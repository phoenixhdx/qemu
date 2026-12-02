/*
 * Polycom's video firmware (v0.image) on the TMS320DM642 of the HDX, seen
 * from the PCI host: a high level model, like hdx-davinci.c for the DM6467.
 *
 * The C64x code cannot run inside qemu-system-ppc, so the model does what
 * the host OBSERVES of that firmware (doc 34):
 *
 *  - the boot: the host loads the COFF through BAR0 (vload_program_coff of
 *    avc) and releases the DSP with HDCR = DSPINT.  The model checks that
 *    the image is Polycom's video firmware (the boot vector at 0 and the
 *    proxy server of the framework in its .const), reads ppc_info at
 *    0x87FF0000, prints in the host's printf ring and answers the
 *    handshake 0x04050504 -> 0x01020201, waits for startup_flag = 2 and
 *    publishes its receive rings in mproc_info (what LBIPCInit and
 *    ipc_init of the firmware do; the DSP writes host memory with its PCI
 *    master: pciTransfer.c);
 *  - the IPC of Polycom (doc 23 §3): the rings (0x180 + 64 slots), the
 *    doorbell host -> DSP (HDCR = DSPINT, set_remote_interrupt of ipc.ko
 *    for type 2), the text RPC with the result written over the
 *    arguments, the data channel in mode 2 ({addr, len} records, the
 *    "Input" buffer of the Packer);
 *  - the video chain of VideoSubsys3 that avc builds on a TI DSP
 *    (VideoDecChainInit_TI + VideoOutSubChainInit 1..4: H26xDecoder ->
 *    VideoChannel -> ImageProc -> VideoOutChan, all on the DM642): the
 *    decoder is libavcodec of the host (hdx-davinci-codec.c) in a thread;
 *    the VideoOutChan opens the video port display (VPORTDIS) with
 *    SetIOParams and leaves its frames in the SDRAM of the DSP, 4:2:2
 *    (Y plane + CbCr), where hdx_dm642_vport_frame() hands them to the
 *    board: the video port of DM642 #n is the input DSPn of the Gipper.
 *
 * What is NOT the real chip: the internal timing, the VPORT clocking, the
 * DSP -> host doorbell (the host polls), the encoder, the capture and the
 * compositor (CompositorChan/CompSrcChan are accepted as plain channels).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/thread.h"
#include "qemu/timer.h"
#include "hw/misc/hdx-dm642.h"
#include "hw/misc/hdx-davinci-codec.h"
#include "hw/pci/pci_device.h"
#include "trace.h"

#define FW_PPC_INFO         0x87FF0000u
#define FW_RING_DATA        0x87F00000u   /* the receive rings (HLE) */
#define FW_RING_CTL         0x87F80000u
#define FW_HEAP             0x80100000u   /* the heap of the BIOS */
#define FW_HEAP_END         0x87A00000u   /* .far starts here */
#define FW_TEXT             0x87A00000u
#define FW_TEXT_END         0x87EC0000u

#define PPC_PROCNUM         0x10
#define PPC_PRINT_ADDR      0x28
#define PPC_PRINT_SIZE      0x2C
#define PPC_STARTUP         0x30
#define PPC_MPROC           0x34

#define PQ_RD               0
#define PQ_HS               1
#define PQ_WR               2
#define PQ_DATA             4
#define PQ_MAX_WORDS        ((0x7fbc - 0x14) / 4)
#define HS_HELLO            0x04050504u
#define HS_READY            0x01020201u

#define MPROC_CTL(p, q)     (0x50 + (p) * 0xF0 + (q) * 4)
#define MPROC_DATA(p, q)    (0xA0 + (p) * 0xF0 + (q) * 4)

#define RB_HDR              0x180
#define RB_ENTRIES          64
#define RB_CTL_SIZE         0x200
#define RB_DATA_SIZE        0x1400

#define IN_HDR              0x40
#define BUFT_DESCLEN        0x08
#define BUFT_PDATA          0x10
#define BUFT_PTR            0x18
#define BUFT_LEN            0x1C
#define BUFT_SRCBUF         0x2C
#define BUFT_OWNER          0x34
#define PKT_LEN             0x1C
#define PKT_FLAGS           0x9C
#define PKT_SPAN            0x1B4

#define FW_MAX_MODS         48
#define FW_MAX_QUEUED       3
#define FW_VOUT_BUFS        3
#define NFMT                21

enum {
    K_VOUT  = 1 << 0,   /* VideoOutChan */
    K_VIN   = 1 << 1,   /* VideoInChannel */
    K_VCHAN = 1 << 2,   /* VideoChannel and the other plain channels */
    K_IMG   = 1 << 3,   /* ImageProc, ImageProcS, ImageProcT */
    K_DEC   = 1 << 4,   /* H26xDecoder */
    K_ENC   = 1 << 5,   /* H26xEncoder */
    K_ALL   = 0x3f,
};

/* the classes of the video module DB of v0.image (its strings) */
static const struct {
    const char *name;
    unsigned kind;
} fw_moddb[] = {
    { "VideoOutChan",   K_VOUT },
    { "VideoInChannel", K_VIN },
    { "VideoChannel",   K_VCHAN },
    { "CompositorChan", K_VCHAN },
    { "CompSrcChan",    K_VCHAN },
    { "ImageProc",      K_IMG },
    { "ImageProcS",     K_IMG },
    { "ImageProcT",     K_IMG },
    { "H26xDecoder",    K_DEC },
    { "H26xEncoder",    K_ENC },
};

typedef enum {
    FW_OFF,             /* in reset, or no valid image */
    FW_BOOTING,         /* the BIOS starts: the printf handshake */
    FW_WAIT_HOST,       /* waiting for startup_flag = 2 */
    FW_UP,
} FwStage;

typedef struct FwMod {
    bool used, inited, enabled, running;
    uint32_t handle, cookie;
    unsigned kind;
    char name[24];
    int inst, state;
    uint32_t out[4];
    int nout;
    int fmt[NFMT];
    int iop[6];         /* SetIOParams: ioRoute refresh frameRate port1 port2 maxBufs */
    int algorithm, maxw, maxh;
    unsigned dw, dh;
    GByteArray *au;
    bool fu_open;
    /* VideoOutChan: the VPORTDIS buffers in the SDRAM */
    bool vp_open;
    uint32_t vbuf[FW_VOUT_BUFS];
    unsigned vw, vh;
    int vcur;
} FwMod;

typedef struct FwWork {
    struct FwWork *next;
    uint32_t handle;
    bool reset;
    uint8_t *data;
    size_t len;
    unsigned w, h;
} FwWork;

struct HdxDm642Fw {
    HdxDm642State *s;
    FwStage stage;
    QEMUTimer *timer;
    QEMUBH *ipc_bh, *pic_bh;
    uint32_t procnum;
    uint64_t pq_addr, mproc;
    uint32_t pq_size, pq_wr;
    unsigned ctl_rd, data_rd, host_ctl_wr;
    uint32_t tag;
    FwMod mods[FW_MAX_MODS];
    uint32_t next_handle;
    uint32_t heap_top;
    GArray *deferred;
    /* the decoder thread */
    QemuThread thread;
    QemuMutex lock;
    QemuCond cond;
    FwWork *in_head, **in_tail, *out_head, **out_tail;
    unsigned queued;
    bool quit;
    /* the frame on the video port */
    FwMod *vp;
    uint32_t vp_seq;
};

/* ---------------------------------------------------------------------- */

static uint8_t *fw_mem(HdxDm642Fw *f, uint32_t addr, uint32_t len)
{
    return hdx_dm642_dsp_ptr(f->s, addr, len);
}

static uint32_t fw_host_rd32(HdxDm642Fw *f, uint64_t a)
{
    uint32_t v = 0;

    pci_dma_read(&f->s->parent_obj, a, &v, 4);
    return le32_to_cpu(v);
}

static void fw_host_wr32(HdxDm642Fw *f, uint64_t a, uint32_t v)
{
    v = cpu_to_le32(v);
    pci_dma_write(&f->s->parent_obj, a, &v, 4);
}

static void G_GNUC_PRINTF(2, 3) fw_printf(HdxDm642Fw *f, const char *fmt, ...)
{
    g_autofree char *text = NULL;
    g_autofree uint32_t *w = NULL;
    va_list ap;
    uint32_t n, size, rd;
    size_t len;

    va_start(ap, fmt);
    text = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    trace_hdx_dm642_fw_printf(f->s->name, text);
    if (!f->pq_addr) {
        return;
    }
    len = strlen(text) + 1;
    n = 1 + (len + 3) / 4;
    size = MIN(f->pq_size, PQ_MAX_WORDS);
    if (n + 1 > size) {
        return;
    }
    rd = fw_host_rd32(f, f->pq_addr + PQ_RD * 4);
    if (f->pq_wr + n + 1 > size) {
        if (rd == 0 || rd > f->pq_wr) {
            return;
        }
        fw_host_wr32(f, f->pq_addr + (PQ_DATA + f->pq_wr) * 4, 0);
        f->pq_wr = 0;
    } else if (rd > f->pq_wr && f->pq_wr + n >= rd) {
        return;
    }
    w = g_new0(uint32_t, n);
    w[0] = cpu_to_le32(n);
    memcpy(&w[1], text, len);
    pci_dma_write(&f->s->parent_obj, f->pq_addr + (PQ_DATA + f->pq_wr) * 4,
                  w, n * 4);
    f->pq_wr += n;
    fw_host_wr32(f, f->pq_addr + PQ_WR * 4, f->pq_wr);
}

/* ipcc_write of the DSP: the host's ring for this processor in mproc_info */
static void fw_send(HdxDm642Fw *f, const char *msg)
{
    uint32_t ring = fw_host_rd32(f, f->mproc + MPROC_CTL(0, f->procnum));
    size_t len = strlen(msg) + 1;
    uint64_t slot;

    trace_hdx_dm642_fw_tx(f->s->name, msg);
    if (!ring || len > RB_CTL_SIZE - 4) {
        return;
    }
    slot = ring + RB_HDR + (uint64_t)f->host_ctl_wr * RB_CTL_SIZE;
    pci_dma_write(&f->s->parent_obj, slot + 4, msg, len);
    fw_host_wr32(f, slot, len);
    f->host_ctl_wr = (f->host_ctl_wr + 1) % RB_ENTRIES;
}

static void G_GNUC_PRINTF(5, 6) fw_call(HdxDm642Fw *f, int prio,
                                        const char *func, uint32_t handle,
                                        const char *fmt, ...)
{
    g_autofree char *args = NULL;
    g_autofree char *msg = NULL;
    va_list ap;

    va_start(ap, fmt);
    args = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    f->tag += 0x1c0;
    msg = g_strdup_printf("%8.8x %1.1d CALL %s %x %s", f->tag, prio, func,
                          handle, args);
    fw_send(f, msg);
}

/* MEM_alloc of the BIOS heap: a bump allocator (the host reuses buffers) */
static uint32_t fw_alloc(HdxDm642Fw *f, uint32_t size)
{
    uint32_t a = ROUND_UP(f->heap_top, 0x80);

    if (!size || a + (uint64_t)size > FW_HEAP_END) {
        return 0;
    }
    f->heap_top = a + size;
    return a;
}

/* ---------------------------------------------------------------------- */
/* The modules                                                             */

static FwMod *fw_mod(HdxDm642Fw *f, uint32_t handle)
{
    for (int i = 0; i < FW_MAX_MODS; i++) {
        if (f->mods[i].used && f->mods[i].handle == handle) {
            return &f->mods[i];
        }
    }
    return NULL;
}

static void fw_queue(HdxDm642Fw *f, FwWork *w)
{
    qemu_mutex_lock(&f->lock);
    w->next = NULL;
    *f->in_tail = w;
    f->in_tail = &w->next;
    f->queued++;
    qemu_cond_signal(&f->cond);
    qemu_mutex_unlock(&f->lock);
}

static void fw_queue_reset(HdxDm642Fw *f, uint32_t handle)
{
    FwWork *w = g_new0(FwWork, 1);

    w->handle = handle;
    w->reset = true;
    fw_queue(f, w);
}

static unsigned fw_queued(HdxDm642Fw *f)
{
    unsigned n;

    qemu_mutex_lock(&f->lock);
    n = f->queued;
    qemu_mutex_unlock(&f->lock);
    return n;
}

static void fw_mod_free(HdxDm642Fw *f, FwMod *m)
{
    if (f->vp == m) {
        f->vp = NULL;
    }
    if (m->kind == K_DEC) {
        fw_queue_reset(f, m->handle);
    }
    if (m->au) {
        g_byte_array_unref(m->au);
    }
    memset(m, 0, sizeof(*m));
}

static void fw_set_state(HdxDm642Fw *f, FwMod *m, int state)
{
    int old = m->state;

    m->state = state;
    if (old != state) {
        fw_call(f, 0, "CallCallbacks", m->cookie, "StateChanged %d %d",
                old, state);
    }
}

/* ---- VideoOutChan: vidout_open on the video port (VPORTDIS) ---- */

static void fw_vp_paint_black(HdxDm642Fw *f, FwMod *m, uint32_t buf)
{
    uint8_t *y = fw_mem(f, buf, 2 * m->vw * m->vh);

    if (y) {
        memset(y, 0x10, m->vw * m->vh);
        memset(y + m->vw * m->vh, 0x80, m->vw * m->vh);
    }
}

static void fw_vout_open(HdxDm642Fw *f, FwMod *m)
{
    unsigned w = m->fmt[1], h = m->fmt[2];
    int port = m->iop[3];

    fw_set_state(f, m, 1);
    if (!w || !h) {
        w = 1280;
        h = 720;
    }
    fw_printf(f, "VideoOutSetState: vidout_open port %d, width %u, height %u, "
              "refresh %d, prog %d, pri %d", port, w, h, m->iop[1], 1, 9);
    if (port < 0 || port > 2) {
        /* vportdis.c: assert(portNum < 3) */
        fw_printf(f, "Assertion failed, (portNum < 3), file vportdis.c, line 163");
        return;
    }
    if (w > 1920 || h > 1080 || (w & 1)) {
        fw_printf(f, "vidout_open: FAILED!!! %ux%u", w, h);
        return;
    }
    if (!m->vbuf[0] || w * h > m->vw * m->vh) {
        for (int i = 0; i < FW_VOUT_BUFS; i++) {
            m->vbuf[i] = fw_alloc(f, 2 * w * h);
            if (!m->vbuf[i]) {
                fw_printf(f, "vidout_open: MEM_alloc failed");
                return;
            }
        }
    }
    m->vw = w;
    m->vh = h;
    for (int i = 0; i < FW_VOUT_BUFS; i++) {
        fw_vp_paint_black(f, m, m->vbuf[i]);
    }
    m->vcur = 0;
    m->vp_open = true;
    f->vp = m;
    f->vp_seq++;
    fw_printf(f, "VideoOutSetState: VP%d display opened %ux%u, %d buffers",
              port, w, h, FW_VOUT_BUFS);
    fw_set_state(f, m, 2);
}

static void fw_vout_close(HdxDm642Fw *f, FwMod *m)
{
    m->vp_open = false;
    if (f->vp == m) {
        f->vp = NULL;
    }
    fw_set_state(f, m, 0);
}

/* the picture (I420) into the next buffer, scaled as the ImageProc does */
static void fw_vout_frame(HdxDm642Fw *f, FwMod *m, const FwWork *pic)
{
    int idx = (m->vcur + 1) % FW_VOUT_BUFS;
    uint8_t *y = fw_mem(f, m->vbuf[idx], 2 * m->vw * m->vh), *c;
    unsigned cw = (pic->w + 1) / 2;
    const uint8_t *py = pic->data;
    const uint8_t *pu = py + (size_t)pic->w * pic->h;
    const uint8_t *pv = pu + (size_t)cw * ((pic->h + 1) / 2);

    if (!y || !m->vp_open) {
        return;
    }
    c = y + m->vw * m->vh;
    for (unsigned r = 0; r < m->vh; r++) {
        unsigned sy = (uint64_t)r * pic->h / m->vh;
        const uint8_t *yr = py + (size_t)sy * pic->w;
        const uint8_t *ur = pu + (size_t)(sy / 2) * cw;
        const uint8_t *vr = pv + (size_t)(sy / 2) * cw;
        uint8_t *yo = y + (size_t)r * m->vw, *co = c + (size_t)r * m->vw;

        for (unsigned x = 0; x < m->vw; x++) {
            unsigned sx = (uint64_t)x * pic->w / m->vw;

            yo[x] = yr[sx];
            co[x] = (x & 1) ? vr[sx / 2] : ur[sx / 2];
        }
    }
    m->vcur = idx;
    f->vp_seq++;
}

static void fw_route(HdxDm642Fw *f, FwMod *from, const FwWork *pic, int depth)
{
    if (depth > 8) {
        return;
    }
    for (int i = 0; i < from->nout; i++) {
        FwMod *m = fw_mod(f, from->out[i]);

        if (!m) {
            continue;
        }
        if (m->kind == K_VOUT) {
            if (m->state == 2) {
                fw_vout_frame(f, m, pic);
            }
        } else if (m->state == 2 && (m->enabled || m->kind == K_IMG)) {
            fw_route(f, m, pic, depth + 1);
        }
    }
}

/* ---------------------------------------------------------------------- */
/* The decoder (the C64x codec), in its thread                             */

static void *fw_dec_thread(void *opaque)
{
    HdxDm642Fw *f = opaque;
    HdxDavinciDecoder *dec = NULL;
    uint32_t dec_handle = 0;

    qemu_mutex_lock(&f->lock);
    for (;;) {
        FwWork *w;
        HdxDavinciFrame fr;

        while (!f->quit && !f->in_head) {
            qemu_cond_wait(&f->cond, &f->lock);
        }
        if (f->quit) {
            break;
        }
        w = f->in_head;
        f->in_head = w->next;
        if (!f->in_head) {
            f->in_tail = &f->in_head;
        }
        qemu_mutex_unlock(&f->lock);

        if (w->reset || (dec && dec_handle != w->handle)) {
            hdx_davinci_decoder_free(dec);
            dec = NULL;
        }
        if (!w->reset && !dec) {
            dec = hdx_davinci_decoder_new();
            dec_handle = w->handle;
            if (!dec) {
                warn_report_once("hdx-dm642: no H.264 decoder in the host "
                                 "(%s): no picture",
                                 hdx_davinci_decoder_backend());
            }
        }
        if (!w->reset && dec &&
            hdx_davinci_decoder_decode(dec, w->data, w->len, &fr) == 0) {
            unsigned cw = (fr.width + 1) / 2, ch = (fr.height + 1) / 2;
            FwWork *pic = g_new0(FwWork, 1);
            uint8_t *p;

            pic->handle = w->handle;
            pic->w = fr.width;
            pic->h = fr.height;
            pic->len = (size_t)fr.width * fr.height + 2 * (size_t)cw * ch;
            pic->data = p = g_malloc(pic->len);
            for (int r = 0; r < fr.height; r++, p += fr.width) {
                memcpy(p, fr.data[0] + (size_t)r * fr.stride[0], fr.width);
            }
            for (int pl = 1; pl < 3; pl++) {
                for (unsigned r = 0; r < ch; r++, p += cw) {
                    memcpy(p, fr.data[pl] + (size_t)r * fr.stride[pl], cw);
                }
            }
            hdx_davinci_frame_release(&fr);
            qemu_mutex_lock(&f->lock);
            *f->out_tail = pic;
            f->out_tail = &pic->next;
            qemu_mutex_unlock(&f->lock);
        }
        g_free(w->data);
        g_free(w);
        qemu_mutex_lock(&f->lock);
        f->queued--;
        qemu_mutex_unlock(&f->lock);
        qemu_bh_schedule(f->pic_bh);
        qemu_mutex_lock(&f->lock);
    }
    qemu_mutex_unlock(&f->lock);
    hdx_davinci_decoder_free(dec);
    return NULL;
}

static void fw_return_buf(HdxDm642Fw *f, uint32_t owner, uint32_t src)
{
    fw_call(f, 1, "ProxyReturnBuf", owner, "%x", src);
}

static void fw_pic_bh(void *opaque)
{
    HdxDm642Fw *f = opaque;
    FwWork *list;

    qemu_mutex_lock(&f->lock);
    list = f->out_head;
    f->out_head = NULL;
    f->out_tail = &f->out_head;
    qemu_mutex_unlock(&f->lock);

    while (list) {
        FwWork *pic = list;
        FwMod *m = fw_mod(f, pic->handle);

        list = pic->next;
        if (f->stage == FW_UP && m && m->kind == K_DEC && m->state == 2) {
            if (pic->w != m->dw || pic->h != m->dh) {
                m->dw = pic->w;
                m->dh = pic->h;
                fw_printf(f, "H26xDecoder: new resolution %ux%u", m->dw, m->dh);
                fw_call(f, 0, "CallCallbacks", m->cookie, "8 0 %u %u 0 0",
                        m->dh, m->dw);
            }
            fw_route(f, m, pic, 0);
        }
        g_free(pic->data);
        g_free(pic);
    }
    while (f->deferred->len >= 2 && fw_queued(f) < FW_MAX_QUEUED) {
        uint32_t owner = g_array_index(f->deferred, uint32_t, 0);
        uint32_t src = g_array_index(f->deferred, uint32_t, 1);

        g_array_remove_range(f->deferred, 0, 2);
        fw_return_buf(f, owner, src);
    }
}

/* ---- the bitstream: the Packer's buffer of RFC 3984 packets -> Annex-B ---- */

static const uint8_t fw_startcode[4] = { 0, 0, 0, 1 };

static void fw_au_submit(HdxDm642Fw *f, FwMod *m)
{
    FwWork *w;

    if (!m->au || !m->au->len) {
        return;
    }
    w = g_new0(FwWork, 1);
    w->handle = m->handle;
    w->len = m->au->len;
    w->data = (uint8_t *)g_byte_array_free(m->au, FALSE);
    m->au = NULL;
    m->fu_open = false;
    fw_queue(f, w);
}

static void fw_depacketize(FwMod *m, const uint8_t *p, uint32_t len)
{
    uint8_t type;

    if (!len) {
        return;
    }
    if (!m->au) {
        m->au = g_byte_array_new();
    }
    type = p[0] & 0x1f;
    if (type >= 1 && type <= 23) {
        g_byte_array_append(m->au, fw_startcode, 4);
        g_byte_array_append(m->au, p, len);
        m->fu_open = false;
    } else if (type == 24) {
        uint32_t o = 1;

        while (o + 2 <= len) {
            uint32_t n = (p[o] << 8) | p[o + 1];

            o += 2;
            if (!n || o + n > len) {
                break;
            }
            g_byte_array_append(m->au, fw_startcode, 4);
            g_byte_array_append(m->au, p + o, n);
            o += n;
        }
        m->fu_open = false;
    } else if (type == 28 && len > 2) {
        if (p[1] & 0x80) {
            uint8_t hdr = (p[0] & 0xe0) | (p[1] & 0x1f);

            g_byte_array_append(m->au, fw_startcode, 4);
            g_byte_array_append(m->au, &hdr, 1);
            m->fu_open = true;
        }
        if (m->fu_open) {
            g_byte_array_append(m->au, p + 2, len - 2);
        }
        if (p[1] & 0x40) {
            m->fu_open = false;
        }
    }
}

static void fw_dec_input(HdxDm642Fw *f, FwMod *m, const uint8_t *p,
                         uint32_t len)
{
    uint32_t o = 0;

    while (o + 4 <= len) {
        uint32_t n = ldl_be_p(p + o), plen;
        const uint8_t *desc = p + o + 4;

        if (!n) {
            return;
        }
        if (o + 4 + PKT_SPAN + (uint64_t)n > len) {
            break;
        }
        plen = ldl_be_p(desc + PKT_LEN);
        if (n != ((plen + 3) & ~3u)) {
            break;
        }
        fw_depacketize(m, desc + PKT_SPAN, plen);
        if (ldl_be_p(desc + PKT_FLAGS) & 1) {
            fw_au_submit(f, m);
        }
        o += 4 + PKT_SPAN + n;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "%s: H26xDecoder: bad packet buffer at "
                  "+0x%x\n", f->s->name, o);
}

static void fw_data_msg(HdxDm642Fw *f, uint32_t addr, uint32_t len)
{
    uint8_t *b = fw_mem(f, addr, len);
    char hdr[IN_HDR + 1], func[16];
    unsigned tag, prio, handle;
    uint32_t desclen, pdata, ptr, plen, owner, src, off;
    FwMod *m;

    if (!b || len < IN_HDR + 0x40) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: ipcd: bad record {0x%08x, %u}\n",
                      f->s->name, addr, len);
        return;
    }
    memcpy(hdr, b, IN_HDR);
    hdr[IN_HDR] = '\0';
    if (sscanf(hdr, "%x %u CALL %15s %x", &tag, &prio, func, &handle) != 4 ||
        strcmp(func, "Input")) {
        return;
    }
    desclen = lduw_be_p(b + IN_HDR + BUFT_DESCLEN);
    pdata = ldl_be_p(b + IN_HDR + BUFT_PDATA);
    ptr = ldl_be_p(b + IN_HDR + BUFT_PTR);
    plen = ldl_be_p(b + IN_HDR + BUFT_LEN);
    src = ldl_be_p(b + IN_HDR + BUFT_SRCBUF);
    owner = ldl_be_p(b + IN_HDR + BUFT_OWNER);
    off = IN_HDR + desclen + (ptr - pdata);

    m = fw_mod(f, handle);
    if (m && m->kind == K_DEC && m->state == 2 && m->enabled && m->running &&
        off <= len && plen <= len - off) {
        fw_dec_input(f, m, b + off, plen);
    }
    if (fw_queued(f) >= FW_MAX_QUEUED) {
        g_array_append_val(f->deferred, owner);
        g_array_append_val(f->deferred, src);
    } else {
        fw_return_buf(f, owner, src);
    }
}

/* ---------------------------------------------------------------------- */
/* The RPC servers                                                         */

static int fw_ints(const char *args, int *v, int n)
{
    int i = 0;
    char *end;

    while (i < n) {
        long x = strtol(args, &end, 0);

        if (end == args) {
            break;
        }
        v[i++] = x;
        args = end;
    }
    return i;
}

static void fw_change_state(HdxDm642Fw *f, FwMod *m, int st, GString *res)
{
    g_string_append(res, "0");
    if (st == 1 || st == 2) {
        if (m->state == 2) {
            return;
        }
        if (m->kind == K_VOUT) {
            fw_vout_open(f, m);
        } else if (m->kind == K_DEC) {
            fw_set_state(f, m, 1);
            if (m->algorithm != 3 || m->maxw <= 0 || m->maxh <= 0) {
                fw_printf(f, "H26xDecChanSetState: algorithm %d %dx%d "
                          "not supported", m->algorithm, m->maxw, m->maxh);
                return;
            }
            m->running = true;
            m->dw = m->dh = 0;
            fw_set_state(f, m, 2);
            fw_call(f, 0, "CallCallbacks", m->cookie, "9 0 0 0 0 0");
        } else {
            fw_set_state(f, m, 2);
        }
    } else if (st == 0 || st == 3) {
        if (m->kind == K_VOUT) {
            fw_vout_close(f, m);
            return;
        }
        if (m->kind == K_DEC && m->running) {
            m->running = false;
            if (m->au) {
                g_byte_array_set_size(m->au, 0);
            }
            fw_queue_reset(f, m->handle);
        }
        fw_set_state(f, m, 0);
    }
}

/* the methods of Mod/Chan/VideoChan/VideoOutChan/VideoCodecChan; false = unknown */
static bool fw_method(HdxDm642Fw *f, FwMod *m, const char *func,
                      const char *args, GString *res)
{
    int v[NFMT] = { 0 };
    unsigned h = 0;

    if (!strcmp(func, "Init")) {
        char name[32];
        int inst = 0;

        if (sscanf(args, "%31s %d", name, &inst) < 2 || strcmp(name, m->name)) {
            g_string_append(res, "-1");
        } else {
            m->inst = inst;
            m->inited = true;
            g_string_append(res, "0");
        }
    } else if (!m->inited) {
        return false;
    } else if (!strcmp(func, "ChangeState")) {
        fw_ints(args, v, 1);
        fw_change_state(f, m, v[0], res);
    } else if (!strcmp(func, "GetState")) {
        g_string_append_printf(res, "0 %d", m->state);
    } else if (!strcmp(func, "SetEnable")) {
        fw_ints(args, v, 1);
        m->enabled = v[0] != 0;
        g_string_append(res, "0");
    } else if (!strcmp(func, "AddOutput")) {
        int proc = -1;

        if (sscanf(args, "%x %d", &h, &proc) < 1) {
            g_string_append(res, "-1");
            return true;
        }
        if (proc != (int)f->procnum) {
            fw_printf(f, "AddOutput: %s -> proc %d not modelled", m->name, proc);
        } else if (m->nout < (int)ARRAY_SIZE(m->out)) {
            m->out[m->nout++] = h;
        }
        g_string_append(res, "0");
    } else if (!strcmp(func, "DeleteOutput")) {
        sscanf(args, "%x", &h);
        for (int i = 0; i < m->nout; i++) {
            if (m->out[i] == h) {
                m->out[i] = m->out[--m->nout];
                break;
            }
        }
        g_string_append(res, "0");
    } else if (!strcmp(func, "SetOutputFormat")) {
        if (fw_ints(args, v, NFMT) != NFMT) {
            g_string_append(res, "-1");
        } else {
            memcpy(m->fmt, v, sizeof(v));
            g_string_append(res, "0");
            /* a new size on an open video port: VideoOutInput ReConfig */
            if (m->kind == K_VOUT && m->vp_open &&
                ((unsigned)v[1] != m->vw || (unsigned)v[2] != m->vh)) {
                fw_printf(f, "======VideoOutInput: Issue ReConfig for vout "
                          "driver mode from %d x %d to %d x %d ",
                          m->vw, m->vh, v[1], v[2]);
                m->state = 0;
                fw_vout_open(f, m);
            }
        }
    } else if (!strcmp(func, "GetOutputFormat") ||
               !strcmp(func, "GetInputFormat")) {
        g_string_append(res, "0");
        for (int i = 0; i < NFMT; i++) {
            g_string_append_printf(res, " %d", m->fmt[i]);
        }
    } else if (!strcmp(func, "SetIOParams") && (m->kind & (K_VOUT | K_VIN))) {
        fw_ints(args, m->iop, 6);
        g_string_append(res, "0");
    } else if (!strcmp(func, "SetAlgorithm")) {
        fw_ints(args, &m->algorithm, 1);
        g_string_append(res, "0");
    } else if (!strcmp(func, "GetAlgorithm")) {
        g_string_append_printf(res, "0 %d", m->algorithm);
    } else if (!strcmp(func, "SetMaxCodingFormat")) {
        fw_ints(args, v, 2);
        m->maxw = v[0];
        m->maxh = v[1];
        g_string_append(res, "0");
    } else if (!strncmp(func, "Get", 3)) {
        g_string_append(res, "0 0");
    } else if (!strncmp(func, "Set", 3) || !strcmp(func, "Exit") ||
               !strcmp(func, "Flush") || !strcmp(func, "Restart") ||
               !strcmp(func, "UseBufPool") || !strcmp(func, "VideoUseBufPool")) {
        /* the setters that only store their value (SetFrameRate, ...) */
        g_string_append(res, "0");
    } else {
        return false;
    }
    return true;
}

static bool fw_proxy(HdxDm642Fw *f, const char *func, uint32_t handle,
                     const char *args, GString *res)
{
    if (!strcmp(func, "ProxyAllocMod")) {
        unsigned cookie;
        char name[32];
        int inst = 0;

        if (sscanf(args, "%x %31s %d", &cookie, name, &inst) >= 2) {
            for (unsigned i = 0; i < ARRAY_SIZE(fw_moddb); i++) {
                if (strcmp(name, fw_moddb[i].name)) {
                    continue;
                }
                for (int j = 0; j < FW_MAX_MODS; j++) {
                    FwMod *m = &f->mods[j];

                    if (m->used) {
                        continue;
                    }
                    memset(m, 0, sizeof(*m));
                    m->used = true;
                    m->handle = f->next_handle;
                    f->next_handle += 0x1000;
                    m->cookie = cookie;
                    m->kind = fw_moddb[i].kind;
                    m->inst = inst;
                    pstrcpy(m->name, sizeof(m->name), name);
                    g_string_append_printf(res, "0x%x", m->handle);
                    return true;
                }
            }
        }
        fw_printf(f, "ProxyAllocModServer: can't clone %s", args);
        g_string_append(res, "0x0");
    } else if (!strcmp(func, "ProxyFreeMod")) {
        FwMod *m = fw_mod(f, handle);

        if (m) {
            fw_mod_free(f, m);
        }
        g_string_append(res, "0");
    } else if (!strcmp(func, "ProxyAllocMem")) {
        int size = 0;

        sscanf(args, "%d", &size);
        g_string_append_printf(res, "0x%x", size > 0 ? fw_alloc(f, size) : 0);
    } else if (!strcmp(func, "ProxyFreeMem")) {
        g_string_append(res, "0");
    } else if (!strcmp(func, "ProxyReturnBuf")) {
        return false;
    } else {
        g_string_append(res, "0");
    }
    return true;
}

static void fw_ctl_msg(HdxDm642Fw *f, char *msg)
{
    char kind[8], func[64];
    unsigned tag, handle;
    int prio, pos = 0;
    g_autoptr(GString) res = g_string_new(NULL);
    g_autoptr(GString) reply = NULL;
    bool answer = true;

    trace_hdx_dm642_fw_rx(f->s->name, msg);
    if (sscanf(msg, "%x %d %7s %63s %x%n", &tag, &prio, kind, func, &handle,
               &pos) != 5 || strcmp(kind, "CALL")) {
        return;
    }
    if (msg[pos] == ' ') {
        pos++;
    }
    if (!strncmp(func, "Proxy", 5)) {
        answer = fw_proxy(f, func, handle, msg + pos, res);
    } else {
        FwMod *m = fw_mod(f, handle);

        if (!m || !fw_method(f, m, func, msg + pos, res)) {
            fw_printf(f, "unknown remote function:%s", func);
            g_string_append(res, "-25");
        }
    }
    if (!answer) {
        return;
    }
    reply = g_string_new_len(msg, pos);
    if (reply->len >= 15) {
        memcpy(reply->str + 11, "RETN", 4);
    }
    g_string_append(reply, res->str);
    fw_send(f, reply->str);
}

static void fw_ipc_bh(void *opaque)
{
    HdxDm642Fw *f = opaque;
    uint8_t *ctl, *data;

    if (f->stage != FW_UP) {
        return;
    }
    ctl = fw_mem(f, FW_RING_CTL, RB_HDR + RB_ENTRIES * RB_CTL_SIZE);
    data = fw_mem(f, FW_RING_DATA, RB_HDR + RB_ENTRIES * RB_DATA_SIZE);
    if (!ctl || !data) {
        return;
    }
    for (int guard = 0; guard < 4 * RB_ENTRIES; guard++) {
        uint8_t *slot = ctl + RB_HDR + f->ctl_rd * RB_CTL_SIZE;
        uint32_t len = ldl_le_p(slot);
        char msg[RB_CTL_SIZE];
        bool any = false;

        if (len) {
            len = MIN(len, RB_CTL_SIZE - 4);
            memcpy(msg, slot + 4, len);
            msg[len] = '\0';
            stl_le_p(slot, 0);
            f->ctl_rd = (f->ctl_rd + 1) % RB_ENTRIES;
            stl_le_p(ctl + 0x80, f->ctl_rd);
            fw_ctl_msg(f, msg);
            any = true;
        }
        slot = data + RB_HDR + f->data_rd * RB_DATA_SIZE;
        len = ldl_le_p(slot);
        if (len) {
            uint32_t a = ldl_le_p(slot + 4), dlen = ldl_le_p(slot + 8);

            stl_le_p(slot, 0);
            f->data_rd = (f->data_rd + 1) % RB_ENTRIES;
            stl_le_p(data + 0x80, f->data_rd);
            if (len == 8) {
                fw_data_msg(f, a, dlen);
            }
            any = true;
        }
        if (!any) {
            break;
        }
    }
}

/* ---------------------------------------------------------------------- */
/* The boot                                                                */

static void fw_ring_init(HdxDm642Fw *f, uint32_t addr, uint32_t esize)
{
    uint8_t *r = fw_mem(f, addr, RB_HDR + RB_ENTRIES * esize);

    memset(r, 0, RB_HDR + RB_ENTRIES * esize);
    stl_le_p(r + 0x100, RB_ENTRIES);
    stl_le_p(r + 0x104, esize);
    stl_le_p(r + 0x10C, RB_ENTRIES - 1);
    stl_le_p(r + 0x110, addr);
    stl_le_p(r + 0x114, RB_HDR + RB_ENTRIES * esize);
}

/* Polycom's video firmware: the boot vector and the proxy framework */
static const char *fw_image_invalid(HdxDm642Fw *f)
{
    /* a string of its proxy server (in .const: loaded by the COFF loader) */
    static const char sig[] = "unknown remote function";
    uint8_t *vec = fw_mem(f, 0, 0x200);
    uint8_t *text = fw_mem(f, FW_TEXT, FW_TEXT_END - FW_TEXT);
    bool any = false;

    for (int i = 0; vec && i < 0x200; i++) {
        any |= vec[i] != 0;
    }
    if (!any) {
        return "no boot vector at 0 (.hwi_vec)";
    }
    if (!text || !memmem(text, FW_TEXT_END - FW_TEXT, sig, sizeof(sig) - 1)) {
        return "no Polycom framework at 0x87a00000 (not v0.image)";
    }
    return NULL;
}

static void fw_tick(void *opaque)
{
    HdxDm642Fw *f = opaque;
    uint8_t *ppc = fw_mem(f, FW_PPC_INFO, 0x100);
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);

    if (!ppc) {
        return;
    }
    switch (f->stage) {
    case FW_BOOTING:
        f->procnum = ldl_le_p(ppc + PPC_PROCNUM);
        f->pq_addr = ldl_le_p(ppc + PPC_PRINT_ADDR);
        f->pq_size = ldl_le_p(ppc + PPC_PRINT_SIZE);
        f->mproc = ldl_le_p(ppc + PPC_MPROC);
        f->pq_wr = 0;
        if (!f->pq_addr || !f->mproc || f->procnum == 0 || f->procnum > 19) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: ppc_info not valid: the "
                          "firmware waits\n", f->s->name);
            timer_mod(f->timer, now + 200);
            return;
        }
        if (fw_host_rd32(f, f->pq_addr + PQ_HS * 4) != HS_HELLO) {
            timer_mod(f->timer, now + 100);
            return;
        }
        fw_printf(f, "DSP/BIOS up: Polycom video DSP, processor %u",
                  f->procnum);
        fw_host_wr32(f, f->pq_addr + PQ_HS * 4, HS_READY);
        f->stage = FW_WAIT_HOST;
        timer_mod(f->timer, now + 20);
        break;
    case FW_WAIT_HOST:
        if (ldl_le_p(ppc + PPC_STARTUP) != 2) {
            timer_mod(f->timer, now + 20);
            return;
        }
        fw_ring_init(f, FW_RING_CTL, RB_CTL_SIZE);
        fw_ring_init(f, FW_RING_DATA, RB_DATA_SIZE);
        f->ctl_rd = f->data_rd = 0;
        f->host_ctl_wr = 0;
        fw_host_wr32(f, f->mproc + MPROC_CTL(f->procnum, 0), FW_RING_CTL);
        fw_host_wr32(f, f->mproc + MPROC_DATA(f->procnum, 0), FW_RING_DATA);
        f->stage = FW_UP;
        fw_printf(f, "NOTIFY: SYS system state up");
        qemu_bh_schedule(f->ipc_bh);
        break;
    default:
        break;
    }
}

void hdx_dm642_fw_reset(HdxDm642State *s)
{
    HdxDm642Fw *f = s->fw;

    if (!f) {
        return;
    }
    timer_del(f->timer);
    for (int i = 0; i < FW_MAX_MODS; i++) {
        if (f->mods[i].used) {
            fw_mod_free(f, &f->mods[i]);
        }
    }
    g_array_set_size(f->deferred, 0);
    f->vp = NULL;
    f->stage = FW_OFF;
    f->pq_addr = f->mproc = 0;
}

/* DSPINT: the release from reset, or the doorbell of a running DSP */
void hdx_dm642_fw_dspint(HdxDm642State *s, bool was_running)
{
    HdxDm642Fw *f = s->fw;
    const char *bad;

    if (!f) {
        return;
    }
    if (was_running) {
        qemu_bh_schedule(f->ipc_bh);
        return;
    }
    bad = fw_image_invalid(f);
    if (bad) {
        trace_hdx_dm642_fw_printf(s->name, bad);
        qemu_log_mask(LOG_GUEST_ERROR, "%s: %s: the DSP runs garbage\n",
                      s->name, bad);
        f->stage = FW_OFF;
        return;
    }
    f->stage = FW_BOOTING;
    f->next_handle = 0x87a40000;
    f->heap_top = FW_HEAP;
    f->tag = 0x8000a000;
    timer_mod(f->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->boot_ms);
}

bool hdx_dm642_vport_frame(HdxDm642State *s, HdxDavinciVpifFrame *fr)
{
    HdxDm642Fw *f = s->fw;
    FwMod *m = f ? f->vp : NULL;

    if (!m || !m->vp_open || !s->dsp_running || f->stage != FW_UP) {
        return false;
    }
    fr->width = m->vw;
    fr->height = m->vh;
    fr->pitch = m->vw;
    fr->y = fw_mem(f, m->vbuf[m->vcur], 2 * m->vw * m->vh);
    fr->c = fr->y ? fr->y + m->vw * m->vh : NULL;
    fr->seq = f->vp_seq;
    return fr->y != NULL;
}

void hdx_dm642_fw_init(HdxDm642State *s)
{
    HdxDm642Fw *f = g_new0(HdxDm642Fw, 1);

    f->s = s;
    f->timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, fw_tick, f);
    f->ipc_bh = qemu_bh_new(fw_ipc_bh, f);
    f->pic_bh = qemu_bh_new(fw_pic_bh, f);
    f->deferred = g_array_new(FALSE, FALSE, sizeof(uint32_t));
    qemu_mutex_init(&f->lock);
    qemu_cond_init(&f->cond);
    f->in_tail = &f->in_head;
    f->out_tail = &f->out_head;
    s->fw = f;
    qemu_thread_create(&f->thread, "hdx-dm642-dec", fw_dec_thread, f,
                       QEMU_THREAD_DETACHED);
}
