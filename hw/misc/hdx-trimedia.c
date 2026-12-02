/*
 * El Philips/NXP TriMedia TM1700 (PCI 1131:5406) del Polycom HDX: el DSP de
 * audio, con el firmware de audio de Polycom (a0.image), visto desde el host.
 *
 * El programa del TriMedia (VLIW) no se puede ejecutar dentro de
 * qemu-system-ppc, así que el modelo implementa, a alto nivel, lo que el
 * host OBSERVA de ese firmware, con los formatos sacados del lado host
 * (avc, ipc.ko) y de las cadenas del propio a0.image
 * (docs/hdx-fisico/diseno-drivers/32-audio-trimedia-real.md):
 *
 *  - las BARs y los registros que escribe la fábrica (avload,
 *    setup_tm_mmio_regs): BAR0 = la SDRAM (64 MiB), BAR1 = la ventana MMIO;
 *    +0x100030 control (0x40 para, 0x80 arranca; la fábrica lo escribe sin
 *    byte-swap), +0x100034..48 las bases de la SDRAM, +0x100820 el doorbell
 *    del host (2, con byte-swap);
 *  - el arranque: con 0x80 el programa lee ppc_info en SDRAM + 0x3FF0000,
 *    escribe en el anillo printf del host, hace el handshake 0x01020201 y,
 *    con startup_flag = 2, publica sus anillos de recepción en mproc_info
 *    (direcciones PCI de su SDRAM: ipc.ko las traduce restando la BAR0);
 *  - el IPC de Polycom: anillos con cabecera de 0x180 y 64 ranuras, control
 *    (0x200) y datos en "modo 1" (0x1400, los datos dentro de la ranura);
 *  - el RPC "Proxy" de texto: ProxyAllocMod/Init/ProxyFreeMod, los canales
 *    (ChangeState, SetEnable, AddOutput, ...), remmsg (SendCmd/SendRsp: el
 *    firmware pide su configuración al host con "config <nombre> <inst>"),
 *    AudioSubsys.ApiReceive (eWavPlayerMWMChainSetup, eNumWavBufNeeded,
 *    eAudManAudSubSysTimeDiff, ...), ACMpnx;
 *  - los WavPlayer: el host manda PCM lineal de 16 bits LE en búferes de
 *    20 ms ("Input", PacketDescT big-endian, estéreo en planos con
 *    audio.flag = 1) y el DSP los mezcla en la mezcla del parlante
 *    ("SpkWavMix"), que sale por la salida de línea.  La salida es el
 *    audiodev de QEMU (propiedad "audiodev"), a 48 kHz estéreo; sin
 *    audiodev, un temporizador de 10 ms hace de conversor D/A (el audio se
 *    consume al ritmo real pero no se oye).
 *
 * Lo que es del MODELO y no del firmware (doc 32 §7): la profundidad del
 * búfer de entrada del mezclador (3 búferes de 20 ms), el remuestreo a
 * 48 kHz (lineal), las curvas de volumen (soundeffectsvolume 3 dB por paso,
 * speakervolumeraw0 1 dB por paso, lineoutlevel 2 dB por paso con
 * lineoutmode=Fixed), el momento en que se pide la hora al host.  No se
 * modelan los micrófonos (CLink2) salvo el de prueba de "mic-hz" (ver el
 * tap), la salida VCR/DVD aparte, los códecs
 * (AudEnc/AudDec aceptan su configuración pero no producen datos) ni el
 * doorbell DSP -> host por PCI (el modelo usa la entrada del message unit
 * que le da la placa; tm1700_rproc sondea los anillos igual).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/hdx-trimedia.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/pci_regs.h"
#include "trace.h"

#include <math.h>

/* BAR1 */
#define TM_CTRL               0x100030
#define TM_DRAM_BASE          0x100034
#define TM_DRAM_LIMIT         0x100038
#define TM_DRAM_GUARD         0x10003c
#define TM_DRAM_BASE2         0x100048
#define TM_DOORBELL           0x100820
#define TM_CTRL_STOP          0x40
#define TM_CTRL_RUN           0x80

/* la SDRAM */
#define TM_PPC_INFO           0x3FF0000
#define TM_RING_CTL           0x3F00000   /* del modelo: donde rb_open los deja */
#define TM_RING_DATA          0x3F10000
#define TM_RING_FULL          0x3F70000   /* el "flash file" (ipcf) */

/* ppc_info (doc 23 §2, dsp_ipc.c:211-292) */
#define PPC_IPCVERSION        0x00
#define PPC_PROCNUM           0x10
#define PPC_PROCCNT           0x18
#define PPC_PRINT_ADDR        0x28
#define PPC_PRINT_SIZE        0x2C
#define PPC_STARTUP           0x30
#define PPC_MPROC             0x34

#define PQ_RD                 0
#define PQ_HS                 1
#define PQ_WR                 2
#define PQ_DATA               4
#define PQ_MAX_WORDS          ((0x7fbc - 0x14) / 4)
#define HS_READY              0x01020201u

#define MPROC_WDOG(p)         ((p) * 4)
#define MPROC_CTL(p, q)       (0x50 + (p) * 0xF0 + (q) * 4)
#define MPROC_DATA(p, q)      (0xA0 + (p) * 0xF0 + (q) * 4)
#define MPROC_FULL(p, q)      (0xF0 + (p) * 0xF0 + (q) * 4)

static void tm_set_stage(HdxTrimediaState *s, HdxTmStage st);

/* las peticiones de archivos del firmware (avc FFReadHandler) */
#define FF_OPEN_READ          1
#define FF_CLOSE              5
#define FF_TAG                0x46460001  /* la palabra de eco del modelo */
#define AS_ECLINK_WAIT_MS     5000        /* AudioCl2Init: ModFindByName ~5 s */

#define RB_HDR                0x180
#define RB_ENTRIES            64
#define RB_CTL_SIZE           0x200
#define RB_DATA_SIZE          0x1400

#define IN_HDR                0x40
#define WAV_DESC_FLAG         0xAC      /* PacketDescT.audio.flag */

/* AudProxyAPIIndexT */
#define AS_WAV_CHAIN_SETUP    4
#define AS_SET_IPS_FLAG       5
#define AS_EV_MIC_MUTE        7
#define AS_NUM_WAV_BUF        9
#define AS_AUDIO_INPUTS       21
#define AS_AUDIO_METER        22
#define AS_MIC_METER          23
#define AS_TEST_TONE          24
#define AS_DTMF               25
#define AS_DTMF_OFF           26
#define AS_CALL_MIX           28
#define AS_TIME_DIFF          35

#define TONE_HZ               1000
#define TONE_AMP              3277      /* -20 dBFS (el nivel del DSP: [HDX]) */
#define METER_FLOOR           (-96)

#define OUT_RATE              48000
#define MIX_TARGET_BUFS       3         /* del modelo: 60 ms en la entrada
                                         * (propiedad "wav-bufs") */
#define FIFO_FRAMES           OUT_RATE  /* 1 s */
#define TIMEREQ_NS            (10 * NANOSECONDS_PER_SECOND)

/* gAudioModDB + gRemMsgModDB del firmware (los mismos nombres que en avc) */
static const char *const tm_moddb[] = {
    "remmsg", "AudioSubsys", "ASDIn", "ASDOut", "ACMpnx", "LecRefIn",
    "AudEnc", "AudDec", "AudioLecRefDec", "WavPlayer", "AudioIPSOut",
    "POTSEncodeData", "POTSDecodeData", "EClink",
};

/* la configuración que el firmware lee al arrancar AudioSubsys */
static const char *const tm_cfg_names[HDX_TM_NCFG] = {
    "speakervolumeraw0", "soundeffectsvolume", "lineoutlevel", "lineoutmode",
    "vcrdvdoutlevel", "vcrdvdouton", "stereoenable", "audiosleepmute",
    /* registered by a0.image, no .choice: the host must not know them */
    "mictype0", "rabbiteyestatus",
};

/* ---------------------------------------------------------------------- */
/* la memoria del host (PCI, 1:1) y la propia                              */

static uint32_t tm_host_rd32(HdxTrimediaState *s, uint64_t addr)
{
    uint32_t v = 0;

    pci_dma_read(&s->parent_obj, addr, &v, 4);
    return le32_to_cpu(v);
}

static void tm_host_wr32(HdxTrimediaState *s, uint64_t addr, uint32_t v)
{
    v = cpu_to_le32(v);
    pci_dma_write(&s->parent_obj, addr, &v, 4);
}

static uint8_t *tm_sdram(HdxTrimediaState *s, uint32_t off, uint32_t len)
{
    if ((uint64_t)off + len > HDX_TRIMEDIA_SDRAM_SIZE) {
        return NULL;
    }
    return s->sdram_ptr + off;
}

static void G_GNUC_PRINTF(2, 3) tm_printf(HdxTrimediaState *s,
                                          const char *fmt, ...)
{
    g_autofree char *text = NULL;
    g_autofree uint32_t *w = NULL;
    va_list ap;
    uint32_t n, size, rd;
    size_t len;

    va_start(ap, fmt);
    text = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    trace_hdx_trimedia_printf(s->name, text);
    if (!s->pq_addr) {
        return;
    }
    len = strlen(text) + 1;
    n = 1 + (len + 3) / 4;
    size = MIN(s->pq_size, PQ_MAX_WORDS);
    if (n + 1 > size) {
        return;
    }
    rd = tm_host_rd32(s, s->pq_addr + PQ_RD * 4);
    if (s->pq_wr + n + 1 > size) {
        if (rd == 0 || rd > s->pq_wr) {
            return;
        }
        tm_host_wr32(s, s->pq_addr + (PQ_DATA + s->pq_wr) * 4, 0);
        s->pq_wr = 0;
    } else if (rd > s->pq_wr && s->pq_wr + n >= rd) {
        return;
    }
    w = g_new0(uint32_t, n);
    w[0] = cpu_to_le32(n);
    memcpy(&w[1], text, len);
    pci_dma_write(&s->parent_obj, s->pq_addr + (PQ_DATA + s->pq_wr) * 4,
                  w, n * 4);
    s->pq_wr += n;
    tm_host_wr32(s, s->pq_addr + PQ_WR * 4, s->pq_wr);
}

/* ---------------------------------------------------------------------- */
/* hacia el host                                                           */

static void tm_send(HdxTrimediaState *s, const char *msg)
{
    uint32_t ring = tm_host_rd32(s, s->mproc + MPROC_CTL(0, s->procnum));
    size_t len = strlen(msg) + 1;
    uint64_t slot;

    trace_hdx_trimedia_tx(s->name, msg);
    if (!ring || len > RB_CTL_SIZE - 4) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: ipcControlWrite: NULL RB address"
                      " - se pierde \"%s\"\n", s->name, msg);
        return;
    }
    slot = ring + RB_HDR + (uint64_t)s->host_ctl_wr * RB_CTL_SIZE;
    pci_dma_write(&s->parent_obj, slot + 4, msg, len);
    tm_host_wr32(s, slot, len);
    s->host_ctl_wr = (s->host_ctl_wr + 1) % RB_ENTRIES;
    hdx_dsp_host_message(s->host_message);
}

/*
 * Una petición de archivo al host por su anillo "flash file" (ipcf_open de
 * ipc.ko lo publica en mproc_info (proc + 0x3c) * 4).  Sin ese anillo el
 * firmware real escribe "ipcDataWrite: NULL RB address" y la tarea de
 * audio queda esperando: no contesta más ningún ApiReceive.
 */
static bool tm_ff_send(HdxTrimediaState *s, uint32_t op, uint32_t a, const char *path)
{
    uint32_t ring = tm_host_rd32(s, s->mproc + MPROC_FULL(0, s->procnum));
    uint8_t buf[12 + 128];
    uint32_t len = 12;
    uint64_t slot;

    if (!ring) {
        tm_printf(s, "ipcDataWrite: NULL RB address - proc num %u, remote proc num 0",
                  s->procnum);
        return false;
    }
    memset(buf, 0, sizeof(buf));
    stl_le_p(buf, op);
    stl_le_p(buf + 4, FF_TAG);
    stl_le_p(buf + 8, 0);
    if (path) {
        pstrcpy((char *)buf + 12, sizeof(buf) - 12, path);
        len += strlen(path) + 1;
    } else {
        stl_le_p(buf + 12, a);
        len += 4;
    }
    slot = ring + RB_HDR + (uint64_t)s->host_full_wr * RB_DATA_SIZE;
    pci_dma_write(&s->parent_obj, slot + 4, buf, len);
    tm_host_wr32(s, slot, len);
    s->host_full_wr = (s->host_full_wr + 1) % RB_ENTRIES;
    hdx_dsp_host_message(s->host_message);
    return true;
}

/*
 * CLink2CallCallbacksProxyClient: "<tag> 0 CALL CallCallbacks %x " + the
 * NUL padded to a word + u32 funcIndex + the struct, the words in the
 * order of the DSP (little-endian), sent raw with ProxyCallRaw
 * [re/out/avc-audio/control-map.c:233-271].  Model only: the test
 * events of the "clink-test" property.
 */
static void tm_send_clink_cb(HdxTrimediaState *s, uint32_t cookie,
                             uint32_t func, const uint32_t *w, unsigned nw)
{
    uint32_t ring = tm_host_rd32(s, s->mproc + MPROC_CTL(0, s->procnum));
    uint8_t buf[RB_CTL_SIZE];
    uint32_t len;
    uint64_t slot;
    int n;

    memset(buf, 0, sizeof(buf));
    s->tag += 0x60;
    n = snprintf((char *)buf, sizeof(buf), "%8.8x 0 CALL CallCallbacks %x ",
                 s->tag, cookie);
    len = n + 8 + nw * 4;
    if (!ring || len > RB_CTL_SIZE - 4) {
        return;
    }
    stl_le_p(buf + n + 4, func);
    for (unsigned i = 0; i < nw; i++) {
        stl_le_p(buf + n + 8 + i * 4, w[i]);
    }
    trace_hdx_trimedia_tx(s->name, (char *)buf);
    slot = ring + RB_HDR + (uint64_t)s->host_ctl_wr * RB_CTL_SIZE;
    pci_dma_write(&s->parent_obj, slot + 4, buf, len);
    tm_host_wr32(s, slot, len);
    s->host_ctl_wr = (s->host_ctl_wr + 1) % RB_ENTRIES;
    hdx_dsp_host_message(s->host_message);
}

/* the struct of a test event: words, then (optionally) a string at @soff */
static void tm_clink_put_str(uint32_t *w, unsigned off, const char *str)
{
    uint8_t b[160] = { 0 };

    pstrcpy((char *)b, sizeof(b), str);
    for (unsigned i = 0; i < strlen(str) + 1; i += 4) {
        w[(off + i) / 4] = ldl_le_p(b + i);
    }
}

static void tm_clink_test(HdxTrimediaState *s, uint32_t cookie)
{
    uint32_t w[64];

    tm_printf(s, "CLink2: sending the clink-test callbacks to %x", cookie);
    /* 7 kCLink2DeviceList: one Onyx phone (0x20), created */
    memset(w, 0, sizeof(w));
    w[0] = 1; w[1] = 1; w[2] = 0x20; w[3] = 0x10203; w[4] = 7;
    tm_send_clink_cb(s, cookie, 7, w, 50);
    /* 8 kCLink2MuteDelta: muted */
    w[0] = 1;
    tm_send_clink_cb(s, cookie, 8, w, 1);
    /* 9 kCLink2VolumeLevel: Onyx, device 3, volume -6 */
    w[0] = 0x20; w[1] = 3; w[2] = (uint32_t)-6;
    tm_send_clink_cb(s, cookie, 9, w, 3);
    /* 16 kCLink2ReportLocalNumCallback */
    memset(w, 0, sizeof(w));
    tm_clink_put_str(w, 0, "5551234");
    tm_send_clink_cb(s, cookie, 16, w, 3);
    /* 22 eCallState: call 1, category 1, type 2, eConnected (8), cause 16 */
    memset(w, 0, sizeof(w));
    w[0] = 1; w[1] = 1; w[2] = 1; w[3] = 2; w[4] = 8; w[5] = 16;
    tm_send_clink_cb(s, cookie, 22, w, 0xf0 / 4);
    /* 22 eCallInfo with the CCtlCallInfoT at word 25 */
    w[0] = 0;
    tm_clink_put_str(w, 25 * 4 + 0, "2026-10-27");
    tm_clink_put_str(w, 25 * 4 + 20, "12:00");
    tm_clink_put_str(w, 25 * 4 + 40, "5551234");
    tm_clink_put_str(w, 25 * 4 + 80, "64k");
    tm_clink_put_str(w, 25 * 4 + 100, "Bob Smith");
    tm_send_clink_cb(s, cookie, 22, w, 0xf0 / 4);
    /* 23 eDial (0): call 2, number at word 0x2c */
    memset(w, 0, sizeof(w));
    w[4] = 2; w[5] = 1; w[6] = 2;
    tm_clink_put_str(w, 0x2c * 4, "5559876");
    tm_send_clink_cb(s, cookie, 23, w, 0x100 / 4);
    /* 25 kCLink2KeyPress */
    w[0] = '5';
    tm_send_clink_cb(s, cookie, 25, w, 1);
    /* 12 kCLink2AudioInCreatedCallback: avc cannot unpack it -> raw */
    w[0] = 0xdeadbeef; w[1] = 2;
    tm_send_clink_cb(s, cookie, 12, w, 2);
}

/*
 * A buffer from a channel of the DSP to a channel of the host, in the data
 * ring of the host (mode 1): the 0x40 byte ASCII header
 * "<tag> 1 CALL Input <cookie>", a BufT of the DSP (little-endian:
 * bufDescLen at +0x08, pData at +0x10, ptr at +0x18, len at +0x1C) and the
 * data, all in one slot [doc 32 §2; tm_rx_data_msg() of tm1700_rproc].
 */
static bool tm_send_data(HdxTrimediaState *s, uint32_t cookie,
                         const void *data, uint32_t len)
{
    uint32_t ring = tm_host_rd32(s, s->mproc + MPROC_DATA(0, s->procnum));
    uint8_t slotbuf[RB_DATA_SIZE];
    uint32_t total = IN_HDR + 0x40 + len;
    uint64_t slot;
    int n;

    if (!ring || total > RB_DATA_SIZE - 4) {
        return false;
    }
    slot = ring + RB_HDR + (uint64_t)s->host_data_wr * RB_DATA_SIZE;
    if (tm_host_rd32(s, slot)) {
        return false;           /* the host has not consumed this slot yet */
    }
    memset(slotbuf, ' ', IN_HDR);
    s->tag += 0x60;
    n = snprintf((char *)slotbuf, IN_HDR, "%8.8x 1 CALL Input %x", s->tag,
                 cookie);
    slotbuf[n] = ' ';
    slotbuf[IN_HDR - 1] = '\0';
    memset(slotbuf + IN_HDR, 0, 0x40);
    stw_le_p(slotbuf + IN_HDR + 0x08, 0x40);
    stl_le_p(slotbuf + IN_HDR + 0x10, 0x10000000);
    stl_le_p(slotbuf + IN_HDR + 0x18, 0x10000000);
    stl_le_p(slotbuf + IN_HDR + 0x1c, len);
    memcpy(slotbuf + IN_HDR + 0x40, data, len);
    pci_dma_write(&s->parent_obj, slot + 4, slotbuf, total);
    tm_host_wr32(s, slot, total);
    s->host_data_wr = (s->host_data_wr + 1) % RB_ENTRIES;
    hdx_dsp_host_message(s->host_message);
    return true;
}

/*
 * The tap: one 20 ms buffer per armed probe to every output of
 * AudioIPSOut.  Como el DSP real, el flujo k es la sonda k que armó el
 * shell (tm_aprobe).  Las señales del modelo: 0/1 la mezcla del parlante
 * L/R (los puntos LineOutL/R, 10/11); con "mic-hz", un micrófono de prueba
 * (un tono a -26 dBFS, mono): 2/3 crudo, con el eco del parlante a -12 dB
 * (las sondas de "microphone probe"), y 4/5 después del cancelador y el
 * mute (VcrOutL/R, 6/7: lo que va a los remotos).
 */
#define MIC_AMP     1642        /* -26 dBFS */
#define MIC_ECHO    0.25        /* el parlante en el micrófono crudo: -12 dB */

static void tm_ips_flush(HdxTrimediaState *s)
{
    uint8_t buf[2 + 2 * HDX_TM_IPS_FRAMES];

    if (!s->ips_capmode) {
        return;                 /* sin sondas armadas el tap no manda nada */
    }
    for (int f = 0; f < s->ips_nprobes; f++) {
        int sig = s->ips_probe[f];

        stw_le_p(buf, f);    /* el número de flujo en el orden del DSP (LE) */
        for (unsigned i = 0; i < HDX_TM_IPS_FRAMES; i++) {
            /* los puntos sin señal en el modelo (Line In, VCR In): silencio */
            int16_t v = sig < 0 || (sig >= 2 && !s->mic_hz) ? 0 : s->ips_buf[sig][i];

            stw_le_p(buf + 2 + 2 * i, v);
        }
        for (int j = 0; j < HDX_TM_MAX_MODS; j++) {
            HdxTmMod *m = &s->mods[j];

            if (!m->used || strcmp(m->name, "AudioIPSOut")) {
                continue;
            }
            for (int o = 0; o < m->nout; o++) {
                if (tm_send_data(s, m->out[o], buf, sizeof(buf))) {
                    s->ips_sent++;
                } else {
                    s->ips_dropped++;
                }
            }
        }
    }
}

static void tm_ips_feed(HdxTrimediaState *s, const int16_t *mix, unsigned n)
{
    for (unsigned i = 0; i < n; i++) {
        s->ips_buf[0][s->ips_fill] = mix[2 * i];
        s->ips_buf[1][s->ips_fill] = mix[2 * i + 1];
        if (s->mic_hz) {
            int32_t m = lrint(MIC_AMP * sin(2 * M_PI * s->mic_hz *
                                            (double)s->mic_phase / OUT_RATE));
            int32_t raw = m + lrint(MIC_ECHO * mix[2 * i]);

            raw = MAX(-32768, MIN(32767, raw));
            s->ips_buf[2][s->ips_fill] = s->ips_buf[3][s->ips_fill] = raw;
            s->ips_buf[4][s->ips_fill] = s->ips_buf[5][s->ips_fill] =
                s->mic_muted ? 0 : m;
            s->mic_phase = (s->mic_phase + 1) % OUT_RATE;
        }
        if (++s->ips_fill == HDX_TM_IPS_FRAMES) {
            tm_ips_flush(s);
            s->ips_fill = 0;
        }
    }
}

static void G_GNUC_PRINTF(4, 5) tm_call(HdxTrimediaState *s, const char *func,
                                        uint32_t handle, const char *fmt, ...)
{
    g_autofree char *args = NULL;
    g_autofree char *msg = NULL;
    va_list ap;

    va_start(ap, fmt);
    args = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    s->tag += 0x60;
    msg = g_strdup_printf("%8.8x 0 CALL %s %x %s", s->tag, func, handle, args);
    tm_send(s, msg);
}

/* ConfigStoreReadSlave: "config <name> <inst>" al host por remmsg */
static void tm_config_read(HdxTrimediaState *s, int i)
{
    if (!s->remmsg_cookie) {
        return;
    }
    /* notify = remoteRspCallback, ud = la ranura (el modelo usa el índice) */
    tm_call(s, "SendCmd", s->remmsg_cookie, "%x %x config %s %d ",
            0x8001234, 0x100 + i, tm_cfg_names[i], 0);
}

/* el pico en "dBFS" entero (la unidad real del DSP es [HDX]) */
static int tm_meter_db(int32_t peak)
{
    if (peak <= 0) {
        return METER_FLOOR;
    }
    return MAX(METER_FLOOR, (int)lrint(20 * log10(peak / 32768.0)));
}

/*
 * Lo diferido de ApiReceive (DeferedAudSysApiReceive del DSP): los
 * medidores contestan con su evento por CallCallbacks, no en la respuesta.
 * eAudioMeter: los 14 int8 empaquetados de a cuatro, el byte bajo primero
 * (micleft, micright, lineinleft... farendleft, farendright); el modelo
 * sólo mide la salida (lineout y farend = la mezcla de los WavPlayer más
 * el tono), el resto queda en el piso.  eMicMeter: bytes 0 y 2 de cada
 * argumento; sin micrófonos, el piso.
 */
static void tm_deferred_events(HdxTrimediaState *s)
{
    if (!s->as_cookie) {
        return;
    }
    if (s->meter_pending) {
        int8_t m[16];
        uint32_t a[4] = { 0 };

        memset(m, METER_FLOOR, sizeof(m));
        m[4] = m[12] = tm_meter_db(s->meter_peak[0]);
        m[5] = m[13] = tm_meter_db(s->meter_peak[1]);
        for (int i = 0; i < 14; i++) {
            a[i / 4] |= (uint32_t)(uint8_t)m[i] << (8 * (i % 4));
        }
        s->meter_peak[0] = s->meter_peak[1] = 0;
        s->meter_pending = false;
        tm_call(s, "CallCallbacks", s->as_cookie, "%d %d %d %d %d %d %d",
                4, AS_AUDIO_METER, a[0], a[1], a[2], a[3], 0);
    }
    if (s->mic_meter_pending) {
        uint32_t f = (uint16_t)(int16_t)METER_FLOOR;

        f |= f << 16;
        s->mic_meter_pending = false;
        tm_call(s, "CallCallbacks", s->as_cookie, "%d %d %d %d %d %d %d",
                4, AS_MIC_METER, f, f, f, f, f);
    }
    if (s->mute_pending >= 0) {
        tm_call(s, "CallCallbacks", s->as_cookie, "%d %d %d %d %d %d %d",
                4, AS_EV_MIC_MUTE, s->mute_pending, 0, 0, 0, 0);
        s->mute_pending = -1;
    }
}

static void tm_ask_time(HdxTrimediaState *s)
{
    if (s->as_cookie) {
        /* AudioSubsys.CallCallbacks: el índice 0x23 pide la hora del host */
        tm_call(s, "CallCallbacks", s->as_cookie, "%d %d %d %d %d %d %d",
                4, AS_TIME_DIFF, 0, 0, 0, 0, 0);
        s->last_timereq = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    }
}

/* ---------------------------------------------------------------------- */
/* la configuración y la ganancia                                          */

static const char *tm_cfg(HdxTrimediaState *s, const char *name)
{
    for (int i = 0; i < HDX_TM_NCFG; i++) {
        if (!strcmp(tm_cfg_names[i], name)) {
            return s->cfg[i].value;
        }
    }
    return "";
}

static void tm_cfg_set(HdxTrimediaState *s, const char *name, const char *val)
{
    for (int i = 0; i < HDX_TM_NCFG; i++) {
        if (!strcmp(tm_cfg_names[i], name)) {
            pstrcpy(s->cfg[i].value, sizeof(s->cfg[i].value), val);
            if (!strcmp(name, "speakervolumeraw0")) {
                tm_printf(s, " Setting Spker Volume to %s ", val);
            } else if (!strcmp(name, "soundeffectsvolume")) {
                tm_printf(s, "Audio: Setting Sound Effects Volume [0 10] to %s ",
                          val);
            } else if (!strcmp(name, "lineoutlevel")) {
                tm_printf(s, "Audio: set lineoutlevel to %s.", val);
            }
            return;
        }
    }
}

static int tm_cfg_int(HdxTrimediaState *s, const char *name, int dflt)
{
    const char *v = tm_cfg(s, name);
    int x;

    return (*v && !qemu_strtoi(v, NULL, 10, &x)) ? x : dflt;
}

/* Curvas del MODELO (doc 32 §7): 0 = silencio */
static double tm_gain(HdxTrimediaState *s)
{
    int se = tm_cfg_int(s, "soundeffectsvolume", 3);
    double g;

    if (se <= 0 || tm_cfg_int(s, "audiosleepmute", 0)) {
        return 0;
    }
    g = pow(10, -(10 - MIN(se, 10)) * 3.0 / 20);
    if (!strcasecmp(tm_cfg(s, "lineoutmode"), "Fixed")) {
        int lo = tm_cfg_int(s, "lineoutlevel", 5);

        return lo <= 0 ? 0 : g * pow(10, -(10 - MIN(lo, 10)) * 2.0 / 20);
    }
    int spk = tm_cfg_int(s, "speakervolumeraw0", 25);

    return spk <= 0 ? 0 : g * pow(10, -(50 - MIN(spk, 50)) * 1.0 / 20);
}

/* ---------------------------------------------------------------------- */
/* los WavPlayer y la mezcla del parlante                                  */

static HdxTmPlayer *tm_player_by_handle(HdxTrimediaState *s, uint32_t h)
{
    for (int i = 0; i < HDX_TM_WAVPLAYERS; i++) {
        if (s->player[i].handle == h) {
            return &s->player[i];
        }
    }
    return NULL;
}

static void tm_player_reset(HdxTmPlayer *p)
{
    p->rd = p->wr = p->fill = 0;
    p->pos = 0;
    p->mark_rd = p->mark_wr = 0;
}

/* Input de un WavPlayer: 20 ms de PCM lineal 16 bits LE (planos si estéreo) */
static void tm_wav_input(HdxTrimediaState *s, HdxTmPlayer *p,
                         const uint8_t *pcm, uint32_t len, bool stereo)
{
    uint32_t frames = len / (stereo ? 4 : 2);

    p->bufs++;
    if (!p->open) {
        return;
    }
    if (frames > p->cap - p->fill) {
        p->overruns++;
        return;
    }
    if (p->mark_wr - p->mark_rd < HDX_TM_MARKS) {
        p->mark[p->mark_wr % HDX_TM_MARKS].frame = p->in_frames;
        p->mark[p->mark_wr % HDX_TM_MARKS].ns =
            qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        p->mark_wr++;
    }
    for (uint32_t i = 0; i < frames; i++) {
        int16_t l = lduw_le_p(pcm + i * 2);
        int16_t r = stereo ? lduw_le_p(pcm + (frames + i) * 2) : l;

        p->fifo[p->wr * 2] = l;
        p->fifo[p->wr * 2 + 1] = r;
        p->wr = (p->wr + 1) % p->cap;
    }
    p->fill += frames;
    p->in_frames += frames;
}

/* eNumWavBufNeeded: los búferes de 20 ms que faltan para el nivel deseado */
static int tm_wav_needed(HdxTmPlayer *p)
{
    uint32_t buf = p->rate / 50;
    int have;

    if (!p->open || !buf) {
        return 0;
    }
    have = (p->fill + buf - 1) / buf;
    return MAX(0, MIN((int)p->target_bufs - have, 4));
}

/* La mezcla: n cuadros estéreo a 48 kHz en out[] */
static void tm_mix(HdxTrimediaState *s, int16_t *out, unsigned n)
{
    double g = tm_gain(s);
    g_autofree int32_t *acc = g_new0(int32_t, n * 2);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    for (int k = 0; k < HDX_TM_WAVPLAYERS; k++) {
        HdxTmPlayer *p = &s->player[k];
        uint64_t step;

        if (!p->open || !p->rate || (!p->fill && !p->out_frames)) {
            continue;
        }
        step = ((uint64_t)p->rate << 32) / OUT_RATE;
        for (unsigned i = 0; i < n; i++) {
            if (!p->fill) {
                p->underruns++;
                break;
            }
            acc[i * 2] += p->fifo[p->rd * 2];
            acc[i * 2 + 1] += p->fifo[p->rd * 2 + 1];
            p->pos += step;
            while (p->pos >= (1ULL << 32) && p->fill) {
                p->pos -= 1ULL << 32;
                p->rd = (p->rd + 1) % p->cap;
                p->fill--;
                p->out_frames++;
                /* la latencia del búfer: desde que llegó hasta que suena */
                while (p->mark_rd != p->mark_wr &&
                       p->mark[p->mark_rd % HDX_TM_MARKS].frame < p->out_frames) {
                    int64_t ms = (now - p->mark[p->mark_rd % HDX_TM_MARKS].ns) /
                                 SCALE_MS;

                    p->lat_last_ms = ms;
                    p->lat_max_ms = MAX(p->lat_max_ms, ms);
                    p->lat_sum_ms += ms;
                    p->lat_n++;
                    p->mark_rd++;
                }
            }
        }
    }
    for (unsigned i = 0; i < n * 2; i++) {
        int32_t v = g == 1.0 ? acc[i] : (int32_t)lrint(acc[i] * g);

        /* eTestTone: el tono entra después de la ganancia del parlante */
        if (s->tone & (1 << (i & 1))) {
            v += lrint(TONE_AMP * sin(2 * M_PI * TONE_HZ *
                                      (double)(s->tone_phase + i / 2) / OUT_RATE));
        }
        v = MAX(-32768, MIN(32767, v));
        out[i] = v;
        s->out_peak = MAX(s->out_peak, abs(v));
        s->meter_peak[i & 1] = MAX(s->meter_peak[i & 1], abs(v));
    }
    s->tone_phase = (s->tone_phase + n) % OUT_RATE;
    s->out_frames += n;
}

/*
 * El reloj del D/A del modelo es el reloj virtual: cada 10 ms se mezclan
 * los cuadros que corresponden al tiempo transcurrido y se entregan al
 * audiodev (si lo hay).  Así el DSP consume a 48 kHz exactos, como su I2S,
 * y no a ráfagas al ritmo con que el backend de audio pide datos.
 */
static void tm_audio_cb(void *opaque, int avail)
{
}

static void tm_tick(void *opaque)
{
    HdxTrimediaState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int16_t buf[2 * 512];
    uint64_t due;

    if (s->stage != HDX_TM_UP) {
        return;
    }
    if (s->as_inited && !s->eclink_inited &&
        qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) > s->as_deadline) {
        /* AudioCl2Init no encontró el EClink (el host lo creó tarde o nunca) */
        tm_printf(s, "ERROR (AudioCl2Init): Could not obtain Clink2 module pointer");
        tm_printf(s, ": Assertion failed: 0, file ../../../src/Common/AudioFlt/"
                  "AudioSubsys/AudioSetup.c, line 2049");
        tm_set_stage(s, HDX_TM_DEAD);
        return;
    }
    if (!s->dac_t0) {
        s->dac_t0 = now;
        s->dac_frames = 0;
    }
    /* "dac-ppm": el cristal del códec corrido (para probar quien lo sigue) */
    due = (uint64_t)((double)(now - s->dac_t0) * OUT_RATE *
                     (1 + s->dac_ppm * 1e-6) / NANOSECONDS_PER_SECOND);
    while (s->dac_frames < due) {
        unsigned n = MIN(due - s->dac_frames, 512);

        tm_mix(s, buf, n);
        if (s->ips_on) {
            tm_ips_feed(s, buf, n);
        }
        if (s->voice && audio_be_is_active_out(s->audio_be, s->voice) &&
            audio_be_write(s->audio_be, s->voice, buf, n * 4) < n * 4) {
            s->out_dropped += n;    /* el audiodev no da abasto */
        }
        s->dac_frames += n;
    }
    tm_deferred_events(s);
    if (now - s->last_timereq > TIMEREQ_NS) {
        tm_ask_time(s);
    }
    timer_mod(s->tick_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 10);
}

static void tm_outputs_on(HdxTrimediaState *s, bool on)
{
    bool any = false;

    for (int i = 0; i < HDX_TM_WAVPLAYERS; i++) {
        any |= s->player[i].open;
    }
    if (s->voice) {
        audio_be_set_active_out(s->audio_be, s->voice, on && any);
    }
}

/* ---------------------------------------------------------------------- */
/* el RPC                                                                  */

static HdxTmMod *tm_mod(HdxTrimediaState *s, uint32_t handle)
{
    for (int i = 0; i < HDX_TM_MAX_MODS; i++) {
        if (s->mods[i].used && s->mods[i].handle == handle) {
            return &s->mods[i];
        }
    }
    return NULL;
}

static int tm_ints(const char *a, int *v, int n)
{
    int i = 0;
    char *end;

    while (i < n) {
        long x = strtol(a, &end, 0);

        if (end == a) {
            break;
        }
        v[i++] = x;
        a = end;
    }
    return i;
}

/* AudioSubsys.ApiReceive "%d %d %d %d %d %d" */
static void tm_api_receive(HdxTrimediaState *s, const char *args, GString *res)
{
    int v[6] = { 0 };
    HdxTmPlayer *p;

    tm_ints(args, v, 6);
    switch (v[0]) {
    case AS_WAV_CHAIN_SETUP:
        if (v[1] < 0 || v[1] >= HDX_TM_WAVPLAYERS) {
            g_string_append(res, "-3");
            return;
        }
        p = &s->player[v[1]];
        if (v[3]) {
            if (v[2] != 8000 && v[2] != 16000 && v[2] != 32000 &&
                v[2] != 48000) {
                /* lo que hace el DSP real (medido con 44100): aserta */
                tm_printf(s, "Audio: This Resampling ratio is NOT supported, ratio=1");
                tm_printf(s, ": Assertion failed: 0, file ../../../src/Common/"
                          "AudioFlt/Resample/Resample.c, line 1579");
                tm_printf(s, "ASSERTION: Processor (%u) going off line.", s->procnum);
                tm_set_stage(s, HDX_TM_DEAD);
                return;
            }
            tm_player_reset(p);
            p->rate = v[2];
            p->open = true;
            tm_printf(s, "Audio: input to MWM WavPlayer%d is created.", v[1]);
        } else {
            p->open = false;
            tm_player_reset(p);
        }
        tm_outputs_on(s, true);
        trace_hdx_trimedia_wav(s->name, v[1], v[2], v[3]);
        g_string_append(res, "0");
        return;
    case AS_NUM_WAV_BUF:
        if (v[1] < 0 || v[1] >= HDX_TM_WAVPLAYERS) {
            g_string_append(res, "-3");
            return;
        }
        /* lo que WavPlayerWork lee con "%d" detrás del eErrorT */
        g_string_append_printf(res, "0 %d", tm_wav_needed(&s->player[v[1]]));
        return;
    case AS_SET_IPS_FLAG:
        s->ips_on = v[1] != 0;
        s->ips_fill = 0;
        tm_printf(s, "Audio: IPS flag set to %d.", v[1]);
        g_string_append(res, "0");
        return;
    case AS_AUDIO_INPUTS:
        tm_printf(s, "Audio: input %d %s.", v[1], v[2] ? "on" : "muted");
        if (v[1] == 0) {
            /* MicNearMuteApi: el DSP avisa el mute (eAudioMuteChange); HIPÓTESIS */
            s->mute_pending = !v[2];
            s->mic_muted = !v[2];
        }
        g_string_append(res, "0");
        return;
    case AS_AUDIO_METER:
        s->meter_pending = true;
        g_string_append(res, "0");
        return;
    case AS_MIC_METER:
        s->mic_meter_pending = true;
        g_string_append(res, "0");
        return;
    case AS_TEST_TONE:
        if (v[1] == 2) {
            s->tone = s->tone ? 0 : (v[2] & 3 ? v[2] & 3 : 3);
        } else {
            s->tone = v[1] ? (v[2] & 3 ? v[2] & 3 : 3) : 0;
        }
        tm_printf(s, "Audio: tone %s.", s->tone ? "on" : "off");
        g_string_append(res, "0");
        return;
    case AS_DTMF:
        tm_printf(s, "Audio: DTMF %c dur=%d local=%d", v[1], v[4], v[5]);
        g_string_append(res, "0");
        return;
    case AS_DTMF_OFF:
        tm_printf(s, "Audio: DTMF off");
        g_string_append(res, "0");
        return;
    case AS_CALL_MIX:
        tm_printf(s, "Audio call mix is set to %d", v[1]);
        g_string_append(res, "0");
        return;
    case AS_TIME_DIFF:
        s->timediff_ms = (int64_t)(uint32_t)v[1] -
                         qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
        tm_printf(s, "Audio: GPP A0 sys clock diff %u ms.", (unsigned)v[1]);
        g_string_append(res, "0");
        return;
    default:
        g_string_append(res, "0");
        return;
    }
}

/* remmsg.SendCmd del host: "<notify> <ud> <comando>" (MsgSendCmd del DSP) */
/*
 * El shell de las sondas de audio (como lo imprime el a0.image real):
 * "aprobe testpoint probe <n>" (6/7 VcrOutL/R, 10/11 LineOutL/R; 8/9
 * LineIn y 4/5 VCRIn, en silencio: el modelo no tiene esas entradas),
 * "aprobe capmode on|off", "aprobe list".
 */
static void tm_aprobe(HdxTrimediaState *s, const char *a)
{
    int tp;

    if (sscanf(a, " testpoint probe %d", &tp) == 1) {
        int sig = tp == 10 ? 0 : tp == 11 ? 1 : tp == 6 ? 4 : tp == 7 ? 5 : -1;

        if (s->ips_nprobes < HDX_TM_IPS_FLOWS) {
            s->ips_probe[s->ips_nprobes++] = sig;
        }
        tm_printf(s, "Audio: (AudioProbeAddTestPoint) probe %d (signal %d)", tp, sig);
    } else if (!strncmp(a, " capmode on", 11)) {
        s->ips_capmode = true;
        tm_printf(s, "Audio: (AudioProbeEnableCaptureModeCmd) Capture mode "
                  "enabled for all active probes.");
    } else if (!strncmp(a, " capmode off", 12)) {
        s->ips_capmode = false;
        s->ips_nprobes = 0;     /* el driver las vuelve a armar en orden */
    } else if (!strncmp(a, " list", 5)) {
        for (int i = 0; i < s->ips_nprobes; i++) {
            tm_printf(s, " %d    signal %d    %d", i, s->ips_probe[i], i);
        }
    }
}

static void tm_sendcmd(HdxTrimediaState *s, const char *args, GString *res)
{
    unsigned notify, ud;
    char cmd[16], name[40], val[40];
    int inst, n = 0;

    if (sscanf(args, "%x %x %n", &notify, &ud, &n) < 2) {
        g_string_append(res, "-3");
        return;
    }
    if (sscanf(args + n, "%15s %39s %d %39s", cmd, name, &inst, val) == 4 &&
        !strcmp(cmd, "config")) {
        tm_cfg_set(s, name, val);
        g_string_append(res, "0");
        return;
    }
    if (!strncmp(args + n, "aprobe", 6)) {
        tm_aprobe(s, args + n + 6);
        g_string_append(res, "0");
        return;
    }
    g_string_append(res, "-25");
}

/* remmsg.SendRsp del host: la respuesta a un "config" (remoteRspCallback) */
static void tm_sendrsp(HdxTrimediaState *s, const char *args, GString *res)
{
    unsigned notify = 0, ud = 0;
    char name[40] = "", val[40] = "";
    int err = 0, n = 0, inst;

    if (sscanf(args, "%d %x %x %n", &err, &notify, &ud, &n) >= 3 &&
        sscanf(args + n, "config %39s %d %39s", name, &inst, val) == 3) {
        tm_cfg_set(s, name, val);
    } else if (ud >= 0x100 && ud < 0x100 + HDX_TM_NCFG) {
        /* "*(config item not set)*": el valor por defecto del firmware */
        tm_printf(s, "config %s: not set, using the default",
                  tm_cfg_names[ud - 0x100]);
    }
    g_string_append(res, "0");
}

static void tm_mod_init(HdxTrimediaState *s, HdxTmMod *m)
{
    m->inited = true;
    if (!strcmp(m->name, "remmsg")) {
        /* RemMsgModInit: gpSlaveRemMsg; ya se puede hablar con el maestro */
        s->remmsg_cookie = m->cookie;
        s->remmsg_handle = m->handle;
        s->msg_path_open = true;
    } else if (!strcmp(m->name, "AudioSubsys")) {
        /*
         * AudioTaskSetup: lo primero, el modelo de la sala de los pods
         * (/var/log/MicPod_TIP.dat) por el anillo de archivos; la
         * configuración y la hora recién cuando el host contesta
         * (tm_ff_msg).  AudioCl2Init espera al EClink ~5 s.
         */
        s->as_cookie = m->cookie;
        s->as_inited = true;
        s->as_ready = false;
        if (!s->eclink_inited) {
            s->as_deadline = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + AS_ECLINK_WAIT_MS;
        }
        tm_printf(s, "Audio: AudioSubsys up (TriMedia model)");
        tm_ff_send(s, FF_OPEN_READ, 0, "/var/log/MicPod_TIP.dat");
    } else if (!strcmp(m->name, "EClink")) {
        if (s->as_inited) {
            /* lo que hizo el DSP real con el EClink después de AudioSubsys */
            tm_printf(s, ": Assertion failed: pMod, file ../../../src/Common/"
                      "framework/mod.c, line 1041");
            tm_printf(s, "ASSERTION: Processor (%u) going off line.", s->procnum);
            tm_set_stage(s, HDX_TM_DEAD);
            return;
        }
        s->eclink_inited = true;
    } else if (!strcmp(m->name, "WavPlayer")) {
        if (m->inst >= 0 && m->inst < HDX_TM_WAVPLAYERS) {
            s->player[m->inst].handle = m->handle;
        }
    } else if (!strcmp(m->name, "EClink") && s->clink_test) {
        tm_clink_test(s, m->cookie);
    }
}

static bool tm_proxy_rpc(HdxTrimediaState *s, const char *func,
                         const char *args, GString *res)
{
    if (!strcmp(func, "ProxyAllocMod")) {
        unsigned cookie;
        char name[32];
        int inst = 0;

        if (sscanf(args, "%x %31s %d", &cookie, name, &inst) < 2) {
            g_string_append(res, "0x0");
            return true;
        }
        for (unsigned i = 0; i < ARRAY_SIZE(tm_moddb); i++) {
            if (strcmp(name, tm_moddb[i])) {
                continue;
            }
            for (int j = 0; j < HDX_TM_MAX_MODS; j++) {
                HdxTmMod *m = &s->mods[j];

                if (m->used) {
                    continue;
                }
                memset(m, 0, sizeof(*m));
                m->used = true;
                m->handle = s->next_handle;
                s->next_handle += 0x420;
                m->cookie = cookie;
                m->inst = inst;
                pstrcpy(m->name, sizeof(m->name), name);
                g_string_append_printf(res, "0x%x", m->handle);
                return true;
            }
            break;
        }
        tm_printf(s, "ModCloneLocal: no module of name %s", name);
        g_string_append(res, "0x0");
    } else if (!strcmp(func, "ProxyFreeMod") || !strcmp(func, "ProxyBacklog")) {
        g_string_append(res, "0");
    } else if (!strcmp(func, "ProxyReturnBuf")) {
        return false;
    } else {
        /* modo 1: ProxyAllocMem no se usa */
        g_string_append(res, "-25");
    }
    return true;
}

static void tm_ctl_msg(HdxTrimediaState *s, char *msg)
{
    char kind[8], func[64];
    unsigned tag, handle;
    int prio, pos = 0;
    g_autoptr(GString) res = g_string_new(NULL);
    g_autoptr(GString) reply = NULL;
    bool answer = true;
    HdxTmMod *m;

    trace_hdx_trimedia_rx(s->name, msg);
    if (sscanf(msg, "%x %d %7s %63s %x%n", &tag, &prio, kind, func, &handle,
               &pos) != 5 || strcmp(kind, "CALL")) {
        return;                 /* RETN del host: nada que esperar */
    }
    if (msg[pos] == ' ') {
        pos++;
    }
    if (!strncmp(func, "Proxy", 5)) {
        answer = tm_proxy_rpc(s, func, msg + pos, res);
        if (!strcmp(func, "ProxyFreeMod") && (m = tm_mod(s, handle))) {
            m->used = false;
        }
        goto reply;
    }
    m = tm_mod(s, handle);
    if (!m || (!m->inited && strcmp(func, "Init"))) {
        tm_printf(s, "no modDB entry, can't execute:%s", func);
        g_string_append(res, "-25");
        goto reply;
    }
    if (!strcmp(func, "Init")) {
        char name[32];

        if (sscanf(msg + pos, "%31s", name) != 1 || strcmp(name, m->name)) {
            g_string_append(res, "-3");
        } else {
            tm_mod_init(s, m);
            g_string_append(res, "0");
        }
    } else if (!strcmp(func, "ApiReceive") && !strcmp(m->name, "AudioSubsys")) {
        if (!s->as_ready) {
            /* la tarea de audio sigue esperando el archivo: no contesta */
            answer = false;
            goto reply;
        }
        tm_api_receive(s, msg + pos, res);
    } else if (!strcmp(func, "SendCmd") && !strcmp(m->name, "remmsg")) {
        tm_sendcmd(s, msg + pos, res);
    } else if (!strcmp(func, "SendRsp") && !strcmp(m->name, "remmsg")) {
        tm_sendrsp(s, msg + pos, res);
    } else if (!strcmp(func, "ChangeState")) {
        tm_ints(msg + pos, &m->state, 1);
        g_string_append(res, "0");
    } else if (!strcmp(func, "GetState")) {
        g_string_append_printf(res, "0 %d", m->state);
    } else if (!strcmp(func, "AddOutput")) {
        unsigned h = 0;

        sscanf(msg + pos, "%x", &h);
        if (m->nout < (int)ARRAY_SIZE(m->out)) {
            m->out[m->nout++] = h;
        }
        g_string_append(res, "0");
    } else if (!strcmp(func, "CallCallbacks")) {
        answer = false;
    } else if (!strcmp(m->name, "EClink")) {
        /* CCtl*, DEP*, SI*: no phone in the model; show what came */
        tm_printf(s, "CLink2: %s %s", func, msg + pos);
        g_string_append(res, "0");
    } else {
        /* SetEnable, SetFreeBufParms, AudioCodecApiCallIn, Defer*Init, ... */
        g_string_append(res, "0");
    }
reply:
    if (!answer) {
        return;
    }
    reply = g_string_new_len(msg, pos);
    if (reply->len >= 15) {
        memcpy(reply->str + 11, "RETN", 4);
    }
    g_string_append(reply, res->str);
    tm_send(s, reply->str);
}

/* Un mensaje de datos (modo 1): cabecera ASCII, BufT/PacketDescT BE, datos */
static void tm_data_msg(HdxTrimediaState *s, const uint8_t *m, uint32_t len)
{
    char hdr[IN_HDR];
    unsigned tag, handle;
    int prio;
    uint16_t dlen;
    uint32_t pdata, ptr, blen;
    HdxTmPlayer *p;

    if (len < IN_HDR + 0x40) {
        return;
    }
    memcpy(hdr, m, IN_HDR);
    hdr[IN_HDR - 1] = '\0';
    if (sscanf(hdr, "%x %d CALL Input %x", &tag, &prio, &handle) != 3) {
        return;
    }
    /* swapBuf: lo mandó el proc 0 (big-endian) */
    dlen = lduw_be_p(m + IN_HDR + 0x08);
    pdata = ldl_be_p(m + IN_HDR + 0x10);
    ptr = ldl_be_p(m + IN_HDR + 0x18);
    blen = ldl_be_p(m + IN_HDR + 0x1c);
    if (dlen < 0x40 || ptr < pdata ||
        (uint64_t)IN_HDR + dlen + (ptr - pdata) + blen > len) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: Input con un BufT inválido\n",
                      s->name);
        return;
    }
    p = tm_player_by_handle(s, handle);
    if (!p) {
        return;                 /* otros canales: el modelo no los procesa */
    }
    tm_wav_input(s, p, m + IN_HDR + dlen + (ptr - pdata), blen,
                 dlen >= 0xB4 && ldl_be_p(m + IN_HDR + WAV_DESC_FLAG) == 1);
}

/* La respuesta del host a una petición de archivo: w1 w2 de eco + el resultado */
static void tm_ff_msg(HdxTrimediaState *s, const uint8_t *m, uint32_t len)
{
    uint32_t h;

    if (len < 8 || ldl_le_p(m) != FF_TAG || s->as_ready || !s->as_inited) {
        return;
    }
    h = len >= 12 ? ldl_le_p(m + 8) : 0;
    if (h) {
        tm_ff_send(s, FF_CLOSE, h, NULL);   /* el modelo no lo lee */
    } else {
        tm_printf(s, ". There is no /var/log/MicPod_TIP.dat in flash, Using "
                  "the arbitary room model to init for now.");
    }
    s->as_ready = true;
    for (int i = 0; i < HDX_TM_NCFG; i++) {
        tm_config_read(s, i);
    }
    tm_ask_time(s);
}

static void tm_ipc_bh(void *opaque)
{
    HdxTrimediaState *s = opaque;
    uint8_t *full = tm_sdram(s, TM_RING_FULL, RB_HDR + RB_ENTRIES * RB_DATA_SIZE);
    uint8_t *ctl = tm_sdram(s, TM_RING_CTL, RB_HDR + RB_ENTRIES * RB_CTL_SIZE);
    uint8_t *data = tm_sdram(s, TM_RING_DATA,
                             RB_HDR + RB_ENTRIES * RB_DATA_SIZE);

    if (s->stage != HDX_TM_UP) {
        return;
    }
    for (int guard = 0; guard < 4 * RB_ENTRIES; guard++) {
        uint8_t *slot = ctl + RB_HDR + s->ctl_rd * RB_CTL_SIZE;
        uint32_t len = ldl_le_p(slot);
        bool any = false;

        if (len) {
            char msg[RB_CTL_SIZE];

            len = MIN(len, RB_CTL_SIZE - 4);
            memcpy(msg, slot + 4, len);
            msg[len] = '\0';
            stl_le_p(slot, 0);
            s->ctl_rd = (s->ctl_rd + 1) % RB_ENTRIES;
            stl_le_p(ctl + 0x80, s->ctl_rd);
            tm_ctl_msg(s, msg);
            any = true;
        }
        slot = data + RB_HDR + s->data_rd * RB_DATA_SIZE;
        len = ldl_le_p(slot);
        if (len) {
            len = MIN(len, RB_DATA_SIZE - 4);
            tm_data_msg(s, slot + 4, len);
            stl_le_p(slot, 0);
            s->data_rd = (s->data_rd + 1) % RB_ENTRIES;
            stl_le_p(data + 0x80, s->data_rd);
            any = true;
        }
        slot = full + RB_HDR + s->full_rd * RB_DATA_SIZE;
        len = ldl_le_p(slot);
        if (len) {
            len = MIN(len, RB_DATA_SIZE - 4);
            tm_ff_msg(s, slot + 4, len);
            stl_le_p(slot, 0);
            s->full_rd = (s->full_rd + 1) % RB_ENTRIES;
            stl_le_p(full + 0x80, s->full_rd);
            any = true;
        }
        if (!any) {
            break;
        }
    }
}

/* ---------------------------------------------------------------------- */
/* el arranque                                                             */

static void tm_ring_init(HdxTrimediaState *s, uint32_t off, uint32_t nsize)
{
    uint8_t *r = tm_sdram(s, off, RB_HDR + RB_ENTRIES * nsize);

    memset(r, 0, RB_HDR + RB_ENTRIES * nsize);
    stl_le_p(r + 0x100, RB_ENTRIES);
    stl_le_p(r + 0x104, nsize);
    stl_le_p(r + 0x10C, RB_ENTRIES - 1);
    stl_le_p(r + 0x110, s->sdram_base + off);
    stl_le_p(r + 0x114, RB_HDR + RB_ENTRIES * nsize);
}

static void tm_set_stage(HdxTrimediaState *s, HdxTmStage st)
{
    s->stage = st;
    trace_hdx_trimedia_stage(s->name, st);
}

static void tm_boot_tick(void *opaque)
{
    HdxTrimediaState *s = opaque;
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    uint8_t *pi = tm_sdram(s, TM_PPC_INFO, 0x100);

    if (s->stage != HDX_TM_BOOT) {
        return;
    }
    if (!s->pq_addr) {
        /* IPCInit del firmware: lee ppc_info */
        s->procnum = ldl_le_p(pi + PPC_PROCNUM);
        s->pq_addr = ldl_le_p(pi + PPC_PRINT_ADDR);
        s->pq_size = ldl_le_p(pi + PPC_PRINT_SIZE);
        s->mproc = ldl_le_p(pi + PPC_MPROC);
        if (ldl_le_p(pi + PPC_IPCVERSION) != 1 || !s->procnum ||
            s->procnum >= ldl_le_p(pi + PPC_PROCCNT) || !s->pq_addr ||
            !s->mproc || s->sdram_base != (uint32_t)pci_get_bar_addr(
                &s->parent_obj, HDX_TRIMEDIA_BAR_SDRAM)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: ppc_info o las bases de la "
                          "SDRAM inválidas: el IPC no arranca\n", s->name);
            s->pq_addr = 0;
            tm_set_stage(s, HDX_TM_DEAD);
            return;
        }
        s->pq_wr = 0;
        tm_printf(s, "TriMedia audio (modelo de QEMU hdx-trimedia: el "
                  "a0.image no se ejecuta) proc %u", s->procnum);
    }
    if (ldl_le_p(pi + PPC_STARTUP) != 2) {
        tm_host_wr32(s, s->pq_addr + PQ_HS * 4, HS_READY);
        timer_mod(s->boot_timer, now + 100);
        return;
    }
    /* rb_open: los anillos de recepción, publicados en mproc_info */
    tm_ring_init(s, TM_RING_CTL, RB_CTL_SIZE);
    tm_ring_init(s, TM_RING_DATA, RB_DATA_SIZE);
    tm_ring_init(s, TM_RING_FULL, RB_DATA_SIZE);
    s->ctl_rd = s->data_rd = s->host_ctl_wr = s->host_data_wr = 0;
    s->full_rd = s->host_full_wr = 0;
    s->as_inited = s->as_ready = s->eclink_inited = false;
    s->ips_nprobes = 0;
    s->ips_capmode = false;
    tm_host_wr32(s, s->mproc + MPROC_CTL(s->procnum, 0),
                 s->sdram_base + TM_RING_CTL);
    tm_host_wr32(s, s->mproc + MPROC_DATA(s->procnum, 0),
                 s->sdram_base + TM_RING_DATA);
    tm_host_wr32(s, s->mproc + MPROC_FULL(s->procnum, 0),
                 s->sdram_base + TM_RING_FULL);
    tm_printf(s, "ipc: control and data rings open");
    tm_set_stage(s, HDX_TM_UP);
    s->dac_t0 = 0;
    timer_mod(s->tick_timer, now + 10);
    qemu_bh_schedule(s->ipc_bh);
}

static void tm_stop(HdxTrimediaState *s)
{
    timer_del(s->boot_timer);
    timer_del(s->tick_timer);
    for (int i = 0; i < HDX_TM_WAVPLAYERS; i++) {
        s->player[i].open = false;
        s->player[i].handle = 0;
        tm_player_reset(&s->player[i]);
    }
    tm_outputs_on(s, false);
    memset(s->mods, 0, sizeof(s->mods));
    s->next_handle = 0x80123400;
    s->remmsg_cookie = s->remmsg_handle = s->as_cookie = 0;
    s->meter_pending = s->mic_meter_pending = false;
    s->mute_pending = -1;
    s->mic_muted = false;
    s->tone = 0;
    s->msg_path_open = false;
    s->pq_addr = 0;
    for (int i = 0; i < HDX_TM_NCFG; i++) {
        s->cfg[i].value[0] = '\0';
    }
    tm_set_stage(s, HDX_TM_OFF);
}

/* ---------------------------------------------------------------------- */
/* la ventana MMIO                                                         */

static uint64_t tm_read(void *opaque, hwaddr addr, unsigned size)
{
    HdxTrimediaState *s = opaque;

    switch (addr) {
    case TM_CTRL:
        return s->ctrl;
    case TM_DRAM_BASE:
    case TM_DRAM_BASE2:
        return s->sdram_base;
    case TM_DRAM_LIMIT:
        return s->sdram_end;
    case TM_DRAM_GUARD:
        return s->sdram_guard;
    case TM_DOORBELL:
        return s->mailbox.doorbell;
    default:
        return 0;
    }
}

static void tm_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    HdxTrimediaState *s = opaque;

    trace_hdx_trimedia_write(s->name, addr, val);
    switch (addr) {
    case TM_CTRL:
        s->ctrl = val;
        /* la fábrica lo escribe sin byte-swap: llega 0x40000000/0x80000000 */
        if (val == TM_CTRL_STOP || val == bswap32(TM_CTRL_STOP)) {
            tm_stop(s);
        } else if (val == TM_CTRL_RUN || val == bswap32(TM_CTRL_RUN)) {
            if (s->stage == HDX_TM_OFF) {
                tm_set_stage(s, HDX_TM_BOOT);
                timer_mod(s->boot_timer,
                          qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 300);
            }
        }
        return;
    case TM_DRAM_BASE:
        s->sdram_base = val;
        return;
    case TM_DRAM_BASE2:
        s->sdram_base2 = val;
        return;
    case TM_DRAM_LIMIT:
        s->sdram_end = val;
        return;
    case TM_DRAM_GUARD:
        s->sdram_guard = val;
        return;
    case TM_DOORBELL:
        hdx_dsp_mailbox_ring(&s->mailbox, val);
        trace_hdx_trimedia_bell(s->name, "ipc", val);
        qemu_bh_schedule(s->ipc_bh);
        return;
    default:
        return;
    }
}

static const MemoryRegionOps tm_ops = {
    .read = tm_read,
    .write = tm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/* ---------------------------------------------------------------------- */
/* el dispositivo                                                          */

static void hdx_trimedia_reset(DeviceState *dev)
{
    HdxTrimediaState *s = HDX_TRIMEDIA(dev);

    tm_stop(s);
    s->ctrl = 0;
    s->sdram_base = s->sdram_end = s->sdram_guard = s->sdram_base2 = 0;
    hdx_dsp_mailbox_reset(&s->mailbox);
}

static void hdx_trimedia_realize(PCIDevice *pdev, Error **errp)
{
    HdxTrimediaState *s = HDX_TRIMEDIA(pdev);

    if (s->audio_be && !audio_be_check(&s->audio_be, errp)) {
        return;
    }
    memory_region_init_ram(&s->sdram, OBJECT(s), "hdx-trimedia.sdram",
                           HDX_TRIMEDIA_SDRAM_SIZE, errp);
    if (*errp) {
        return;
    }
    s->sdram_ptr = memory_region_get_ram_ptr(&s->sdram);
    memory_region_init_io(&s->mmio, OBJECT(s), &tm_ops, s,
                          "hdx-trimedia.mmio", HDX_TRIMEDIA_MMIO_SIZE);
    pci_register_bar(pdev, HDX_TRIMEDIA_BAR_SDRAM,
                     PCI_BASE_ADDRESS_MEM_PREFETCH, &s->sdram);
    pci_register_bar(pdev, HDX_TRIMEDIA_BAR_MMIO, 0, &s->mmio);
    pci_set_byte(pdev->config + PCI_INTERRUPT_PIN, 1);
    qdev_init_gpio_out_named(DEVICE(pdev), &s->host_message,
                             HDX_DSP_GPIO_HOST_MESSAGE, 1);

    s->boot_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, tm_boot_tick, s);
    s->tick_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, tm_tick, s);
    s->ipc_bh = qemu_bh_new(tm_ipc_bh, s);
    for (int i = 0; i < HDX_TM_WAVPLAYERS; i++) {
        s->player[i].cap = FIFO_FRAMES;
        s->player[i].fifo = g_new0(int16_t, 2 * FIFO_FRAMES);
        s->player[i].target_bufs = MAX(1, MIN(s->wav_bufs, 25));
    }
    for (int i = 0; i < HDX_TM_NCFG; i++) {
        s->cfg[i].name = tm_cfg_names[i];
    }
    if (s->audio_be) {
        struct audsettings as = { OUT_RATE, 2, AUDIO_FORMAT_S16, false };

        s->voice = audio_be_open_out(s->audio_be, NULL, "hdx-trimedia.lineout",
                                     s, tm_audio_cb, &as);
        if (!s->voice) {
            error_setg(errp, "hdx-trimedia: no se pudo abrir la salida de audio");
            return;
        }
    }
    s->next_handle = 0x80123400;
}

static void hdx_trimedia_exit(PCIDevice *pdev)
{
    HdxTrimediaState *s = HDX_TRIMEDIA(pdev);

    timer_free(s->boot_timer);
    timer_free(s->tick_timer);
    qemu_bh_delete(s->ipc_bh);
    if (s->voice) {
        audio_be_close_out(s->audio_be, s->voice);
    }
    for (int i = 0; i < HDX_TM_WAVPLAYERS; i++) {
        g_free(s->player[i].fifo);
    }
}

static char *hdx_trimedia_get_dump(Object *obj, Error **errp)
{
    HdxTrimediaState *s = HDX_TRIMEDIA(obj);
    GString *out = g_string_new(NULL);

    g_string_append_printf(out, "%s: stage=%d sdram_base=0x%08x proc=%u "
                           "msgpath=%d out_frames=%" PRIu64 " peak=%" PRId64
                           " dropped=%" PRIu64 " gain=%.3f voice=%s timediff=%" PRId64 "ms\n",
                           s->name, s->stage, s->sdram_base, s->procnum,
                           s->msg_path_open, s->out_frames, s->out_peak, s->out_dropped,
                           tm_gain(s), s->voice ? "audiodev" : "timer",
                           s->timediff_ms);
    for (int i = 0; i < HDX_TM_NCFG; i++) {
        g_string_append_printf(out, " %s=%s", tm_cfg_names[i],
                               s->cfg[i].value[0] ? s->cfg[i].value : "-");
    }
    g_string_append(out, "\n");
    for (int i = 0; i < HDX_TM_WAVPLAYERS; i++) {
        HdxTmPlayer *p = &s->player[i];

        g_string_append_printf(out, " wav%d: handle=0x%x open=%d rate=%u "
                               "fill=%u bufs=%" PRIu64 " in=%" PRIu64
                               " out=%" PRIu64 " underruns=%" PRIu64
                               " overruns=%" PRIu64 " latency(ms) last=%"
                               PRId64 " avg=%" PRId64 " max=%" PRId64 "\n",
                               i, p->handle, p->open, p->rate, p->fill,
                               p->bufs, p->in_frames, p->out_frames,
                               p->underruns, p->overruns, p->lat_last_ms,
                               p->lat_n ? p->lat_sum_ms / p->lat_n : 0,
                               p->lat_max_ms);
    }
    return g_string_free(out, FALSE);
}

static void hdx_trimedia_instance_init(Object *obj)
{
    HdxTrimediaState *s = HDX_TRIMEDIA(obj);

    s->name = g_strdup("hdx-trimedia");
}

static const Property hdx_trimedia_properties[] = {
    DEFINE_PROP_STRING("name", HdxTrimediaState, name),
    DEFINE_PROP_BOOL("clink-test", HdxTrimediaState, clink_test, false),
    DEFINE_PROP_UINT32("mic-hz", HdxTrimediaState, mic_hz, 0),
    /* el reloj de muestreo del modelo, corrido estas ppm del reloj virtual */
    DEFINE_PROP_INT32("dac-ppm", HdxTrimediaState, dac_ppm, 0),
    /*
     * Lo que el WavPlayer del modelo junta antes de pedir más (búferes de 20
     * ms).  Bajo TCG el trabajo del PPC llega tarde a veces y con 3 se
     * vacía (~0,7 cortes/s, todo W5); para escuchar, 6.
     */
    DEFINE_PROP_UINT32("wav-bufs", HdxTrimediaState, wav_bufs, MIX_TARGET_BUFS),
    DEFINE_AUDIO_PROPERTIES(HdxTrimediaState, audio_be),
};

static void hdx_trimedia_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = hdx_trimedia_realize;
    k->exit = hdx_trimedia_exit;
    k->vendor_id = 0x1131;
    k->device_id = 0x5406;
    k->class_id = HDX_DSP_CLASS_ID;
    device_class_set_legacy_reset(dc, hdx_trimedia_reset);
    dc->desc = "Philips/NXP TriMedia TM1700, audio DSP (Polycom HDX)";
    device_class_set_props(dc, hdx_trimedia_properties);
    set_bit(DEVICE_CATEGORY_SOUND, dc->categories);
    object_class_property_add_str(klass, "dump", hdx_trimedia_get_dump, NULL);
}

static const TypeInfo hdx_trimedia_types[] = {
    {
        .name          = TYPE_HDX_TRIMEDIA,
        .parent        = TYPE_PCI_DEVICE,
        .instance_size = sizeof(HdxTrimediaState),
        .instance_init = hdx_trimedia_instance_init,
        .class_init    = hdx_trimedia_class_init,
        .interfaces    = (const InterfaceInfo[]) {
            { INTERFACE_CONVENTIONAL_PCI_DEVICE },
            { },
        },
    },
};

DEFINE_TYPES(hdx_trimedia_types)
