/*
 * El decodificador H.264 del DM6467 en el emulador: libavcodec del host.
 * Ver include/hw/misc/hdx-davinci-codec.h.
 *
 * libavcodec y libavutil se cargan con dlopen() (QEMU no enlaza contra
 * ellas) y sólo se usa su API público.  Las estructuras que el API entrega
 * (AVCodecContext, AVPacket, AVFrame) son las de las cabeceras de FFmpeg,
 * nunca una copia a mano: por eso hacen falta las cabeceras al compilar y
 * la biblioteca cargada tiene que ser de la misma versión mayor (la ABI de
 * esas estructuras sólo se garantiza dentro de una versión mayor).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"

#include <dlfcn.h>

#include "hw/misc/hdx-davinci-codec.h"

#if !defined(HDX_NO_FFMPEG) && defined(__has_include)
# if __has_include(<libavcodec/avcodec.h>)
#  define HDX_HAVE_LIBAVCODEC 1
# endif
#endif

#ifdef HDX_HAVE_LIBAVCODEC
#include <libavcodec/avcodec.h>
#include <libavutil/avutil.h>

static struct {
    void *libavcodec, *libavutil;
    unsigned (*avcodec_version)(void);
    unsigned (*avutil_version)(void);
    const AVCodec *(*find_decoder)(enum AVCodecID id);
    AVCodecContext *(*alloc_context3)(const AVCodec *codec);
    int (*open2)(AVCodecContext *avctx, const AVCodec *codec,
                 AVDictionary **options);
    void (*free_context)(AVCodecContext **avctx);
    int (*send_packet)(AVCodecContext *avctx, const AVPacket *avpkt);
    int (*receive_frame)(AVCodecContext *avctx, AVFrame *frame);
    AVPacket *(*packet_alloc)(void);
    void (*packet_free)(AVPacket **pkt);
    AVFrame *(*frame_alloc)(void);
    void (*frame_free)(AVFrame **frame);
} hdx_av;

static bool hdx_av_tried;
static char hdx_av_backend[96] = "ninguno (no se encontró libavcodec)";

static void *hdx_av_open_lib(const char *const *names)
{
    for (; *names; names++) {
        void *h = dlopen(*names, RTLD_NOW | RTLD_LOCAL);

        if (h) {
            return h;
        }
    }
    return NULL;
}

static bool hdx_av_load(void)
{
    static const char *const avcodec_names[] = {
        "libavcodec.so." G_STRINGIFY(LIBAVCODEC_VERSION_MAJOR),
        "libavcodec.so", NULL,
    };
    static const char *const avutil_names[] = {
        "libavutil.so." G_STRINGIFY(LIBAVUTIL_VERSION_MAJOR),
        "libavutil.so", NULL,
    };

    if (hdx_av_tried) {
        return hdx_av.libavcodec != NULL;
    }
    hdx_av_tried = true;

    hdx_av.libavcodec = hdx_av_open_lib(avcodec_names);
    hdx_av.libavutil = hdx_av_open_lib(avutil_names);
    if (!hdx_av.libavcodec || !hdx_av.libavutil) {
        goto fail;
    }

#define SYM(lib, field, name)                                       \
    do {                                                            \
        *(void **)&hdx_av.field = dlsym(hdx_av.lib, name);          \
        if (!hdx_av.field) {                                        \
            goto fail;                                              \
        }                                                           \
    } while (0)

    SYM(libavcodec, avcodec_version, "avcodec_version");
    SYM(libavcodec, find_decoder, "avcodec_find_decoder");
    SYM(libavcodec, alloc_context3, "avcodec_alloc_context3");
    SYM(libavcodec, open2, "avcodec_open2");
    SYM(libavcodec, free_context, "avcodec_free_context");
    SYM(libavcodec, send_packet, "avcodec_send_packet");
    SYM(libavcodec, receive_frame, "avcodec_receive_frame");
    SYM(libavcodec, packet_alloc, "av_packet_alloc");
    SYM(libavcodec, packet_free, "av_packet_free");
    SYM(libavutil, avutil_version, "avutil_version");
    SYM(libavutil, frame_alloc, "av_frame_alloc");
    SYM(libavutil, frame_free, "av_frame_free");
#undef SYM

    if ((hdx_av.avcodec_version() >> 16) != LIBAVCODEC_VERSION_MAJOR ||
        (hdx_av.avutil_version() >> 16) != LIBAVUTIL_VERSION_MAJOR) {
        warn_report("hdx-davinci: libavcodec %u (cabeceras %d): versión "
                    "mayor distinta, no se usa", hdx_av.avcodec_version() >> 16,
                    LIBAVCODEC_VERSION_MAJOR);
        goto fail;
    }
    snprintf(hdx_av_backend, sizeof(hdx_av_backend), "libavcodec %u.%u.%u",
             hdx_av.avcodec_version() >> 16,
             (hdx_av.avcodec_version() >> 8) & 0xff,
             hdx_av.avcodec_version() & 0xff);
    return true;

fail:
    if (hdx_av.libavcodec) {
        dlclose(hdx_av.libavcodec);
    }
    if (hdx_av.libavutil) {
        dlclose(hdx_av.libavutil);
    }
    memset(&hdx_av, 0, sizeof(hdx_av));
    return false;
}

struct HdxDavinciDecoder {
    AVCodecContext *ctx;
    AVPacket *pkt;
};

/* Si la imagen no es 4:2:0 planar, una copia convertida (nearest). */
typedef struct HdxFramePriv {
    AVFrame *frame;
    uint8_t *conv;
} HdxFramePriv;

const char *hdx_davinci_decoder_backend(void)
{
    hdx_av_load();
    return hdx_av_backend;
}

HdxDavinciDecoder *hdx_davinci_decoder_new(void)
{
    HdxDavinciDecoder *dec;
    const AVCodec *codec;

    if (!hdx_av_load()) {
        return NULL;
    }
    codec = hdx_av.find_decoder(AV_CODEC_ID_H264);
    if (!codec) {
        return NULL;
    }
    dec = g_new0(HdxDavinciDecoder, 1);
    dec->ctx = hdx_av.alloc_context3(codec);
    dec->pkt = hdx_av.packet_alloc();
    if (!dec->ctx || !dec->pkt) {
        goto fail;
    }
    /*
     * Una imagen entra, una imagen sale: el decodificador del DSP no
     * retiene cuadros (perfil Baseline, sin B).  Sin hilos de cuadro (que
     * añaden un cuadro de retardo por hilo).
     */
    dec->ctx->thread_count = 1;
    dec->ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;
    if (hdx_av.open2(dec->ctx, codec, NULL) < 0) {
        goto fail;
    }
    return dec;

fail:
    hdx_davinci_decoder_free(dec);
    return NULL;
}

void hdx_davinci_decoder_free(HdxDavinciDecoder *dec)
{
    if (!dec) {
        return;
    }
    if (dec->ctx) {
        hdx_av.free_context(&dec->ctx);
    }
    if (dec->pkt) {
        hdx_av.packet_free(&dec->pkt);
    }
    g_free(dec);
}

void hdx_davinci_frame_release(HdxDavinciFrame *f)
{
    HdxFramePriv *p = f->priv;

    if (p) {
        hdx_av.frame_free(&p->frame);
        g_free(p->conv);
        g_free(p);
    }
    memset(f, 0, sizeof(*f));
}

static bool hdx_av_is_420p(int fmt)
{
    return fmt == AV_PIX_FMT_YUV420P || fmt == AV_PIX_FMT_YUVJ420P;
}

int hdx_davinci_decoder_decode(HdxDavinciDecoder *dec, const uint8_t *au,
                               size_t len, HdxDavinciFrame *out)
{
    AVFrame *frame = NULL, *tmp;
    HdxFramePriv *p;
    uint8_t *buf;
    int ret;

    memset(out, 0, sizeof(*out));
    if (!dec || !len || len > INT_MAX - AV_INPUT_BUFFER_PADDING_SIZE) {
        return -1;
    }
    /* el decodificador puede leer hasta PADDING bytes más allá del final */
    buf = g_malloc0(len + AV_INPUT_BUFFER_PADDING_SIZE);
    memcpy(buf, au, len);
    dec->pkt->data = buf;
    dec->pkt->size = len;
    ret = hdx_av.send_packet(dec->ctx, dec->pkt);
    dec->pkt->data = NULL;
    dec->pkt->size = 0;
    g_free(buf);
    if (ret < 0) {
        return -1;
    }

    /* se queda con la última imagen que salga */
    tmp = hdx_av.frame_alloc();
    while (tmp && hdx_av.receive_frame(dec->ctx, tmp) >= 0) {
        if (frame) {
            hdx_av.frame_free(&frame);
        }
        frame = tmp;
        tmp = hdx_av.frame_alloc();
    }
    if (tmp) {
        hdx_av.frame_free(&tmp);
    }
    if (!frame) {
        return -1;
    }

    p = g_new0(HdxFramePriv, 1);
    p->frame = frame;
    out->priv = p;
    out->width = frame->width;
    out->height = frame->height;
    if (hdx_av_is_420p(frame->format)) {
        for (int i = 0; i < 3; i++) {
            out->data[i] = frame->data[i];
            out->stride[i] = frame->linesize[i];
        }
        return 0;
    }

    /* 4:2:2 / 4:4:4 / gris: a 4:2:0 (el DSP sólo saca 4:2:0) */
    {
        int w = frame->width, h = frame->height;
        int cw = (w + 1) / 2, ch = (h + 1) / 2;
        int sx, sy;
        uint8_t *y, *u, *v;

        switch (frame->format) {
        case AV_PIX_FMT_YUV422P:
        case AV_PIX_FMT_YUVJ422P:
            sx = 1; sy = 2;
            break;
        case AV_PIX_FMT_YUV444P:
        case AV_PIX_FMT_YUVJ444P:
            sx = 2; sy = 2;
            break;
        case AV_PIX_FMT_GRAY8:
            sx = 0; sy = 0;
            break;
        default:
            hdx_davinci_frame_release(out);
            return -1;
        }
        p->conv = g_malloc((size_t)w * h + 2 * (size_t)cw * ch);
        y = p->conv;
        u = y + (size_t)w * h;
        v = u + (size_t)cw * ch;
        for (int r = 0; r < h; r++) {
            memcpy(y + (size_t)r * w,
                   frame->data[0] + (size_t)r * frame->linesize[0], w);
        }
        for (int r = 0; r < ch; r++) {
            for (int c = 0; c < cw; c++) {
                if (!sx) {
                    u[r * cw + c] = v[r * cw + c] = 128;
                    continue;
                }
                u[r * cw + c] = frame->data[1][(size_t)r * sy *
                                               frame->linesize[1] + c * sx];
                v[r * cw + c] = frame->data[2][(size_t)r * sy *
                                               frame->linesize[2] + c * sx];
            }
        }
        out->data[0] = y;
        out->data[1] = u;
        out->data[2] = v;
        out->stride[0] = w;
        out->stride[1] = out->stride[2] = cw;
    }
    return 0;
}

#else /* !HDX_HAVE_LIBAVCODEC */

const char *hdx_davinci_decoder_backend(void)
{
    return "ninguno (QEMU compilado sin las cabeceras de libavcodec)";
}

HdxDavinciDecoder *hdx_davinci_decoder_new(void)
{
    return NULL;
}

int hdx_davinci_decoder_decode(HdxDavinciDecoder *dec, const uint8_t *au,
                               size_t len, HdxDavinciFrame *out)
{
    memset(out, 0, sizeof(*out));
    return -1;
}

void hdx_davinci_frame_release(HdxDavinciFrame *f)
{
    memset(f, 0, sizeof(*f));
}

void hdx_davinci_decoder_free(HdxDavinciDecoder *dec)
{
}

#endif /* HDX_HAVE_LIBAVCODEC */
