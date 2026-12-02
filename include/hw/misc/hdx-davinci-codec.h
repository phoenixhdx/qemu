/*
 * El decodificador H.264 del DM6467 (Polycom HDX) en el emulador.
 *
 * En el DM6467 real decodifica el DSP C64x+ (dhddsp.out: el TXNVD/HDVICP
 * de TI envuelto en el API "buzz" de Polycom, doc 24 §4).  El emulador no
 * puede correr ese DSP: el modelo usa el decodificador del host
 * (libavcodec), que se carga en tiempo de ejecución con dlopen() y del que
 * sólo se usa el API público.  Las cabeceras de FFmpeg son opcionales al
 * compilar: sin ellas no hay decodificador y el modelo lo dice.
 *
 * La entrada es una unidad de acceso completa en Annex-B (lo que el modelo
 * arma con los paquetes RFC 3984 que manda el host) y la salida una imagen
 * 4:2:0 en tres planos.  El estado (SPS/PPS, referencias) se conserva de una
 * imagen a la siguiente, como en el decodificador real.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_HDX_DAVINCI_CODEC_H
#define HW_MISC_HDX_DAVINCI_CODEC_H

/* Una imagen decodificada: Y, Cb y Cr (4:2:0) */
typedef struct HdxDavinciFrame {
    const uint8_t *data[3];
    int stride[3];
    int width;
    int height;
    void *priv;                 /* el AVFrame (o los planos convertidos) */
} HdxDavinciFrame;

typedef struct HdxDavinciDecoder HdxDavinciDecoder;

/* "libavcodec 60.31.102", o por qué no hay decodificador */
const char *hdx_davinci_decoder_backend(void);

/* Un decodificador H.264, o NULL si el host no tiene */
HdxDavinciDecoder *hdx_davinci_decoder_new(void);

/*
 * Decodifica una unidad de acceso (Annex-B).  Devuelve 0 si sale una imagen
 * (en *out, hasta hdx_davinci_frame_release()) y -1 si no.
 */
int hdx_davinci_decoder_decode(HdxDavinciDecoder *dec, const uint8_t *au,
                               size_t len, HdxDavinciFrame *out);

void hdx_davinci_frame_release(HdxDavinciFrame *f);
void hdx_davinci_decoder_free(HdxDavinciDecoder *dec);

#endif /* HW_MISC_HDX_DAVINCI_CODEC_H */
