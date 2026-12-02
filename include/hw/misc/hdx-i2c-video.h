/*
 * Modelos de los chips I2C de video del Polycom HDX (Gipper, Drake, Knute,
 * AD9388, CH7303, FS453, ADV7171, ADV7401).
 *
 * El firmware (avc / i2c-vcfg-legacy) los maneja como ficheros de registros
 * de 1 byte con puntero autoincremental: primero se escribe el numero de
 * registro y a continuacion los datos.  Cada chip tiene ademas algunos
 * registros con lectura "viva" (revision del Drake, HPD del AD9388, estado
 * del DLL del Gipper, identificacion del CH7303, estado del ADV7401) que el
 * firmware consulta para decidir el protocolo de programacion.
 *
 * Que chip hay en cada direccion lo dice el firmware, no el modelo: las
 * tablas kSystemDesc del binario i2c-vcfg-legacy (0x1003498c) y del avc
 * (0x10bf49e0) listan, para cada board, los dispositivos de cada tarjeta con
 * su segmento de bus.  Ver docs/hdx-fisico/catalogo/07-chips-i2c-video-qemu.md.
 *
 * Direcciones de 7 bits (de I2C_kDevProps, ver re/out/i2c-vcfg-legacy.c):
 *   Gipper  0x58   Drake   0x59   Knute  0x5A
 *   AD9388  0x20/0x21 (mapa principal), 0x22 (USER1), 0x30 (USER2), 0x34 (HDMI)
 *   FS453   0x4A/0x6A   ADV7171 0x2A/0x2B   ADV7401 0x20/0x21
 *   CH7303  0x75/0x76
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */

#ifndef HW_MISC_HDX_I2C_VIDEO_H
#define HW_MISC_HDX_I2C_VIDEO_H

#include "hw/i2c/i2c.h"
#include "qom/object.h"

typedef enum {
    HDX_VIDEO_GENERIC = 0,      /* fichero de registros sin semantica extra */
    HDX_VIDEO_GIPPER,           /* FPGA de escalado/DE de salida (0x58)   */
    HDX_VIDEO_DRAKE,            /* FPGA del crossbar de salida (0x59)     */
    HDX_VIDEO_KNUTE,            /* FPGA de entrada de camara (0x5A)      */
    HDX_VIDEO_AD9388,           /* TX HDMI/DVI, mapa principal (0x20)     */
    HDX_VIDEO_AD9388_USER1,     /* TX HDMI/DVI, mapa USER1 (0x22)         */
    HDX_VIDEO_AD9388_USER2,     /* TX HDMI/DVI, mapa USER2 (0x30)         */
    HDX_VIDEO_AD9388_HDMI,      /* TX HDMI/DVI, mapa HDMI (0x34)          */
    HDX_VIDEO_FS453,            /* escalador PC->TV (0x4A/0x6A)          */
    HDX_VIDEO_ADV7171,         /* codificador de TV SD (0x2A/0x2B)       */
    HDX_VIDEO_ADV7401,          /* decodificador de entrada (0x20/0x21)   */
    HDX_VIDEO_MON_DVI,          /* transmisor de MON1/MON2 (0x75/0x76)    */
    HDX_VIDEO_KIND_MAX
} HdxVideoChipKind;

#define TYPE_HDX_I2C_VIDEO "hdx-i2c-video"
OBJECT_DECLARE_SIMPLE_TYPE(HdxI2cVideo, HDX_I2C_VIDEO)

/* Un registro con nombre (tablas kKnownRegs* del firmware) */
typedef struct HdxVideoReg {
    uint8_t reg;
    const char *name;
} HdxVideoReg;

/* Escrituras que se guardan de la secuencia de programacion en curso */
#define HDX_VIDEO_SEQ_MAX     32

struct HdxI2cVideo {
    I2CSlave parent_obj;

    uint32_t kind;               /* HdxVideoChipKind */
    char *name;                 /* nombre del chip, para el trace */

    uint8_t regs[256];          /* contenido actual de los registros */
    uint8_t init[256];          /* contenido tras el reset */
    uint8_t ptr;                /* puntero de registro */
    bool addr_byte;             /* el proximo byte es el puntero */

    /*
     * Seguimiento de la secuencia de programacion (solo para los chips que
     * el firmware programa con una secuencia conocida: CH7303, FS453,
     * ADV7171).  Se guarda la ultima secuencia de escrituras para poder
     * decir que modo quedo programado.
     */
    uint8_t seq[HDX_VIDEO_SEQ_MAX][2];  /* (registro, valor) */
    unsigned seq_len;                   /* escrituras de la secuencia actual */
    int seq_id;                         /* secuencia reconocida (-1 = ninguna) */
};

/*
 * Crea el chip `kind` en `bus` con la direccion de 7 bits `addr`.
 * `name` es solo para el trace (identifica el chip en el log).
 */
I2CSlave *hdx_i2c_video_create(I2CBus *bus, uint8_t addr,
                                HdxVideoChipKind kind, const char *name);

/* Vuelca el contenido de los registros del chip (registros != reset). */
char *hdx_i2c_video_dump(HdxI2cVideo *s);

#endif /* HW_MISC_HDX_I2C_VIDEO_H */
