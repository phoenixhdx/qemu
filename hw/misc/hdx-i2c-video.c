/*
 * Modelos de los chips I2C de video del Polycom HDX.
 *
 * Chips:
 *   - Gipper  (0x58): FPGA de escalado/DE de la salida de video.
 *   - Drake   (0x59): FPGA del crossbar de salida.
 *   - Knute   (0x5A): FPGA de entrada de camara.
 *   - AD9388  (0x20/0x21 + 0x22 USER1 + 0x30 USER2 + 0x34 HDMI):
 *              transmisor HDMI/DVI.  Solo existe en la entrada DVI de la
 *              camara 4 de JFK (ver el reparto de buses del board).
 *   - ADV7401 (0x20/0x21): decodificador de entrada de camara (componente/
 *              HDCI).  En la familia IKE (churchill/ike/...) es lo que hay
 *              en 0x20/0x21.
 *   - CH7303  (0x75/0x76): transmisor de las salidas MON1/MON2 de la familia
 *              IKE (el "DVI" de verdad de esas boards).
 *   - FS453   (0x4A/0x6A): escalador "PC -> TV" de la salida RCA (MON3).
 *   - ADV7171 (0x2A/0x2B): codificador de TV SD (NTSC/PAL) de MON3.
 *
 * Todos se comportan como un fichero de registros de 1 byte con puntero
 * autoincremental (se escribe el numero de registro y luego los datos), que
 * es lo que espera el firmware (I2C_devNum2Addr / VIOP_readByte /
 * VIOP_writeByte).  El estado se guarda, de modo que se puede volcar para
 * ver que escribio el firmware.
 *
 * Ademas, cada chip tiene los registros "vivos" que el firmware consulta:
 *   - Drake 0x02 = revision (>= 10 => protocolo moderno de ruteo)
 *   - Drake 0x06 = watchdog de entrada (0 => todo bien)
 *   - Gipper 0x04 = estado del DLL (bit6 lock, bit7 inicializado)
 *   - AD9388 0x12 = STATUS2 (bit7 = PLL bloqueado)
 *   - AD9388 0xB5 = RB_STANDARD_IDENT5 (bit7 = HPD, bits 6/4 = sync/reloj)
 *   - AD9388 (mapa HDMI) 0x04 = HDMI_STAT1 (bit3 = reloj digital presente)
 *   - CH7303 0xca/0xcb = VID/DID (identificacion del transmisor)
 *   - ADV7401 0x10 = STATUS1 (bit0 timing, bit1 cambio de estado)
 *   - ADV7401 0x12 = STATUS2 (bit7 = lock)
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/i2c/i2c.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/hdx-i2c-video.h"
#include "trace.h"

/* Revision que devuelve el Drake (0x02).  El firmware compara (rev & 0x7F) */
#define HDX_DRAKE_REVISION     0x0a

/* AD9388, mapa principal */
#define HDX_AD9388_STATUS2     0x12    /* bit7 = PLL bloqueado            */
#define HDX_AD9388_PLL_LOCK    0x80
#define HDX_AD9388_IDENT5      0xb5    /* bit7 = HPD, 0x50 = sync+reloj   */
#define HDX_AD9388_HPD         0xd0    /* HPD + vsync + clock             */

/* AD9388, mapa HDMI */
#define HDX_AD9388_HDMI_STAT1  0x04    /* bit3 = TMDS/reloj digital        */

/* CH7303 (el transmisor de MON1/MON2 de la familia IKE) */
#define HDX_CH7303_VID         0xca    /* identificacion del chip         */
#define HDX_CH7303_DID         0xcb    /* identificacion del chip         */
#define HDX_CH7303_ID0         0x0c    /* identificacion (lectura)        */
#define HDX_CH7303_ID1         0x0d
#define HDX_CH7303_ID2         0x0e
#define HDX_CH7303_VID_VALUE   0x03
#define HDX_CH7303_DID_VALUE   0x07

/* ADV7401 (el decodificador de entrada de camara) */
#define HDX_ADV7401_STATUS1    0x10    /* bit0 = timing, bit1 = cambio    */
#define HDX_ADV7401_IDENT      0x11    /* identificacion del decoder      */
#define HDX_ADV7401_STATUS2    0x12    /* bit7 = lock                     */
#define HDX_ADV7401_STATUS3    0x13
#define HDX_ADV7401_LOCK       0x80
#define HDX_ADV7401_TIMING     0x03

/* FS453 (el escalador "PC -> TV") */
#define HDX_FS453_CTRL_ID      0x32    /* CTRL_ID                         */
#define HDX_FS453_CTRL_STATUS  0x34    /* CTRL_STATUS                     */
#define HDX_FS453_SDIN_HW      0x04    /* SDIN_HW: pixeles activos        */

/* ADV7171 (el codificador SD) */
#define HDX_ADV7171_MODE0      0x00    /* MODE0: 0x10 NTSC, 0x11 PAL      */
#define HDX_ADV7171_MODE1      0x01    /* MODE1: 0x60 S-Video, 0x68 comp. */

static const char *hdx_i2c_video_kind_name(HdxVideoChipKind kind)
{
    switch (kind) {
    case HDX_VIDEO_GIPPER:       return "GIPPER";
    case HDX_VIDEO_DRAKE:        return "DRAKE";
    case HDX_VIDEO_KNUTE:        return "KNUTE";
    case HDX_VIDEO_AD9388:       return "AD9388";
    case HDX_VIDEO_AD9388_USER1: return "AD9388_USER1";
    case HDX_VIDEO_AD9388_USER2: return "AD9388_USER2";
    case HDX_VIDEO_AD9388_HDMI:  return "AD9388_HDMI";
    case HDX_VIDEO_FS453:        return "FS453";
    case HDX_VIDEO_ADV7171:     return "ADV7171";
    case HDX_VIDEO_ADV7401:      return "ADV7401";
    case HDX_VIDEO_MON_DVI:      return "CH7303";
    default:                     return "UNKNOWN";
    }
}

/*
 * Nombres de los registros (tablas kKnownRegs* del firmware: las usa el
 * "--describe-writecfg" de i2c-vcfg-legacy para nombrar cada escritura).
 */
static const HdxVideoReg hdx_ch7303_regs[] = {
    { 0x80, "DM" }, { 0x83, "PO" }, { 0x85, "HP" }, { 0x86, "VP" },
    { 0x87, "BL" }, { 0x94, "HDTVM" }, { 0x95, "MACRO" }, { 0x9c, "CM" },
    { 0x9d, "IC" }, { 0x9e, "GPIO" }, { 0x9f, "IDF" }, { 0xa0, "CD" },
    { 0xa1, "DC" }, { 0xa3, "HPD" }, { 0xb1, "TCTL" }, { 0xb3, "TPCP" },
    { 0xb4, "TPD" }, { 0xb6, "TLPF" }, { 0xc8, "RES" }, { 0xc9, "PM" },
    { 0xca, "VID" }, { 0xcb, "DID" }, { 0xd6, "DSP" }, { 0, NULL },
};

static const HdxVideoReg hdx_fs453_regs[] = {
    { 0x00, "SDIN_HO" }, { 0x02, "SDIN_VO" }, { 0x04, "SDIN_HW" },
    { 0x06, "SDIN_VSC" }, { 0x08, "SDIN_HSC" }, { 0x0a, "CTRL_BYPASS" },
    { 0x0c, "CTRL_CMD" }, { 0x0e, "CTRL_MISC" }, { 0x10, "CLK_NCON" },
    { 0x14, "CLK_NCOD" }, { 0x18, "CLK_PLLM" }, { 0x1a, "CLK_PLLN" },
    { 0x1c, "CLK_PLLP" }, { 0x24, "SDOUT_SHP" }, { 0x26, "SDOUT_FLK" },
    { 0x28, "CTRL_GPIO" }, { 0x32, "CTRL_ID" }, { 0x34, "CTRL_STATUS" },
    { 0x36, "CTRL_FIFO_STAT" }, { 0x38, "SDIN_FIFO" }, { 0x40, "SDOUT_MODE" },
    { 0x46, "SDOUT_CTRL" }, { 0x47, "SDOUT_CTRL2" }, { 0x48, "SDOUT_CTRL3" },
    { 0x4a, "SDOUT_SYNC" }, { 0x4b, "SDOUT_H1" }, { 0x4c, "SDOUT_H2" },
    { 0x4d, "SDOUT_CTRL4" }, { 0x4e, "SDOUT_S1" }, { 0x50, "SDOUT_S2" },
    { 0x5e, "SDOUT_CTRL5" }, { 0x60, "SDOUT_H3" }, { 0x62, "SDOUT_H4" },
    { 0x69, "SDOUT_V1" }, { 0x6c, "SDOUT_V2" }, { 0x73, "SDOUT_CTRL6" },
    { 0x74, "SDOUT_CTRL7" }, { 0x75, "SDOUT_CTRL8" }, { 0x7c, "SDOUT_S3" },
    { 0x7e, "SDOUT_SWAP" }, { 0x8d, "SDOUT_CTRL9" }, { 0x92, "CTRL_VID" },
    { 0x9e, "CTRL_DAC" }, { 0xa0, "CTRL_PWR_MGMT" }, { 0xa2, "CTRL_A2" },
    { 0xa4, "CTRL_A4" }, { 0xa6, "CTRL_A6" }, { 0xa8, "CTRL_A8" },
    { 0xaa, "CTRL_AA" }, { 0xac, "CTRL_AC" }, { 0, NULL },
};

static const HdxVideoReg hdx_adv7171_regs[] = {
    { 0x00, "MODE0" }, { 0x01, "MODE1" }, { 0x02, "MODE2" },
    { 0x03, "MODE3" }, { 0x04, "MODE4" }, { 0x07, "TIMING_MODE0" },
    { 0x08, "TIMING_MODE1" }, { 0x09, "SUB_CARRIER_FREQ0" },
    { 0x0a, "SUB_CARRIER_FREQ1" }, { 0x0b, "SUB_CARRIER_FREQ2" },
    { 0x0c, "SUB_CARRIER_FREQ3" }, { 0x0d, "SUB_CARRIER_PHASE" },
    { 0x12, "PEDESTAL/TTX_CTRL0" }, { 0x16, "CGMS_WSS0" },
    { 0x19, "TTX_REQ_CTRL" }, { 0, NULL },
};

static const HdxVideoReg hdx_adv7401_regs[] = {
    { 0x00, "IN_CTRL" }, { 0x01, "VID_SELECT" }, { 0x03, "OUT_CTRL1" },
    { 0x04, "OUT_CTRL2" }, { 0x05, "PRIMARY_MODE" }, { 0x06, "VID_STANDARD" },
    { 0x0e, "ADI_CTRL" }, { 0x0f, "POWER_MGMT" }, { 0x10, "STATUS1" },
    { 0x11, "IDENT" }, { 0x12, "STATUS2" }, { 0x13, "STATUS3" },
    { 0x1d, "VERT_SCALE_VAL1" }, { 0x3a, "ADC_CTRL" }, { 0x3b, "BIAS_CTRL" },
    { 0x3c, "TLLC_CTRL_ANALOG" }, { 0x52, "CSC1" }, { 0x54, "CSC3" },
    { 0x6b, "OUT_CTRL3" }, { 0x7b, "HSYNC_POS" }, { 0x85, "VSYNC_POS" },
    { 0x86, "HSYNC_WIDTH" }, { 0x91, "OUT_CTRL4" }, { 0xbf, "OUT_CTRL5" },
    { 0xc0, "OUT_CTRL6" }, { 0xc1, "OUT_CTRL7" }, { 0xc2, "OUT_CTRL8" },
    { 0, NULL },
};

static const HdxVideoReg *hdx_i2c_video_reg_names(HdxVideoChipKind kind)
{
    switch (kind) {
    case HDX_VIDEO_MON_DVI:  return hdx_ch7303_regs;
    case HDX_VIDEO_FS453:    return hdx_fs453_regs;
    case HDX_VIDEO_ADV7171:  return hdx_adv7171_regs;
    case HDX_VIDEO_ADV7401:  return hdx_adv7401_regs;
    default:                 return NULL;
    }
}

static const char *hdx_i2c_video_reg_name(HdxVideoChipKind kind, uint8_t reg)
{
    const HdxVideoReg *r = hdx_i2c_video_reg_names(kind);

    for (; r && r->name; r++) {
        if (r->reg == reg) {
            return r->name;
        }
    }
    return NULL;
}

/*
 * Valores por defecto (reset) de cada chip.  Solo se tocan los registros que
 * el firmware necesita leer con un valor util.
 */
static void hdx_i2c_video_init_regs(HdxI2cVideo *s)
{
    memset(s->init, 0, sizeof(s->init));

    switch (s->kind) {
    case HDX_VIDEO_GIPPER:
        /*
         * 0x04 = GSTAT: bit6 = "DLL bloqueado", bit7 = "ya inicializado".
         * Con ambos a 1 el firmware no repite la secuencia de reset del DLL
         * (0x03) y el check "RGB DLL" (GIPPER_ioctl cmd 5, que exige el bit
         * 0x40) pasa.
         * 0x03 = GCTRL: bit1 = enable del DDC, bit5 = enable del DLL RGB,
         * bit6 = trigger de reset del DLL RGB.
         */
        s->init[0x04] = 0xc0;
        s->init[0x03] = 0x02;
        break;

    case HDX_VIDEO_DRAKE:
        /* 0x03 = DDC_CTRL: bit1 = enable del camino DDC. */
        s->init[0x03] = 0x02;
        break;

    case HDX_VIDEO_KNUTE:
        /* 0x03 = GCTRL: bit1 = enable del camino DDC. */
        s->init[0x03] = 0x02;
        break;

    case HDX_VIDEO_AD9388:
        /* 0x12 = STATUS2: bit7 = PLL bloqueado (el firmware espera el lock) */
        s->init[HDX_AD9388_STATUS2] = HDX_AD9388_PLL_LOCK;
        /* 0xB5 = RB_STANDARD_IDENT5: HPD + sincronismo vertical + reloj */
        s->init[HDX_AD9388_IDENT5] = HDX_AD9388_HPD;
        break;

    case HDX_VIDEO_ADV7401:
        /*
         * 0x10 STATUS1: bit0 = timing detectado, bit1 = cambio de estado
         * (el firmware deriva de ahi la resolucion de entrada).
         * 0x12 STATUS2: bit7 = lock del decoder (lo espera hasta 12 veces).
         */
        s->init[HDX_ADV7401_STATUS1] = HDX_ADV7401_TIMING;
        s->init[HDX_ADV7401_STATUS2] = HDX_ADV7401_LOCK;
        s->init[HDX_ADV7401_IDENT] = 0x00;
        s->init[HDX_ADV7401_STATUS3] = 0x00;
        break;

    case HDX_VIDEO_MON_DVI:
        /*
         * Identificacion del CH7303: 0xca (VID) y 0xcb (DID), mas los
         * registros 0x0c/0x0d/0x0e que el firmware consulta para saber si
         * el transmisor esta en el bus.
         */
        s->init[HDX_CH7303_VID] = HDX_CH7303_VID_VALUE;
        s->init[HDX_CH7303_DID] = HDX_CH7303_DID_VALUE;
        s->init[HDX_CH7303_ID0] = HDX_CH7303_VID_VALUE;
        s->init[HDX_CH7303_ID1] = HDX_CH7303_DID_VALUE;
        s->init[HDX_CH7303_ID2] = 0x00;
        break;

    case HDX_VIDEO_FS453:
        /* CTRL_ID: el FS453 de verdad (0x32 = "FS453" leido por el avc). */
        s->init[HDX_FS453_CTRL_ID] = 0x34;
        s->init[HDX_FS453_CTRL_STATUS] = 0x00;
        break;

    default:
        break;
    }
}

/* Valor devuelto por la lectura de un registro (con los registros "vivos") */
static uint8_t hdx_i2c_video_read_reg(HdxI2cVideo *s, uint8_t reg)
{
    uint8_t val = s->regs[reg];

    switch (s->kind) {
    case HDX_VIDEO_DRAKE:
        switch (reg) {
        case 0x02:
            /* REV: el firmware usa (rev & 0x7F) < 10 para elegir el
             * protocolo de ruteo; con 10 usa el completo (MONx, INx, INTLC,
             * HAD). */
            return HDX_DRAKE_REVISION;
        case 0x06:
            /* INT_POLL: bit (input+4) = watchdog de entrada.  0 = sin
             * watchdog (el firmware devuelve -0x3E si lo encuentra). */
            return 0;
        }
        break;

    case HDX_VIDEO_GIPPER:
        if (reg == 0x04) {
            /* GSTAT: siempre "lock" + "inicializado". */
            return val | 0xc0;
        }
        break;

    case HDX_VIDEO_AD9388:
        if (reg == HDX_AD9388_STATUS2) {
            /* PLL bloqueado. */
            return val | HDX_AD9388_PLL_LOCK;
        }
        if (reg == HDX_AD9388_IDENT5) {
            /* HPD asserted (monitor conectado) + sync + reloj. */
            return val | HDX_AD9388_HPD;
        }
        break;

    case HDX_VIDEO_ADV7401:
        if (reg == HDX_ADV7401_STATUS1) {
            /* timing detectado + hay cambio de estado */
            return val | HDX_ADV7401_TIMING;
        }
        if (reg == HDX_ADV7401_STATUS2) {
            /* lock del decoder */
            return val | HDX_ADV7401_LOCK;
        }
        break;

    default:
        break;
    }

    return val;
}

/*
 * Secuencias de programacion del CH7303 medidas con el firmware real
 * (i2c-vcfg-legacy --type churchill --monitor 1 --cable <cable> --writecfg,
 * traza hdx_i2c_video_write del 2026-10-20):
 *
 *   dvi-d (24 escrituras en total: 3 del THS7303 + 15 del CH7303 + 6 del
 *          DRAKE):
 *     CH7303  c8=00 c8=10 c9=0e d6=00 a1=00 9f=80 9d=4f a3=04
 *             b3=64 b4=26 b6=a0 95=00 c8=10 c8=18 c9=c0
 *   dvi-a (15 escrituras: 3 del THS7303 + 12 del CH7303, sin escritura al
 *          DRAKE):
 *     CH7303  c8=00 c8=10 c9=0e d6=00 a1=0b 9f=80 9d=4f a3=04
 *             95=00 c8=10 c8=18 c9=00
 *
 * La diferencia entre las dos es la que espera el firmware (el codigo de
 * VIOP_ch7303SetVesaMode): el DC (0xa1) vale 0x00 para DVI digital y 0x0b
 * para el cable analogico, y el reloj de pixel (0xb3/0xb4/0xb6) solo se
 * programa en digital.
 *
 * El modelo las reconoce: cuando la secuencia de escrituras coincide con una
 * de estas, dice que modo quedo programado (asi se ve en el log que el
 * firmware real programo el transmisor como debe).
 */
typedef struct {
    uint8_t reg;
    uint8_t val;
} HdxVideoSeq;

static const HdxVideoSeq hdx_ch7303_seq_dvi_d[] = {
    { 0xc8, 0x00 }, { 0xc8, 0x10 }, { 0xc9, 0x0e }, { 0xd6, 0x00 },
    { 0xa1, 0x00 }, { 0x9f, 0x80 }, { 0x9d, 0x4f }, { 0xa3, 0x04 },
    { 0xb3, 0x64 }, { 0xb4, 0x26 }, { 0xb6, 0xa0 }, { 0x95, 0x00 },
    { 0xc8, 0x10 }, { 0xc8, 0x18 }, { 0xc9, 0xc0 },
    { 0, 0 },
};

static const HdxVideoSeq hdx_ch7303_seq_dvi_a[] = {
    { 0xc8, 0x00 }, { 0xc8, 0x10 }, { 0xc9, 0x0e }, { 0xd6, 0x00 },
    { 0xa1, 0x0b }, { 0x9f, 0x80 }, { 0x9d, 0x4f }, { 0xa3, 0x04 },
    { 0x95, 0x00 }, { 0xc8, 0x10 }, { 0xc8, 0x18 }, { 0xc9, 0x00 },
    { 0, 0 },
};

/*
 * El FS453 no escala: sus entradas son 720x480, 720x576, 1280x720 y
 * 1920x1080 (gFs453ModeParams del avc).  El ancho activo se programa en
 * SDIN_HW (0x04), que es un registro de 16 bits; el firmware lo escribe
 * "multi byte" con el ancho ya preescalado (hactive_in >> hpre_scale):
 * 720 (SD), 640 (1280x720) o 960 (1920x1080).
 *
 * Ojo con el orden de los bytes: el avc (fs453WriteMultiByte) escribe el
 * byte bajo primero y el driver del kernel (ofdrm_i2c_write_multi) el alto
 * primero, asi que el modelo acepta las dos convenciones.
 */
static const char *hdx_fs453_mode_name(uint16_t h_active)
{
    switch (h_active) {
    case 720:  return "720x480/576 (SD, PAL/NTSC)";
    case 640:  return "1280x720 (HD)";
    case 960:  return "1920x1080 (HD)";
    default:   return NULL;
    }
}

/*
 * Guarda la escritura en la secuencia en curso y, cuando coincide con una
 * secuencia conocida del chip, la reconoce y lo dice en el log.
 */
static void hdx_i2c_video_track_seq(HdxI2cVideo *s, uint8_t reg, uint8_t val)
{
    static const struct {
        const HdxVideoSeq *seq;
        const char *what;
    } known[] = {
        { hdx_ch7303_seq_dvi_d, "DVI digital (dvi-d)" },
        { hdx_ch7303_seq_dvi_a, "analógico (dvi-a)" },
    };
    unsigned k, i, len;

    /* La secuencia empieza con el pulso de reset de registros (c8=00). */
    if (reg == 0xc8 && val == 0x00) {
        s->seq_len = 0;
    }
    if (s->seq_len >= HDX_VIDEO_SEQ_MAX) {
        s->seq_len = 0;
    }
    s->seq[s->seq_len][0] = reg;
    s->seq[s->seq_len][1] = val;
    s->seq_len++;

    if (s->kind != HDX_VIDEO_MON_DVI) {
        return;
    }

    for (k = 0; k < sizeof(known) / sizeof(known[0]); k++) {
        bool match = true;

        for (len = 0; known[k].seq[len].reg; len++) {
            /* contar */
        }
        if (s->seq_len != len) {
            continue;
        }
        for (i = 0; i < len; i++) {
            if (s->seq[i][0] != known[k].seq[i].reg ||
                s->seq[i][1] != known[k].seq[i].val) {
                match = false;
                break;
            }
        }
        if (match) {
            qemu_log("hdx-i2c: %s: secuencia de programacion medida "
                     "reconocida: %s (%u escrituras)\n",
                     s->name, known[k].what, len);
            s->seq_len = 0;
        }
    }
}

/* El ADV7171: al final de su secuencia dice que standard y que salida. */
static void hdx_i2c_video_adv7171_check(HdxI2cVideo *s)
{
    uint8_t mode0 = s->regs[HDX_ADV7171_MODE0];
    uint8_t mode1 = s->regs[HDX_ADV7171_MODE1];
    const char *std = (mode0 & 0x01) ? "PAL" : "NTSC";
    const char *out = (mode1 == 0x68) ? "compuesto" : "S-Video";

    if (mode0 != 0x10 && mode0 != 0x11) {
        return;
    }
    qemu_log("hdx-i2c: %s: codificador SD programado: %s %s\n",
             s->name, out, std);
}

/* El FS453: cuando se ha escrito el ancho activo dice que modo es. */
static void hdx_i2c_video_fs453_check(HdxI2cVideo *s)
{
    uint16_t be = (s->regs[HDX_FS453_SDIN_HW] << 8) |
                  s->regs[HDX_FS453_SDIN_HW + 1];
    uint16_t le = (s->regs[HDX_FS453_SDIN_HW + 1] << 8) |
                  s->regs[HDX_FS453_SDIN_HW];
    const char *mode = hdx_fs453_mode_name(be);

    if (!mode) {
        mode = hdx_fs453_mode_name(le);
    }
    if (mode) {
        qemu_log("hdx-i2c: %s: escalador PC->TV programado: %s\n",
                 s->name, mode);
    }
}

static int hdx_i2c_video_event(I2CSlave *i2c, enum i2c_event event)
{
    HdxI2cVideo *s = HDX_I2C_VIDEO(i2c);

    if (event == I2C_START_SEND) {
        s->addr_byte = true;
    }
    return 0;
}

static uint8_t hdx_i2c_video_recv(I2CSlave *i2c)
{
    HdxI2cVideo *s = HDX_I2C_VIDEO(i2c);
    uint8_t reg = s->ptr++;
    uint8_t val = hdx_i2c_video_read_reg(s, reg);

    trace_hdx_i2c_video_read(s->name, i2c->address, reg, val);
    return val;
}

static int hdx_i2c_video_send(I2CSlave *i2c, uint8_t data)
{
    HdxI2cVideo *s = HDX_I2C_VIDEO(i2c);
    uint8_t reg;

    if (s->addr_byte) {
        /* primer byte de la escritura: puntero de registro */
        s->ptr = data;
        s->addr_byte = false;
        return 0;
    }

    reg = s->ptr++;
    s->regs[reg] = data;

    switch (s->kind) {
    case HDX_VIDEO_GIPPER:
        if (reg == 0x03 && (data & 0x40)) {
            /*
             * GCTRL bit6 = trigger de reset del DLL RGB.  El DLL vuelve a
             * quedar bloqueado: GSTAT (0x04) mantiene el bit de lock.
             */
            s->regs[0x04] |= 0x40;
        }
        break;

    case HDX_VIDEO_MON_DVI:
        hdx_i2c_video_track_seq(s, reg, data);
        break;

    case HDX_VIDEO_FS453:
        /*
         * SDIN_HW es un registro de 16 bits que el firmware escribe "multi
         * byte" (byte bajo primero), asi que el ancho activo queda completo
         * al escribir el segundo byte.
         */
        if (reg == HDX_FS453_SDIN_HW || reg == HDX_FS453_SDIN_HW + 1) {
            hdx_i2c_video_fs453_check(s);
        }
        break;

    case HDX_VIDEO_ADV7171:
        if (reg == HDX_ADV7171_MODE1) {
            hdx_i2c_video_adv7171_check(s);
        }
        break;

    default:
        break;
    }

    trace_hdx_i2c_video_write(s->name, i2c->address, reg, data);
    return 0;
}

static void hdx_i2c_video_reset(DeviceState *dev)
{
    HdxI2cVideo *s = HDX_I2C_VIDEO(dev);

    memcpy(s->regs, s->init, sizeof(s->regs));
    s->ptr = 0;
    s->addr_byte = false;
    s->seq_len = 0;
    s->seq_id = -1;
}

/*
 * Vuelca el estado del chip: los registros que el firmware ha cambiado
 * respecto al reset.  Se puede ver con "qom-get" sobre el dispositivo, o
 * con el trace "-d trace:hdx_i2c_video_write" que loguea cada escritura.
 */
char *hdx_i2c_video_dump(HdxI2cVideo *s)
{
    GString *out = g_string_new(NULL);
    int i;

    g_string_append_printf(out, "%s @ 0x%02x (%s):", s->name,
                           s->parent_obj.address,
                           hdx_i2c_video_kind_name(s->kind));
    for (i = 0; i < 256; i++) {
        if (s->regs[i] != s->init[i]) {
            const char *rn = hdx_i2c_video_reg_name(s->kind, i);

            if (rn) {
                g_string_append_printf(out, " 0x%02x(%s)=0x%02x", i, rn,
                                       s->regs[i]);
            } else {
                g_string_append_printf(out, " 0x%02x=0x%02x", i, s->regs[i]);
            }
        }
    }
    g_string_append_printf(out, "\n");

    qemu_log("hdx-i2c: %s", out->str);
    return g_string_free(out, FALSE);
}

static void hdx_i2c_video_instance_init(Object *obj)
{
    HdxI2cVideo *s = HDX_I2C_VIDEO(obj);

    s->kind = HDX_VIDEO_GENERIC;
    s->name = g_strdup("hdx-i2c-video");
    s->seq_id = -1;
}

static void hdx_i2c_video_realize(DeviceState *dev, Error **errp)
{
    HdxI2cVideo *s = HDX_I2C_VIDEO(dev);

    hdx_i2c_video_init_regs(s);
    memcpy(s->regs, s->init, sizeof(s->regs));
}

static const Property hdx_i2c_video_properties[] = {
    DEFINE_PROP_UINT32("kind", HdxI2cVideo, kind, HDX_VIDEO_GENERIC),
    DEFINE_PROP_STRING("name", HdxI2cVideo, name),
};

static char *hdx_i2c_video_get_dump(Object *obj, Error **errp)
{
    return hdx_i2c_video_dump(HDX_I2C_VIDEO(obj));
}

static void hdx_i2c_video_class_init(ObjectClass *klass, const void *data)
{
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    k->event = hdx_i2c_video_event;
    k->recv = hdx_i2c_video_recv;
    k->send = hdx_i2c_video_send;
    device_class_set_legacy_reset(dc, hdx_i2c_video_reset);
    device_class_set_props(dc, hdx_i2c_video_properties);
    dc->realize = hdx_i2c_video_realize;

    /* "qom-get" del dispositivo devuelve el volcado de los registros */
    object_class_property_add_str(klass, "dump", hdx_i2c_video_get_dump, NULL);
}

static const TypeInfo hdx_i2c_video_info = {
    .name          = TYPE_HDX_I2C_VIDEO,
    .parent        = TYPE_I2C_SLAVE,
    .instance_size = sizeof(HdxI2cVideo),
    .instance_init = hdx_i2c_video_instance_init,
    .class_init    = hdx_i2c_video_class_init,
};

static void hdx_i2c_video_register(void)
{
    type_register_static(&hdx_i2c_video_info);
}
type_init(hdx_i2c_video_register)

I2CSlave *hdx_i2c_video_create(I2CBus *bus, uint8_t addr,
                                HdxVideoChipKind kind, const char *name)
{
    DeviceState *dev = DEVICE(i2c_slave_new(TYPE_HDX_I2C_VIDEO, addr));

    qdev_prop_set_uint32(dev, "kind", kind);
    qdev_prop_set_string(dev, "name", name);
    i2c_slave_realize_and_unref(I2C_SLAVE(dev), bus, &error_abort);
    return I2C_SLAVE(dev);
}
