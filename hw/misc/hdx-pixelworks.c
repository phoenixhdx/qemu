/*
 * The model of the PixelWorks chip: the digitalizer of the DVI input of the
 * cameras (the camera 4 of the HDX 7000).
 *
 * See include/hw/misc/hdx-pixelworks.h for the description of the protocol.
 *
 * The chip answers the messages that the firmware sends to it:
 *
 *   0x01  the reset of the chip
 *   0x02  the timing of the input
 *   0x03  the timing of the output
 *   0x04  the selection of the cable
 *   0x05  the selection of the mode of the output
 *   0x23  the version of the firmware
 *   0x25  the aspect ratio
 *   0x2c  the calibration of the input (the gains)
 *   0x2d  the calibration of the input (the offsets)
 *
 * What the chip answers is what the *emulator* invents: the real chip
 * would answer with the timing that it measures on its input.  The model
 * says so: the values are the ones of a 720p60 DVI input, which is what
 * the camera 4 of the HDX delivers.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/module.h"

#include "hw/misc/hdx-pixelworks.h"
#include "trace.h"

/* The size of the header of a message */
#define HDX_PW_HDR_LEN   8

/* The version of the firmware that the model announces */
#define HDX_PW_VERSION   0x0121

/*
 * The geometry of the input that the model announces: 720p60 (the mode that
 * the camera 4 of the HDX delivers when it is a DVI input).
 */
#define HDX_PW_IN_WIDTH      1280
#define HDX_PW_IN_HEIGHT     720
#define HDX_PW_IN_REFRESH    6000       /* in hundredths of a Hz */
#define HDX_PW_IN_TOTAL_W    1470
#define HDX_PW_IN_TOTAL_H    750

/* The status of the input: the table of the firmware (re/out/vin-pixelworks.c) */
#define HDX_PW_STATUS_NONE      0
#define HDX_PW_STATUS_VALID     1
#define HDX_PW_STATUS_DVI_A     2
#define HDX_PW_STATUS_DVI_D     3

/*
 * The CRC-16/ARC (the polynomial 0xA001 reflected, the initial value
 * 0xFFFF): it is the CRC of the messages of the firmware
 * [re/out/vin-pixelworks.c:1173-1193].
 */
static uint16_t hdx_pw_crc(const uint8_t *data, int len)
{
    uint16_t crc = 0xffff;
    int i, b;

    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (b = 0; b < 8; b++) {
            crc = (crc & 1) ? (crc >> 1) ^ 0xa001 : (crc >> 1);
        }
    }
    return crc;
}

/*
 * Build a message and send it to the host.
 */
static void hdx_pw_send(HdxPixelworks *pw, uint8_t opcode, uint8_t interface,
                        const uint8_t *payload, int len)
{
    uint8_t msg[HDX_PIXELWORKS_MSG_MAX];
    uint16_t crc;

    if (len + HDX_PW_HDR_LEN > (int)sizeof(msg)) {
        return;
    }

    msg[0] = HDX_PIXELWORKS_MAGIC0;
    msg[1] = HDX_PIXELWORKS_MAGIC1;
    msg[2] = 0;
    msg[3] = 0;
    msg[4] = HDX_PIXELWORKS_TYPE;
    msg[5] = len + 2;
    msg[6] = opcode;
    msg[7] = interface;
    if (len > 0) {
        memcpy(&msg[HDX_PW_HDR_LEN], payload, len);
    }

    /* the CRC is computed with its own field put to zero */
    crc = hdx_pw_crc(msg, len + HDX_PW_HDR_LEN);
    msg[2] = crc & 0xff;
    msg[3] = (crc >> 8) & 0xff;

    pw->seq++;
    trace_hdx_pixelworks_msg(pw->seq, opcode, len, interface);

    if (pw->send) {
        pw->send(pw->opaque, msg, len + HDX_PW_HDR_LEN);
    }
}

/*
 * The answer to the query of the timing of the input or of the output: nine
 * 16 bit words [re/out/vin-pixelworks.c:514-598 (the query and its print)]:
 *
 *   0  the status of the video (0 none, 1 valid, 2 dvi-a, 3 dvi-d)
 *   1  the vertical refresh, in hundredths of a Hz
 *   2  the width of the whole frame
 *   3  the height of the whole frame
 *   4  the width of the active picture
 *   5  the height of the active picture
 *   6  the horizontal refresh, in hundredths of a Hz
 *   7  the mode of the input table (the low byte) and the number of the
 *      mode (the high byte)
 *   8  the source of the input
 */
static void hdx_pw_answer_timing(HdxPixelworks *pw, uint8_t opcode,
                                 uint8_t interface, bool output)
{
    uint8_t payload[18];
    uint16_t w[9];

    w[0] = pw->status;
    w[1] = HDX_PW_IN_REFRESH;
    w[2] = HDX_PW_IN_TOTAL_W;
    w[3] = HDX_PW_IN_TOTAL_H;
    w[4] = HDX_PW_IN_WIDTH;
    w[5] = HDX_PW_IN_HEIGHT;
    w[6] = HDX_PW_IN_REFRESH;
    w[7] = 0;               /* the mode table 0, the mode number 0 */
    w[8] = 0;               /* the source of the input */

    if (output) {
        /* the output of the chip works at the same rate as its input */
        w[0] = HDX_PW_STATUS_VALID;
    }

    for (int i = 0; i < 9; i++) {
        payload[i * 2] = w[i] & 0xff;
        payload[i * 2 + 1] = (w[i] >> 8) & 0xff;
    }

    hdx_pw_send(pw, opcode, interface, payload, sizeof(payload));
}

/*
 * Answer a message that has just arrived complete.
 */
static void hdx_pw_answer(HdxPixelworks *pw, const uint8_t *msg, int len)
{
    uint8_t opcode = msg[6];
    uint8_t interface = msg[7];
    uint8_t payload[2];

    switch (opcode) {
    case HDX_PW_OP_QUERY_VERSION:
        payload[0] = pw->version & 0xff;
        payload[1] = (pw->version >> 8) & 0xff;
        hdx_pw_send(pw, opcode, interface, payload, sizeof(payload));
        break;

    case HDX_PW_OP_QUERY_IN:
        hdx_pw_answer_timing(pw, opcode, interface, false);
        break;

    case HDX_PW_OP_QUERY_OUT:
        hdx_pw_answer_timing(pw, opcode, interface, true);
        break;

    case HDX_PW_OP_SET_CABLE:
        /*
         * The cable: 0 composite, 1 svideo, 2 component, 3 none, 4 dvi.
         * The chip answers the state of its input: a DVI input is always
         * a valid one.
         */
        if (len >= HDX_PW_HDR_LEN + 2) {
            pw->cable = msg[HDX_PW_HDR_LEN] | (msg[HDX_PW_HDR_LEN + 1] << 8);
        }
        pw->status = HDX_PW_STATUS_DVI_D;
        hdx_pw_send(pw, opcode, interface, NULL, 0);
        break;

    case HDX_PW_OP_RESET:
    case HDX_PW_OP_SET_OUT_MODE:
    case HDX_PW_OP_SET_ASPECT:
    case HDX_PW_OP_SET_CALIB_A:
    case HDX_PW_OP_SET_CALIB_B:
        hdx_pw_send(pw, opcode, interface, NULL, 0);
        break;

    default:
        /* an opcode that the model does not know: the chip says nothing */
        trace_hdx_pixelworks_unknown(opcode);
        break;
    }
}

void hdx_pixelworks_init(HdxPixelworks *pw, HdxPixelworksSend send,
                         void *opaque)
{
    memset(pw, 0, sizeof(*pw));
    pw->send = send;
    pw->opaque = opaque;
    pw->version = HDX_PW_VERSION;
    pw->cable = 4;             /* the DVI input */
    pw->status = HDX_PW_STATUS_DVI_D;
}

void hdx_pixelworks_rx(HdxPixelworks *pw, uint8_t byte)
{
    int total;

    if (pw->len >= (int)sizeof(pw->buf)) {
        pw->len = 0;
    }

    pw->buf[pw->len++] = byte;

    if (pw->len < HDX_PW_HDR_LEN) {
        return;
    }

    /* the length of the message: the payload plus 2 */
    total = pw->buf[5] + 6;
    if (total < HDX_PW_HDR_LEN || total > (int)sizeof(pw->buf)) {
        trace_hdx_pixelworks_error(pw->len, pw->buf[5]);
        pw->len = 0;
        return;
    }
    if (pw->len < total) {
        return;
    }

    /* a whole message: check the header and the CRC */
    if (pw->buf[0] != HDX_PIXELWORKS_MAGIC0 ||
        pw->buf[1] != HDX_PIXELWORKS_MAGIC1 ||
        pw->buf[4] != HDX_PIXELWORKS_TYPE) {
        trace_hdx_pixelworks_error(pw->len, pw->buf[5]);
        pw->len = 0;
        return;
    }

    {
        uint8_t crc_field[2];
        uint16_t crc;

        crc_field[0] = pw->buf[2];
        crc_field[1] = pw->buf[3];
        pw->buf[2] = 0;
        pw->buf[3] = 0;
        crc = hdx_pw_crc(pw->buf, total);
        pw->buf[2] = crc_field[0];
        pw->buf[3] = crc_field[1];

        if (crc != (uint16_t)(crc_field[0] | (crc_field[1] << 8))) {
            trace_hdx_pixelworks_crc_error(pw->buf[6]);
            pw->len = 0;
            return;
        }
    }

    hdx_pw_answer(pw, pw->buf, total);
    pw->len = 0;
}
