/*
 * The PixelWorks chip of the digital input of the cameras (the camera 4 of
 * the HDX 7000), and the protocol that it speaks.
 *
 * The chip is not behind a bus of its own: it is behind one of the RS-232
 * ports of the FPGA, and the guest talks to it through the daemon of the
 * firmware (PWDaemon), which moves the messages between the named pipes and
 * the serial port:
 *
 *   guest (vin-pixelworks) --PWWtCmd<N>--> PWDaemon --serial--> chip
 *   guest (vin-pixelworks) <--PWRdCmd<N>-- PWDaemon <--serial-- chip
 *
 * The daemon does NOT translate the messages: it copies them verbatim
 * [re/out/PWDaemon.c:229-248 (FUN_10001084) and :252-276 (FUN_10001190)],
 * so the messages of the named pipes and the messages of the serial port
 * are the same ones.
 *
 * The format of the message is the one of the PWApi of the firmware
 * [re/out/vin-pixelworks.c:956-1017 (PWSendMsg) and :1021-1141
 * (PWReceiveMsg)]:
 *
 *   offset 0  2 bytes  the magic: 0xBEEF (the bytes 0xBE 0xEF)
 *   offset 2  2 bytes  the CRC-16 of the message, in little endian
 *   offset 4  1 byte   the type of the message: 0x1B
 *   offset 5  1 byte   the length of the payload plus 2
 *   offset 6  1 byte   the opcode
 *   offset 7  1 byte   the interface (0 = the diagnostic one, 1 = the
 *                       command one)
 *   offset 8  n bytes  the payload: 16 bit words in little endian
 *
 * The CRC is the CRC-16/ARC (the polynomial 0xA001 reflected, the initial
 * value 0xFFFF) of the whole message with the field of the CRC put to zero
 * [re/out/vin-pixelworks.c:1173-1193 (the tables of the CRC are the ones of
 * the binary: they are the standard table of the CRC-16/ARC)].
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_HDX_PIXELWORKS_H
#define HW_MISC_HDX_PIXELWORKS_H

#include "qemu/osdep.h"

/* The maximum size of a message of the protocol */
#define HDX_PIXELWORKS_MSG_MAX     264

/* The magic of the messages */
#define HDX_PIXELWORKS_MAGIC0       0xbe
#define HDX_PIXELWORKS_MAGIC1       0xef

/* The type of the messages */
#define HDX_PIXELWORKS_TYPE         0x1b

/* The opcodes that the firmware uses */
#define HDX_PW_OP_RESET             0x01
#define HDX_PW_OP_QUERY_IN          0x02
#define HDX_PW_OP_QUERY_OUT         0x03
#define HDX_PW_OP_SET_CABLE         0x04
#define HDX_PW_OP_SET_OUT_MODE      0x05
#define HDX_PW_OP_QUERY_VERSION     0x23
#define HDX_PW_OP_SET_ASPECT        0x25
#define HDX_PW_OP_SET_CALIB_A       0x2c
#define HDX_PW_OP_SET_CALIB_B       0x2d

typedef struct HdxPixelworks HdxPixelworks;

/*
 * The callback that delivers the answer of the chip to the host (the serial
 * port that the chip is behind).
 */
typedef void (*HdxPixelworksSend)(void *opaque, const uint8_t *buf, int len);

/*
 * The state of one chip.
 */
struct HdxPixelworks {
    /* the bytes that arrive from the host */
    uint8_t buf[HDX_PIXELWORKS_MSG_MAX];
    int len;
    /* the callback that sends the answer */
    HdxPixelworksSend send;
    void *opaque;
    /* the state of the chip */
    uint16_t version;       /* the version of the firmware */
    uint8_t cable;          /* the cable that was selected */
    uint8_t status;         /* the status of the input: 0 none, 1 valid... */
    uint32_t seq;           /* the number of the answers */
};

/**
 * hdx_pixelworks_init: prepare a chip
 * @send: the callback that sends the answer to the host
 * @opaque: the cookie of the callback
 */
void hdx_pixelworks_init(HdxPixelworks *pw, HdxPixelworksSend send,
                         void *opaque);

/**
 * hdx_pixelworks_rx: a byte that arrives from the host
 *
 * The bytes are accumulated until a whole message is there; the chip then
 * answers it.
 */
void hdx_pixelworks_rx(HdxPixelworks *pw, uint8_t byte);

#endif /* HW_MISC_HDX_PIXELWORKS_H */
