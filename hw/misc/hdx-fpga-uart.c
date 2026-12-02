/*
 * RS-232 UARTs of the Polycom HDX control FPGA.
 *
 * The Polycom HDX has ten RS-232 ports implemented in its FPGAs: eight in
 * the control FPGA (PCI 0123:0001) and two in the Brio FPGA (PCI
 * 0123:0003).  The vendor's fpgaserial_mod.ko (firmware 3.0.2.1, kernel
 * 2.6.33) drives them through a sparse register file in BAR0 of each FPGA;
 * every port has its own table of register offsets and bit masks.
 *
 * This model reproduces that register file, including the camera that sits
 * behind the four camera ports, so that the tty driver and the JCCP+ layer
 * can be exercised end to end.
 *
 * The camera speaks JCCP+, the protocol of the Polycom Eagle Eye (the
 * MPTZ-9):
 *
 *	byte0 = 0x80 | (len - 1)
 *	[CMD][ITEM][DATA...]
 *
 * There is no checksum and no terminator, and the link is point to point.
 * The family of the camera that is behind the port is a property of the
 * device, so that the detection of the driver can be exercised with every
 * family that the firmware knows (and with no camera at all).
 *
 * Register map (offsets are byte offsets into BAR0; the words are 32 bit
 * little endian, as the vendor's read_fpga_reg()/write_fpga_reg() do):
 *
 *   0x0000  status of serial 0 (TX ready, RX available) plus its "enabled"
 *           bit and the three bits of its baud divisor
 *   0x0004  the same for serial 3
 *   0x001c  line control: one "two stop bits" bit and one "auxiliary" bit
 *           per port
 *   0x0020  baud divisors of the four camera ports (3 bits each)
 *   0x0070  line control: two 2-bit parity fields per port
 *   0x1000  data register of serial 0 (RX byte / TX byte)
 *   0x1004  data register of the main camera
 *   0x1008  data register of serial 2
 *   0x100c  data register of serial 3
 *   0x1010  data register of serial 1
 *   0x1014  data register of PTZ camera 1
 *   0x1018  data register of PTZ camera 2
 *   0x101c  data register of PTZ camera 3
 *   0x9000  status of PTZ cameras 1..3 and of serials 1 and 2, plus the
 *           baud divisors of serials 1 and 2
 *
 * The Brio FPGA has its own, much smaller window: 0x0018 holds the status
 * of both of its ports and 0x1000/0x1004 their data registers.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"
#include "trace.h"

#include "hw/misc/hdx-fpga-uart.h"
#include "hw/misc/hdx-pixelworks.h"

/* Which of the two FPGAs a port belongs to. */
#define HDX_FPGA_CTRL	0
#define HDX_FPGA_BRIO	1

#define HDX_FPGA_UART_VENDOR_ID	0x0123
#define HDX_FPGA_UART_DEVICE_ID	0x0004

/* Depth of the receive FIFO of a port. */
#define HDX_FPGA_UART_RX_FIFO_DEPTH	256

struct HDXFpgaUartState;

/*
 * One UART.  The register offsets and masks are a transcription of the
 * per-port tables of the vendor driver (re/out/fpgaserial_mod.c, the
 * "maincamera0_regvalues" ... "BrioSerial1_regvalues" tables in .data).
 */
typedef struct HDXFpgaUartPort {
    HDXFpgaUartState *uart;
    int index;                  /* port number, 0..9 */
    int fpga;                   /* HDX_FPGA_CTRL or HDX_FPGA_BRIO */

    uint32_t status_reg;        /* status register of the port */
    uint32_t tx_ready;          /* mask: all bits set => TX FIFO has room */
    uint32_t rx_avail;          /* mask: any bit set => a byte is waiting */
    uint32_t enable;            /* mask of the "port enabled" bit */
    uint32_t data_reg;          /* data register */
    uint32_t rx_more;           /* "more data waiting" bit in the data reg */
    uint32_t baud_reg;          /* register holding the baud divisor */
    uint32_t baud_shift;
    uint32_t baud_mask;

    /* receive FIFO */
    uint8_t rx_fifo[HDX_FPGA_UART_RX_FIFO_DEPTH];
    unsigned int rx_head;
    unsigned int rx_tail;

    /* the JCCP+ camera behind the port (the camera ports only) */
    int family;                 /* HDX_CAM_FAMILY_* */
    uint8_t type;               /* the JvcCameraType: 1 to 4 */
    char model[24];             /* the name of the model */
    char sys_fw[8];             /* the version of the system firmware */
    char cam_fw[8];             /* the version of the camera firmware */
    bool bad_length;            /* answer the GetType with a wrong length */

    uint8_t frame[64];          /* the frame that is being received */
    unsigned int frame_len;     /* the bytes that arrived */
    unsigned int frame_need;    /* the bytes that the frame needs */

    /* the state of the camera */
    uint16_t pan, tilt, zoom;
    uint8_t pan_speed, tilt_speed, zoom_speed;
    int8_t pan_dir, tilt_dir, zoom_dir; /* the moves PanStart..ZoomStop */
    int64_t motion_ns;          /* when the position was last advanced */
    uint16_t focus;
    uint8_t focus_mode;
    uint8_t iris, black, color, enhance, wb, gain, exposure, backlight;
    uint8_t video_mode, video_path, hdmi, test_signal, standby;
    uint8_t start_mode, auto_power_off, pixel_comp, shutter;

    /* the PixelWorks chip behind the port (the standard serial ports) */
    bool pixelworks;
    HdxPixelworks pw;
} HDXFpgaUartPort;

/* One register window (BAR0 of one of the two FPGAs). */
typedef struct HDXFpgaUartWin {
    HDXFpgaUartState *uart;
    int fpga;
    MemoryRegion mr;
    uint32_t regs[HDX_FPGA_UART_BAR_SIZE / 4];
} HDXFpgaUartWin;

struct HDXFpgaUartState {
    SysBusDevice parent_obj;

    HDXFpgaUartWin win[2];
    HDXFpgaUartPort port[HDX_FPGA_UART_NR_PORTS];
    qemu_irq irq;

    /* the camera that is behind the ports */
    char *camera_family;
    char *camera_model;
    char *camera_sys_fw;
    char *camera_cam_fw;
    bool camera_bad_length;
};

/* ------------------------------------------------------------------ */
/* Port tables (transcribed from the vendor driver's .data section)   */
/* ------------------------------------------------------------------ */

/* Where the registers of a port live in the register file of its FPGA. */
typedef struct HDXFpgaUartPortInfo {
    int fpga;
    uint32_t status_reg, tx_ready, rx_avail, enable;
    uint32_t data_reg;
    uint32_t baud_reg, baud_shift, baud_mask;
} HDXFpgaUartPortInfo;

static const HDXFpgaUartPortInfo
hdx_fpga_uart_port_info[HDX_FPGA_UART_NR_PORTS] = {
    /* 0: FPGA Main Camera Port */
    { HDX_FPGA_CTRL, 0x0000, 0x10, 0x20, 0x1000, 0x1004, 0x0020,  0, 0x07 },
    /* 1: FPGA PTZ Camera Port 1 */
    { HDX_FPGA_CTRL, 0x9000, 0x10, 0x20, 0x100000, 0x1014, 0x0020, 3, 0x38 },
    /* 2: FPGA PTZ Camera Port 2 */
    { HDX_FPGA_CTRL, 0x9000, 0x40, 0x80, 0x200000, 0x1018, 0x0020, 6, 0x1c0 },
    /* 3: FPGA PTZ Camera Port 3 */
    { HDX_FPGA_CTRL, 0x9000, 0x100, 0x200, 0x400000, 0x101c, 0x0020, 9, 0xe00 },
    /* 4: FPGA Standard Serial Port 0 */
    { HDX_FPGA_CTRL, 0x0000, 0x04, 0x08, 0x10000, 0x1000, 0x0000, 24, 0x07000000 },
    /* 5: FPGA Standard Serial Port 1 */
    { HDX_FPGA_CTRL, 0x9000, 0x04, 0x08, 0x10000, 0x1010, 0x9000, 24, 0x07000000 },
    /* 6: FPGA Standard Serial Port 2 */
    { HDX_FPGA_CTRL, 0x9000, 0x01, 0x02, 0x20000, 0x1008, 0x9000, 29, 0xe0000000 },
    /* 7: FPGA Standard Serial Port 3 */
    { HDX_FPGA_CTRL, 0x0004, 0x10, 0x20, 0x40, 0x100c, 0x0004, 7, 0x380 },
    /* 8: BRIO Serial Port 0 */
    { HDX_FPGA_BRIO, 0x0018, 0x01, 0x02, 0x10, 0x1000, 0x0018, 8, 0x700 },
    /* 9: BRIO Serial Port 1 */
    { HDX_FPGA_BRIO, 0x0018, 0x04, 0x08, 0x20, 0x1004, 0x0018, 12, 0x7000 },
};

/* ------------------------------------------------------------------ */
/* The JCCP+ camera model                                              */
/* ------------------------------------------------------------------ */

/*
 * The framing of the protocol: the first byte of a frame is 0x80 | (len -
 * 1) and the frame is [CMD][ITEM][DATA...] after it.
 */
#define HDX_JCCP_FRAME_HDR	0x80
#define HDX_JCCP_FRAME_MAX	64

/* The commands of the protocol. */
#define HDX_JCCP_GET_TYPE		0x0677	/* 82 06 77 */
#define HDX_JCCP_GET_CAPABILITIES	0x067f	/* 82 06 7f */
#define HDX_JCCP_GET_VIDEO_MODE		0x0113	/* 82 01 13 */
#define HDX_JCCP_GET_PTZ_POSITION	0x0150	/* 82 01 50 */
#define HDX_JCCP_GET_PAN_POSITION	0x0304	/* 82 03 04 */
#define HDX_JCCP_GET_TILT_POSITION	0x0305	/* 82 03 05 */
#define HDX_JCCP_GET_ZOOM_POSITION	0x0302	/* 82 03 02 */
#define HDX_JCCP_GET_FOCUS_POS		0x0303	/* 82 03 03 */
#define HDX_JCCP_GET_FOCUS_MODE		0x0209	/* 82 02 09 */
#define HDX_JCCP_GET_AUTO_IRIS		0x0133	/* 82 01 33 */
#define HDX_JCCP_GET_MASTER_BLACK	0x0132	/* 82 01 32 */
#define HDX_JCCP_GET_COLOR		0x033e	/* 82 03 3e */
#define HDX_JCCP_GET_ENHANCE		0x033d	/* 82 03 3d */
#define HDX_JCCP_GET_WB_MODE		0x0212	/* 82 02 12 */
#define HDX_JCCP_GET_GAIN		0x0131	/* 82 01 31 */
#define HDX_JCCP_GET_EXPOSURE		0x0211	/* 82 02 11 */
#define HDX_JCCP_GET_BACKLIGHT		0x0215	/* 82 02 15 */
#define HDX_JCCP_GET_VIDEO_PATH		0x0111	/* 82 01 11 */
#define HDX_JCCP_GET_HDMI		0x0112	/* 82 01 12 */
#define HDX_JCCP_GET_TEST_SIGNAL	0x0110	/* 82 01 10 */
#define HDX_JCCP_GET_STANDBY		0x0100	/* 82 01 00 */
#define HDX_JCCP_GET_START_MODE		0x0102	/* 82 01 02 */
#define HDX_JCCP_GET_AUTO_POWER_OFF	0x0101	/* 82 01 01 */
#define HDX_JCCP_GET_PIXEL_COMP		0x0130	/* 82 01 30 */
#define HDX_JCCP_GET_SHUTTER_SPEED	0x0214	/* 82 02 14 */

/* The families of camera that the model can play. */
#define HDX_CAM_FAMILY_NONE	0	/* nobody is behind the port */
#define HDX_CAM_FAMILY_JVC	1	/* JCCP+: the MPTZ-6, MPTZ-8, MPTZ-9 */
#define HDX_CAM_FAMILY_PLCM	2	/* the PLCM JCCP+ (the Bird Eye) */
#define HDX_CAM_FAMILY_RABBITEYE 3	/* the RabbitEye cameras */
#define HDX_CAM_FAMILY_SONY	4	/* the VISCA cameras of Sony */

/* The types of the JCCP+ cameras, the JvcCameraType of the firmware. */
#define HDX_JCCP_TYPE_MPTZ6	1
#define HDX_JCCP_TYPE_MPTZ6_SD	2
#define HDX_JCCP_TYPE_MPTZ8	3
#define HDX_JCCP_TYPE_MPTZ9	4

/* The length of the descriptor of the GetType. */
#define HDX_JCCP_DESC_LEN	26

static unsigned int hdx_fpga_uart_rx_count(HDXFpgaUartPort *port)
{
    return (port->rx_head - port->rx_tail) & (HDX_FPGA_UART_RX_FIFO_DEPTH - 1);
}

static void hdx_fpga_uart_update_irq(HDXFpgaUartPort *port)
{
    qemu_set_irq(port->uart->irq, hdx_fpga_uart_rx_count(port) > 0);
}

static void hdx_fpga_uart_rx_push(HDXFpgaUartPort *port, uint8_t byte)
{
    unsigned int next = (port->rx_head + 1) & (HDX_FPGA_UART_RX_FIFO_DEPTH - 1);

    if (next == port->rx_tail) {
        return;                     /* FIFO full: drop the byte */
    }
    port->rx_fifo[port->rx_head] = byte;
    port->rx_head = next;
    hdx_fpga_uart_update_irq(port);
}

static void hdx_fpga_uart_rx_write(HDXFpgaUartPort *port,
                                    const uint8_t *buf, unsigned int len)
{
    for (unsigned int i = 0; i < len; i++) {
        hdx_fpga_uart_rx_push(port, buf[i]);
        trace_hdx_fpga_uart_rx(port->index, buf[i]);
    }
}

/*
 * The answer of a command: a frame of the protocol with the length byte, a
 * status byte, the command and the value.
 */
static void hdx_jccp_answer_value(HDXFpgaUartPort *port, uint16_t cmd,
                                  uint8_t value)
{
    uint8_t reply[5];

    reply[0] = HDX_JCCP_FRAME_HDR | 4;
    reply[1] = 0x00;
    reply[2] = cmd >> 8;
    reply[3] = cmd & 0xff;
    reply[4] = value;

    trace_hdx_fpga_uart_jccp_rx(port->index, cmd >> 8, cmd & 0xff, 5);
    hdx_fpga_uart_rx_write(port, reply, sizeof(reply));
}

/*
 * The answer of a command that carries a position of 16 bits.
 */
static void hdx_jccp_answer_pos(HDXFpgaUartPort *port, uint16_t cmd,
                                uint16_t value)
{
    uint8_t reply[6];

    reply[0] = HDX_JCCP_FRAME_HDR | 5;
    reply[1] = 0x00;
    reply[2] = cmd >> 8;
    reply[3] = cmd & 0xff;
    reply[4] = value >> 8;
    reply[5] = value & 0xff;

    trace_hdx_fpga_uart_jccp_rx(port->index, cmd >> 8, cmd & 0xff, 6);
    hdx_fpga_uart_rx_write(port, reply, sizeof(reply));
}

/*
 * The answer of a command that carries the three positions of the camera.
 */
static void hdx_jccp_answer_ptz(HDXFpgaUartPort *port)
{
    uint8_t reply[10];

    reply[0] = HDX_JCCP_FRAME_HDR | 9;
    reply[1] = 0x00;
    reply[2] = HDX_JCCP_GET_PTZ_POSITION >> 8;
    reply[3] = HDX_JCCP_GET_PTZ_POSITION & 0xff;
    reply[4] = port->pan >> 8;
    reply[5] = port->pan & 0xff;
    reply[6] = port->tilt >> 8;
    reply[7] = port->tilt & 0xff;
    reply[8] = port->zoom >> 8;
    reply[9] = port->zoom & 0xff;

    trace_hdx_fpga_uart_jccp_rx(port->index, 0x01, 0x50, sizeof(reply));
    hdx_fpga_uart_rx_write(port, reply, sizeof(reply));
}

/*
 * The descriptor of the JCCP+ cameras: the answer of the GetType.  It is
 * the 26 bytes that the firmware reads when it looks for a camera:
 *
 *	offset 0      0x77 (the header of the descriptor)
 *	offset 1      0x04
 *	offset 2..4   "010"
 *	offset 5      the JvcCameraType: 1 to 4
 *	offset 6..9   the version of the system firmware
 *	offset 10..13 the version of the camera firmware
 *	offset 14..25 the bitmap of the capabilities
 */
static void hdx_jccp_answer_type(HDXFpgaUartPort *port)
{
    uint8_t desc[HDX_JCCP_DESC_LEN];
    unsigned int len = HDX_JCCP_DESC_LEN;

    memset(desc, 0, sizeof(desc));
    desc[0] = 0x77;
    desc[1] = 0x04;
    desc[2] = '0';
    desc[3] = '1';
    desc[4] = '0';
    desc[5] = port->type;
    if (port->family == HDX_CAM_FAMILY_PLCM) {
        /* The marker of the vendor that the firmware uses to tell the
         * cameras of Polycom (the PLCM ones) from the JVC ones.
         */
        desc[4] = 0x10;
    }
    memcpy(&desc[6], port->sys_fw, 4);
    memcpy(&desc[10], port->cam_fw, 4);
    /* The bitmap of the capabilities, in ASCII, as in the template of the
     * firmware.
     */
    memcpy(&desc[14], "0100010101", 10);

    /*
     * A camera that answers with a length that is neither 26 nor 22 makes
     * the driver fall back to the template of the firmware.
     */
    if (port->bad_length) {
        len = 12;
    }

    trace_hdx_fpga_uart_jccp_rx(port->index, 0x06, 0x77, len);
    hdx_fpga_uart_rx_write(port, desc, len);
}

/*
 * The answer of the RabbitEye cameras to the probe of the capabilities: a
 * frame whose second byte is the number of cameras and whose third one is
 * the model (0 is the Director, 1 the Director II and 2 the Director III).
 */
static void hdx_jccp_answer_capabilities(HDXFpgaUartPort *port)
{
    uint8_t reply[24];

    memset(reply, 0, sizeof(reply));
    reply[0] = 0x00;
    reply[1] = 0x00;
    reply[2] = sizeof(reply) - 2;  /* the length of the answer minus two */
    reply[5] = 0x01;               /* one camera */
    reply[6] = 0x02;               /* the Director III */
    for (unsigned int i = 7; i < sizeof(reply); i++) {
        reply[i] = 0xa5;
    }

    trace_hdx_fpga_uart_jccp_rx(port->index, 0x06, 0x7f, sizeof(reply));
    hdx_fpga_uart_rx_write(port, reply, sizeof(reply));
}

/*
 * The answer of the VISCA cameras of Sony to the probe of the type: ten
 * bytes with the vendor and the model of the camera.
 */
static void hdx_jccp_answer_sony(HDXFpgaUartPort *port)
{
    uint8_t reply[10];

    memset(reply, 0, sizeof(reply));
    reply[0] = 0x90;               /* the completion of VISCA */
    reply[1] = 0x01;
    reply[2] = 0x00;
    reply[3] = 0x01;               /* the vendor: Sony */
    reply[4] = 0x05;
    reply[5] = 0x06;               /* the model: the Eagle Eye 1080 */
    reply[6] = 0x00;
    reply[7] = 0x00;
    reply[8] = 0x00;
    reply[9] = 0x00;

    trace_hdx_fpga_uart_jccp_rx(port->index, 0x81, 0x09, sizeof(reply));
    hdx_fpga_uart_rx_write(port, reply, sizeof(reply));
}

/*
 * The position of the camera in the frame of the GoToPTZPosition: the
 * bits 7 of the two halves of each coordinate travel in the byte of the
 * flags, and the sentinel 0x7f7f means that the coordinate does not move.
 */
/*
 * The continuous moves (PanStart, TiltStart, ZoomStart until their Stop):
 * the position advances with the virtual clock, HDX_JCCP_MOVE_RATE units
 * per second per unit of speed, and stops at the ends of the travel.  The
 * positions are 15 bits with the sign in bit 14 (pan and tilt) and 0..16383
 * for the zoom.  It is advanced before every command, so a GetPTZPosition
 * sees where the camera is.
 */
#define HDX_JCCP_MOVE_RATE      400

static uint16_t hdx_jccp_advance(uint16_t raw, int dir, int speed, double dt,
                                 bool is_signed)
{
    int v = raw & 0x7fff;

    if (is_signed && (v & 0x4000)) {
        v -= 0x8000;
    }
    v += (int)(dir * MAX(speed, 1) * HDX_JCCP_MOVE_RATE * dt);
    v = is_signed ? MAX(-16384, MIN(16383, v)) : MAX(0, MIN(16383, v));
    return (uint16_t)v & 0x7fff;
}

static void hdx_jccp_motion(HDXFpgaUartPort *port)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    double dt = (now - port->motion_ns) / 1e9;

    port->motion_ns = now;
    if (port->pan_dir) {
        port->pan = hdx_jccp_advance(port->pan, port->pan_dir, port->pan_speed, dt, true);
    }
    if (port->tilt_dir) {
        port->tilt = hdx_jccp_advance(port->tilt, port->tilt_dir, port->tilt_speed, dt, true);
    }
    if (port->zoom_dir) {
        port->zoom = hdx_jccp_advance(port->zoom, port->zoom_dir, port->zoom_speed, dt, false);
    }
}

static uint16_t hdx_jccp_goto_coord(const uint8_t *f, unsigned int i,
                                    uint8_t flags, unsigned int flagbit)
{
    uint8_t hi = f[4 + i * 2] & 0x7f;
    uint8_t lo = f[5 + i * 2] & 0x7f;
    uint16_t val = ((uint16_t)hi << 8) | lo;

    if (flags & (1 << flagbit)) {
        val |= 0x8000;
    }
    if (flags & (1 << (flagbit + 1))) {
        val |= 0x0080;
    }

    return val;
}

/*
 * Answer a complete frame of the protocol.
 */
static void hdx_jccp_answer(HDXFpgaUartPort *port)
{
    const uint8_t *f = port->frame;
    uint16_t cmd = (f[1] << 8) | f[2];
    unsigned int len = port->frame_len;

    hdx_jccp_motion(port);
    switch (cmd) {
    case HDX_JCCP_GET_TYPE:
        if (port->family == HDX_CAM_FAMILY_JVC ||
            port->family == HDX_CAM_FAMILY_PLCM) {
            hdx_jccp_answer_type(port);
        }
        return;
    case HDX_JCCP_GET_CAPABILITIES:
        if (port->family == HDX_CAM_FAMILY_RABBITEYE) {
            hdx_jccp_answer_capabilities(port);
        }
        return;
    case HDX_JCCP_GET_PTZ_POSITION:
        hdx_jccp_answer_ptz(port);
        return;
    case HDX_JCCP_GET_PAN_POSITION:
        hdx_jccp_answer_pos(port, cmd, port->pan);
        return;
    case HDX_JCCP_GET_TILT_POSITION:
        hdx_jccp_answer_pos(port, cmd, port->tilt);
        return;
    case HDX_JCCP_GET_ZOOM_POSITION:
        hdx_jccp_answer_pos(port, cmd, port->zoom);
        return;
    case HDX_JCCP_GET_FOCUS_POS:
        hdx_jccp_answer_pos(port, cmd, port->focus);
        return;
    case HDX_JCCP_GET_FOCUS_MODE:
        hdx_jccp_answer_value(port, cmd, port->focus_mode);
        return;
    case HDX_JCCP_GET_AUTO_IRIS:
        hdx_jccp_answer_value(port, cmd, port->iris);
        return;
    case HDX_JCCP_GET_MASTER_BLACK:
        hdx_jccp_answer_value(port, cmd, port->black);
        return;
    case HDX_JCCP_GET_COLOR:
        hdx_jccp_answer_value(port, cmd, port->color);
        return;
    case HDX_JCCP_GET_ENHANCE:
        hdx_jccp_answer_value(port, cmd, port->enhance);
        return;
    case HDX_JCCP_GET_WB_MODE:
        hdx_jccp_answer_value(port, cmd, port->wb);
        return;
    case HDX_JCCP_GET_GAIN:
        hdx_jccp_answer_value(port, cmd, port->gain);
        return;
    case HDX_JCCP_GET_EXPOSURE:
        hdx_jccp_answer_value(port, cmd, port->exposure);
        return;
    case HDX_JCCP_GET_BACKLIGHT:
        hdx_jccp_answer_value(port, cmd, port->backlight);
        return;
    case HDX_JCCP_GET_VIDEO_MODE:
        hdx_jccp_answer_value(port, cmd, port->video_mode);
        return;
    case HDX_JCCP_GET_VIDEO_PATH:
        hdx_jccp_answer_value(port, cmd, port->video_path);
        return;
    case HDX_JCCP_GET_HDMI:
        hdx_jccp_answer_value(port, cmd, port->hdmi);
        return;
    case HDX_JCCP_GET_TEST_SIGNAL:
        hdx_jccp_answer_value(port, cmd, port->test_signal);
        return;
    case HDX_JCCP_GET_STANDBY:
        hdx_jccp_answer_value(port, cmd, port->standby);
        return;
    case HDX_JCCP_GET_START_MODE:
        hdx_jccp_answer_value(port, cmd, port->start_mode);
        return;
    case HDX_JCCP_GET_AUTO_POWER_OFF:
        hdx_jccp_answer_value(port, cmd, port->auto_power_off);
        return;
    case HDX_JCCP_GET_PIXEL_COMP:
        hdx_jccp_answer_value(port, cmd, port->pixel_comp);
        return;
    case HDX_JCCP_GET_SHUTTER_SPEED:
        hdx_jccp_answer_value(port, cmd, port->shutter);
        return;
    default:
        break;
    }

    /* The commands that carry a value. */
    switch (cmd) {
    case 0x4500:                  /* PanStart (right) */
    case 0x4501:                  /* PanStart (left) */
        if (len > 3) {
            port->pan_speed = f[3];
        }
        port->pan_dir = cmd == 0x4500 ? 1 : -1;
        break;
    case 0x4503:                  /* TiltStart (up) */
    case 0x4504:                  /* TiltStart (down) */
        if (len > 3) {
            port->tilt_speed = f[3];
        }
        port->tilt_dir = cmd == 0x4503 ? 1 : -1;
        break;
    case 0x450c:                  /* ZoomStart (tele) */
    case 0x450d:                  /* ZoomStart (wide) */
        if (len > 3) {
            port->zoom_speed = f[3];
        }
        port->zoom_dir = cmd == 0x450c ? 1 : -1;
        break;
    case 0x4502:                  /* PanStop */
        port->pan_dir = 0;
        break;
    case 0x4505:                  /* TiltStop */
        port->tilt_dir = 0;
        break;
    case 0x450e:                  /* ZoomStop */
        port->zoom_dir = 0;
        break;
    case 0x4150: {                /* GoToPTZPosition */
        uint8_t flags = f[3];

        if (!(flags & 0x03)) {
            port->pan = hdx_jccp_goto_coord(f, 0, flags, 0);
        }
        if (!(flags & 0x0c)) {
            port->tilt = hdx_jccp_goto_coord(f, 1, flags, 2);
        }
        if (!(flags & 0x30)) {
            port->zoom = hdx_jccp_goto_coord(f, 2, flags, 4);
        }
        break;
    }
    case 0x4302:                  /* ZoomToPosition */
        if (len > 3) {
            port->zoom = (len > 4) ?
                         (((f[3] & 0x7f) << 7) | (f[4] & 0x7f)) : f[3];
        }
        break;
    case 0x4304:                  /* PanToPosition */
        if (len > 3) {
            port->pan = (len > 4) ?
                        (((f[3] & 0x7f) << 7) | (f[4] & 0x7f)) : f[3];
        }
        break;
    case 0x4305:                  /* TiltToPosition */
        if (len > 3) {
            port->tilt = (len > 4) ?
                         (((f[3] & 0x7f) << 7) | (f[4] & 0x7f)) : f[3];
        }
        break;
    case 0x4303:                  /* SetFocusPos */
        if (len > 3) {
            port->focus = (len > 4) ?
                          (((f[3] & 0x7f) << 7) | (f[4] & 0x7f)) : f[3];
        }
        break;
    case 0x4209:                  /* SetFocusMode */
        if (len > 3) {
            port->focus_mode = f[3];
        }
        break;
    case 0x4133:                  /* SetAutoIrisLevel */
        if (len > 3) {
            port->iris = f[len - 1];
        }
        break;
    case 0x4132:                  /* SetMasterBlackLevel */
        if (len > 3) {
            port->black = f[3];
        }
        break;
    case 0x433e:                  /* SetColorLevel */
        if (len > 3) {
            port->color = f[3];
        }
        break;
    case 0x433d:                  /* SetEnhanceLevel */
        if (len > 3) {
            port->enhance = f[3];
        }
        break;
    case 0x4212:                  /* SetWhiteBalanceMode */
        if (len > 3) {
            port->wb = f[3];
        }
        break;
    case 0x4131:                  /* SetGainMode */
        if (len > 3) {
            port->gain = f[3];
        }
        break;
    case 0x4211:                  /* SetExposure */
        if (len > 3) {
            port->exposure = f[3];
        }
        break;
    case 0x4215:                  /* SetBacklight */
        if (len > 3) {
            port->backlight = f[3];
        }
        break;
    case 0x4113:                  /* SetVideoOutputMode */
        if (len > 3) {
            port->video_mode = f[3];
        }
        break;
    case 0x4111:                  /* SetVideoOutputPath */
        if (len > 3) {
            port->video_path = f[3];
        }
        break;
    case 0x4112:                  /* SetHdmiOutput */
        if (len > 3) {
            port->hdmi = f[3];
        }
        break;
    case 0x4110:                  /* SetTestSignal */
        if (len > 3) {
            port->test_signal = f[3];
        }
        break;
    case 0x4100:                  /* SetStandBy */
        if (len > 3) {
            port->standby = f[3];
        }
        break;
    case 0x4102:                  /* SetStartModeSelect */
        if (len > 3) {
            port->start_mode = f[3];
        }
        break;
    case 0x4101:                  /* SetAutoPowerOff */
        if (len > 3) {
            port->auto_power_off = f[3];
        }
        break;
    case 0x4130:                  /* SetPixelCompDetect */
        if (len > 3) {
            port->pixel_comp = f[3];
        }
        break;
    case 0x4214:                  /* SetManualShutterSpeed */
        if (len > 3) {
            port->shutter = f[3];
        }
        break;
    case 0x4517:                  /* OnePushWhiteBalance */
        break;
    case 0x4532:                  /* InterfaceClear */
        port->pan_dir = port->tilt_dir = port->zoom_dir = 0;
        port->pan = 0x7fff;
        port->tilt = 0x7fff;
        port->zoom = 0;
        break;
    default:
        trace_hdx_fpga_uart_jccp_unknown(port->index, cmd >> 8, cmd & 0xff);
        return;
    }

    /* The camera says that it is done. */
    {
        uint8_t reply[4];

        reply[0] = HDX_JCCP_FRAME_HDR | 3;
        reply[1] = 0x00;
        reply[2] = cmd >> 8;
        reply[3] = cmd & 0xff;

        trace_hdx_fpga_uart_jccp_rx(port->index, cmd >> 8, cmd & 0xff,
                                    sizeof(reply));
        hdx_fpga_uart_rx_write(port, reply, sizeof(reply));
    }
}

/*
 * The answer of the PixelWorks chip goes to the receive FIFO of the port.
 */
static void hdx_fpga_uart_pw_send(void *opaque, const uint8_t *buf, int len)
{
    HDXFpgaUartPort *port = opaque;

    hdx_fpga_uart_rx_write(port, buf, len);
}

/*
 * A byte has been transmitted by the guest: feed it to the parser of the
 * camera and answer when the frame is complete.
 */
static void hdx_fpga_uart_jccp_rx(HDXFpgaUartPort *port, uint8_t byte)
{
    if (port->index > 3) {
        return;                   /* not a camera port */
    }
    if (port->family == HDX_CAM_FAMILY_NONE) {
        return;                   /* nobody is behind the port */
    }

    if (port->family == HDX_CAM_FAMILY_SONY) {
        /* The VISCA cameras do not use the framing of JCCP+. */
        if (port->frame_len == 0 && byte != 0x81) {
            return;
        }
        if (port->frame_len >= sizeof(port->frame)) {
            port->frame_len = 0;
            return;
        }
        port->frame[port->frame_len++] = byte;
        if (port->frame_len == 5) {
            hdx_jccp_answer_sony(port);
            port->frame_len = 0;
        }
        return;
    }

    if (port->frame_len == 0) {
        if (!(byte & 0x80)) {
            return;               /* not the start of a frame */
        }
        port->frame_need = (byte & 0x7f) + 1;
    }

    if (port->frame_len >= sizeof(port->frame)) {
        port->frame_len = 0;
        return;
    }
    port->frame[port->frame_len++] = byte;

    if (port->frame_len >= port->frame_need) {
        trace_hdx_fpga_uart_jccp_tx(port->index, port->frame[1],
                                    port->frame[2], port->frame_len);
        hdx_jccp_answer(port);
        port->frame_len = 0;
    }
}

/* ------------------------------------------------------------------ */
/* Register access                                                      */
/* ------------------------------------------------------------------ */

static HDXFpgaUartPort *hdx_fpga_uart_port_by_data(HDXFpgaUartWin *win,
                                                   uint32_t off)
{
    HDXFpgaUartState *s = win->uart;
    int i;

    for (i = 0; i < HDX_FPGA_UART_NR_PORTS; i++) {
        HDXFpgaUartPort *port = &s->port[i];

        if (port->fpga == win->fpga && port->data_reg == off) {
            return port;
        }
    }
    return NULL;
}

/*
 * The status register of a port holds the software bits (the "enabled" bit)
 * and the hardware bits (TX ready, RX available), which the FPGA updates by
 * itself.  Reading it merges both.
 */
static uint32_t hdx_fpga_uart_status_read(HDXFpgaUartWin *win, uint32_t off)
{
    HDXFpgaUartState *s = win->uart;
    uint32_t v = win->regs[off / 4];
    int i;

    for (i = 0; i < HDX_FPGA_UART_NR_PORTS; i++) {
        HDXFpgaUartPort *port = &s->port[i];

        if (port->fpga != win->fpga || port->status_reg != off) {
            continue;
        }
        v &= ~(port->tx_ready | port->rx_avail);
        v |= port->tx_ready;              /* the TX FIFO always has room */
        if (hdx_fpga_uart_rx_count(port)) {
            v |= port->rx_avail;
        }
    }
    return v;
}

/*
 * Reading the data register pops a received byte.  Bit 8 of the register
 * tells the driver whether more bytes are waiting, which is how the
 * vendor's driver drains the FIFO.
 */
static uint32_t hdx_fpga_uart_data_read(HDXFpgaUartPort *port)
{
    uint32_t v = 0;

    trace_hdx_fpga_uart_dataread(port->index);

    if (hdx_fpga_uart_rx_count(port)) {
        v = port->rx_fifo[port->rx_tail];
        port->rx_tail = (port->rx_tail + 1) &
                        (HDX_FPGA_UART_RX_FIFO_DEPTH - 1);
        trace_hdx_fpga_uart_rx(port->index, v);
        hdx_fpga_uart_update_irq(port);
    }
    if (hdx_fpga_uart_rx_count(port)) {
        v |= port->rx_more;
    }
    return v;
}

static uint64_t hdx_fpga_uart_win_read(void *opaque, hwaddr addr, unsigned size)
{
    HDXFpgaUartWin *win = opaque;
    HDXFpgaUartState *s = win->uart;
    uint32_t off = addr & ~(hwaddr)3;
    HDXFpgaUartPort *port;
    int i;

    for (i = 0; i < HDX_FPGA_UART_NR_PORTS; i++) {
        HDXFpgaUartPort *p = &s->port[i];

        if (p->fpga == win->fpga && p->status_reg == off) {
            return hdx_fpga_uart_status_read(win, off);
        }
    }

    port = hdx_fpga_uart_port_by_data(win, off);
    if (port) {
        return hdx_fpga_uart_data_read(port);
    }

    return win->regs[off / 4];
}

static void hdx_fpga_uart_win_write(void *opaque, hwaddr addr, uint64_t val,
                                    unsigned size)
{
    HDXFpgaUartWin *win = opaque;
    uint32_t off = addr & ~(hwaddr)3;
    HDXFpgaUartPort *port = hdx_fpga_uart_port_by_data(win, off);

    if (port) {
        uint8_t byte = val & 0xff;

        trace_hdx_fpga_uart_tx(port->index, byte);
        hdx_fpga_uart_jccp_rx(port, byte);
        if (port->pixelworks) {
            hdx_pixelworks_rx(&port->pw, byte);
        }
        return;
    }

    win->regs[off / 4] = val;
}

static const MemoryRegionOps hdx_fpga_uart_ops = {
    .read = hdx_fpga_uart_win_read,
    .write = hdx_fpga_uart_win_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/* ------------------------------------------------------------------ */
/* PCI plumbing                                                         */
/* ------------------------------------------------------------------ */

/* ------------------------------------------------------------------ */
/* Reset                                                                */
/* ------------------------------------------------------------------ */

/*
 * A machine reset empties the receive FIFOs and puts the cameras back in
 * the middle of their travel.  Without this the bytes that a camera sent
 * just before the reset would still be waiting, and the interrupt of the
 * block would stay asserted, which the guest cannot clear before it opens
 * the port.
 */
static void hdx_fpga_uart_reset(DeviceState *dev)
{
    HDXFpgaUartState *s = HDX_FPGA_UART(dev);
    int i;

    for (i = 0; i < HDX_FPGA_UART_NR_PORTS; i++) {
        HDXFpgaUartPort *port = &s->port[i];

        port->rx_head = 0;
        port->rx_tail = 0;
        port->frame_len = 0;
        port->frame_need = 0;

        /* a camera starts at the middle of its travel */
        port->pan = 0x7fff;
        port->tilt = 0x7fff;
        port->zoom = 0;
        port->pan_speed = 0;
        port->tilt_speed = 0;
        port->zoom_speed = 0;
        port->pan_dir = port->tilt_dir = port->zoom_dir = 0;
    }

    memset(s->win[HDX_FPGA_CTRL].regs, 0, sizeof(s->win[HDX_FPGA_CTRL].regs));
    memset(s->win[HDX_FPGA_BRIO].regs, 0, sizeof(s->win[HDX_FPGA_BRIO].regs));

    qemu_set_irq(s->irq, 0);
}

/*
 * The family of the camera that is behind the ports.
 */
static int hdx_fpga_uart_camera_family(HDXFpgaUartState *s)
{
    const char *family = s->camera_family ? s->camera_family : "none";

    if (!strcmp(family, "none")) {
        return HDX_CAM_FAMILY_NONE;
    }
    if (!strcmp(family, "jvc") || !strcmp(family, "mptz9")) {
        return HDX_CAM_FAMILY_JVC;
    }
    if (!strcmp(family, "plcm") || !strcmp(family, "bird_eye")) {
        return HDX_CAM_FAMILY_PLCM;
    }
    if (!strcmp(family, "rabbiteye")) {
        return HDX_CAM_FAMILY_RABBITEYE;
    }
    if (!strcmp(family, "sony") || !strcmp(family, "visca")) {
        return HDX_CAM_FAMILY_SONY;
    }

    error_report("hdx-fpga-uart: unknown camera family '%s'", family);

    return HDX_CAM_FAMILY_NONE;
}

/*
 * The type of a JCCP+ camera, the JvcCameraType of the firmware, which is
 * the index of the table of the names of the models.
 */
static uint8_t hdx_fpga_uart_camera_type(HDXFpgaUartState *s)
{
    const char *model = s->camera_model ? s->camera_model : "MPTZ-9";

    if (!strcmp(model, "MPTZ-6")) {
        return HDX_JCCP_TYPE_MPTZ6;
    }
    if (!strcmp(model, "MPTZ6-SD")) {
        return HDX_JCCP_TYPE_MPTZ6_SD;
    }
    if (!strcmp(model, "MPTZ-8")) {
        return HDX_JCCP_TYPE_MPTZ8;
    }

    return HDX_JCCP_TYPE_MPTZ9;
}

static void hdx_fpga_uart_realize(DeviceState *dev, Error **errp)
{
    HDXFpgaUartState *s = HDX_FPGA_UART(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    int family = hdx_fpga_uart_camera_family(s);
    uint8_t type = hdx_fpga_uart_camera_type(s);
    int i;

    for (i = 0; i < HDX_FPGA_UART_NR_PORTS; i++) {
        HDXFpgaUartPort *port = &s->port[i];
        const HDXFpgaUartPortInfo *info = &hdx_fpga_uart_port_info[i];

        port->uart = s;
        port->index = i;
        port->fpga = info->fpga;
        port->status_reg = info->status_reg;
        port->tx_ready = info->tx_ready;
        port->rx_avail = info->rx_avail;
        port->enable = info->enable;
        port->data_reg = info->data_reg;
        port->baud_reg = info->baud_reg;
        port->baud_shift = info->baud_shift;
        port->baud_mask = info->baud_mask;
        port->rx_more = 0x100;

        /* a camera starts at the middle of its travel */
        port->pan = 0x7fff;
        port->tilt = 0x7fff;
        port->zoom = 0;

        /*
         * The PixelWorks chips: the firmware links /dev/PWPort0..2 to
         * /dev/ttyFPGAS5..7 (firmware/.../polycom/bin/pdrvs_mknod.sh:82-84),
         * so the three chips of the digital input are behind the standard
         * serial ports 5, 6 and 7.
         */
        if (i >= 5 && i <= 7) {
            port->pixelworks = true;
            hdx_pixelworks_init(&port->pw, hdx_fpga_uart_pw_send, port);
        }

        if (i > 3) {
            continue;           /* not a camera port */
        }

        port->family = family;
        port->type = type;
        port->bad_length = s->camera_bad_length;
        g_strlcpy(port->model, s->camera_model ?
                  s->camera_model : "MPTZ-9", sizeof(port->model));
        g_strlcpy(port->sys_fw, s->camera_sys_fw ?
                  s->camera_sys_fw : "A313", sizeof(port->sys_fw));
        g_strlcpy(port->cam_fw, s->camera_cam_fw ?
                  s->camera_cam_fw : "C023", sizeof(port->cam_fw));
    }

    for (i = 0; i < 2; i++) {
        HDXFpgaUartWin *win = &s->win[i];
        char *name = g_strdup_printf("hdx-fpga-uart.%s",
                                     i == HDX_FPGA_CTRL ? "ctrl" : "brio");

        win->uart = s;
        win->fpga = i;
        memory_region_init_io(&win->mr, OBJECT(s), &hdx_fpga_uart_ops, win,
                              name, HDX_FPGA_UART_BAR_SIZE);
        g_free(name);
        sysbus_init_mmio(sbd, &win->mr);
    }

    sysbus_init_irq(sbd, &s->irq);
}

static char *hdx_fpga_uart_get_camera_family(Object *obj, Error **errp)
{
    HDXFpgaUartState *s = HDX_FPGA_UART(obj);

    return g_strdup(s->camera_family ? s->camera_family : "none");
}

static void hdx_fpga_uart_set_camera_family(Object *obj, const char *value,
                                             Error **errp)
{
    HDXFpgaUartState *s = HDX_FPGA_UART(obj);

    g_free(s->camera_family);
    s->camera_family = g_strdup(value);
}

static char *hdx_fpga_uart_get_camera_model(Object *obj, Error **errp)
{
    HDXFpgaUartState *s = HDX_FPGA_UART(obj);

    return g_strdup(s->camera_model ? s->camera_model : "MPTZ-9");
}

static void hdx_fpga_uart_set_camera_model(Object *obj, const char *value,
                                            Error **errp)
{
    HDXFpgaUartState *s = HDX_FPGA_UART(obj);

    g_free(s->camera_model);
    s->camera_model = g_strdup(value);
}

static char *hdx_fpga_uart_get_camera_sys_fw(Object *obj, Error **errp)
{
    HDXFpgaUartState *s = HDX_FPGA_UART(obj);

    return g_strdup(s->camera_sys_fw ? s->camera_sys_fw : "A313");
}

static void hdx_fpga_uart_set_camera_sys_fw(Object *obj, const char *value,
                                             Error **errp)
{
    HDXFpgaUartState *s = HDX_FPGA_UART(obj);

    g_free(s->camera_sys_fw);
    s->camera_sys_fw = g_strdup(value);
}

static char *hdx_fpga_uart_get_camera_cam_fw(Object *obj, Error **errp)
{
    HDXFpgaUartState *s = HDX_FPGA_UART(obj);

    return g_strdup(s->camera_cam_fw ? s->camera_cam_fw : "C023");
}

static void hdx_fpga_uart_set_camera_cam_fw(Object *obj, const char *value,
                                             Error **errp)
{
    HDXFpgaUartState *s = HDX_FPGA_UART(obj);

    g_free(s->camera_cam_fw);
    s->camera_cam_fw = g_strdup(value);
}

static bool hdx_fpga_uart_get_camera_bad_length(Object *obj, Error **errp)
{
    HDXFpgaUartState *s = HDX_FPGA_UART(obj);

    return s->camera_bad_length;
}

static void hdx_fpga_uart_set_camera_bad_length(Object *obj, bool value,
                                                 Error **errp)
{
    HDXFpgaUartState *s = HDX_FPGA_UART(obj);

    s->camera_bad_length = value;
}

static void hdx_fpga_uart_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "RS-232 UARTs of the Polycom HDX FPGAs";
    dc->realize = hdx_fpga_uart_realize;
    device_class_set_legacy_reset(dc, hdx_fpga_uart_reset);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);

    object_class_property_add_str(klass, "camera-family",
                                  hdx_fpga_uart_get_camera_family,
                                  hdx_fpga_uart_set_camera_family);
    object_class_property_set_description(klass, "camera-family",
        "The family of the camera that is behind the camera ports: "
        "'none' (nobody), 'jvc' (the MPTZ-6, MPTZ-8 and MPTZ-9, which "
        "speak JCCP+), 'plcm' (the PLCM JCCP+), 'rabbiteye' or 'sony' "
        "(the VISCA cameras)");

    object_class_property_add_str(klass, "camera-model",
                                  hdx_fpga_uart_get_camera_model,
                                  hdx_fpga_uart_set_camera_model);
    object_class_property_set_description(klass, "camera-model",
        "The model of the camera: 'MPTZ-6', 'MPTZ6-SD', 'MPTZ-8' or "
        "'MPTZ-9' (the default)");

    object_class_property_add_str(klass, "camera-sys-fw",
                                  hdx_fpga_uart_get_camera_sys_fw,
                                  hdx_fpga_uart_set_camera_sys_fw);
    object_class_property_set_description(klass, "camera-sys-fw",
        "The version of the system firmware of the camera");

    object_class_property_add_str(klass, "camera-cam-fw",
                                  hdx_fpga_uart_get_camera_cam_fw,
                                  hdx_fpga_uart_set_camera_cam_fw);
    object_class_property_set_description(klass, "camera-cam-fw",
        "The version of the camera firmware of the camera");

    object_class_property_add_bool(klass, "camera-bad-length",
                                   hdx_fpga_uart_get_camera_bad_length,
                                   hdx_fpga_uart_set_camera_bad_length);
    object_class_property_set_description(klass, "camera-bad-length",
        "The camera answers the GetType with a length that is neither 26 "
        "nor 22, so that the driver falls back to the template of the "
        "firmware");
}

static const TypeInfo hdx_fpga_uart_types[] = {
    {
        .name          = TYPE_HDX_FPGA_UART,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(HDXFpgaUartState),
        .class_init    = hdx_fpga_uart_class_init,
    },
};

DEFINE_TYPES(hdx_fpga_uart_types)
