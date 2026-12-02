/*
 * RS-232 UARTs of the Polycom HDX control FPGA.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_HDX_FPGA_UART_H
#define HW_MISC_HDX_FPGA_UART_H

#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_HDX_FPGA_UART "hdx-fpga-uart"
OBJECT_DECLARE_SIMPLE_TYPE(HDXFpgaUartState, HDX_FPGA_UART)

/*
 * Ten UARTs: 0 = main camera, 1..3 = PTZ cameras, 4..7 = standard serial,
 * 8..9 = the BRIO camera's serial ports.  The first eight live in the
 * control FPGA (PCI 0123:0001), the last two in the Brio FPGA
 * (PCI 0123:0003).
 */
#define HDX_FPGA_UART_NR_PORTS		10
#define HDX_FPGA_UART_NR_CTRL		8
#define HDX_FPGA_UART_NR_BRIO		2

/*
 * The register window of each FPGA.  The control FPGA's window is the one
 * of BAR0, where the vendor's driver finds the registers; the Brio FPGA
 * has a window of its own.
 */
#define HDX_FPGA_UART_BAR_SIZE		0x100000

#endif /* HW_MISC_HDX_FPGA_UART_H */
