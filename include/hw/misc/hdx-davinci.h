/*
 * El TI TMS320DM6467 ("DaVinci HD", PCI 104c:b002) del Polycom HDX, visto
 * desde el host PCI, corriendo el firmware de fábrica de Polycom.
 *
 * El ARM926 y el C64x+ del DM6467 no se pueden emular dentro de
 * qemu-system-ppc: el modelo implementa lo que el host OBSERVA del UBL, de
 * armipc.ko, de armavc y de dhddsp.out (docs/hdx-fisico/diseno-drivers/23,
 * 24 y 26; el detalle está en hw/misc/hdx-davinci.c y en el doc 27).
 *
 *   BAR0  32 KiB  la RAM interna del ARM: el UBL va en +0x20, la palabra de
 *                 arranque (entry point) en +0x7E80
 *   BAR1  32 KiB  (sin uso por el host)
 *   BAR2   4 MiB  los registros del DM6467 desde 0x01C00000: el VPIF en
 *                 +0x12000, el módulo PCI (PCISTATSET +0x1A010) en +0x1A000
 *                 y BOOTCMPLT en +0x40010
 *   BAR3 128 KiB  (sin uso por el host)
 *   BAR4 256 MiB  la DDR2, que el ARM ve en 0x80000000
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_HDX_DAVINCI_H
#define HW_MISC_HDX_DAVINCI_H

#include "qemu/units.h"
#include "hw/pci/pci_device.h"
#include "qom/object.h"

#define TYPE_HDX_DAVINCI "hdx-davinci"
OBJECT_DECLARE_SIMPLE_TYPE(HdxDavinciState, HDX_DAVINCI)

/* Las BARs, con los tamaños del HDX 7000 real (catálogo 04 §1, 08 §1) */
#define HDX_DAVINCI_BAR_ARMRAM 0
#define HDX_DAVINCI_BAR_1      1
#define HDX_DAVINCI_BAR_REGS   2
#define HDX_DAVINCI_BAR_3      3
#define HDX_DAVINCI_BAR_DDR    4

#define HDX_DAVINCI_ARMRAM_SIZE (32 * KiB)
#define HDX_DAVINCI_REGS_SIZE   (4 * MiB)
#define HDX_DAVINCI_DDR_SIZE    (256 * MiB)
#define HDX_DAVINCI_DDR_BASE    0x80000000u     /* la DDR vista por el ARM */

/*
 * El cuadro que el VPIF display está sacando por sus pines: 4:2:2
 * semiplanar (Y y, aparte, CbCr intercalado), en la DDR del DM6467.  Es lo
 * que entra por la HDAM del Gipper si este DM6467 es el cableado (en el HDX
 * 7000, sólo el de pciDev 3).
 */
typedef struct HdxDavinciVpifFrame {
    const uint8_t *y;           /* plano Y (en la DDR del DM6467) */
    const uint8_t *c;           /* plano CbCr intercalado */
    unsigned width, height;
    unsigned pitch;             /* bytes por línea de cada plano */
    uint32_t seq;               /* cambia con cada cuadro nuevo */
} HdxDavinciVpifFrame;

/*
 * El cuadro actual del VPIF display, o false si el VPIF no saca nada
 * (canal deshabilitado: nadie abrió un VideoOutChan).  Los punteros valen
 * hasta la próxima vuelta del bucle principal.
 */
bool hdx_davinci_vpif_frame(HdxDavinciState *s, HdxDavinciVpifFrame *f);

#endif /* HW_MISC_HDX_DAVINCI_H */
