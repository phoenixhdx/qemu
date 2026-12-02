/*
 * El extremo de red mínimo del DaVinci emulado (stack TI, red hdxpci): lo
 * que la pila IP del Linux 2.6.18 del DM6467 contesta por la interfaz
 * hdxpci0 sin que haga falta ejecutar código ARM (ver hw/misc/hdx-davinci.c
 * y docs/hdx-fisico/diseno-drivers/33).
 *
 *   ARP       contesta a quien pregunte por su IP
 *   ICMP      eco (ping), sin fragmentos
 *   UDP 7     eco (para medir ida y vuelta)
 *   UDP 9     descarte (para medir PPC -> DaVinci), con contadores
 *   UDP otro  al dueño (el receptor RTP del modelo), o se cuenta y se tira
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_HDX_DAVINCI_NET_H
#define HW_MISC_HDX_DAVINCI_NET_H

typedef struct HdxDmNet {
    uint8_t mac[6];
    uint32_t ip;                /* en orden de host */
    /* manda una trama Ethernet por la interfaz */
    void (*output)(void *opaque, const uint8_t *frame, size_t len);
    /* un datagrama UDP a un puerto que no es 7 ni 9; false = nadie escucha */
    bool (*udp)(void *opaque, uint16_t dport, const uint8_t *data,
                size_t len);
    void *opaque;

    /* contadores */
    uint64_t rx_frames, rx_bytes, rx_dropped;
    uint64_t arp, icmp_echo, udp_echo, udp_other, udp_noport;
    uint64_t discard_pkts, discard_bytes;
} HdxDmNet;

void hdx_dm_net_input(HdxDmNet *n, const uint8_t *frame, size_t len);

#endif
