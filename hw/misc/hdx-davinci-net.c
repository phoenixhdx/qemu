/*
 * El extremo de red mínimo del DaVinci emulado (ver hdx-davinci-net.h): ARP,
 * eco ICMP, eco y descarte UDP, y los demás datagramas UDP al modelo.  Lo
 * que haría la pila IPv4 del Linux 2.6.18 del DM6467 con lo que le llega por
 * hdxpci0; sin fragmentación ni opciones.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "net/checksum.h"
#include "hw/misc/hdx-davinci-net.h"

#define ETH_HLEN        14
#define ETH_P_IP        0x0800
#define ETH_P_ARP       0x0806
#define IP_PROTO_ICMP   1
#define IP_PROTO_UDP    17

static void dm_net_reply_eth(HdxDmNet *n, uint8_t *f)
{
    memcpy(f, f + 6, 6);
    memcpy(f + 6, n->mac, 6);
}

static void dm_net_arp(HdxDmNet *n, uint8_t *f, size_t len)
{
    uint8_t *a = f + ETH_HLEN;

    if (len < ETH_HLEN + 28 || lduw_be_p(a) != 1 ||
        lduw_be_p(a + 2) != ETH_P_IP || a[4] != 6 || a[5] != 4 ||
        lduw_be_p(a + 6) != 1 || ldl_be_p(a + 24) != n->ip) {
        return;
    }
    n->arp++;
    stw_be_p(a + 6, 2);                     /* reply */
    memcpy(a + 18, a + 8, 10);              /* target = quien preguntó */
    memcpy(a + 8, n->mac, 6);
    stl_be_p(a + 14, n->ip);
    dm_net_reply_eth(n, f);
    n->output(n->opaque, f, ETH_HLEN + 28);
}

/* La suma UDP con la pseudo cabecera IPv4 */
static uint16_t dm_net_udp_csum(uint8_t *ip, uint8_t *udp,
                                size_t ulen)
{
    uint32_t sum = net_checksum_add(8, ip + 12);

    sum += IP_PROTO_UDP + ulen;
    sum += net_checksum_add(ulen, udp);
    return net_checksum_finish_nozero(sum);
}

static void dm_net_ipv4(HdxDmNet *n, uint8_t *f, size_t len)
{
    uint8_t *ip = f + ETH_HLEN, *l4;
    size_t ihl, tot, l4len;
    uint32_t tmp;

    if (len < ETH_HLEN + 20 || (ip[0] >> 4) != 4) {
        return;
    }
    ihl = (ip[0] & 0xf) * 4;
    tot = lduw_be_p(ip + 2);
    if (ihl < 20 || tot < ihl || ETH_HLEN + tot > len ||
        net_checksum_finish(net_checksum_add(ihl, ip)) != 0 ||
        ldl_be_p(ip + 16) != n->ip) {
        n->rx_dropped++;
        return;
    }
    if (lduw_be_p(ip + 6) & 0x3fff) {
        n->rx_dropped++;                    /* fragmento: no se rearma */
        return;
    }
    l4 = ip + ihl;
    l4len = tot - ihl;

    /* la respuesta: mismas direcciones al revés, TTL 64 */
    tmp = ldl_be_p(ip + 12);
    stl_be_p(ip + 12, n->ip);
    stl_be_p(ip + 16, tmp);
    ip[8] = 64;

    if (ip[9] == IP_PROTO_ICMP) {
        if (l4len < 8 || l4[0] != 8) {
            return;
        }
        n->icmp_echo++;
        l4[0] = 0;                          /* echo reply */
        stw_be_p(l4 + 2, 0);
        stw_be_p(l4 + 2, net_checksum_finish(net_checksum_add(l4len, l4)));
    } else if (ip[9] == IP_PROTO_UDP) {
        uint16_t sport, dport;
        size_t ulen;

        if (l4len < 8) {
            return;
        }
        sport = lduw_be_p(l4);
        dport = lduw_be_p(l4 + 2);
        ulen = MIN(lduw_be_p(l4 + 4), l4len);
        if (ulen < 8) {
            return;
        }
        if (dport == 9) {
            n->discard_pkts++;
            n->discard_bytes += ulen - 8;
            return;
        }
        if (dport != 7) {
            if (n->udp && n->udp(n->opaque, dport, l4 + 8, ulen - 8)) {
                n->udp_other++;
            } else {
                n->udp_noport++;
            }
            return;
        }
        n->udp_echo++;
        stw_be_p(l4, dport);
        stw_be_p(l4 + 2, sport);
        stw_be_p(l4 + 6, 0);
        stw_be_p(l4 + 6, dm_net_udp_csum(ip, l4, ulen));
    } else {
        return;
    }
    stw_be_p(ip + 10, 0);
    stw_be_p(ip + 10, net_checksum_finish(net_checksum_add(ihl, ip)));
    dm_net_reply_eth(n, f);
    n->output(n->opaque, f, ETH_HLEN + tot);
}

void hdx_dm_net_input(HdxDmNet *n, const uint8_t *frame, size_t len)
{
    g_autofree uint8_t *f = NULL;

    n->rx_frames++;
    n->rx_bytes += len;
    if (len < ETH_HLEN ||
        (memcmp(frame, n->mac, 6) && !(frame[0] & 1))) {
        n->rx_dropped++;
        return;
    }
    /* se contesta sobre una copia */
    f = g_memdup2(frame, len);
    switch (lduw_be_p(f + 12)) {
    case ETH_P_ARP:
        dm_net_arp(n, f, len);
        break;
    case ETH_P_IP:
        dm_net_ipv4(n, f, len);
        break;
    default:
        break;
    }
}
