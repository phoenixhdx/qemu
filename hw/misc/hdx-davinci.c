/*
 * El TI TMS320DM6467 ("DaVinci HD", PCI 104c:b002) del Polycom HDX, con el
 * firmware de fábrica de Polycom, visto desde el host PCI.
 *
 * El DM6467 es un SoC con un ARM926 (Linux 2.6.10 de MontaVista, armipc.ko
 * y la aplicación armavc de Polycom) y un DSP C64x+ (dhddsp.out, el
 * decodificador H.264 de TI).  Nada de eso se puede ejecutar dentro de
 * qemu-system-ppc, así que el modelo implementa, a alto nivel, lo que el
 * host OBSERVA de ese software, con los formatos medidos y verificados en
 * docs/hdx-fisico/diseno-drivers/23 (lado host), 24 (lado DaVinci) y 26
 * (lo validado en el HDX real el 2026-10-21):
 *
 *  - las BARs del chip (catálogo 04 §1): BAR0 = la RAM interna del ARM
 *    (el UBL en +0x20, la palabra de arranque en +0x7E80), BAR2 = los
 *    registros desde 0x01C00000 (BOOTCMPLT 0x01C40010, el módulo PCI
 *    0x01C1A000 con PCISTATSET, el VPIF 0x01C12000), BAR4 = la DDR2
 *    (0x80000000 para el ARM);
 *  - el arranque por PCI (SPRUER2, doc 24 §2.2, §2.8, §7): el primer
 *    BOOTCMPLT con un UBL válido levanta la DDR; el segundo, con U-Boot,
 *    el uImage y el rootfs válidos en la DDR, arranca el Linux del DaVinci,
 *    y al rato armipc lee ppc_info, armavc escribe en el anillo printf del
 *    host y hace el handshake 0x01020201 <-> startup_flag 2, publica sus
 *    anillos de recepción en mproc_info, arranca el DSP y queda "Up";
 *  - el IPC de Polycom (doc 23 §3-4, doc 24 §2.5-3.6): los anillos (cabecera
 *    0x180 + 64 ranuras, len LE y datos), el doorbell del host (PCISTATSET
 *    bit 24, SOFT_INT0), el RPC de texto "<tag> <prio> CALL <Func> <handle>
 *    <args>" con el resultado escrito ENCIMA de los argumentos, el catálogo
 *    de módulos de armavc (gVideoModDB) y sus funciones, los eventos
 *    CallCallbacks y ProxyReturnBuf;
 *  - el canal de datos en modo 2 (registro {phys, len}) con el búfer
 *    "Input" (cabecera ASCII, BufT y PacketDescT big-endian, paquetes RFC
 *    3984), que se despaquetiza a Annex-B y se decodifica con libavcodec
 *    del host (hdx-davinci-codec.c) en un hilo propio, al ritmo del
 *    decodificador real (~62 Mpixel/s);
 *  - la cadena H26xDecoder -> VideoChannel -> HwFormatConverter ->
 *    VideoOutChan y el VPIF display: los cuadros quedan en la DDR del
 *    DM6467 en 4:2:2 semiplanar, en las direcciones que dicen los registros
 *    del VPIF, como en el chip real (doc 26 §5).  El VPIF sólo abre con los
 *    SetHwParms que acepta armavc (SYSTL_GetTiVidSysInfo, doc 23 §12.1).
 *
 * Qué DM6467 tiene el display cableado a la entrada HDAM del Gipper es cosa
 * de la placa, no del chip: la máquina (hw/ppc/mpc83xx.c) le pide el cuadro
 * al de pciDev 3 con hdx_davinci_vpif_frame().
 *
 * El DM6467 también puede correr el stack ESTÁNDAR de TI (doc 30 §4, doc 33):
 * el host deja en la DDR el U-Boot PCI de TI (0x81080000), su script
 * (0x82080000), el uImage (0x82100000) y el uRamdisk (0x82800000).  El
 * modelo valida las imágenes como U-Boot (firmas, CRC, tipo, el "autoscr
 * 0x82080000" del bootcmd, el "bootm" del script), "arranca" y hace lo que
 * el host observa del rootfs de tools/davinci: el buzón 'HDXT' en
 * 0x87800000 con las etapas de /init y rcS, y el módulo hdxpci.ko (la red IP
 * sobre PCI) al nivel de la memoria compartida y los doorbells: DMCTL y el
 * anillo H2D en su DDR, HOSTBUF y el anillo D2H en la RAM del host por las
 * ventanas salientes PCIADDSUB, SOFT_INT0 hacia el ARM y SOFT_INT1 + la
 * habilitación PCIHINTSET hacia la INTA.  Detrás de hdxpci0 hay un extremo
 * IP mínimo (hdx-davinci-net.c: ARP, ping, eco y descarte UDP) y el
 * receptor RTP H.264 de rtp-rx.sh (udpsrc ! rtph264depay ! TIViddec2 !
 * TIDmaiVideoSink): despaquetiza, decodifica con el mismo hilo del DSP y
 * saca el cuadro por el VPIF como el display de TI.
 *
 * Lo que NO se modela (ver el doc 27): el doorbell DaVinci -> host (el ARM
 * escribe 1 << ProcessorNum en el bus 0x30000000 + 0x8068, que sólo llega
 * al message unit del MPC8343 si la PIMMR del host está ahí; el driver
 * dm6467_rproc sondea los anillos), el reset (el DM6467 no se puede
 * resetear desde el host: sólo con el reset de la máquina), la captura
 * (VideoInChannel), el codificador y los envíos de datos hacia el host.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/thread.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/hdx-davinci.h"
#include "hw/misc/hdx-davinci-codec.h"
#include "hw/misc/hdx-davinci-net.h"
#include "hw/misc/hdx-ipc.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/pci_regs.h"
#include "trace.h"

#include <zlib.h>

/* ---------------------------------------------------------------------- */
/* El chip                                                                 */

/* BAR0: la RAM interna del ARM (SPRUER2, arranque por PCI) */
#define DM_UBL_OFF            0x20      /* donde el host copia el UBL */
#define DM_BOOT_ADDR_REG      0x7E80    /* el entry point del UBL */
#define DM_AIS_MAGIC          0x41504954u  /* "TIPA": la firma del UBL */

/* BAR2: los registros, desde 0x01C00000 */
#define DM_REG_VPIF           0x12000   /* 0x01C12000: VPIF display */
#define DM_REG_PCI            0x1A000   /* 0x01C1A000: el módulo PCI */
#define DM_REG_SYS            0x40000   /* 0x01C40000: el system module */
#define DM_REG_WDT            0x21000   /* 0x01C21000: Timer 2, el watchdog */
#define DM_WDTCR              0xC28     /* claves 0xA5C6 y 0xDA7E en 31:16 */
#define DM_PAGE               0x1000

/* el módulo PCI (SPRUER2B tabla 21; doc 24 §2.1) */
#define DM_PCISTATSET         0x10      /* W1S: bits 27-24 = SOFT_INT3..0 */
#define DM_PCISTATCLR         0x14
#define DM_PCIBINTSET         0x30      /* habilitación de la IRQ al ARM */
#define DM_PCIBINTCLR         0x34
#define DM_PCIHINTSET         0x20      /* habilitación de la INTA (W1S) */
#define DM_PCIHINTCLR         0x24      /* W1C; lee el estado AND la hab. */
#define DM_PCIADDSUB(n)       (0x314 + 4 * (n))  /* ventanas salientes */
#define DM_SOFT_INT0          0x01000000u
#define DM_SOFT_INT1          0x02000000u
#define DM_ARMIPC_BINT        0x8F000066u  /* lo que habilita ipc_init */

#define DM_BOOTCMPLT          0x10      /* 0x01C40010 */

/* el VPIF display (doc 20 §3.2, doc 26 §5): offsets desde 0x01C12000 */
#define VPIF_GLOBAL           0x038
#define VPIF_C2CTRL           0x00C
#define VPIF_C3CTRL           0x010
#define VPIF_C2_Y             0x0C0
#define VPIF_C2_C             0x0C4
#define VPIF_C2_VIDEO         0x0E4
#define VPIF_C2_SIZE          0x0EC
#define VPIF_C2_PITCH         0x0FC
#define VPIF_C3_Y             0x148
#define VPIF_C3_C             0x14C
#define VPIF_C3_VIDEO         0x164
#define VPIF_C3_SIZE          0x16C
#define VPIF_C3_PITCH         0x17C
#define VPIF_CTRL_ON          0x00001005u  /* bit0 enable, bit2, bit12 */

/* la DDR del ARM */
#define DM_DDR_BASE           HDX_DAVINCI_DDR_BASE
#define DM_ADDR_UBOOT         0x81080000u
#define DM_ADDR_KERNEL        0x80800000u
#define DM_ADDR_ROOTFS        0x82000000u
#define DM_PPC_INFO           0x87FF0000u
#define DM_KLOG               0x80144e00u  /* el printk del kernel (doc 26 §5) */
#define DM_CMEM_START         0x85a00000u  /* cmemk phys_start/phys_end */
#define DM_CMEM_END           0x8b600000u
/* los anillos que reserva armipc con dma_alloc_coherent (medidos, doc 26) */
#define DM_RING_CTL           0x84ce0000u
#define DM_RING_DATA          0x84f00000u

/* El stack TI (SPRUGA1 tabla 1; doc 30 §3-4; tools/davinci) */
#define DM_TI_ADDR_SCRIPT     0x82080000u
#define DM_TI_ADDR_KERNEL     0x82100000u
#define DM_TI_ADDR_RAMDISK    0x82800000u
#define DM_TI_LOGBUF          0x80407a20u  /* __log_buf de uImage-dm6467-hdx */
#define DM_TI_MBOX            0x87800000u  /* hdxmbox */
#define DM_TI_MBOX_SIZE       0x10000u
#define DM_TI_MBOX_LOG        0x1000u
#define DM_TI_MAGIC           0x54584448u  /* "HDXT" */
#define DM_TI_CMEM            0x87900000u  /* el CMEM de loadmodules.sh */
/* hdxctl.ko: el reset prolijo (doc 33 §10), páginas CTL y PARK */
#define DM_TI_CTL             0x878FE000u
#define DM_TI_PARK            0x878FF000u
#define CTL_MAGIC             0x4C544348u  /* "HCTL" */
#define PARK_PRKD             0x444B5250u
#define PARK_GO               0x21214F47u
#define PARK_GONE             0x454E4F47u
#define PARK_QSCD             0x44435351u
#define CTL_TICK_MS           20
#define DM_TI_DEC_HANDLE      0x7d000001u  /* el TIViddec2 de rtp-rx.sh */
#define DM_TI_MAX_QUEUED      30
#define DM_PCI_WIN_BASE       0x30000000u  /* el bus PCI visto por el ARM */
#define DM_PCI_WIN_SIZE       0x00800000u

/* hdx_pcicon (doc 33 §3.1): la consola del kernel en un anillo del host */
#define DM_TI_CONINFO         0x878F0000u
#define DM_CONINFO_MAGIC      0x4E4F4348u  /* "HCON" */
#define DM_CON_MAGIC          0x444E4348u  /* "HCND" */
#define DM_CON_DATA           0x1000

/* hdxpci (doc 33 §2): DMCTL y el anillo H2D en la DDR, HOSTBUF en el host */
#define HP_DMCTL              0x87810000u
#define HP_H2D_RING           0x87811000u
#define HP_RING               0x1000    /* el anillo D2H en HOSTBUF */
#define HP_SLOT_HDR           8
#define HP_WIN                24        /* parámetro win= del módulo */
#define HP_TICK_MS            10        /* HZ = 100 en el 2.6.18 de TI */
#define HP_BACKLOG            1000      /* txqueuelen de hdxpci0 */
#define DMC_MAGIC             0x000
#define DMC_MAGIC_VAL         0x48504349u
#define DMC_VERSION           0x004
#define DMC_IDX               0x008
#define DMC_NSLOTS            0x00c
#define DMC_SLOT_SIZE         0x010
#define DMC_HOST_BUS          0x014
#define DMC_HOST_LEN          0x018
#define DMC_DM_MAC            0x028
#define DMC_HOST_UP           0x040
#define DMC_H2D_PROD          0x080
#define DMC_D2H_CONS          0x0c0
#define DMC_H2D_STOP          0x100
#define HB_MAGIC              0x000
#define HB_MAGIC_VAL          0x48504344u
#define HB_VERSION            0x004
#define HB_DM_UP              0x008
#define HB_D2H_PROD           0x080
#define HB_H2D_CONS           0x0c0
#define HB_D2H_STOP           0x100

/* ppc_info (doc 24 §2.2), todo LE */
#define PPC_IPCVERSION        0x00
#define PPC_HWTYPE            0x04
#define PPC_PROCNUM           0x10
#define PPC_PROCCNT           0x18
#define PPC_DACNT             0x24
#define PPC_PRINT_ADDR        0x28
#define PPC_PRINT_SIZE        0x2C
#define PPC_STARTUP           0x30
#define PPC_MPROC             0x34
#define PPC_SEM               0x38

/* el anillo printf del host (dm6467_rproc.c, ipc.c:printf_read) */
#define PQ_RD                 0         /* palabra 0: índice de lectura */
#define PQ_HS                 1         /* palabra 1: handshake */
#define PQ_WR                 2         /* palabra 2: índice de escritura */
#define PQ_DATA               4         /* las entradas, desde la palabra 4 */
#define PQ_MAX_WORDS          ((0x7fbc - 0x14) / 4)
#define HS_READY              0x01020201u

/* mproc_info (doc 24 §2.3) */
#define MPROC_WDOG(p)         ((p) * 4)
#define MPROC_CTL(p, q)       (0x50 + (p) * 0xF0 + (q) * 4)
#define MPROC_DATA(p, q)      (0xA0 + (p) * 0xF0 + (q) * 4)
#define SEM_EVQ(p)            (0x3D40 + (p) * 0x208)

/* el anillo (doc 24 §2.5) */
#define RB_HDR                0x180
#define RB_ENTRIES            64
#define RB_CTL_SIZE           0x200
#define RB_DATA_SIZE          0x1400

/* el búfer "Input" (doc 23 §4.5, §6; doc 26 §4) */
#define IN_HDR                0x40      /* la cabecera ASCII */
#define BUFT_DESCLEN          0x08
#define BUFT_PDATA            0x10
#define BUFT_PTR              0x18
#define BUFT_LEN              0x1C
#define BUFT_SRCBUF           0x2C
#define BUFT_OWNER            0x34
#define PKT_LEN               0x1C      /* PacketDescT.buf.len */
#define PKT_FLAGS             0x9C      /* bit 0 = marker */
#define PKT_CLOCK             0x4C
#define PKT_SPAN              0x1B4     /* PacketDescT + hueco */

#define DM_MAX_MODS           64
#define DM_MAX_QUEUED         3         /* imágenes en cola del DSP */
#define DM_VOUT_MAXBUFS       6         /* vidout_setHwParm */

typedef enum {
    DM_OFF,             /* esperando el UBL (ROM de arranque por PCI) */
    DM_UBL,             /* el UBL corre: la DDR está arriba */
    DM_KERNEL,          /* U-Boot + Linux del DaVinci arrancando */
    DM_HANDSHAKE,       /* armavc espera startup_flag = 2 */
    DM_STARTING,        /* anillos publicados, arrancando el DSP */
    DM_UP,              /* "NOTIFY: SYS system state up" */
    DM_DEAD,            /* firmware inválido: no arranca */
    DM_TI_KERNEL,       /* stack TI: U-Boot PCI + Linux 2.6.18 arrancando */
    DM_TI_RCS,          /* stack TI: /init y rcS (hdxpci.ko, red) */
    DM_TI_UP,           /* stack TI: rcS terminó */
    DM_TI_PARKED,       /* stack TI: el ARM aparcado (hdxctl), espera "GO!!" */
} DmStage;

/* Los módulos de gVideoModDB (doc 24 §3.5) */
enum {
    K_VOUT  = 1 << 0,   /* VideoOutChan */
    K_VIN   = 1 << 1,   /* VideoInChannel */
    K_VCHAN = 1 << 2,   /* VideoChannel, VidAssembler, FragChan, ... */
    K_FC    = 1 << 3,   /* HwFormatConverter */
    K_IMG   = 1 << 4,   /* ImageProc */
    K_DEC   = 1 << 5,   /* H26xDecoder */
    K_ENC   = 1 << 6,   /* H26xEncoder */
    K_ALL   = 0x7f,
};

static const struct {
    const char *name;
    unsigned kind;
    unsigned size;      /* instanceSize */
} dm_moddb[] = {
    { "VideoOutChan",      K_VOUT,  2204 },
    { "VideoInChannel",    K_VIN,   2324 },
    { "VideoChannel",      K_VCHAN, 1716 },
    { "VidAssembler",      K_VCHAN, 1856 },
    { "FragChan",          K_VCHAN, 1740 },
    { "DeFragChan",        K_VCHAN, 1728 },
    { "ScalerChan",        K_VCHAN, 1856 },
    { "HwFormatConverter", K_FC,    1904 },
    { "ImageProc",         K_IMG,   1856 },
    { "H26xDecoder",       K_DEC,   6660 },
    { "H26xEncoder",       K_ENC,   2700 },
};

#define NFMT 21         /* los campos de VideoChanFormatS */

typedef struct DmMod {
    bool used;
    uint32_t handle;    /* el ModT* en armavc */
    uint32_t cookie;    /* remHandle: la cookie del host */
    unsigned kind;
    char name[24];
    int inst;
    bool inited;
    int state;          /* 0 Closed, 1 Opening, 2 Opened, 3 Closing */
    bool enabled;
    uint32_t out[4];    /* AddOutput (canales locales) */
    int nout;
    int fmt[NFMT];      /* SetOutputFormat */
    int infmt[NFMT];    /* SetInputFormat */
    /* VideoOutChan */
    int iop[6];         /* SetIOParams: ioRoute refresh frameRate port1 port2 maxBufs */
    int hw[6];          /* SetHwParms: pciBus pciDev hdamType maxW maxH maxBufs */
    bool vpif_open;
    uint32_t vbuf[DM_VOUT_MAXBUFS];
    int nvbuf, vcur;
    unsigned vw, vh;
    /* H26xDecoder */
    int algorithm;
    int maxw, maxh;
    bool running;       /* bCodecIsRunning */
    unsigned dw, dh;    /* la resolución que va decodificando */
    GByteArray *au;     /* la unidad de acceso que se está armando */
    bool fu_open;       /* hay un FU-A a medias */
} DmMod;

/* Unidad de acceso para el hilo del decodificador / imagen que sale */
typedef struct DmWork {
    struct DmWork *next;
    uint32_t handle;    /* el H26xDecoder */
    bool reset;         /* cerrar el decodificador */
    uint8_t *data;      /* AU (entrada) o I420 (salida) */
    size_t len;
    unsigned w, h;
} DmWork;

typedef struct DmCmemBlock {
    uint32_t addr, size;
} DmCmemBlock;

struct HdxDavinciState {
    PCIDevice parent_obj;

    MemoryRegion armram;        /* BAR0 */
    MemoryRegion bar1;
    MemoryRegion regs;          /* BAR2 */
    MemoryRegion bar3;
    MemoryRegion ddr_win;       /* BAR4: la ventana */
    MemoryRegion ddr;           /* la DDR2 (activa cuando el UBL corre) */
    uint8_t *ddr_ptr;

    uint32_t pci_regs[DM_PAGE / 4];
    uint32_t sys_regs[DM_PAGE / 4];
    uint32_t vpif[DM_PAGE / 4];

    DmStage stage;
    unsigned bootcmplt;         /* las escrituras de BOOTCMPLT */
    QEMUTimer *boot_timer;
    QEMUTimer *ubl_timer;
    QEMUTimer *maxreset_timer;  /* el Max Reset del watchdog (doc 33 §11) */
    uint32_t wdt_regs[DM_PAGE / 4];
    unsigned wdt_keys;          /* 1 tras 0xA5C6, 2 tras 0xDA7E */
    unsigned maxresets;         /* cuántos Max Reset hubo */
    bool ddr_up;
    QEMUTimer *wdog_timer;
    int boot_step;
    int64_t hs_start;

    /* lo que armipc leyó de ppc_info */
    uint32_t procnum, proccnt;
    uint64_t pq_addr;           /* el anillo printf (host) */
    uint32_t pq_size, pq_wr;
    uint64_t mproc, sem;
    unsigned ctl_rd, data_rd;   /* rindex de los anillos propios */
    unsigned host_ctl_wr;       /* windex en el anillo del host */
    uint32_t tag;

    DmMod mods[DM_MAX_MODS];
    uint32_t next_handle;
    GArray *cmem;               /* DmCmemBlock ocupados, ordenados */
    QEMUBH *ipc_bh;

    /* el decodificador (el DSP), en su hilo */
    QemuThread thread;
    QemuMutex lock;
    QemuCond cond;
    DmWork *in_head, **in_tail; /* AU pendientes */
    DmWork *out_head, **out_tail; /* imágenes decodificadas */
    unsigned queued;
    bool quit;
    QEMUBH *pic_bh;
    GArray *deferred;           /* ProxyReturnBuf retenidos: pares owner/src */
    uint32_t vpif_seq;

    /* el stack TI */
    bool ti;
    char *ti_bootargs;
    char ti_kname[33];
    int ti_wait;                /* segundos del rcS esperando DMCTL */
    unsigned ti_vw, ti_vh;      /* el videoStd de TIDmaiVideoSink */
    uint16_t ti_rtp_port;       /* hdxrtp=: el puerto de rtp-rx.sh */
    uint32_t ti_rtp_ts;
    bool ti_rtp_have_ts;
    DmMod ti_dec, ti_vout;
    uint64_t ti_rtp_pkts, ti_aus, ti_aus_dropped, ti_frames;
    uint32_t con_arm, con_size, con_wr;   /* hdx_pcicon; con_arm 0 = sin */

    /* hdxpci.ko (el lado del ARM) */
    bool hp_loaded, hp_attached, hp_ifup, hp_stopped, hp_bad;
    int hp_idx;
    uint32_t hp_nslots, hp_slot, hp_host_bus, hp_host_len;
    uint32_t hp_h2d_cons, hp_d2h_prod;
    GQueue *hp_backlog;         /* GByteArray: la cola de hdxpci0 */
    QEMUBH *hp_bh;
    QEMUTimer *hp_timer;
    HdxDmNet net;
    uint64_t hp_tx, hp_rx, hp_drop, hp_irqs, hp_doorbells;

    /* hdxctl.ko (el reset prolijo, doc 33 §10) */
    bool ctl_loaded;
    QEMUTimer *ctl_timer;
    int ctl_phase;              /* 0 nada, 1 aquietando (park) */
    int64_t ctl_t;
    uint32_t ctl_beat, park_beat;
    uint64_t parks, warm_boots, bme_off_writes;

    /* propiedades */
    char *name;
    uint32_t boot_ms;
    uint32_t ti_boot_ms;
    uint32_t mpixps;
};

/* ---------------------------------------------------------------------- */
/* La memoria del host (por PCI, 1:1) y la DDR propia                      */

static uint32_t dm_host_rd32(HdxDavinciState *s, uint64_t addr)
{
    uint32_t v = 0;

    pci_dma_read(&s->parent_obj, addr, &v, 4);
    return le32_to_cpu(v);
}

/* Una escritura del DaVinci como maestro con el Bus Master apagado: se pierde (y se cuenta) */
static bool dm_bme_off(HdxDavinciState *s)
{
    if (pci_get_word(s->parent_obj.config + PCI_COMMAND) & PCI_COMMAND_MASTER) {
        return false;
    }
    if (!s->bme_off_writes++) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: el DaVinci escribe como maestro PCI "
                      "con el Bus Master apagado\n", s->name);
    }
    return true;
}

static void dm_host_wr32(HdxDavinciState *s, uint64_t addr, uint32_t v)
{
    dm_bme_off(s);
    v = cpu_to_le32(v);
    pci_dma_write(&s->parent_obj, addr, &v, 4);
}

/* La DDR del DM6467 por dirección del ARM (0x8xxxxxxx), o NULL */
static uint8_t *dm_ddr(HdxDavinciState *s, uint32_t addr, uint32_t len)
{
    uint64_t off = (uint64_t)addr - DM_DDR_BASE;

    if (addr < DM_DDR_BASE || off + len > HDX_DAVINCI_DDR_SIZE) {
        return NULL;
    }
    return s->ddr_ptr + off;
}

/* ---------------------------------------------------------------------- */
/* El anillo printf del host (lo que el host ve como dmesg "dhdN: ...")    */

static void G_GNUC_PRINTF(2, 3) dm_printf(HdxDavinciState *s,
                                          const char *fmt, ...)
{
    g_autofree char *text = NULL;
    va_list ap;
    uint32_t n, size, rd;
    size_t len;
    g_autofree uint32_t *w = NULL;

    va_start(ap, fmt);
    text = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    trace_hdx_davinci_printf(s->name, text);
    if (!s->pq_addr) {
        return;
    }
    len = strlen(text) + 1;
    n = 1 + (len + 3) / 4;
    size = MIN(s->pq_size, PQ_MAX_WORDS);
    if (n + 1 > size) {
        return;
    }
    rd = dm_host_rd32(s, s->pq_addr + PQ_RD * 4);
    if (s->pq_wr + n + 1 > size) {
        /* no entra: un 0 marca la vuelta al principio */
        if (rd == 0 || rd > s->pq_wr) {
            return;             /* el host no ha leído: se pierde */
        }
        dm_host_wr32(s, s->pq_addr + (PQ_DATA + s->pq_wr) * 4, 0);
        s->pq_wr = 0;
    } else if (rd > s->pq_wr && s->pq_wr + n >= rd) {
        return;
    }
    w = g_new0(uint32_t, n);
    w[0] = cpu_to_le32(n);
    memcpy(&w[1], text, len);
    /* los datos primero, el índice de escritura después */
    pci_dma_write(&s->parent_obj, s->pq_addr + (PQ_DATA + s->pq_wr) * 4,
                  w, n * 4);
    s->pq_wr += n;
    dm_host_wr32(s, s->pq_addr + PQ_WR * 4, s->pq_wr);
}

/* ---------------------------------------------------------------------- */
/* Los anillos de control: mandar al host                                  */

/*
 * Lo que hace ipcc_write de armipc: el anillo del host lo dice
 * mproc.Proc[0].pIPCCtrl[ProcessorNum] (si es 0, el mensaje se pierde);
 * los datos primero y el len después; sin control de flujo (doc 24 §2.5).
 */
static void dm_send(HdxDavinciState *s, const char *msg)
{
    uint32_t ring = dm_host_rd32(s, s->mproc + MPROC_CTL(0, s->procnum));
    size_t len = strlen(msg) + 1;
    uint64_t slot;

    trace_hdx_davinci_tx(s->name, msg);
    if (!ring) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: ipcc_write: el host no publicó "
                      "su anillo de control: se pierde \"%s\"\n", s->name, msg);
        return;
    }
    if (len > RB_CTL_SIZE - 4) {
        return;
    }
    slot = ring + RB_HDR + (uint64_t)s->host_ctl_wr * RB_CTL_SIZE;
    pci_dma_write(&s->parent_obj, slot + 4, msg, len);
    dm_host_wr32(s, slot, len);
    s->host_ctl_wr = (s->host_ctl_wr + 1) % RB_ENTRIES;
}

/* Un CALL del DaVinci al host (eventos, ProxyReturnBuf): no espera RETN */
static void G_GNUC_PRINTF(5, 6) dm_call(HdxDavinciState *s, int prio,
                                        const char *func, uint32_t handle,
                                        const char *fmt, ...)
{
    g_autofree char *args = NULL;
    g_autofree char *msg = NULL;
    va_list ap;

    va_start(ap, fmt);
    args = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    /* la etiqueta es la dirección del IORB en armavc */
    s->tag += 0x240;
    msg = g_strdup_printf("%8.8x %1.1d CALL %s %x %s", s->tag, prio, func,
                          handle, args);
    dm_send(s, msg);
}

/* ---------------------------------------------------------------------- */
/* CMEM (cmemk phys_start=0x85a00000 phys_end=0x8b600000)                  */

static uint32_t dm_cmem_alloc(HdxDavinciState *s, uint32_t size)
{
    uint32_t addr = DM_CMEM_START;
    guint i;

    size = ROUND_UP(MAX(size, 1), 0x80);
    for (i = 0; i <= s->cmem->len; i++) {
        uint32_t lim = i < s->cmem->len ?
                       g_array_index(s->cmem, DmCmemBlock, i).addr :
                       DM_CMEM_END;

        if (addr + (uint64_t)size <= lim) {
            DmCmemBlock b = { addr, size };

            g_array_insert_val(s->cmem, i, b);
            return addr;
        }
        if (i < s->cmem->len) {
            DmCmemBlock *b = &g_array_index(s->cmem, DmCmemBlock, i);

            addr = ROUND_UP(b->addr + b->size, 0x80);
        }
    }
    return 0;
}

static bool dm_cmem_free(HdxDavinciState *s, uint32_t addr)
{
    for (guint i = 0; i < s->cmem->len; i++) {
        if (g_array_index(s->cmem, DmCmemBlock, i).addr == addr) {
            g_array_remove_index(s->cmem, i);
            return true;
        }
    }
    return false;
}

static void dm_cmem_reset(HdxDavinciState *s)
{
    /*
     * ppc_info (0x87FF0000) cae dentro del CMEM; en fábrica funciona, así
     * que el CMEM no llega a repartir esa zona (doc 24 §2.11): se aparta.
     */
    DmCmemBlock b = { DM_PPC_INFO, 0x10000 };

    g_array_set_size(s->cmem, 0);
    g_array_append_val(s->cmem, b);
}

/* ---------------------------------------------------------------------- */
/* Los módulos de armavc                                                   */

static DmMod *dm_mod(HdxDavinciState *s, uint32_t handle)
{
    for (int i = 0; i < DM_MAX_MODS; i++) {
        if (s->mods[i].used && s->mods[i].handle == handle) {
            return &s->mods[i];
        }
    }
    return NULL;
}

static void dm_queue_reset(HdxDavinciState *s, uint32_t handle);

static void dm_mod_free(HdxDavinciState *s, DmMod *m)
{
    for (int i = 0; i < m->nvbuf; i++) {
        dm_cmem_free(s, m->vbuf[i]);
    }
    if (m->kind == K_DEC) {
        dm_queue_reset(s, m->handle);
    }
    if (m->au) {
        g_byte_array_unref(m->au);
    }
    memset(m, 0, sizeof(*m));
}

/* Cambio de estado del canal: el evento genérico de Chan (doc 23 §4.6) */
static void dm_set_state(HdxDavinciState *s, DmMod *m, int state)
{
    int old = m->state;

    m->state = state;
    if (old != state) {
        /* HIPÓTESIS: los dos %d son el estado anterior y el nuevo */
        dm_call(s, 0, "CallCallbacks", m->cookie, "StateChanged %d %d",
                old, state);
    }
}

/* ---- el VPIF display ---- */

static void dm_vpif_paint(HdxDavinciState *s, DmMod *m, uint32_t buf,
                          int what)
{
    /* jDrawColorBars: 8 barras al 75% (Y, Cb, Cr) */
    static const uint8_t bars[8][3] = {
        { 180, 128, 128 }, { 162,  44, 142 }, { 131, 156,  44 },
        { 112,  72,  58 }, {  84, 184, 198 }, {  65, 100, 212 },
        {  35, 212, 114 }, {  16, 128, 128 },
    };
    uint8_t *y = dm_ddr(s, buf, 2 * m->vw * m->vh);
    uint8_t *c;

    if (!y) {
        return;
    }
    c = y + m->vw * m->vh;
    if (what == 3) {
        for (unsigned r = 0; r < m->vh; r++) {
            for (unsigned x = 0; x < m->vw; x += 2) {
                const uint8_t *b = bars[x * 8 / m->vw];

                y[r * m->vw + x] = y[r * m->vw + x + 1] = b[0];
                c[r * m->vw + x] = b[1];
                c[r * m->vw + x + 1] = b[2];
            }
        }
    } else {
        /* negro, como vidout_open: 0x10 el Y y 0x81 el C (doc 24 §5.1) */
        memset(y, 0x10, m->vw * m->vh);
        memset(c, what == 2 ? 0x60 : 0x81, m->vw * m->vh);
    }
}

/*
 * Encola el búfer en el VPIF: las direcciones en los registros del canal.
 * El VPIF tiene UNA salida HD: el canal 2 lleva el Y y el canal 3 el C
 * (medido: un segundo VideoOutChan en el puerto 2 pisa la croma del
 * primero).  El puerto 1 programa los dos; el puerto 2, el canal 3.
 */
static void dm_vpif_show(HdxDavinciState *s, DmMod *m, int idx)
{
    uint32_t y = m->vbuf[idx], c = y + m->vw * m->vh;
    uint32_t size = (m->vw & 0x1fff) | (((m->vh - 8) & 0x1fff) << 16);
    int port = m->iop[3];

    m->vcur = idx;
    if (port != 2) {
        s->vpif[VPIF_C2_Y / 4] = y;
        s->vpif[VPIF_C2_C / 4] = c;
        s->vpif[VPIF_C2_SIZE / 4] = size;
        s->vpif[VPIF_C2_PITCH / 4] = m->vw & 0xfff;
        s->vpif[VPIF_C3_Y / 4] = c;
        s->vpif[VPIF_C3_C / 4] = c;
    } else {
        s->vpif[VPIF_C3_Y / 4] = y;
        s->vpif[VPIF_C3_C / 4] = c;
    }
    s->vpif[VPIF_C3_SIZE / 4] = size;
    s->vpif[VPIF_C3_PITCH / 4] = m->vw & 0xfff;
    s->vpif_seq++;
}

/* jkpVPortInfoIkeHdam: qué (pciBus, pciDev, hdamType) tiene display */
static bool dm_vpif_port_allowed(const int *hw)
{
    /* DaVinciQty3: sólo el de pciDev 3 (doc 23 §12.1, doc 26 §3) */
    if (hw[0] == 8 && hw[1] == 3 && hw[2] == 5) {
        return true;
    }
    /* DaVinciQty1 (PciBusses bit 0, PciDevs bit 18): puerto 1 también */
    return hw[0] == 0 && hw[1] == 18 && hw[2] == 6;
}

/* VideoOutSetState(Opening) -> vidout_open (doc 24 §5.1) */
static void dm_vout_open(HdxDavinciState *s, DmMod *m)
{
    unsigned w = m->fmt[1], h = m->fmt[2];
    unsigned maxw = m->hw[3], maxh = m->hw[4];
    int nbuf;

    dm_set_state(s, m, 1);
    if (!w || !h) {
        w = m->infmt[1];
        h = m->infmt[2];
    }
    dm_printf(s, "VideoOutSetState: vidout_open port %d, width %u, height %u, "
              "refresh %d, prog %d, pri %d", m->iop[3], w, h, m->iop[1], 1, 9);
    if (!w || !h || (uint64_t)w * h > (uint64_t)maxw * maxh) {
        dm_printf(s, "vidout_open: FAILED!!! Opening driver :whose total size "
                  "is %u, when the max size is %u", w * h, maxw * maxh);
        return;
    }
    if (!dm_vpif_port_allowed(m->hw)) {
        /* SYSTL_GetTiVidSysInfo sin coincidencia: VPIF_Open falla */
        dm_printf(s, "Error Opening VPIF_driver!!!!!!!!!!!!");
        return;
    }
    if (!m->nvbuf) {
        nbuf = m->hw[5] > 0 ? MIN(m->hw[5], DM_VOUT_MAXBUFS) : 4;
        for (int i = 0; i < nbuf; i++) {
            m->vbuf[i] = dm_cmem_alloc(s, 2 * maxw * maxh);
            if (!m->vbuf[i]) {
                dm_printf(s, "vidout_open: CMEM_alloc failed");
                return;
            }
            m->nvbuf++;
        }
    }
    m->vw = w;
    m->vh = h;
    for (int i = 0; i < m->nvbuf; i++) {
        dm_vpif_paint(s, m, m->vbuf[i], 1);
    }
    dm_vpif_show(s, m, 0);
    s->vpif[VPIF_GLOBAL / 4] = 0x80;
    if (m->iop[3] != 2) {
        s->vpif[VPIF_C2CTRL / 4] = VPIF_CTRL_ON;
    }
    s->vpif[VPIF_C3CTRL / 4] = VPIF_CTRL_ON;
    m->vpif_open = true;
    dm_printf(s, "VideoOutSetState: VPIF port %d opened %ux%u, %d buffers",
              m->iop[3], w, h, m->nvbuf);
    dm_set_state(s, m, 2);
}

static void dm_vout_close(HdxDavinciState *s, DmMod *m)
{
    if (m->vpif_open) {
        if (m->iop[3] != 2) {
            s->vpif[VPIF_C2CTRL / 4] &= ~1u;
        }
        s->vpif[VPIF_C3CTRL / 4] &= ~1u;
        m->vpif_open = false;
    }
    dm_set_state(s, m, 0);
}

/*
 * Un cuadro llega al VideoOutChan: al siguiente búfer del VPIF.  Desde el
 * HwFormatConverter (VDCE) llega 4:2:2; si no, VideoOutWork lo copia tal
 * cual (memcpy de un 4:2:0: la croma sale mal, como en el chip).
 */
static void dm_vout_frame(HdxDavinciState *s, DmMod *m, const DmWork *pic,
                          bool is422)
{
    int idx = (m->vcur + 1) % m->nvbuf;
    uint8_t *y = dm_ddr(s, m->vbuf[idx], 2 * m->vw * m->vh);
    unsigned cw = (pic->w + 1) / 2, cols = MIN(pic->w, m->vw);
    unsigned rows = MIN(pic->h, m->vh);
    const uint8_t *py = pic->data;
    const uint8_t *pu = py + (size_t)pic->w * pic->h;
    const uint8_t *pv = pu + (size_t)cw * ((pic->h + 1) / 2);
    uint8_t *c;

    if (!y || !m->vpif_open) {
        return;
    }
    c = y + m->vw * m->vh;
    if (!is422) {
        memcpy(y, py, MIN((size_t)pic->w * pic->h * 3 / 2,
                          2 * (size_t)m->vw * m->vh));
        dm_vpif_show(s, m, idx);
        return;
    }
    if (pic->w != m->vw || pic->h != m->vh) {
        memset(y, 0x10, m->vw * m->vh);
        memset(c, 0x80, m->vw * m->vh);
    }
    for (unsigned r = 0; r < rows; r++) {
        const uint8_t *ur = pu + (size_t)(r / 2) * cw;
        const uint8_t *vr = pv + (size_t)(r / 2) * cw;
        uint8_t *cr = c + (size_t)r * m->vw;

        memcpy(y + (size_t)r * m->vw, py + (size_t)r * pic->w, cols);
        for (unsigned x = 0; x + 1 < cols; x += 2) {
            cr[x] = ur[x / 2];
            cr[x + 1] = vr[x / 2];
        }
    }
    dm_vpif_show(s, m, idx);
}

/* Lleva la imagen por las salidas del canal (ChanOutput) */
static void dm_route(HdxDavinciState *s, DmMod *from, const DmWork *pic,
                     bool is422, int depth)
{
    if (depth > 8) {
        return;
    }
    for (int i = 0; i < from->nout; i++) {
        DmMod *m = dm_mod(s, from->out[i]);

        if (!m) {
            continue;
        }
        switch (m->kind) {
        case K_VOUT:
            if (m->state == 2) {
                dm_vout_frame(s, m, pic, is422);
            }
            break;
        case K_FC:
            /* VDCE: 4:2:0 -> 4:2:2 (setFCType 422) */
            if (m->state == 2) {
                dm_route(s, m, pic, true, depth + 1);
            }
            break;
        default:
            /* un canal que no está Opened + enabled tira el búfer */
            if (m->state == 2 && m->enabled) {
                dm_route(s, m, pic, is422, depth + 1);
            }
            break;
        }
    }
}

/* ---------------------------------------------------------------------- */
/* El decodificador (el DSP): su hilo                                      */

static void *dm_dec_thread(void *opaque)
{
    HdxDavinciState *s = opaque;
    HdxDavinciDecoder *dec = NULL;
    uint32_t dec_handle = 0;

    qemu_mutex_lock(&s->lock);
    for (;;) {
        DmWork *w;
        HdxDavinciFrame f;
        int64_t t0;

        while (!s->quit && !s->in_head) {
            qemu_cond_wait(&s->cond, &s->lock);
        }
        if (s->quit) {
            break;
        }
        w = s->in_head;
        s->in_head = w->next;
        if (!s->in_head) {
            s->in_tail = &s->in_head;
        }
        qemu_mutex_unlock(&s->lock);

        if (w->reset || (dec && dec_handle != w->handle)) {
            hdx_davinci_decoder_free(dec);
            dec = NULL;
        }
        if (!w->reset && !dec) {
            dec = hdx_davinci_decoder_new();
            dec_handle = w->handle;
            if (!dec) {
                warn_report_once("hdx-davinci: no hay decodificador H.264 en "
                                 "el host (%s): no sale imagen",
                                 hdx_davinci_decoder_backend());
            }
        }
        t0 = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);
        if (!w->reset && dec &&
            hdx_davinci_decoder_decode(dec, w->data, w->len, &f) == 0) {
            unsigned cw = (f.width + 1) / 2, ch = (f.height + 1) / 2;
            DmWork *pic = g_new0(DmWork, 1);
            uint8_t *p;
            int64_t cost;

            pic->handle = w->handle;
            pic->w = f.width;
            pic->h = f.height;
            pic->len = (size_t)f.width * f.height + 2 * (size_t)cw * ch;
            pic->data = p = g_malloc(pic->len);
            for (int r = 0; r < f.height; r++, p += f.width) {
                memcpy(p, f.data[0] + (size_t)r * f.stride[0], f.width);
            }
            for (int pl = 1; pl < 3; pl++) {
                for (unsigned r = 0; r < ch; r++, p += cw) {
                    memcpy(p, f.data[pl] + (size_t)r * f.stride[pl], cw);
                }
            }
            hdx_davinci_frame_release(&f);
            /* el ritmo del DSP: ~62 Mpixel/s (doc 26, medido) */
            cost = (int64_t)pic->w * pic->h * 1000 / MAX(s->mpixps, 1);
            cost -= qemu_clock_get_ns(QEMU_CLOCK_REALTIME) - t0;
            if (cost > 0) {
                g_usleep(cost / 1000);
            }
            qemu_mutex_lock(&s->lock);
            *s->out_tail = pic;
            s->out_tail = &pic->next;
            qemu_mutex_unlock(&s->lock);
        }
        g_free(w->data);
        g_free(w);
        qemu_mutex_lock(&s->lock);
        s->queued--;
        qemu_mutex_unlock(&s->lock);
        qemu_bh_schedule(s->pic_bh);
        qemu_mutex_lock(&s->lock);
    }
    qemu_mutex_unlock(&s->lock);
    hdx_davinci_decoder_free(dec);
    return NULL;
}

static void dm_queue(HdxDavinciState *s, DmWork *w)
{
    qemu_mutex_lock(&s->lock);
    w->next = NULL;
    *s->in_tail = w;
    s->in_tail = &w->next;
    s->queued++;
    qemu_cond_signal(&s->cond);
    qemu_mutex_unlock(&s->lock);
}

static void dm_queue_reset(HdxDavinciState *s, uint32_t handle)
{
    DmWork *w = g_new0(DmWork, 1);

    w->handle = handle;
    w->reset = true;
    dm_queue(s, w);
}

static unsigned dm_queued(HdxDavinciState *s)
{
    unsigned n;

    qemu_mutex_lock(&s->lock);
    n = s->queued;
    qemu_mutex_unlock(&s->lock);
    return n;
}

static void dm_return_buf(HdxDavinciState *s, uint32_t owner, uint32_t src)
{
    /* ProxyReturnBuf: por control, prioridad 1, sin respuesta (doc 24 §3.4) */
    dm_call(s, 1, "ProxyReturnBuf", owner, "%x", src);
}

static void dm_ti_show(HdxDavinciState *s, const DmWork *pic);

/* Las imágenes que salieron del DSP (bajo el BQL) */
static void dm_pic_bh(void *opaque)
{
    HdxDavinciState *s = opaque;
    DmWork *list;

    qemu_mutex_lock(&s->lock);
    list = s->out_head;
    s->out_head = NULL;
    s->out_tail = &s->out_head;
    qemu_mutex_unlock(&s->lock);

    while (list) {
        DmWork *pic = list;
        DmMod *m = dm_mod(s, pic->handle);

        list = pic->next;
        if (s->ti && pic->handle == DM_TI_DEC_HANDLE) {
            dm_ti_show(s, pic);
        } else if (m && m->kind == K_DEC && m->state == 2) {
            if (pic->w != m->dw || pic->h != m->dh) {
                unsigned a = pic->w, b = pic->h;

                while (b) {
                    unsigned t = a % b;

                    a = b;
                    b = t;
                }
                m->dw = pic->w;
                m->dh = pic->h;
                dm_printf(s, "H26xDecoder: new resolution %ux%u", m->dw, m->dh);
                /* kVideoCodecResChangeCallback (doc 23 §4.6) */
                dm_call(s, 0, "CallCallbacks", m->cookie, "8 0 %u %u %u %u",
                        m->dh, m->dw, m->dw / a, m->dh / a);
            }
            trace_hdx_davinci_frame(s->name, pic->w, pic->h);
            dm_route(s, m, pic, false, 0);
        }
        g_free(pic->data);
        g_free(pic);
    }

    /* los búferes de entrada retenidos, cuando el DSP se descarga */
    while (s->deferred->len >= 2 && dm_queued(s) < DM_MAX_QUEUED) {
        uint32_t owner = g_array_index(s->deferred, uint32_t, 0);
        uint32_t src = g_array_index(s->deferred, uint32_t, 1);

        g_array_remove_range(s->deferred, 0, 2);
        dm_return_buf(s, owner, src);
    }
}

/* ---------------------------------------------------------------------- */
/* El bitstream: el búfer agregado de paquetes RFC 3984 -> Annex-B         */

static const uint8_t dm_startcode[4] = { 0, 0, 0, 1 };

static void dm_au_submit(HdxDavinciState *s, DmMod *m)
{
    DmWork *w;

    if (!m->au || !m->au->len) {
        return;
    }
    w = g_new0(DmWork, 1);
    w->handle = m->handle;
    w->len = m->au->len;
    w->data = (uint8_t *)g_byte_array_free(m->au, FALSE);
    m->au = NULL;
    m->fu_open = false;
    dm_queue(s, w);
}

static void dm_depacketize(DmMod *m, const uint8_t *p, uint32_t len)
{
    uint8_t type;

    if (!len) {
        return;
    }
    if (!m->au) {
        m->au = g_byte_array_new();
    }
    type = p[0] & 0x1f;
    if (type >= 1 && type <= 23) {          /* NAL simple */
        g_byte_array_append(m->au, dm_startcode, 4);
        g_byte_array_append(m->au, p, len);
        m->fu_open = false;
    } else if (type == 24) {                /* STAP-A */
        uint32_t o = 1;

        while (o + 2 <= len) {
            uint32_t n = (p[o] << 8) | p[o + 1];

            o += 2;
            if (!n || o + n > len) {
                break;
            }
            g_byte_array_append(m->au, dm_startcode, 4);
            g_byte_array_append(m->au, p + o, n);
            o += n;
        }
        m->fu_open = false;
    } else if (type == 28 && len > 2) {     /* FU-A */
        if (p[1] & 0x80) {
            uint8_t hdr = (p[0] & 0xe0) | (p[1] & 0x1f);

            g_byte_array_append(m->au, dm_startcode, 4);
            g_byte_array_append(m->au, &hdr, 1);
            m->fu_open = true;
        }
        if (m->fu_open) {
            g_byte_array_append(m->au, p + 2, len - 2);
        }
        if (p[1] & 0x40) {
            m->fu_open = false;
        }
    }
}

/*
 * H26xDecChanInput: el búfer agregado del Packer (doc 24 §4.2): por paquete
 * be32 N = roundup4(len), PacketDescT (BE), hueco hasta +0x1B4 y el
 * payload; termina con un 0.  Si N no casa con el len, se tira el resto.
 */
static void dm_dec_input(HdxDavinciState *s, DmMod *m, const uint8_t *p,
                         uint32_t len)
{
    uint32_t o = 0;

    while (o + 4 <= len) {
        uint32_t n = ldl_be_p(p + o), plen;
        const uint8_t *desc = p + o + 4;

        if (!n) {
            return;
        }
        if (o + 4 + PKT_SPAN + (uint64_t)n > len) {
            break;
        }
        plen = ldl_be_p(desc + PKT_LEN);
        if (n != ((plen + 3) & ~3u)) {
            break;
        }
        dm_depacketize(m, desc + PKT_SPAN, plen);
        if (ldl_be_p(desc + PKT_FLAGS) & 1) {     /* marker: fin de imagen */
            dm_au_submit(s, m);
        }
        o += 4 + PKT_SPAN + n;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "%s: H26xDecoder: búfer de paquetes "
                  "inválido en +0x%x\n", s->name, o);
}

/* Un registro {phys, len} del anillo de datos: el mensaje "Input" */
static void dm_data_msg(HdxDavinciState *s, uint32_t phys, uint32_t len)
{
    uint8_t *b = dm_ddr(s, phys, len);
    char hdr[IN_HDR + 1], func[16];
    unsigned tag, prio, handle;
    uint32_t desclen, pdata, ptr, plen, owner, src, off;
    DmMod *m;

    if (!b || len < IN_HDR + 0x40) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: ipcd: registro inválido "
                      "{0x%08x, %u}\n", s->name, phys, len);
        return;
    }
    memcpy(hdr, b, IN_HDR);
    hdr[IN_HDR] = '\0';
    if (sscanf(hdr, "%x %u CALL %15s %x", &tag, &prio, func, &handle) != 4 ||
        strcmp(func, "Input")) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: ipcd: cabecera \"%.40s\"\n",
                      s->name, hdr);
        return;
    }
    /* swapBuf: el BufT viene big-endian del proc 0 */
    desclen = lduw_be_p(b + IN_HDR + BUFT_DESCLEN);
    pdata = ldl_be_p(b + IN_HDR + BUFT_PDATA);
    ptr = ldl_be_p(b + IN_HDR + BUFT_PTR);
    plen = ldl_be_p(b + IN_HDR + BUFT_LEN);
    src = ldl_be_p(b + IN_HDR + BUFT_SRCBUF);
    owner = ldl_be_p(b + IN_HDR + BUFT_OWNER);
    off = IN_HDR + desclen + (ptr - pdata);
    trace_hdx_davinci_input(s->name, handle, phys, plen);

    m = dm_mod(s, handle);
    if (m && m->kind == K_DEC && m->state == 2 && m->enabled && m->running &&
        off <= len && plen <= len - off) {
        dm_dec_input(s, m, b + off, plen);
    }
    /* el canal libera el búfer: ProxyReturnBuf (retenido si el DSP va lleno) */
    if (dm_queued(s) >= DM_MAX_QUEUED) {
        g_array_append_val(s->deferred, owner);
        g_array_append_val(s->deferred, src);
    } else {
        dm_return_buf(s, owner, src);
    }
}

/* ---------------------------------------------------------------------- */
/* El RPC: los servidores                                                  */

typedef struct DmCall {
    HdxDavinciState *s;
    DmMod *m;
    const char *args;
    GString *res;       /* el resultado (lo que va encima de los args) */
} DmCall;

static int dm_ints(const char *args, int *v, int n)
{
    int i = 0;
    char *end;

    while (i < n) {
        long x = strtol(args, &end, 0);

        if (end == args) {
            break;
        }
        v[i++] = x;
        args = end;
    }
    return i;
}

static void fn_init(DmCall *c)
{
    char name[32];
    int inst;
    unsigned owner;

    if (sscanf(c->args, "%31s %d %x", name, &inst, &owner) < 2 ||
        strcmp(name, c->m->name)) {
        g_string_append(c->res, "-1");
        return;
    }
    c->m->inst = inst;
    c->m->inited = true;
    g_string_append(c->res, "0");
}

static void fn_change_state(DmCall *c)
{
    HdxDavinciState *s = c->s;
    DmMod *m = c->m;
    int st = 0;

    dm_ints(c->args, &st, 1);
    g_string_append(c->res, "0");
    if (st == 1 || st == 2) {
        if (m->state == 2) {
            return;
        }
        switch (m->kind) {
        case K_VOUT:
            dm_vout_open(s, m);
            break;
        case K_DEC:
            /*
             * H26xDecChanSetState(Opening): H.264/RTV -> RESMGR_IMPL_TXN,
             * VD_Initialize ... VD_SetAlgorithmOptions(maxW, maxH, level)
             * por PLCMV (doc 24 §4.1).  Sin algoritmo o sin tamaño máximo
             * el DSP no arranca.
             */
            dm_set_state(s, m, 1);
            if (m->algorithm != 3 && m->algorithm != 6) {
                dm_printf(s, "H26xDecChanSetState: algorithm %d not "
                          "supported by TXN", m->algorithm);
                return;
            }
            if (m->maxw <= 0 || m->maxh <= 0) {
                dm_printf(s, "VD_SetAlgorithmOptions: bad size %dx%d",
                          m->maxw, m->maxh);
                return;
            }
            m->running = true;
            m->dw = m->dh = 0;
            dm_printf(s, "PLCMVD: decoder started (%dx%d max)", m->maxw,
                      m->maxh);
            dm_set_state(s, m, 2);
            /* kNeedFastUpdate: que el emisor mande un IDR */
            dm_call(s, 0, "CallCallbacks", m->cookie, "9 0 0 0 0 0");
            break;
        default:
            dm_set_state(s, m, 2);
            break;
        }
    } else if (st == 0 || st == 3) {
        if (m->kind == K_VOUT) {
            dm_vout_close(s, m);
            return;
        }
        if (m->kind == K_DEC && m->running) {
            m->running = false;
            if (m->au) {
                g_byte_array_set_size(m->au, 0);
            }
            dm_queue_reset(s, m->handle);
        }
        dm_set_state(s, m, 0);
    }
}

static void fn_get_state(DmCall *c)
{
    g_string_append_printf(c->res, "0 %d", c->m->state);
}

static void fn_set_enable(DmCall *c)
{
    int on = 0;

    dm_ints(c->args, &on, 1);
    c->m->enabled = on != 0;
    g_string_append(c->res, "0");
}

static void fn_add_output(DmCall *c)
{
    unsigned h = 0;
    int proc = -1;

    if (sscanf(c->args, "%x %d", &h, &proc) < 1) {
        g_string_append(c->res, "-1");
        return;
    }
    if (proc != (int)c->s->procnum) {
        /* DummyOutputChan hacia otro procesador: no se modela */
        dm_printf(c->s, "AddOutput: %s -> proc %d not supported in the "
                  "emulator", c->m->name, proc);
    } else if (c->m->nout < (int)ARRAY_SIZE(c->m->out)) {
        c->m->out[c->m->nout++] = h;
    }
    g_string_append(c->res, "0");
}

static void fn_delete_output(DmCall *c)
{
    unsigned h = 0;

    sscanf(c->args, "%x", &h);
    for (int i = 0; i < c->m->nout; i++) {
        if (c->m->out[i] == h) {
            c->m->out[i] = c->m->out[--c->m->nout];
            break;
        }
    }
    g_string_append(c->res, "0");
}

static void fn_set_out_fmt(DmCall *c)
{
    int v[NFMT] = { 0 };

    if (dm_ints(c->args, v, NFMT) != NFMT) {
        g_string_append(c->res, "-1");
        return;
    }
    memcpy(c->m->fmt, v, sizeof(v));
    g_string_append(c->res, "0");
}

static void fn_set_in_fmt(DmCall *c)
{
    int v[NFMT] = { 0 };

    if (dm_ints(c->args, v, NFMT) != NFMT) {
        g_string_append(c->res, "-1");
        return;
    }
    memcpy(c->m->infmt, v, sizeof(v));
    g_string_append(c->res, "0");
}

static void dm_put_fmt(GString *res, const int *f)
{
    static const int def[NFMT] = {
        0, 1920, 1080, 1080, 1920, 1080, 0, 0, 1920, 1920, 0, 0, 0, 16, 3,
        0, 0, 0, 0, 0, 0,
    };

    if (!f[1]) {
        f = def;
    }
    g_string_append(res, "0");
    for (int i = 0; i < NFMT; i++) {
        g_string_append_printf(res, " %d", f[i]);
    }
}

static void fn_get_out_fmt(DmCall *c)
{
    dm_put_fmt(c->res, c->m->fmt);
}

static void fn_get_in_fmt(DmCall *c)
{
    dm_put_fmt(c->res, c->m->infmt);
}

static void fn_set_io_params(DmCall *c)
{
    dm_ints(c->args, c->m->iop, 6);
    g_string_append(c->res, "0");
}

static void fn_set_hw_parms(DmCall *c)
{
    int v[6] = { 0 };

    dm_ints(c->args, v, 6);
    if (v[5] > DM_VOUT_MAXBUFS) {
        v[5] = DM_VOUT_MAXBUFS;
    }
    memcpy(c->m->hw, v, sizeof(v));
    g_string_append(c->res, "0");
}

static void fn_set_display(DmCall *c)
{
    DmMod *m = c->m;
    int st = 0;

    dm_ints(c->args, &st, 1);
    dm_printf(c->s, "VideoOutSetDisplay: Setting display with state %d", st);
    if (m->vpif_open && (st == 1 || st == 2 || st == 3)) {
        int idx = (m->vcur + 1) % m->nvbuf;

        dm_vpif_paint(c->s, m, m->vbuf[idx], st);
        dm_vpif_show(c->s, m, idx);
    }
    g_string_append(c->res, "0");
}

static void fn_set_algorithm(DmCall *c)
{
    dm_ints(c->args, &c->m->algorithm, 1);
    g_string_append(c->res, "0");
}

static void fn_get_algorithm(DmCall *c)
{
    g_string_append_printf(c->res, "0 %d", c->m->algorithm);
}

static void fn_set_max_fmt(DmCall *c)
{
    int v[2] = { 0, 0 };

    dm_ints(c->args, v, 2);
    c->m->maxw = v[0];
    c->m->maxh = v[1];
    g_string_append(c->res, "0");
}

static void fn_get_freeze(DmCall *c)
{
    g_string_append(c->res, "0 0");
}

/* Las que guardan su argumento y devuelven 0 */
static void fn_ok(DmCall *c)
{
    g_string_append(c->res, "0");
}

static void fn_zero_value(DmCall *c)
{
    g_string_append(c->res, "0 0");
}

/* Las tablas de funciones (doc 24 §3.5): nombre, clases que la tienen */
static const struct {
    const char *name;
    unsigned kinds;
    void (*fn)(DmCall *c);
} dm_funcs[] = {
    /* Mod / Chan */
    { "Exit",               K_ALL, fn_ok },
    { "ChangeState",        K_ALL, fn_change_state },
    { "GetState",           K_ALL, fn_get_state },
    { "SetEnable",          K_ALL, fn_set_enable },
    { "AddOutput",          K_ALL, fn_add_output },
    { "DeleteOutput",       K_ALL, fn_delete_output },
    { "SetFormat",          K_ALL, fn_ok },
    { "GetFormat",          K_ALL, fn_zero_value },
    { "SetRate",            K_ALL, fn_ok },
    { "SetPassThrough",     K_ALL, fn_ok },
    { "Backlog",            K_ALL, fn_zero_value },
    { "FwdLatency",         K_ALL, fn_zero_value },
    { "RevLatency",         K_ALL, fn_zero_value },
    { "Flush",              K_ALL, fn_ok },
    { "GetStats",           K_ALL, fn_zero_value },
    { "SetAssocChan",       K_ALL, fn_ok },
    { "SetLoopback",        K_ALL, fn_ok },
    { "SetDualLoopback",    K_ALL, fn_ok },
    { "UseBufPool",         K_ALL, fn_ok },
    { "SetFreeBufParms",    K_ALL, fn_ok },
    { "SetBufPoolLimit",    K_ALL, fn_ok },
    { "SetProxyBufLimit",   K_ALL, fn_ok },
    { "SetPropagate",       K_ALL, fn_ok },
    { "GetPropagate",       K_ALL, fn_zero_value },
    { "SetWorkTask",        K_ALL, fn_ok },
    /* VideoChan */
    { "SetInputFormat",     K_ALL, fn_set_in_fmt },
    { "SetOutputFormat",    K_ALL, fn_set_out_fmt },
    { "GetInputFormat",     K_ALL, fn_get_in_fmt },
    { "GetOutputFormat",    K_ALL, fn_get_out_fmt },
    { "SetFrameRate",       K_ALL, fn_ok },
    { "VideoUseBufPool",    K_ALL, fn_ok },
    /* VideoIOChan */
    { "SetIOParams",        K_VOUT | K_VIN, fn_set_io_params },
    { "Restart",            K_VOUT | K_VIN, fn_ok },
    /* VideoOutChan */
    { "SetDynamicDriverFlag", K_VOUT, fn_ok },
    { "SetDisplay",         K_VOUT, fn_set_display },
    { "SetHwParms",         K_VOUT, fn_set_hw_parms },
    /* VideoCodecChan */
    { "SetClassification",  K_DEC | K_ENC, fn_ok },
    { "GetClassification",  K_DEC | K_ENC, fn_zero_value },
    { "SetAlgorithm",       K_DEC | K_ENC, fn_set_algorithm },
    { "GetAlgorithm",       K_DEC | K_ENC, fn_get_algorithm },
    { "SetProfileIdc",      K_DEC | K_ENC, fn_ok },
    { "SetBFrameFlag",      K_DEC | K_ENC, fn_ok },
    { "GetLevelID",         K_DEC | K_ENC, fn_zero_value },
    { "GetSrcFormat",       K_DEC | K_ENC, fn_zero_value },
    { "SetMaxCodingFormat", K_DEC | K_ENC, fn_set_max_fmt },
    { "SetDebugMode",       K_DEC | K_ENC, fn_ok },
    { "GetBitRate",         K_DEC | K_ENC, fn_zero_value },
    { "GetActualBitRate",   K_DEC | K_ENC, fn_zero_value },
    { "GetFrameRate",       K_DEC | K_ENC, fn_zero_value },
    { "GetActualFrameRate", K_DEC | K_ENC, fn_zero_value },
    { "SetConcealmentMode", K_DEC | K_ENC, fn_ok },
    { "GetConcealmentMode", K_DEC | K_ENC, fn_zero_value },
    { "SetSectionMode",     K_DEC | K_ENC, fn_ok },
    { "GetSectionMode",     K_DEC | K_ENC, fn_zero_value },
    { "SetCurrentSection",  K_DEC | K_ENC, fn_ok },
    { "GetCurrentSection",  K_DEC | K_ENC, fn_zero_value },
    /* H26xCodecDec */
    { "GetFreezeState",     K_DEC, fn_get_freeze },
    { "SetFreezeState",     K_DEC, fn_ok },
    { "SetDivergencePeriod", K_DEC, fn_ok },
    /* ImgProc (y HwFormatConv, que hereda de ImgProc) */
    { "SetPassThroughMode", K_IMG | K_FC, fn_ok },
    { "GetPassThroughMode", K_IMG | K_FC, fn_zero_value },
    { "SetIMParameters",    K_IMG | K_FC, fn_ok },
    { "SetMinResParameters", K_IMG | K_FC, fn_ok },
    /* HwFormatConv */
    { "setOutputBuffer",    K_FC, fn_ok },
    { "setFCType",          K_FC, fn_ok },
    { "setBaseFrameRate",   K_FC, fn_ok },
};

/* gProxyRPCFuncTable (doc 24 §3.5).  Devuelve false si no hay respuesta. */
static bool dm_proxy_rpc(HdxDavinciState *s, const char *func,
                         const char *args, GString *res)
{
    if (!strcmp(func, "ProxyAllocMod")) {
        unsigned cookie;
        char name[32];
        int inst = 0;

        if (sscanf(args, "%x %31s %d", &cookie, name, &inst) < 2) {
            g_string_append(res, "0x0");
            return true;
        }
        for (unsigned i = 0; i < ARRAY_SIZE(dm_moddb); i++) {
            if (strcmp(name, dm_moddb[i].name)) {
                continue;
            }
            for (int j = 0; j < DM_MAX_MODS; j++) {
                DmMod *m = &s->mods[j];

                if (m->used) {
                    continue;
                }
                memset(m, 0, sizeof(*m));
                m->used = true;
                m->handle = s->next_handle;
                s->next_handle += ROUND_UP(dm_moddb[i].size + 8, 16);
                m->cookie = cookie;
                m->kind = dm_moddb[i].kind;
                m->inst = inst;
                pstrcpy(m->name, sizeof(m->name), name);
                g_string_append_printf(res, "0x%x", m->handle);
                return true;
            }
            break;
        }
        dm_printf(s, "ProxyAllocModServer: can't clone %s", name);
        g_string_append(res, "0x0");
    } else if (!strcmp(func, "ProxyFreeMod")) {
        /* el handle va en la cabecera: lo resuelve el llamador */
        g_string_append(res, "0");
    } else if (!strcmp(func, "ProxyAllocMem")) {
        int size = 0, type = 0;

        sscanf(args, "%d %d", &size, &type);
        g_string_append_printf(res, "0x%x",
                               size > 0 ? dm_cmem_alloc(s, size) : 0);
    } else if (!strcmp(func, "ProxyFreeMem")) {
        unsigned addr = 0;

        sscanf(args, "%x", &addr);
        g_string_append(res, dm_cmem_free(s, addr) ? "0" : "-1");
    } else if (!strcmp(func, "ProxyBacklog")) {
        g_string_append(res, "0");
    } else if (!strcmp(func, "ProxyAddMod")) {
        g_string_append(res, "0");
    } else if (!strcmp(func, "ProxyReturnBuf")) {
        return false;           /* sin respuesta */
    } else {
        dm_printf(s, "unknown remote function:%s", func);
        g_string_append(res, "-25");
    }
    return true;
}

/*
 * ProxyReadComplete + ProxyProcessCallMsg + ProxySendReply: el resultado
 * se escribe encima de los argumentos (el espacio detrás del handle se
 * conserva; si no lo hay, el resultado queda pegado al handle) y el
 * mensaje vuelve con "RETN" (doc 24 §3.2-3.3, doc 26 §3).
 */
static void dm_ctl_msg(HdxDavinciState *s, char *msg)
{
    char kind[8], func[64];
    unsigned tag, handle;
    int prio, pos = 0;
    g_autoptr(GString) res = g_string_new(NULL);
    g_autoptr(GString) reply = NULL;
    bool answer = true;

    trace_hdx_davinci_rx(s->name, msg);
    if (sscanf(msg, "%x %d %7s %63s %x%n", &tag, &prio, kind, func, &handle,
               &pos) != 5) {
        return;                 /* ProxyParseMsg: menos de 5 campos */
    }
    if (strcmp(kind, "CALL")) {
        return;                 /* un RETN del host: nada que esperar */
    }
    if (msg[pos] == ' ') {
        pos++;
    }

    if (!strncmp(func, "Proxy", 5)) {
        answer = dm_proxy_rpc(s, func, msg + pos, res);
        if (!strcmp(func, "ProxyFreeMod")) {
            DmMod *m = dm_mod(s, handle);

            if (m) {
                dm_mod_free(s, m);
            }
        }
    } else {
        DmMod *m = dm_mod(s, handle);
        unsigned i = 0;

        if (m && (m->inited || !strcmp(func, "Init"))) {
            if (!strcmp(func, "Init")) {
                DmCall c = { s, m, msg + pos, res };

                fn_init(&c);
                goto reply;
            }
            for (i = 0; i < ARRAY_SIZE(dm_funcs); i++) {
                if (!strcmp(func, dm_funcs[i].name) &&
                    (dm_funcs[i].kinds & m->kind)) {
                    DmCall c = { s, m, msg + pos, res };

                    dm_funcs[i].fn(&c);
                    goto reply;
                }
            }
        }
        dm_printf(s, "unknown remote function:%s", func);
        g_string_append(res, "-25");
    }
reply:
    if (!answer) {
        return;
    }
    reply = g_string_new_len(msg, pos);
    if (reply->len >= 15) {
        memcpy(reply->str + 11, "RETN", 4);
    }
    g_string_append(reply, res->str);
    dm_send(s, reply->str);
}

/* armipc: el handler de la IRQ PCI y la lectura de los anillos propios */
static void dm_ipc_bh(void *opaque)
{
    HdxDavinciState *s = opaque;
    uint8_t *ctl, *data;

    if (s->stage != DM_UP) {
        return;
    }
    /*
     * check_global_semaphores(ProcessorNum): si ev_send_queue[n] no está
     * vacía armipc incrementa enteros en direcciones sacadas de ahí
     * (doc 24 §2.10).  Con el Semaphore_struct a cero no pasa nada.
     */
    if (s->sem) {
        uint32_t r = dm_host_rd32(s, s->sem + SEM_EVQ(s->procnum));
        uint32_t w = dm_host_rd32(s, s->sem + SEM_EVQ(s->procnum) + 4);

        if (r != w) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: ev_send_queue[%u] no vacía "
                          "(%u != %u): armipc escribiría en direcciones "
                          "arbitrarias\n", s->name, s->procnum, r, w);
        }
    }

    ctl = dm_ddr(s, DM_RING_CTL, RB_HDR + RB_ENTRIES * RB_CTL_SIZE);
    data = dm_ddr(s, DM_RING_DATA, RB_HDR + RB_ENTRIES * RB_DATA_SIZE);
    for (int guard = 0; guard < 4 * RB_ENTRIES; guard++) {
        uint8_t *slot = ctl + RB_HDR + s->ctl_rd * RB_CTL_SIZE;
        uint32_t len = ldl_le_p(slot);
        char msg[RB_CTL_SIZE];
        bool any = false;

        if (len) {
            len = MIN(len, RB_CTL_SIZE - 4);
            memcpy(msg, slot + 4, len);
            msg[len] = '\0';
            stl_le_p(slot, 0);
            s->ctl_rd = (s->ctl_rd + 1) % RB_ENTRIES;
            stl_le_p(ctl + 0x80, s->ctl_rd);
            dm_ctl_msg(s, msg);
            any = true;
        }
        slot = data + RB_HDR + s->data_rd * RB_DATA_SIZE;
        len = ldl_le_p(slot);
        if (len) {
            /* modo 2: sólo los 8 B del descriptor */
            uint32_t phys = ldl_le_p(slot + 4), dlen = ldl_le_p(slot + 8);

            stl_le_p(slot, 0);
            s->data_rd = (s->data_rd + 1) % RB_ENTRIES;
            stl_le_p(data + 0x80, s->data_rd);
            if (len == 8) {
                dm_data_msg(s, phys, dlen);
            }
            any = true;
        }
        if (!any) {
            break;
        }
    }
}

/* ---------------------------------------------------------------------- */
/* El arranque                                                             */

static void dm_set_stage(HdxDavinciState *s, DmStage st)
{
    s->stage = st;
    trace_hdx_davinci_stage(s->name, st);
}

/* El UBL: el entry point en la RAM del ARM y su cabecera */
static bool dm_ubl_valid(HdxDavinciState *s)
{
    uint8_t *ram = memory_region_get_ram_ptr(&s->armram);
    uint32_t entry = ldl_le_p(ram + DM_BOOT_ADDR_REG);

    if (entry < DM_UBL_OFF || entry + 8 > DM_BOOT_ADDR_REG) {
        return false;
    }
    return ldl_le_p(ram + entry) == DM_AIS_MAGIC ||
           ldl_le_p(ram + entry + 4) == DM_AIS_MAGIC;
}

/* U-Boot, el uImage (cabecera y datos con su CRC) y el rootfs */
static const char *dm_images_invalid(HdxDavinciState *s)
{
    uint8_t *ub = dm_ddr(s, DM_ADDR_UBOOT, 4);
    uint8_t *ki = dm_ddr(s, DM_ADDR_KERNEL, 64);
    uint8_t *fs = dm_ddr(s, DM_ADDR_ROOTFS, 2);
    uint8_t hdr[64];
    uint32_t size;

    if ((ldl_le_p(ub) & 0xff000000) != 0xea000000) {
        return "U-Boot (0x81080000) no es código ARM";
    }
    if (ldl_be_p(ki) != 0x27051956) {
        return "Wrong Image Format (0x80800000)";
    }
    memcpy(hdr, ki, 64);
    memset(hdr + 4, 0, 4);
    if ((uint32_t)crc32(0, hdr, 64) != (uint32_t)ldl_be_p(ki + 4)) {
        return "Bad Header Checksum";
    }
    size = ldl_be_p(ki + 12);
    if (!dm_ddr(s, DM_ADDR_KERNEL + 64, size) ||
        (uint32_t)crc32(0, ki + 64, size) != (uint32_t)ldl_be_p(ki + 24)) {
        return "Bad Data CRC";
    }
    if (ki[29] != 2 || ki[30] != 2) {
        return "Unsupported Architecture / not a kernel";
    }
    if (fs[0] != 0x1f || fs[1] != 0x8b) {
        return "el rootfs (0x82000000) no es un gzip";
    }
    return NULL;
}

/* Los anillos de recepción que armipc reserva en su DDR (rb_open) */
static void dm_ring_init(HdxDavinciState *s, uint32_t addr, uint32_t nsize)
{
    uint8_t *r = dm_ddr(s, addr, RB_HDR + RB_ENTRIES * nsize);

    memset(r, 0, RB_HDR + RB_ENTRIES * nsize);
    stl_le_p(r + 0x100, RB_ENTRIES);
    stl_le_p(r + 0x104, nsize);
    stl_le_p(r + 0x10C, RB_ENTRIES - 1);
    stl_le_p(r + 0x110, addr - DM_DDR_BASE);
    stl_le_p(r + 0x114, RB_HDR + RB_ENTRIES * nsize);
}

/* ---------------------------------------------------------------------- */
/* El stack TI: el arranque PCI de TI, el buzón de /init y rcS             */

/* PCI_INTA: estado AND habilitación (PCIHINTSET), nivel bajo en el pin */
static void dm_update_inta(HdxDavinciState *s)
{
    pci_set_irq(&s->parent_obj, !!(s->pci_regs[DM_PCISTATSET / 4] &
                                   s->pci_regs[DM_PCIHINTSET / 4]));
}

/* El ARM levanta SOFT_INT1 (PCISTATSET): la INTA si el host la habilitó */
static void dm_arm_soft_int1(HdxDavinciState *s)
{
    s->pci_regs[DM_PCISTATSET / 4] |= DM_SOFT_INT1;
    s->hp_irqs++;
    dm_update_inta(s);
}

/*
 * El ARM escribe en el bus PCI por sus ventanas salientes: la dirección
 * 0x30000000 + n * 8 MiB + d va al bus PCIADDSUBn + d (doc 24 §2.4).
 */
static void dm_arm_pci_write(HdxDavinciState *s, uint32_t arm,
                             const void *buf, uint32_t len)
{
    const uint8_t *p = buf;

    while (len) {
        uint32_t off = arm - DM_PCI_WIN_BASE;
        uint32_t n = off / DM_PCI_WIN_SIZE, in = off % DM_PCI_WIN_SIZE;
        uint32_t chunk = MIN(len, DM_PCI_WIN_SIZE - in);

        if (arm < DM_PCI_WIN_BASE || n >= 32) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: escritura del ARM fuera de "
                          "las ventanas PCI: 0x%08x\n", s->name, arm);
            return;
        }
        dm_bme_off(s);
        pci_dma_write(&s->parent_obj,
                      (s->pci_regs[DM_PCIADDSUB(n) / 4] &
                       ~(DM_PCI_WIN_SIZE - 1)) + in, p, chunk);
        p += chunk;
        arm += chunk;
        len -= chunk;
    }
}

/* ---- hdxmbox: el buzón de /init, rcS y test-ti.sh ---- */

static uint8_t *dm_mbox(HdxDavinciState *s, bool init)
{
    uint8_t *m = dm_ddr(s, DM_TI_MBOX, DM_TI_MBOX_SIZE);

    if (init || ldl_le_p(m) != DM_TI_MAGIC) {
        memset(m, 0, DM_TI_MBOX_SIZE);
        stl_le_p(m, DM_TI_MAGIC);
    }
    return m;
}

static void dm_mbox_count(uint8_t *m)
{
    stl_le_p(m + 0x10, ldl_le_p(m + 0x10) + 1);
}

static void dm_mbox_stage(HdxDavinciState *s, uint32_t stage, uint32_t rc)
{
    uint8_t *m = dm_mbox(s, false);

    stl_le_p(m + 4, stage);
    stl_le_p(m + 8, rc);
    dm_mbox_count(m);
}

static void G_GNUC_PRINTF(2, 3) dm_mbox_log(HdxDavinciState *s,
                                            const char *fmt, ...)
{
    g_autofree char *text = NULL;
    uint8_t *m = dm_mbox(s, false);
    uint32_t len = ldl_le_p(m + 0xc);
    size_t l;
    va_list ap;

    va_start(ap, fmt);
    text = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    trace_hdx_davinci_printf(s->name, text);
    l = strlen(text);
    if (len + l + 2 < DM_TI_MBOX_SIZE - DM_TI_MBOX_LOG) {
        memcpy(m + DM_TI_MBOX_LOG + len, text, l);
        len += l;
        m[DM_TI_MBOX_LOG + len++] = '\n';
        stl_le_p(m + 0xc, len);
    }
    dm_mbox_count(m);
}

/* ---- hdx_pcicon: la consola del kernel por PCI ---- */

/* postcore_initcall: CONINFO dice dónde está el anillo en la RAM del host */
static void dm_con_init(HdxDavinciState *s)
{
    uint8_t *ci = dm_ddr(s, DM_TI_CONINFO, 0x20);
    uint32_t bus = ldl_le_p(ci + 8), len = ldl_le_p(ci + 12);
    uint32_t win = ldl_le_p(ci + 16), base = bus & ~(DM_PCI_WIN_SIZE - 1);
    uint32_t v;

    s->con_arm = 0;
    if (ldl_le_p(ci) != DM_CONINFO_MAGIC || ldl_le_p(ci + 4) != 1 ||
        win > 30 || len <= DM_CON_DATA || (bus & 0xfff) ||
        (bus & (DM_PCI_WIN_SIZE - 1)) + len > 2 * DM_PCI_WIN_SIZE) {
        return;
    }
    for (s->con_size = 1; s->con_size * 2 <= len - DM_CON_DATA;) {
        s->con_size *= 2;
    }
    s->pci_regs[DM_PCIADDSUB(win) / 4] = base;
    s->pci_regs[DM_PCIADDSUB(win + 1) / 4] = base + DM_PCI_WIN_SIZE;
    s->con_arm = DM_PCI_WIN_BASE + win * DM_PCI_WIN_SIZE + (bus - base);
    s->con_wr = 0;
    v = 0;
    dm_arm_pci_write(s, s->con_arm, &v, 4);
    v = cpu_to_le32(1);
    dm_arm_pci_write(s, s->con_arm + 8, &v, 4);
    v = cpu_to_le32(s->con_size);
    dm_arm_pci_write(s, s->con_arm + 12, &v, 4);
    v = cpu_to_le32(DM_CON_MAGIC);
    dm_arm_pci_write(s, s->con_arm + 4, &v, 4);
}

/* printk: al __log_buf no (ya está el texto del arranque) y a la consola */
static void G_GNUC_PRINTF(2, 3) dm_klog(HdxDavinciState *s, const char *fmt,
                                        ...)
{
    g_autofree char *text = NULL;
    const char *p;
    size_t n;
    uint32_t v;
    va_list ap;

    va_start(ap, fmt);
    text = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    if (!s->con_arm) {
        return;
    }
    for (p = text, n = strlen(text); n;) {
        uint32_t o = s->con_wr & (s->con_size - 1);
        uint32_t c = MIN(n, s->con_size - o);

        dm_arm_pci_write(s, s->con_arm + DM_CON_DATA + o, p, c);
        p += c;
        n -= c;
        s->con_wr += c;
    }
    v = cpu_to_le32(s->con_wr);
    dm_arm_pci_write(s, s->con_arm, &v, 4);
}

/* ---- las imágenes, como las ve U-Boot ---- */

/* Un uImage de U-Boot 1.2: firma, CRC de cabecera y de datos, ARM, tipo */
static const char *dm_uimage_check(HdxDavinciState *s, uint32_t addr,
                                   uint8_t type, uint32_t *size)
{
    uint8_t *h = dm_ddr(s, addr, 64);
    uint8_t hdr[64];
    uint32_t sz;

    if (!h || ldl_be_p(h) != 0x27051956) {
        return "Wrong Image Format";
    }
    memcpy(hdr, h, 64);
    memset(hdr + 4, 0, 4);
    /* ldl_be_p() es int: sin el cast un CRC >= 2^31 no coincide nunca */
    if ((uint32_t)crc32(0, hdr, 64) != (uint32_t)ldl_be_p(h + 4)) {
        return "Bad Header Checksum";
    }
    sz = ldl_be_p(h + 12);
    if (!dm_ddr(s, addr + 64, sz) ||
        (uint32_t)crc32(0, h + 64, sz) != (uint32_t)ldl_be_p(h + 24)) {
        return "Bad Data CRC";
    }
    if (h[29] != 2 || h[30] != type) {
        return "Unsupported Architecture / wrong image type";
    }
    *size = sz;
    return NULL;
}

/* ¿El host dejó las imágenes donde las pone el arranque PCI de TI? */
static bool dm_ti_layout(HdxDavinciState *s)
{
    return ldl_be_p(dm_ddr(s, DM_TI_ADDR_KERNEL, 4)) == 0x27051956 ||
           ldl_be_p(dm_ddr(s, DM_TI_ADDR_SCRIPT, 4)) == 0x27051956;
}

static const char *dm_ti_images_invalid(HdxDavinciState *s)
{
    static const char autoscr[] = "autoscr 0x82080000";
    static const char bootm[] = "bootm 0x82100000 0x82800000";
    uint8_t *ub = dm_ddr(s, DM_ADDR_UBOOT, 256 * KiB);
    uint8_t *sc, *k;
    uint32_t size, o;
    const char *why, *a, *b;
    g_autofree char *text = NULL;

    if ((ldl_le_p(ub) & 0xff000000) != 0xea000000) {
        return "U-Boot (0x81080000) no es código ARM";
    }
    /* el bootcmd del U-Boot PCI de TI (con el de Polycom no hay script) */
    if (!memmem(ub, 256 * KiB, autoscr, sizeof(autoscr) - 1)) {
        return "el U-Boot de 0x81080000 no corre el script de 0x82080000";
    }
    why = dm_uimage_check(s, DM_TI_ADDR_SCRIPT, 6, &size);
    if (why) {
        return why;
    }
    /* autoscr: la lista de largos (be32, termina en 0) y el texto */
    sc = dm_ddr(s, DM_TI_ADDR_SCRIPT + 64, size);
    for (o = 0; o + 4 <= size && ldl_be_p(sc + o); o += 4) {
        /* nada */
    }
    o += 4;
    if (o >= size) {
        return "script vacío";
    }
    text = g_strndup((const char *)sc + o, size - o);
    if (!strstr(text, bootm)) {
        return "el script no hace bootm 0x82100000 0x82800000";
    }
    g_free(s->ti_bootargs);
    s->ti_bootargs = NULL;
    a = strstr(text, "setenv bootargs '");
    if (a) {
        a += strlen("setenv bootargs '");
        b = strchr(a, '\'');
        s->ti_bootargs = g_strndup(a, b ? b - a : strlen(a));
    }
    why = dm_uimage_check(s, DM_TI_ADDR_KERNEL, 2, &size);
    if (why) {
        return why;
    }
    k = dm_ddr(s, DM_TI_ADDR_KERNEL, 64);
    memcpy(s->ti_kname, k + 32, 32);
    s->ti_kname[32] = '\0';
    why = dm_uimage_check(s, DM_TI_ADDR_RAMDISK, 3, &size);
    if (why) {
        return why;
    }
    k = dm_ddr(s, DM_TI_ADDR_RAMDISK + 64, 2);
    if (k[0] != 0x1f || k[1] != 0x8b) {
        return "el ramdisk (0x82800000) no es un cpio.gz";
    }
    return NULL;
}

/* El valor de una opción "clave=valor" de los bootargs, o NULL */
static char *dm_ti_arg(HdxDavinciState *s, const char *key)
{
    g_auto(GStrv) v = g_strsplit(s->ti_bootargs ?: "", " ", -1);
    size_t kl = strlen(key);

    for (int i = 0; v[i]; i++) {
        if (!strncmp(v[i], key, kl) && v[i][kl] == '=') {
            return g_strdup(v[i] + kl + 1);
        }
    }
    return NULL;
}

/* U-Boot PCI de TI: autoscr 0x82080000 -> bootm 0x82100000 0x82800000 */
static void dm_ti_start(HdxDavinciState *s)
{
    g_autofree char *mode = NULL;
    g_autofree char *rtp = NULL;

    s->ti = true;
    mode = dm_ti_arg(s, "davinci_enc_mngr.ch0_mode");
    if (mode && strstr(mode, "1080")) {
        s->ti_vw = 1920;
        s->ti_vh = 1080;
    } else {
        s->ti_vw = 1280;                    /* 720P-60, el de Polycom */
        s->ti_vh = 720;
    }
    rtp = dm_ti_arg(s, "hdxrtp");
    s->ti_rtp_port = rtp ? atoi(rtp) : 0;
    dm_set_stage(s, DM_TI_KERNEL);
    timer_mod(s->boot_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->ti_boot_ms);
}

/* ---- hdxpci.ko: la red IP sobre PCI, del lado del ARM (doc 33 §2) ---- */

static uint8_t *hp_dmctl(HdxDavinciState *s)
{
    return dm_ddr(s, HP_DMCTL, 0x1000);
}

static uint32_t hp_host_arm(HdxDavinciState *s, uint32_t off)
{
    return DM_PCI_WIN_BASE + HP_WIN * DM_PCI_WIN_SIZE +
           (s->hp_host_bus & (DM_PCI_WIN_SIZE - 1)) + off;
}

static void hp_host_wr32(HdxDavinciState *s, uint32_t off, uint32_t v)
{
    v = cpu_to_le32(v);
    dm_arm_pci_write(s, hp_host_arm(s, off), &v, 4);
}

static bool hp_carrier(HdxDavinciState *s)
{
    return s->hp_attached && s->hp_ifup &&
           ldl_le_p(hp_dmctl(s) + DMC_HOST_UP);
}

static uint32_t hp_room(HdxDavinciState *s)
{
    return s->hp_nslots -
           (s->hp_d2h_prod - ldl_le_p(hp_dmctl(s) + DMC_D2H_CONS));
}

/* Una trama al anillo D2H (la RAM del host): trama + len, luego el índice */
static void hp_put(HdxDavinciState *s, const uint8_t *f, size_t len)
{
    g_autofree uint8_t *b = g_malloc(HP_SLOT_HDR + len);
    uint32_t off = HP_RING + (s->hp_d2h_prod % s->hp_nslots) * s->hp_slot;

    stl_le_p(b, len);
    stl_le_p(b + 4, 0);
    memcpy(b + HP_SLOT_HDR, f, len);
    dm_arm_pci_write(s, hp_host_arm(s, off), b, HP_SLOT_HDR + len);
    s->hp_d2h_prod++;
    hp_host_wr32(s, HB_D2H_PROD, s->hp_d2h_prod);
    s->hp_tx++;
    dm_arm_soft_int1(s);
}

/* hard_start_xmit de hdxpci0 (con la cola del dispositivo delante) */
static void hp_output(void *opaque, const uint8_t *f, size_t len)
{
    HdxDavinciState *s = opaque;

    if (!hp_carrier(s) || len > s->hp_slot - HP_SLOT_HDR) {
        s->hp_drop++;
        return;
    }
    if (g_queue_is_empty(s->hp_backlog) && hp_room(s)) {
        hp_put(s, f, len);
        return;
    }
    if (g_queue_get_length(s->hp_backlog) < HP_BACKLOG) {
        g_queue_push_tail(s->hp_backlog, g_byte_array_append(
                              g_byte_array_new(), f, len));
    } else {
        s->hp_drop++;
    }
    if (!s->hp_stopped) {
        /* netif_stop_queue: que el host avise al liberar lugar */
        s->hp_stopped = true;
        hp_host_wr32(s, HB_D2H_STOP, 1);
    }
}

static void hp_backlog_clear(HdxDavinciState *s)
{
    GByteArray *b;

    while ((b = g_queue_pop_head(s->hp_backlog))) {
        g_byte_array_unref(b);
    }
}

static void hp_flush(HdxDavinciState *s)
{
    GByteArray *b;

    while (!g_queue_is_empty(s->hp_backlog) && hp_room(s) && hp_carrier(s)) {
        b = g_queue_pop_head(s->hp_backlog);
        hp_put(s, b->data, b->len);
        g_byte_array_unref(b);
    }
    if (s->hp_stopped && g_queue_is_empty(s->hp_backlog)) {
        s->hp_stopped = false;
        hp_host_wr32(s, HB_D2H_STOP, 0);
    }
}

static void hp_detach(HdxDavinciState *s)
{
    /* el ack que espera el host antes de liberar HOSTBUF */
    hp_host_wr32(s, HB_DM_UP, 0);
    hp_host_wr32(s, HB_MAGIC, 0);
    s->hp_attached = false;
    s->hp_stopped = false;
    hp_backlog_clear(s);
    dm_arm_soft_int1(s);
    dm_klog(s, "hdxpci: el PPC se fue (DMCTL sin magic)\n");
}

static void hp_attach(HdxDavinciState *s, const uint8_t *c)
{
    uint32_t n = ldl_le_p(c + DMC_NSLOTS), sz = ldl_le_p(c + DMC_SLOT_SIZE);
    uint32_t bus = ldl_le_p(c + DMC_HOST_BUS), len = ldl_le_p(c + DMC_HOST_LEN);

    if (!n || (n & (n - 1)) || n > 4096 || sz < 64 || sz > 64 * KiB ||
        (sz & 3) || (uint64_t)n * sz > HP_DMCTL + 0xF0000 - HP_H2D_RING ||
        len < HP_RING + n * sz || len > DM_PCI_WIN_SIZE || (bus & 0xfff)) {
        if (!s->hp_bad) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: hdxpci: DMCTL inválido "
                          "(nslots %u, slot %u, host 0x%08x+0x%x)\n",
                          s->name, n, sz, bus, len);
        }
        s->hp_bad = true;
        return;
    }
    s->hp_bad = false;
    s->hp_nslots = n;
    s->hp_slot = sz;
    s->hp_host_bus = bus;
    s->hp_host_len = len;
    s->hp_idx = ldl_le_p(c + DMC_IDX);
    memcpy(s->net.mac, c + DMC_DM_MAC, 6);
    /* las dos ventanas salientes, por si HOSTBUF cruza un límite de 8 MiB */
    s->pci_regs[DM_PCIADDSUB(HP_WIN) / 4] = bus & ~(DM_PCI_WIN_SIZE - 1);
    s->pci_regs[DM_PCIADDSUB(HP_WIN + 1) / 4] =
        (bus & ~(DM_PCI_WIN_SIZE - 1)) + DM_PCI_WIN_SIZE;
    /* los índices del host, por si el módulo se recarga */
    s->hp_h2d_cons = ldl_le_p(c + DMC_H2D_PROD);
    s->hp_d2h_prod = ldl_le_p(c + DMC_D2H_CONS);
    hp_host_wr32(s, HB_VERSION, 1);
    hp_host_wr32(s, HB_DM_UP, s->hp_ifup);
    hp_host_wr32(s, HB_D2H_PROD, s->hp_d2h_prod);
    hp_host_wr32(s, HB_H2D_CONS, s->hp_h2d_cons);
    hp_host_wr32(s, HB_D2H_STOP, 0);
    hp_host_wr32(s, HB_MAGIC, HB_MAGIC_VAL);
    s->hp_attached = true;
    dm_arm_soft_int1(s);
    dm_klog(s, "hdxpci: enganchado al PPC: idx %d, %u ranuras de %u B, HOSTBUF "
            "bus 0x%08x (ventanas %d/%d), MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
            s->hp_idx, n, sz, bus, HP_WIN, HP_WIN + 1, s->net.mac[0],
            s->net.mac[1], s->net.mac[2], s->net.mac[3], s->net.mac[4],
            s->net.mac[5]);
}

/* netif_rx de lo que dejó el host en H2D */
static void hp_rx(HdxDavinciState *s, const uint8_t *c)
{
    uint8_t *ring = dm_ddr(s, HP_H2D_RING, s->hp_nslots * s->hp_slot);
    uint32_t prod = ldl_le_p(c + DMC_H2D_PROD);
    unsigned n = 0;

    while (s->hp_h2d_cons != prod && n < s->hp_nslots) {
        uint8_t *slot = ring + (s->hp_h2d_cons % s->hp_nslots) * s->hp_slot;
        uint32_t len = ldl_le_p(slot);

        s->hp_h2d_cons++;
        n++;
        if (len < 14 || len > s->hp_slot - HP_SLOT_HDR || !s->hp_ifup) {
            s->hp_drop++;
            continue;
        }
        s->hp_rx++;
        hdx_dm_net_input(&s->net, slot + HP_SLOT_HDR, len);
    }
    if (n) {
        hp_host_wr32(s, HB_H2D_CONS, s->hp_h2d_cons);
        if (ldl_le_p(c + DMC_H2D_STOP)) {
            dm_arm_soft_int1(s);
        }
    }
}

/* El tasklet (doorbell) y el temporizador de cada tick del módulo */
static void hp_poll(HdxDavinciState *s)
{
    uint8_t *c;
    bool valid;

    if (!s->hp_loaded) {
        return;
    }
    c = hp_dmctl(s);
    valid = ldl_le_p(c + DMC_MAGIC) == DMC_MAGIC_VAL &&
            ldl_le_p(c + DMC_VERSION) == 1;
    if (s->hp_attached &&
        (!valid || ldl_le_p(c + DMC_HOST_BUS) != s->hp_host_bus)) {
        hp_detach(s);
    }
    if (!s->hp_attached && valid) {
        hp_attach(s, c);
    }
    if (!s->hp_attached) {
        return;
    }
    hp_rx(s, c);
    hp_flush(s);
}

static void hp_bh(void *opaque)
{
    hp_poll(opaque);
}

static void hp_tick(void *opaque)
{
    HdxDavinciState *s = opaque;

    hp_poll(s);
    if (s->hp_loaded) {
        timer_mod(s->hp_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + HP_TICK_MS);
    }
}

/* insmod hdxpci.ko: la IRQ 15 (SOFT_INT0) y la INTA (SOFT_INT1) */
static void hp_load(HdxDavinciState *s)
{
    s->hp_loaded = true;
    s->hp_idx = -1;
    s->pci_regs[DM_PCIBINTSET / 4] |= DM_SOFT_INT0;
    s->pci_regs[DM_PCIHINTSET / 4] |= DM_SOFT_INT1;
    dm_update_inta(s);
    hp_tick(s);
}

/* ifconfig hdxpci0 ... up */
static void hp_ifconfig(HdxDavinciState *s, bool up)
{
    s->hp_ifup = up;
    if (s->hp_attached) {
        hp_host_wr32(s, HB_DM_UP, up);
        dm_arm_soft_int1(s);
    }
}

/* ---- rtp-rx.sh: udpsrc ! rtph264depay ! TIViddec2 ! TIDmaiVideoSink ---- */

static bool dm_ti_udp(void *opaque, uint16_t dport, const uint8_t *p,
                      size_t len)
{
    HdxDavinciState *s = opaque;
    DmMod *m = &s->ti_dec;
    size_t hdr = 12;
    uint32_t ts;

    if (!s->ti_rtp_port || dport != s->ti_rtp_port) {
        return false;
    }
    if (len < 12 || (p[0] >> 6) != 2) {
        return true;                        /* rtph264depay lo tira */
    }
    hdr += 4 * (p[0] & 0xf);
    if ((p[0] & 0x10) && len >= hdr + 4) {
        hdr += 4 + 4 * lduw_be_p(p + hdr + 2);
    }
    if (len <= hdr) {
        return true;
    }
    s->ti_rtp_pkts++;
    ts = ldl_be_p(p + 4);
    /* sin marker y con otra marca de tiempo: la imagen anterior terminó */
    if (s->ti_rtp_have_ts && ts != s->ti_rtp_ts && m->au && m->au->len) {
        dm_au_submit(s, m);
        s->ti_aus++;
    }
    s->ti_rtp_ts = ts;
    s->ti_rtp_have_ts = true;
    dm_depacketize(m, p + hdr, len - hdr);
    if (p[1] & 0x80) {
        if (dm_queued(s) >= DM_TI_MAX_QUEUED && m->au) {
            /* la cola de GStreamer llena: udpsrc pierde */
            g_byte_array_unref(m->au);
            m->au = NULL;
            m->fu_open = false;
            s->ti_aus_dropped++;
        } else {
            dm_au_submit(s, m);
            s->ti_aus++;
        }
    }
    return true;
}

/* TIDmaiVideoSink: Display_create con el videoStd la primera vez */
static void dm_ti_show(HdxDavinciState *s, const DmWork *pic)
{
    DmMod *m = &s->ti_vout;

    if (!m->vpif_open) {
        m->kind = K_VOUT;
        m->state = 2;
        m->vw = s->ti_vw;
        m->vh = s->ti_vh;
        m->iop[3] = 1;
        m->nvbuf = 3;
        for (int i = 0; i < m->nvbuf; i++) {
            m->vbuf[i] = DM_TI_CMEM + i * 2 * m->vw * m->vh;
            dm_vpif_paint(s, m, m->vbuf[i], 1);
        }
        dm_vpif_show(s, m, 0);
        s->vpif[VPIF_GLOBAL / 4] = 0x80;
        s->vpif[VPIF_C2CTRL / 4] = VPIF_CTRL_ON;
        s->vpif[VPIF_C3CTRL / 4] = VPIF_CTRL_ON;
        m->vpif_open = true;
    }
    s->ti_frames++;
    trace_hdx_davinci_frame(s->name, pic->w, pic->h);
    dm_vout_frame(s, m, pic, true);
}

/* ---- el arranque: el kernel, /init y rcS (tools/davinci/rootfs) ---- */

/* ---- hdxctl.ko: apps, dsp y aparcar el ARM (doc 33 §10) ---- */

static void dm_ti_reset(HdxDavinciState *s);

static uint8_t *ctl_page(HdxDavinciState *s)
{
    return dm_ddr(s, DM_TI_CTL, 0x1000);
}

static uint8_t *park_page(HdxDavinciState *s)
{
    return dm_ddr(s, DM_TI_PARK, 0x1000);
}

static void ctl_load(HdxDavinciState *s)
{
    uint8_t *c = ctl_page(s);

    stl_le_p(c + 0x0c, ldl_le_p(c + 0x40));     /* ack = seq: nada pendiente */
    stl_le_p(c + 0x08, 0);
    stl_le_p(c + 0x10, 0);
    stl_le_p(c + 0x04, 1);
    stl_le_p(c, CTL_MAGIC);
    s->ctl_loaded = true;
    s->ctl_phase = 0;
    dm_mbox_log(s, "hdxctl: listo (CTL 0x%08x, PARK 0x%08x)", DM_TI_CTL,
                DM_TI_PARK);
    timer_mod(s->ctl_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + CTL_TICK_MS);
}

/* hdx-ti-ctl quiesce terminó: el kernel aquieta el chip y el ARM salta al lazo */
static void ctl_park(HdxDavinciState *s)
{
    uint8_t *pk = park_page(s), *c = ctl_page(s);
    int nz = 0;

    stl_le_p(c + 0x08, 5);
    dm_mbox_log(s, "hdxctl: aparcando el ARM en 0x%08x", DM_TI_PARK);
    dm_klog(s, "hdxctl: aparcando el ARM en 0x%08x\n", DM_TI_PARK);
    /* rmmod hdxpci (el PPC ya desenganchó; si no, el ack ahora) y hdxst */
    if (s->hp_attached) {
        hp_detach(s);
    }
    s->hp_loaded = false;
    s->hp_ifup = false;
    timer_del(s->hp_timer);
    hp_backlog_clear(s);
    s->ti_rtp_port = 0;
    /* hdxctl_quiet_hw: interrupciones del módulo PCI, ventanas, consola */
    s->pci_regs[DM_PCIHINTSET / 4] = 0;
    s->pci_regs[DM_PCIBINTSET / 4] = 0;
    s->pci_regs[DM_PCISTATSET / 4] &= ~0x0F000000;
    dm_update_inta(s);
    for (int n = 0; n < 32; n++) {
        nz += !!s->pci_regs[DM_PCIADDSUB(n) / 4];
        s->pci_regs[DM_PCIADDSUB(n) / 4] = 0;
    }
    s->con_arm = 0;
    memset(pk, 0, 0x100);
    stl_le_p(pk + 0x38, nz);
    stl_le_p(pk + 0x30, 0x00000003);            /* MDCTL del DSP: LRST puesto */
    stl_le_p(pk + 0x20, PARK_QSCD);
    stl_le_p(pk, PARK_PRKD);
    s->park_beat = 0;
    s->ctl_loaded = false;
    s->parks++;
    dm_set_stage(s, DM_TI_PARKED);
}

/* El lazo de PARK: latido y "GO!!" -> U-Boot otra vez (como la fase 2 del arranque) */
static void ctl_parked_tick(HdxDavinciState *s)
{
    uint8_t *pk = park_page(s);
    uint32_t entry = ldl_le_p(pk + 0x0c);
    const char *why;

    stl_le_p(pk + 4, ++s->park_beat);
    if (ldl_le_p(pk + 8) != PARK_GO) {
        timer_mod(s->ctl_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + CTL_TICK_MS);
        return;
    }
    stl_le_p(pk, PARK_GONE);
    dm_ti_reset(s);
    s->warm_boots++;
    if (entry != DM_ADDR_UBOOT) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: el ARM aparcado salta a 0x%08x "
                      "(no es U-Boot): muerto\n", s->name, entry);
        dm_set_stage(s, DM_DEAD);
        return;
    }
    why = dm_ti_images_invalid(s);
    if (why) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: arranque en caliente del stack TI: "
                      "%s\n", s->name, why);
        dm_set_stage(s, DM_DEAD);
        return;
    }
    dm_ti_start(s);
}

static void ctl_tick(void *opaque)
{
    HdxDavinciState *s = opaque;
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    uint8_t *c;
    uint32_t seq;

    if (s->stage == DM_TI_PARKED) {
        ctl_parked_tick(s);
        return;
    }
    if (!s->ctl_loaded) {
        return;
    }
    c = ctl_page(s);
    stl_le_p(c + 0x18, ++s->ctl_beat);
    if (s->ctl_phase == 1) {
        if (now >= s->ctl_t) {
            dm_mbox_log(s, "hdx-ti-ctl: quiesce 6/6: listo");
            ctl_park(s);
            timer_mod(s->ctl_timer, now + CTL_TICK_MS);
            return;
        }
    } else if ((seq = ldl_le_p(c + 0x40)) != ldl_le_p(c + 0x0c)) {
        uint32_t cmd = ldl_le_p(c + 0x44);

        stl_le_p(c + 0x08, 1);
        stl_le_p(c + 0x0c, seq);
        switch (cmd) {
        case 1:
        case 2:
            dm_mbox_log(s, "hdxctl: comando %s", cmd == 1 ? "apps" : "dsp");
            dm_klog(s, "hdx-ti-ctl: %s: listo\n", cmd == 1 ? "apps" : "dsp");
            stl_le_p(c + 0x10, 0);
            stl_le_p(c + 0x08, 2);
            break;
        case 3:
            stl_le_p(c + 0x08, 4);
            dm_mbox_log(s, "hdxctl: comando park: aquietar");
            dm_klog(s, "hdx-ti-ctl: quiesce 1/6: programas de la imagen\n");
            s->ctl_phase = 1;
            s->ctl_t = now + 800;
            break;
        default:
            stl_le_p(c + 0x10, (uint32_t)-22);
            stl_le_p(c + 0x08, 3);
            break;
        }
    }
    timer_mod(s->ctl_timer, now + CTL_TICK_MS);
}

static void dm_ti_tick(HdxDavinciState *s)
{
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);

    switch (s->stage) {
    case DM_TI_KERNEL: {
        g_autofree char *klog = g_strdup_printf(
            "<5>Linux version 2.6.18_pro500-davinci_evm-arm_v5t_le (%s; modelo "
            "de QEMU hdx-davinci: el stack TI no se ejecuta)\n"
            "<5>Kernel command line: %s\n", s->ti_kname,
            s->ti_bootargs ?: "");

        memcpy(dm_ddr(s, DM_TI_LOGBUF, strlen(klog) + 1), klog,
               strlen(klog) + 1);
        /* hdx_pcicon: CON_PRINTBUFFER repite el __log_buf (sin los <n>) */
        dm_con_init(s);
        dm_klog(s, "Linux version 2.6.18_pro500-davinci_evm-arm_v5t_le (%s; "
                "modelo de QEMU hdx-davinci: el stack TI no se ejecuta)\n"
                "Kernel command line: %s\n"
                "Freeing init memory: 120K\n", s->ti_kname,
                s->ti_bootargs ?: "");
        dm_klog(s, "hdxti: init arriba (2.6.18_pro500-davinci_evm-arm_v5t_le)\n");
        /* /init */
        dm_mbox_count(dm_mbox(s, true));
        dm_mbox_stage(s, 1, 0);
        dm_mbox_log(s, "init: 2.6.18_pro500-davinci_evm-arm_v5t_le %s",
                    s->ti_bootargs ?: "");
        dm_set_stage(s, DM_TI_RCS);
        s->ti_wait = -1;
        timer_mod(s->boot_timer, now + 500);
        return;
    }
    case DM_TI_RCS:
        if (s->ti_wait < 0) {
            dm_mbox_stage(s, 2, 0);
            dm_mbox_log(s, "rcS: memoria 118448 kB, modulos "
                        "2.6.18_pro500-davinci_evm-arm_v5t_le");
            ctl_load(s);
            hp_load(s);
            s->ti_wait = 0;
        }
        if (s->hp_idx >= 0) {
            s->net.ip = (10u << 24) | (88u << 16) | ((s->hp_idx & 0xff) << 8) | 2;
            hp_ifconfig(s, true);
            dm_mbox_stage(s, 3, 0);
            dm_mbox_log(s, "rcS: hdxpci0 10.88.%d.2", s->hp_idx);
        } else if (s->ti_wait++ < 30) {
            timer_mod(s->boot_timer, now + 1000);       /* sleep 1 */
            return;
        } else {
            hp_ifconfig(s, true);
            dm_mbox_stage(s, 3, 1);
            dm_mbox_log(s, "rcS: hdxpci0 sin DMCTL del PPC en 30 s (sin IP)");
        }
        if (s->ti_rtp_port) {
            dm_mbox_stage(s, 4, 0);
            dm_mbox_log(s, "rcS: rtp-rx.sh en udp/%u (H.264 -> VPIF)",
                        s->ti_rtp_port);
        }
        dm_set_stage(s, DM_TI_UP);
        return;
    default:
        return;
    }
}

static void dm_ti_reset(HdxDavinciState *s)
{
    timer_del(s->hp_timer);
    timer_del(s->ctl_timer);
    s->ctl_loaded = false;
    s->ctl_phase = 0;
    hp_backlog_clear(s);
    if (s->ti_dec.au) {
        g_byte_array_unref(s->ti_dec.au);
    }
    if (s->ti) {
        dm_queue_reset(s, DM_TI_DEC_HANDLE);
    }
    memset(&s->ti_dec, 0, sizeof(s->ti_dec));
    memset(&s->ti_vout, 0, sizeof(s->ti_vout));
    s->ti_dec.kind = K_DEC;
    s->ti_dec.handle = DM_TI_DEC_HANDLE;
    s->ti = false;
    s->con_arm = 0;
    g_free(s->ti_bootargs);
    s->ti_bootargs = NULL;
    s->ti_rtp_port = 0;
    s->ti_rtp_have_ts = false;
    s->hp_loaded = s->hp_attached = s->hp_ifup = s->hp_stopped = false;
    s->hp_bad = false;
    s->hp_idx = -1;
    s->ti_rtp_pkts = s->ti_aus = s->ti_aus_dropped = s->ti_frames = 0;
    s->hp_tx = s->hp_rx = s->hp_drop = s->hp_irqs = s->hp_doorbells = 0;
    memset(&s->net, 0, sizeof(s->net));
    s->net.output = hp_output;
    s->net.udp = dm_ti_udp;
    s->net.opaque = s;
}

static void dm_boot_tick(void *opaque)
{
    HdxDavinciState *s = opaque;
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    uint8_t *pi;

    switch (s->stage) {
    case DM_KERNEL:
        /* el Linux del DaVinci arrancó: rcS, módulos, armipc, armavc */
        pi = dm_ddr(s, DM_PPC_INFO, 0x134);
        {
            static const char klog[] =
                "<5>Linux version 2.6.10_mvl401-davinci_evm (modelo de QEMU "
                "hdx-davinci: el firmware de Polycom no se ejecuta)\n"
                "<6>DaVinci HD: PCI boot\n<6>vpif display registered\n";
            memcpy(dm_ddr(s, DM_KLOG, sizeof(klog)), klog, sizeof(klog));
        }
        s->procnum = ldl_le_p(pi + PPC_PROCNUM);
        s->proccnt = ldl_le_p(pi + PPC_PROCCNT);
        s->pq_addr = ldl_le_p(pi + PPC_PRINT_ADDR);
        s->pq_size = ldl_le_p(pi + PPC_PRINT_SIZE);
        s->mproc = ldl_le_p(pi + PPC_MPROC);
        s->sem = ldl_le_p(pi + PPC_SEM);
        if (ldl_le_p(pi + PPC_IPCVERSION) != 1 || s->proccnt < 2 ||
            s->proccnt > 20 || s->procnum >= s->proccnt || !s->procnum ||
            !s->pq_addr || !s->mproc) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: armipc: ppc_info inválido: "
                          "el IPC no arranca\n", s->name);
            s->pq_addr = 0;
            dm_set_stage(s, DM_DEAD);
            return;
        }
        s->pq_wr = 0;
        s->pci_regs[DM_PCIBINTSET / 4] = DM_ARMIPC_BINT;
        dm_printf(s, "ppc_info:%08x printf_addr=%08x DACnt=%d proc=%d, *pq= "
                  "0x01020201", DM_PPC_INFO, (uint32_t)s->pq_addr,
                  ldl_le_p(pi + PPC_DACNT), s->procnum);
        dm_set_stage(s, DM_HANDSHAKE);
        s->hs_start = now;
        QEMU_FALLTHROUGH;
    case DM_HANDSHAKE:
        pi = dm_ddr(s, DM_PPC_INFO, 0x134);
        if (ldl_le_p(pi + PPC_STARTUP) != 2) {
            /* armavc repite el 0x01020201 cada tick hasta que el host pone 2 */
            dm_host_wr32(s, s->pq_addr + PQ_HS * 4, HS_READY);
            timer_mod(s->boot_timer, now + 100);
            return;
        }
        /* IPCControlInit/IPCDataInit: rb_open publica los anillos */
        dm_ring_init(s, DM_RING_CTL, RB_CTL_SIZE);
        dm_ring_init(s, DM_RING_DATA, RB_DATA_SIZE);
        s->ctl_rd = s->data_rd = 0;
        s->host_ctl_wr = 0;
        dm_host_wr32(s, s->mproc + MPROC_CTL(s->procnum, 0),
                     DM_RING_CTL - DM_DDR_BASE);
        dm_host_wr32(s, s->mproc + MPROC_DATA(s->procnum, 0),
                     DM_RING_DATA - DM_DDR_BASE);
        dm_printf(s, "ipc0: init, file:/dev/dsp/ipcc0 fd:5");
        dm_printf(s, "ipd0: init, file:/dev/dsp/ipcd0 fd:6");
        dm_printf(s, "open watchdog device file failed 6");
        dm_set_stage(s, DM_STARTING);
        s->boot_step = 0;
        timer_mod(s->boot_timer, now + 800);
        return;
    case DM_TI_KERNEL:
    case DM_TI_RCS:
        dm_ti_tick(s);
        return;
    case DM_STARTING:
        /* dsp_task: PROC_load(dhddsp.out), MSGQ; PLCMV; SystemInit */
        switch (s->boot_step++) {
        case 0:
            dm_printf(s, "DSP: DSP messageq running");
            for (int id = 2; id <= 6; id++) {
                dm_printf(s, "PLCMV_Init clientID:%d done", id);
            }
            timer_mod(s->boot_timer, now + 400);
            return;
        case 1:
            dm_printf(s, "DSP: Codec Server task ready");
            timer_mod(s->boot_timer, now + 300);
            return;
        default:
            dm_printf(s, "NOTIFY: SYS system state up");
            dm_set_stage(s, DM_UP);
            timer_mod(s->wdog_timer, now + 810);
            /* lo que el host haya dejado en los anillos */
            qemu_bh_schedule(s->ipc_bh);
            return;
        }
    default:
        return;
    }
}

/* monitor_task: watchdog[ProcessorNum] = 10 cada ~0,81 s (doc 24 §6) */
static void dm_wdog_tick(void *opaque)
{
    HdxDavinciState *s = opaque;

    if (s->stage != DM_UP) {
        return;
    }
    dm_host_wr32(s, s->mproc + MPROC_WDOG(s->procnum), 10);
    timer_mod(s->wdog_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 810);
}

/* El UBL levanta la DDR (la fábrica espera 10 ms) */
static void dm_ubl_ddr_up(void *opaque)
{
    HdxDavinciState *s = opaque;

    memory_region_set_enabled(&s->ddr, true);
    s->ddr_up = true;
    dm_set_stage(s, DM_UBL);
}

static void dm_bootcmplt(HdxDavinciState *s)
{
    const char *why;

    s->bootcmplt++;
    switch (s->stage) {
    case DM_OFF:
        if (!dm_ubl_valid(s)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: BOOTCMPLT sin un UBL válido en "
                          "la RAM del ARM: el DM6467 no arranca\n", s->name);
            return;
        }
        timer_mod(s->ubl_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 10);
        return;
    case DM_UBL:
        /* PCI boot phase 2: U-Boot, que arranca el uImage con el rootfs */
        if (dm_ti_layout(s)) {
            why = dm_ti_images_invalid(s);
            if (why) {
                qemu_log_mask(LOG_GUEST_ERROR, "%s: el DM6467 (stack TI) no "
                              "arranca: %s\n", s->name, why);
                dm_set_stage(s, DM_DEAD);
                return;
            }
            dm_ti_start(s);
            return;
        }
        why = dm_images_invalid(s);
        if (why) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: el DM6467 no arranca: %s\n",
                          s->name, why);
            dm_set_stage(s, DM_DEAD);
            return;
        }
        dm_set_stage(s, DM_KERNEL);
        timer_mod(s->boot_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->boot_ms);
        return;
    default:
        return;
    }
}

/* ---------------------------------------------------------------------- */
/* BAR2: los registros                                                     */

static uint64_t dm_regs_read(void *opaque, hwaddr addr, unsigned size)
{
    HdxDavinciState *s = opaque;
    uint32_t page = addr & ~(DM_PAGE - 1), off = addr & (DM_PAGE - 1) & ~3;
    uint32_t v = 0;

    switch (page) {
    case DM_REG_PCI:
        v = s->pci_regs[off / 4];
        if (off == DM_PCIBINTCLR) {
            /* PCIBINTCLR lee el estado AND la habilitación */
            v = s->pci_regs[DM_PCISTATSET / 4] &
                s->pci_regs[DM_PCIBINTSET / 4];
        } else if (off == DM_PCIHINTCLR) {
            /* PCIHINTCLR, ídem con la del host: quién levantó la INTA */
            v = s->pci_regs[DM_PCISTATSET / 4] &
                s->pci_regs[DM_PCIHINTSET / 4];
        } else if (off == DM_PCISTATCLR) {
            v = s->pci_regs[DM_PCISTATSET / 4];
        }
        break;
    case DM_REG_SYS:
        v = s->sys_regs[off / 4];
        break;
    case DM_REG_WDT:
        v = s->wdt_regs[off / 4];
        break;
    case DM_REG_VPIF:
        v = qatomic_read(&s->vpif[off / 4]);
        break;
    default:
        break;
    }
    return v;
}

static void dm_regs_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    HdxDavinciState *s = opaque;
    uint32_t page = addr & ~(DM_PAGE - 1), off = addr & (DM_PAGE - 1) & ~3;

    trace_hdx_davinci_reg_write(s->name, addr, val);
    switch (page) {
    case DM_REG_PCI:
        if (off == DM_PCISTATSET) {
            /* W1S; el bit 0 es reservado (R-0): escribir 1 no hace nada */
            val &= 0x0F000000;
            s->pci_regs[off / 4] |= val;
            if ((val & DM_SOFT_INT0) &&
                (s->pci_regs[DM_PCIBINTSET / 4] & DM_SOFT_INT0)) {
                /* la IRQ 15 del ARM: el handler lo reconoce (PCISTATCLR) */
                s->pci_regs[off / 4] &= ~DM_SOFT_INT0;
                trace_hdx_davinci_doorbell(s->name, val);
                if (s->ti) {
                    s->hp_doorbells++;
                    qemu_bh_schedule(s->hp_bh);  /* el tasklet de hdxpci */
                } else {
                    qemu_bh_schedule(s->ipc_bh);
                }
            }
            dm_update_inta(s);
        } else if (off == DM_PCISTATCLR) {
            s->pci_regs[DM_PCISTATSET / 4] &= ~val;
            dm_update_inta(s);
        } else if (off == DM_PCIHINTSET || off == DM_PCIBINTSET) {
            s->pci_regs[off / 4] |= val;        /* W1S */
            dm_update_inta(s);
        } else if (off == DM_PCIHINTCLR || off == DM_PCIBINTCLR) {
            s->pci_regs[(off - 4) / 4] &= ~val; /* W1C de la habilitación */
            dm_update_inta(s);
        } else {
            s->pci_regs[off / 4] = val;
        }
        break;
    case DM_REG_SYS:
        s->sys_regs[off / 4] = val;
        if (off == DM_BOOTCMPLT && (val & 1)) {
            dm_bootcmplt(s);
        }
        break;
    case DM_REG_VPIF:
        qatomic_set(&s->vpif[off / 4], val);
        break;
    case DM_REG_WDT:
        s->wdt_regs[off / 4] = val;
        if (off == DM_WDTCR) {
            uint32_t key = (val >> 16) & 0xffff;

            if (key == 0xA5C6) {
                s->wdt_keys = 1;
            } else if (key == 0xDA7E && s->wdt_keys == 1) {
                s->wdt_keys = 2;            /* armado */
            } else if (s->wdt_keys == 2) {
                /* una clave mala con el watchdog armado: el Max Reset */
                s->wdt_keys = 0;
                s->maxresets++;
                qemu_log_mask(LOG_GUEST_ERROR, "%s: Max Reset por el watchdog (%u)\n",
                              s->name, s->maxresets);
                timer_mod(s->maxreset_timer,
                          qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 5);
            } else {
                s->wdt_keys = 0;
            }
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: registro 0x%08" PRIx64 " <= 0x%08"
                      PRIx64 "\n", s->name, 0x01C00000 + addr, val);
        break;
    }
}

static const MemoryRegionOps dm_regs_ops = {
    .read = dm_regs_read,
    .write = dm_regs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t dm_unused_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0;
}

static void dm_unused_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
}

static const MemoryRegionOps dm_unused_ops = {
    .read = dm_unused_read,
    .write = dm_unused_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* ---------------------------------------------------------------------- */
/* El cuadro del VPIF, para la placa                                       */

bool hdx_davinci_vpif_frame(HdxDavinciState *s, HdxDavinciVpifFrame *f)
{
    uint32_t size = qatomic_read(&s->vpif[VPIF_C2_SIZE / 4]);
    uint32_t ya = qatomic_read(&s->vpif[VPIF_C2_Y / 4]);
    uint32_t ca = qatomic_read(&s->vpif[VPIF_C3_Y / 4]);

    if (!(qatomic_read(&s->vpif[VPIF_C2CTRL / 4]) & 1) ||
        !(qatomic_read(&s->vpif[VPIF_C3CTRL / 4]) & 1) ||
        !s->ddr_up) {
        return false;
    }
    f->width = size & 0x1fff;
    f->height = ((size >> 16) & 0x1fff) + 8;
    f->pitch = qatomic_read(&s->vpif[VPIF_C2_PITCH / 4]) & 0xfff;
    if (!f->width || f->pitch < f->width) {
        return false;
    }
    f->y = dm_ddr(s, ya, f->pitch * f->height);
    f->c = dm_ddr(s, ca, f->pitch * f->height);
    f->seq = s->vpif_seq;
    return f->y && f->c;
}

/* ---------------------------------------------------------------------- */
/* El dispositivo                                                          */

/* el Max Reset: el chip vuelve a la ROM y borra sus BAR y su comando (BOOTCFG modo 2) */
static void dm_maxreset(void *opaque)
{
    HdxDavinciState *s = opaque;

    pci_device_reset(&s->parent_obj);
}

static void hdx_davinci_reset(DeviceState *dev)
{
    HdxDavinciState *s = HDX_DAVINCI(dev);

    /* el reset de la placa (power-on): el DM6467 vuelve a la ROM */
    timer_del(s->boot_timer);
    timer_del(s->wdog_timer);
    timer_del(s->ubl_timer);
    timer_del(s->maxreset_timer);
    memset(s->wdt_regs, 0, sizeof(s->wdt_regs));
    s->wdt_keys = 0;
    for (int i = 0; i < DM_MAX_MODS; i++) {
        if (s->mods[i].used) {
            dm_mod_free(s, &s->mods[i]);
        }
    }
    g_array_set_size(s->deferred, 0);
    dm_cmem_reset(s);
    dm_ti_reset(s);
    memset(s->pci_regs, 0, sizeof(s->pci_regs));
    memset(s->sys_regs, 0, sizeof(s->sys_regs));
    pci_set_irq(&s->parent_obj, 0);
    for (int i = 0; i < DM_PAGE / 4; i++) {
        qatomic_set(&s->vpif[i], 0);
    }
    memory_region_set_enabled(&s->ddr, false);
    s->ddr_up = false;
    s->bootcmplt = 0;
    s->pq_addr = 0;
    s->mproc = s->sem = 0;
    s->next_handle = 0x000a7008;
    s->tag = 0x00c3a000;
    dm_set_stage(s, DM_OFF);
}

static void hdx_davinci_realize(PCIDevice *pdev, Error **errp)
{
    HdxDavinciState *s = HDX_DAVINCI(pdev);
    Object *o = OBJECT(s);

    if (!memory_region_init_ram(&s->armram, o, "hdx-davinci.armram",
                                HDX_DAVINCI_ARMRAM_SIZE, errp)) {
        return;
    }
    memory_region_init_io(&s->bar1, o, &dm_unused_ops, s, "hdx-davinci.bar1",
                          32 * KiB);
    memory_region_init_io(&s->regs, o, &dm_regs_ops, s, "hdx-davinci.regs",
                          HDX_DAVINCI_REGS_SIZE);
    memory_region_init_io(&s->bar3, o, &dm_unused_ops, s, "hdx-davinci.bar3",
                          128 * KiB);
    /*
     * La DDR: RAM que el sistema operativo del host respalda a demanda
     * (sólo ocupa lo que se toca).  Detrás de una ventana: hasta que el UBL
     * la inicializa no responde (dm6467_rproc lo comprueba leyendo la
     * firma del uImage).
     */
    memory_region_init(&s->ddr_win, o, "hdx-davinci.ddr-win",
                       HDX_DAVINCI_DDR_SIZE);
    if (!memory_region_init_ram(&s->ddr, o, "hdx-davinci.ddr",
                                HDX_DAVINCI_DDR_SIZE, errp)) {
        return;
    }
    memory_region_add_subregion(&s->ddr_win, 0, &s->ddr);
    memory_region_set_enabled(&s->ddr, false);
    s->ddr_ptr = memory_region_get_ram_ptr(&s->ddr);

    pci_register_bar(pdev, HDX_DAVINCI_BAR_ARMRAM, 0, &s->armram);
    pci_register_bar(pdev, HDX_DAVINCI_BAR_1, 0, &s->bar1);
    pci_register_bar(pdev, HDX_DAVINCI_BAR_REGS, 0, &s->regs);
    pci_register_bar(pdev, HDX_DAVINCI_BAR_3, PCI_BASE_ADDRESS_MEM_PREFETCH,
                     &s->bar3);
    pci_register_bar(pdev, HDX_DAVINCI_BAR_DDR, PCI_BASE_ADDRESS_MEM_PREFETCH,
                     &s->ddr_win);
    pci_set_byte(pdev->config + PCI_INTERRUPT_PIN, 1);

    s->boot_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, dm_boot_tick, s);
    s->wdog_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, dm_wdog_tick, s);
    s->ubl_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, dm_ubl_ddr_up, s);
    s->maxreset_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, dm_maxreset, s);
    s->ipc_bh = qemu_bh_new(dm_ipc_bh, s);
    s->hp_bh = qemu_bh_new(hp_bh, s);
    s->hp_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, hp_tick, s);
    s->ctl_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, ctl_tick, s);
    s->hp_backlog = g_queue_new();
    dm_ti_reset(s);
    s->pic_bh = qemu_bh_new(dm_pic_bh, s);
    s->cmem = g_array_new(FALSE, FALSE, sizeof(DmCmemBlock));
    s->deferred = g_array_new(FALSE, FALSE, sizeof(uint32_t));
    qemu_mutex_init(&s->lock);
    qemu_cond_init(&s->cond);
    s->in_tail = &s->in_head;
    s->out_tail = &s->out_head;
    qemu_thread_create(&s->thread, "hdx-davinci-dsp", dm_dec_thread, s,
                       QEMU_THREAD_JOINABLE);
}

static void hdx_davinci_exit(PCIDevice *pdev)
{
    HdxDavinciState *s = HDX_DAVINCI(pdev);

    qemu_mutex_lock(&s->lock);
    s->quit = true;
    qemu_cond_signal(&s->cond);
    qemu_mutex_unlock(&s->lock);
    qemu_thread_join(&s->thread);
    timer_free(s->boot_timer);
    timer_free(s->wdog_timer);
    timer_free(s->ubl_timer);
    timer_free(s->maxreset_timer);
    qemu_bh_delete(s->ipc_bh);
    qemu_bh_delete(s->pic_bh);
    hp_backlog_clear(s);
    g_queue_free(s->hp_backlog);
    timer_free(s->hp_timer);
    timer_free(s->ctl_timer);
    qemu_bh_delete(s->hp_bh);
    g_free(s->ti_bootargs);
}

static char *hdx_davinci_get_dump(Object *obj, Error **errp)
{
    HdxDavinciState *s = HDX_DAVINCI(obj);
    static const char *const stages[] = {
        "off", "ubl", "kernel", "handshake", "starting", "up", "dead",
        "ti-kernel", "ti-rcs", "ti-up", "ti-parked",
    };
    GString *out = g_string_new(NULL);

    g_string_append_printf(out, "%s: %s proc=%u vpif c2=0x%08x c3=0x%08x "
                           "y=0x%08x c=0x%08x size=0x%08x", s->name,
                           stages[s->stage], s->procnum,
                           s->vpif[VPIF_C2CTRL / 4], s->vpif[VPIF_C3CTRL / 4],
                           s->vpif[VPIF_C2_Y / 4], s->vpif[VPIF_C3_Y / 4],
                           s->vpif[VPIF_C2_SIZE / 4]);
    g_string_append_printf(out, "\n  hdxctl: %s parks=%" PRIu64 " warm=%" PRIu64
                           " bme_off_writes=%" PRIu64,
                           s->stage == DM_TI_PARKED ? "parked" :
                           s->ctl_loaded ? "loaded" : "-", s->parks,
                           s->warm_boots, s->bme_off_writes);
    if (s->ti) {
        HdxDmNet *n = &s->net;

        g_string_append_printf(out, "\n  ti: kernel \"%s\" bootargs \"%s\"",
                               s->ti_kname, s->ti_bootargs ?: "");
        g_string_append_printf(out, "\n  hdxpci: %s idx=%d ifup=%d carrier=%d "
                               "nslots=%u slot=%u host=0x%08x h2d_cons=%u "
                               "d2h_prod=%u backlog=%u tx=%" PRIu64 " rx=%"
                               PRIu64 " drop=%" PRIu64 " inta=%" PRIu64
                               " doorbells=%" PRIu64,
                               s->hp_attached ? "attached" : "detached",
                               s->hp_idx, s->hp_ifup, hp_carrier(s),
                               s->hp_nslots, s->hp_slot, s->hp_host_bus,
                               s->hp_h2d_cons, s->hp_d2h_prod,
                               g_queue_get_length(s->hp_backlog), s->hp_tx,
                               s->hp_rx, s->hp_drop, s->hp_irqs,
                               s->hp_doorbells);
        g_string_append_printf(out, "\n  net: rx=%" PRIu64 " (%" PRIu64 " B) "
                               "dropped=%" PRIu64 " arp=%" PRIu64 " ping=%"
                               PRIu64 " udp-echo=%" PRIu64 " discard=%" PRIu64
                               " (%" PRIu64 " B) udp=%" PRIu64 " noport=%"
                               PRIu64, n->rx_frames, n->rx_bytes,
                               n->rx_dropped, n->arp, n->icmp_echo,
                               n->udp_echo, n->discard_pkts, n->discard_bytes,
                               n->udp_other, n->udp_noport);
        g_string_append_printf(out, "\n  rtp: port=%u pkts=%" PRIu64 " aus=%"
                               PRIu64 " dropped=%" PRIu64 " frames=%" PRIu64
                               " vpif=%ux%u", s->ti_rtp_port, s->ti_rtp_pkts,
                               s->ti_aus, s->ti_aus_dropped, s->ti_frames,
                               s->ti_vout.vw, s->ti_vout.vh);
    }
    for (int i = 0; i < DM_MAX_MODS; i++) {
        DmMod *m = &s->mods[i];

        if (m->used) {
            g_string_append_printf(out, "\n  0x%x %s (cookie %x) state %d%s",
                                   m->handle, m->name, m->cookie, m->state,
                                   m->enabled ? " enabled" : "");
        }
    }
    return g_string_free(out, FALSE);
}

static void hdx_davinci_instance_init(Object *obj)
{
    HdxDavinciState *s = HDX_DAVINCI(obj);

    s->name = g_strdup("hdx-davinci");
}

static const Property hdx_davinci_properties[] = {
    DEFINE_PROP_STRING("name", HdxDavinciState, name),
    /* desde el segundo BOOTCMPLT hasta que armavc escribe en el printf */
    DEFINE_PROP_UINT32("boot-ms", HdxDavinciState, boot_ms, 5000),
    /* stack TI: del segundo BOOTCMPLT al 'HDXT' de /init */
    DEFINE_PROP_UINT32("ti-boot-ms", HdxDavinciState, ti_boot_ms, 6000),
    /* el ritmo del decodificador del DSP (medido: ~62 Mpixel/s) */
    DEFINE_PROP_UINT32("decode-mpixps", HdxDavinciState, mpixps, 62),
};

static void hdx_davinci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = hdx_davinci_realize;
    k->exit = hdx_davinci_exit;
    k->vendor_id = 0x104c;
    k->device_id = 0xb002;
    k->class_id = HDX_DSP_CLASS_ID;
    device_class_set_legacy_reset(dc, hdx_davinci_reset);
    dc->desc = "TI TMS320DM6467 (DaVinci HD) con el firmware de Polycom";
    device_class_set_props(dc, hdx_davinci_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    object_class_property_add_str(klass, "dump", hdx_davinci_get_dump, NULL);
}

static const TypeInfo hdx_davinci_types[] = {
    {
        .name          = TYPE_HDX_DAVINCI,
        .parent        = TYPE_PCI_DEVICE,
        .instance_size = sizeof(HdxDavinciState),
        .instance_init = hdx_davinci_instance_init,
        .class_init    = hdx_davinci_class_init,
        .interfaces    = (const InterfaceInfo[]) {
            { INTERFACE_CONVENTIONAL_PCI_DEVICE },
            { },
        },
    },
};

DEFINE_TYPES(hdx_davinci_types)
