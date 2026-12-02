/*
 * The Philips/NXP TriMedia TM1700 (PCI 1131:5406) of the Polycom HDX, the
 * audio DSP, running Polycom's audio firmware (a0.image) as the host sees
 * it.  See hw/misc/hdx-trimedia.c.
 *
 *   BAR0  64 MiB  the SDRAM of the DSP
 *   BAR1   2 MiB  the MMIO window of the DSP
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_HDX_TRIMEDIA_H
#define HW_MISC_HDX_TRIMEDIA_H

#include "hw/misc/hdx-ipc.h"
#include "hw/pci/pci_device.h"
#include "qemu/audio.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_HDX_TRIMEDIA "hdx-trimedia"
OBJECT_DECLARE_SIMPLE_TYPE(HdxTrimediaState, HDX_TRIMEDIA)

#define HDX_TRIMEDIA_BAR_SDRAM  0
#define HDX_TRIMEDIA_BAR_MMIO   1
#define HDX_TRIMEDIA_SDRAM_SIZE (64 * MiB)
#define HDX_TRIMEDIA_MMIO_SIZE  (2 * MiB)

#define HDX_TM_MAX_MODS     96
#define HDX_TM_WAVPLAYERS   3
#define HDX_TM_NCFG         10
#define HDX_TM_MARKS        32

typedef enum {
    HDX_TM_OFF,          /* stopped (0x40) or never started */
    HDX_TM_BOOT,         /* running the image: reads ppc_info, handshake */
    HDX_TM_UP,           /* rings published, Proxy RPC running */
    HDX_TM_DEAD,         /* bad ppc_info */
} HdxTmStage;

#define HDX_TM_IPS_FRAMES 960   /* 20 ms at 48 kHz */
#define HDX_TM_IPS_FLOWS  6     /* the model's: see tm_ips_flush */

typedef struct HdxTmMod {
    bool used;
    bool inited;
    uint32_t handle;     /* the ModT* in the DSP */
    uint32_t cookie;     /* remHandle: the host's handle */
    char name[24];
    int inst;
    int state;           /* eChanStateT */
    uint32_t out[4];     /* AddOutput */
    int nout;
} HdxTmMod;

/* A WavPlayer channel and its input of the mixer ("SpkWavMix") */
typedef struct HdxTmPlayer {
    uint32_t handle;
    bool open;           /* eWavPlayerMWMChainSetup ... 1 */
    uint32_t rate;
    int16_t *fifo;       /* stereo interleaved, at the rate of the player */
    uint32_t target_bufs; /* 20 ms buffers it asks for (eNumWavBufNeeded) */
    uint32_t cap, rd, wr, fill;   /* frames */
    uint64_t pos;        /* 32.32 position for the resampler */
    uint64_t in_frames, out_frames, bufs, underruns, overruns;
    /* latency: the arrival of a buffer and the frame that starts it */
    struct { uint64_t frame; int64_t ns; } mark[HDX_TM_MARKS];
    unsigned mark_rd, mark_wr;
    int64_t lat_last_ms, lat_max_ms, lat_sum_ms, lat_n;
} HdxTmPlayer;

struct HdxTrimediaState {
    PCIDevice parent_obj;

    MemoryRegion sdram;
    MemoryRegion mmio;
    uint8_t *sdram_ptr;

    /* the registers the factory writes */
    uint32_t ctrl;
    uint32_t sdram_base, sdram_end, sdram_guard, sdram_base2;
    HdxDspMailbox mailbox;
    qemu_irq host_message;

    /* the firmware */
    HdxTmStage stage;
    QEMUTimer *boot_timer;
    QEMUTimer *tick_timer;      /* 10 ms: the mixer when there is no audiodev */
    QEMUBH *ipc_bh;
    uint32_t procnum;
    uint64_t pq_addr, mproc;
    uint32_t pq_size, pq_wr;
    unsigned ctl_rd, data_rd, host_ctl_wr, host_data_wr;
    /*
     * The "flash file" rings (ipcf): the firmware asks the host for files
     * while AudioSubsys initializes (MicPod_TIP.dat) and its audio task
     * waits for the answer: without the host's ring no ApiReceive is ever
     * answered (what the real HDX did, 2026-10-28).
     */
    unsigned full_rd, host_full_wr;
    bool as_inited, as_ready, eclink_inited;
    int64_t as_deadline;        /* EClink has to exist by then */
    uint32_t tag;
    HdxTmMod mods[HDX_TM_MAX_MODS];
    uint32_t next_handle;
    uint32_t remmsg_cookie, remmsg_handle, as_cookie;
    bool msg_path_open;
    int64_t timediff_ms;
    int64_t last_timereq;

    /* the configuration the firmware read from the host */
    struct { const char *name; char value[32]; } cfg[HDX_TM_NCFG];

    /* the outputs: line out (the loudspeaker mix) */
    HdxTmPlayer player[HDX_TM_WAVPLAYERS];
    AudioBackend *audio_be;
    SWVoiceOut *voice;
    uint64_t out_frames, out_dropped;
    int64_t dac_t0;
    uint64_t dac_frames;
    int64_t out_peak;

    /*
     * The AudioIPSOut debug tap (eSetIPSFlag): 20 ms buffers of
     * "[u16 LE flow#][samples]" to the host.  Model only: flows 0/1 carry
     * the loudspeaker mix L/R, and with "mic-hz" 2/3 a raw test mic and
     * 4/5 the same after the echo canceller; which signal each of the 16
     * flows carries on the real DSP is not known (docs/.../33f §5).
     */
    bool ips_on;
    /*
     * On the real DSP the flows are the capture IDs of the audio probes the
     * shell armed ("aprobe testpoint probe <n>", "aprobe capmode on"), in
     * order: nothing goes out without them.  ips_probe[k] = the model's
     * signal of flow k (see tm_ips_flush), -1 none.
     */
    int ips_probe[HDX_TM_IPS_FLOWS];
    int ips_nprobes;
    bool ips_capmode;
    /* eAudioMeter/eMicMeter (consulta → evento diferido), eTestTone */
    int32_t meter_peak[2];      /* pico de la salida de línea desde la consulta */
    bool meter_pending, mic_meter_pending;
    int mute_pending;           /* eAudioInputs 0: eAudioMuteChange a mandar (-1 no) */
    int tone;                   /* 0 apagado, 1 izq., 2 der., 3 ambos */
    uint64_t tone_phase;
    int16_t ips_buf[HDX_TM_IPS_FLOWS][HDX_TM_IPS_FRAMES];
    uint32_t mic_hz;            /* property "mic-hz": the test mic (0 none) */
    uint32_t wav_bufs;          /* property "wav-bufs": the WavPlayer target */
    int32_t dac_ppm;            /* property "dac-ppm": the sample clock offset */
    uint64_t mic_phase;
    bool mic_muted;             /* eAudioInputs 0 off */
    unsigned ips_fill;
    uint64_t ips_sent, ips_dropped;

    /*
     * Test only (property "clink-test"): when the host inits EClink, send
     * it one binary CallCallbacks of each kind the host decodes.
     */
    bool clink_test;

    char *name;
};

#endif /* HW_MISC_HDX_TRIMEDIA_H */
