#ifndef HAPTICS_H
#define HAPTICS_H

/* Dual-Band 48 kHz DualSense Haptics -> Asymmetric ERM Motor Translator.
 *
 * PS5 native titles stream DualSense haptics as 48 kHz interleaved stereo float32 PCM
 * through `libSceAudioOut2` shared memory inside `orbis_audiod`.
 *
 * Architecture:
 *   1. Portable DSP core (`haptics_dsp_t`, testable on host):
 *      - Double-precision 2nd-order Butterworth crossover (LP85 Hz mid / HP105 Hz L+R+side)
 *        splits each 256-frame (5.33 ms @ 48 kHz) grain between heavy left and fast small right ERMs.
 *      - Crest-factor boosted RMS preserves 2-3 ms hitstop spikes inside a 5.33 ms grain.
 *      - Hybrid Transient + Sustain separator punches sharp impacts without ambient hum.
 *      - Bounded, silence-frozen per-band AGC normalizes mastering level across titles.
 *      - 5 ms sub-grain pacing FIFO replays batched writes (e.g. 1024-frame / 4-grain bursts)
 *        in real time without collapsing them into a single pulse.
 *   2. PS5 `orbis_audiod` SHM reader (under `__PROSPERO__`):
 *      - Reads kernel `vm_map_entry` names (`SceAuOut2ChPShm*P6000*`) at +0x150 on FW >= 6.00
 *        (+0x142 on < 6.00) and prefers the highest matching game PID, resetting DSP/AGC/FIFO on switch.
 *      - Runs on a 400 Hz (2.5 ms) worker thread ONLY while a rumble-capable pad is connected,
 *        serialized with `debug_trylock()` so it never overlaps `ptrace` on SceShellUI/SceShellCore. */

#include <stdint.h>
#include <stddef.h>

#define HAPTICS_GRAIN_SAMPLES 256u
#define HAPTICS_FIFO_CAP      16u
#define HAPTICS_FIFO_MAX      12u

typedef struct {
    uint8_t large[HAPTICS_FIFO_CAP];
    uint8_t small[HAPTICS_FIFO_CAP];
    uint8_t head;
    uint8_t count;
} haptics_fifo_t;

typedef struct {
    double  lp_z1;
    double  lp_z2;
    double  hp_l_z1;
    double  hp_l_z2;
    double  hp_r_z1;
    double  hp_r_z2;
    float   base_low;
    float   base_high;
    float   env_low;
    float   env_high;
    float   gain_pct;       /* 25..400, default 100 */
    float   gate;           /* default 0.0035f (gate_milli = 4) */
    float   sustain_pct;    /* 0..100, default 45 (roar/charge continuous body) */
    float   agc_ref_low;
    float   agc_ref_high;
    float   agc_gain_low;
    float   agc_gain_high;
    uint16_t rms_low_milli;
    uint16_t rms_high_milli;
    uint8_t out_large;      /* 0..255 low-band heavy ERM drive */
    uint8_t out_small;      /* 0..255 high-band light ERM drive */
} haptics_dsp_t;

typedef struct {
    int      enabled;
    int      found;
    int      pid;
    uint64_t region_va;
    uint64_t region_size;
    uint32_t sig_off;
    uint32_t live_off;
    uint32_t active_slot_a;
    uint32_t active_slot_b;
    uint32_t grains_processed;
    uint16_t rms_low_milli;
    uint16_t rms_high_milli;
    uint8_t  hap_large;
    uint8_t  hap_small;
    int      gain_pct;
    int      gate_milli;
    int      sustain_pct;
    int      trigger_pct;
    int      agc_low_pct;
    int      agc_high_pct;
    char     status_msg[128];
} haptics_diag_t;

/* Portable DSP functions (host + PS5) */
void haptics_dsp_init(haptics_dsp_t *dsp);
void haptics_dsp_reset_runtime(haptics_dsp_t *dsp);
void haptics_dsp_configure(haptics_dsp_t *dsp, int gain_pct, int gate_milli, int sustain_pct);
void haptics_dsp_process_grain(haptics_dsp_t *dsp, const float *samples, size_t count);
void haptics_dsp_process_stereo_grain(haptics_dsp_t *dsp, const float *interleaved_lr, size_t frames);
void haptics_dsp_decay_tick(haptics_dsp_t *dsp);
int  haptics_should_decay_idle_poll(int idle_polls, int batch_grains);
int  haptics_parse_shm_pid(const char *name);
void haptics_fifo_reset(haptics_fifo_t *f);
void haptics_fifo_push(haptics_fifo_t *f, uint8_t large, uint8_t small);
int  haptics_fifo_peek(const haptics_fifo_t *f, uint8_t *large_out, uint8_t *small_out);
int  haptics_fifo_pop(haptics_fifo_t *f, uint8_t *large_out, uint8_t *small_out);

/* Runtime lifecycle & live levels */
void haptics_start(void);
void haptics_stop(void);
void haptics_get_levels(uint8_t *large_out, uint8_t *small_out);
void haptics_peek_levels(uint8_t *large_out, uint8_t *small_out);
void haptics_consume_levels(uint8_t *large_out, uint8_t *small_out);
int  haptics_trigger_pct(void);

/* Runtime configuration & diagnostics (persisted in /data/anypad/haptics.cfg) */
void haptics_set_enabled(int on);
int  haptics_enabled(void);
void haptics_set_tuning(int gain_pct, int gate_milli, int sustain_pct, int trigger_pct);
void haptics_get_diag(haptics_diag_t *out);
void haptics_save_cfg(void);
void haptics_load_cfg(void);

#endif /* HAPTICS_H */
