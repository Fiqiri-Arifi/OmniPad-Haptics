#include "haptics.h"
#include "usb_hotplug.h"
#include "bt_adapter.h"
#include "shellui_inject.h"
#include "log.h"
#include "util.h"

#include <math.h>
#include <pthread.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#ifdef __PROSPERO__
#include <sys/types.h>
#include <sys/sysctl.h>
#include <sys/user.h>
#include <ps5/mdbg.h>
#include <ps5/kernel.h>
extern unsigned long kernel_get_vmem_entry(int pid, unsigned long addr);
#endif

/* Double-precision 2nd-order Butterworth biquads (Q = 0.7071) @ 48 kHz:
 * - LP85  (fc = 85 Hz):  maximally flat sub-bass for heavy left ERM, steep -12 dB/oct roll-off.
 * - HP105 (fc = 105 Hz): independent L/R channels for fast small right ERM, zero mid-band droop.
 * Double DF2T state eliminates quantization noise at fc/Fs ~ 0.0018. */
#define LP85_B0           0.0000307083
#define LP85_B1           0.0000614166
#define LP85_B2           0.0000307083
#define LP85_A1          -1.98426510
#define LP85_A2           0.98438793

#define HP105_B0          0.99032842
#define HP105_B1         -1.98065684
#define HP105_B2          0.99032842
#define HP105_A1         -1.98056328
#define HP105_A2          0.98075039

#define DECAY_LOW_TICK    0.18f       /* near-zero software tail so ERM friction is the decay */
#define DECAY_HIGH_TICK   0.10f       /* crisp zero-tail cut-off for light motor / UI ticks */
#define BASE_TRACK_LOW    0.035f
#define BASE_TRACK_HIGH   0.045f

#define AGC_TARGET_LOW    0.16f
#define AGC_TARGET_HIGH   0.18f
#define AGC_MIN_GAIN      0.80f
#define AGC_MAX_GAIN      1.65f
#define AGC_CLAMP_SAMPLE  0.25f

static inline double biquad_step(double x, double *z1, double *z2,
                                 double b0, double b1, double b2,
                                 double a1, double a2)
{
    double y = b0 * x + *z1;
    *z1 = b1 * x - a1 * y + *z2;
    *z2 = b2 * x - a2 * y;
    return y;
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void haptics_dsp_reset_runtime(haptics_dsp_t *dsp)
{
    if (!dsp) return;
    dsp->lp_z1 = dsp->lp_z2 = 0.0;
    dsp->hp_l_z1 = dsp->hp_l_z2 = 0.0;
    dsp->hp_r_z1 = dsp->hp_r_z2 = 0.0;
    dsp->base_low = dsp->base_high = 0.0f;
    dsp->env_low = dsp->env_high = 0.0f;
    dsp->agc_ref_low = AGC_TARGET_LOW;
    dsp->agc_ref_high = AGC_TARGET_HIGH;
    dsp->agc_gain_low = 1.0f;
    dsp->agc_gain_high = 1.0f;
    dsp->rms_low_milli = 0;
    dsp->rms_high_milli = 0;
    dsp->out_large = 0;
    dsp->out_small = 0;
}

void haptics_dsp_init(haptics_dsp_t *dsp)
{
    if (!dsp) return;
    memset(dsp, 0, sizeof(*dsp));
    dsp->gain_pct = 100.0f;
    dsp->gate = 0.005f;
    dsp->sustain_pct = 45.0f;
    haptics_dsp_reset_runtime(dsp);
}

void haptics_dsp_configure(haptics_dsp_t *dsp, int gain_pct, int gate_milli, int sustain_pct)
{
    if (!dsp) return;
    if (gain_pct >= 20 && gain_pct <= 400) dsp->gain_pct = (float)gain_pct;
    if (gate_milli >= 0 && gate_milli <= 100) dsp->gate = (float)gate_milli / 1000.0f;
    if (sustain_pct >= 0 && sustain_pct <= 100) dsp->sustain_pct = (float)sustain_pct;
}

static void dsp_update_outputs(haptics_dsp_t *dsp)
{
    float g = dsp->gain_pct / 100.0f;
    float g_low  = g * (dsp->agc_gain_low  > 0.0f ? dsp->agc_gain_low  : 1.0f);
    float g_high = g * (dsp->agc_gain_high > 0.0f ? dsp->agc_gain_high : 1.0f);
    /* Reserve heavy left motor for big <85 Hz impacts; let fast small motor shine on fine textures */
    float low_norm  = clampf(tanhf(dsp->env_low  * 5.2f * g_low),  0.0f, 1.0f);
    float high_norm = clampf(tanhf(dsp->env_high * 7.8f * g_high), 0.0f, 1.0f);

    /* Heavy left motor gets <85 Hz sub-bass + spillover only on extreme high-band crashes */
    float heavy_mix = low_norm;
    if (high_norm > 0.80f) {
        float spill = (high_norm - 0.80f) * 0.25f;
        if (spill > heavy_mix) heavy_mix = spill;
        else heavy_mix = clampf(heavy_mix + spill * 0.5f, 0.0f, 1.0f);
    }

    /* Fast small motor gets >110 Hz stereo fine grain + medium low-band body */
    float light_mix = high_norm;
    if (low_norm > 0.15f) {
        float body = (low_norm - 0.15f) * 0.55f;
        if (body > light_mix) light_mix = body;
        else light_mix = clampf(light_mix + body * 0.4f, 0.0f, 1.0f);
    }

    dsp->out_large = heavy_mix > 0.14f ? (uint8_t)(powf(heavy_mix, 1.45f) * 255.0f + 0.5f) : 0;
    dsp->out_small = light_mix > 0.022f ? (uint8_t)(powf(light_mix, 0.85f) * 255.0f + 0.5f) : 0;
}

static void dsp_finish_grain(haptics_dsp_t *dsp, float rms_low, float peak_low, float rms_high, float peak_high)
{
    dsp->rms_low_milli  = (uint16_t)(clampf(rms_low  * 1000.0f, 0.0f, 65535.0f) + 0.5f);
    dsp->rms_high_milli = (uint16_t)(clampf(rms_high * 1000.0f, 0.0f, 65535.0f) + 0.5f);

    /* Crest-factor blend so 2-3 ms weapon hitstop impulses inside a 5.33 ms grain aren't averaged out */
    float e_low  = 0.70f * rms_low  + 0.30f * (peak_low  * 0.5f);
    float e_high = 0.65f * rms_high + 0.35f * (peak_high * 0.5f);

    float gate_low  = dsp->gate * 4.5f;
    float gate_high = dsp->gate * 0.60f;
    if (e_low  < gate_low)  e_low  = 0.0f;
    if (e_high < gate_high) e_high = 0.0f;

    /* Silence-frozen bounded AGC: adapt only on active grains above gate margin */
    if (e_low > gate_low * 1.5f) {
        float s = e_low > AGC_CLAMP_SAMPLE ? AGC_CLAMP_SAMPLE : e_low;
        if (s > dsp->agc_ref_low) dsp->agc_ref_low += 0.08f * (s - dsp->agc_ref_low);
        else dsp->agc_ref_low += 0.0025f * (s - dsp->agc_ref_low);
        float denom = dsp->agc_ref_low > 0.04f ? dsp->agc_ref_low : 0.04f;
        dsp->agc_gain_low = clampf(AGC_TARGET_LOW / denom, AGC_MIN_GAIN, AGC_MAX_GAIN);
    }
    if (e_high > gate_high * 2.0f) {
        float s = e_high > AGC_CLAMP_SAMPLE ? AGC_CLAMP_SAMPLE : e_high;
        if (s > dsp->agc_ref_high) dsp->agc_ref_high += 0.06f * (s - dsp->agc_ref_high);
        else dsp->agc_ref_high += 0.0020f * (s - dsp->agc_ref_high);
        float denom = dsp->agc_ref_high > 0.04f ? dsp->agc_ref_high : 0.04f;
        dsp->agc_gain_high = clampf(AGC_TARGET_HIGH / denom, AGC_MIN_GAIN, AGC_MAX_GAIN);
    }

    dsp->base_low  += BASE_TRACK_LOW  * (e_low  - dsp->base_low);
    dsp->base_high += BASE_TRACK_HIGH * (e_high - dsp->base_high);
    if (e_low == 0.0f && dsp->base_low < gate_low * 0.5f) dsp->base_low = 0.0f;
    if (e_high == 0.0f && dsp->base_high < gate_high * 0.5f) dsp->base_high = 0.0f;

    float trans_low  = e_low  > dsp->base_low  ? (e_low  - dsp->base_low)  : 0.0f;
    float trans_high = e_high > dsp->base_high ? (e_high - dsp->base_high) : 0.0f;

    float sust_k = dsp->sustain_pct / 100.0f;
    float drive_low  = (e_low  > 0.0f) ? (trans_low  * 1.55f + dsp->base_low  * sust_k * 0.70f) : 0.0f;
    float drive_high = (e_high > 0.0f) ? (trans_high * 1.65f + dsp->base_high * sust_k * 1.45f) : 0.0f;

    if (drive_low > dsp->env_low) dsp->env_low = drive_low;
    else dsp->env_low = dsp->env_low * DECAY_LOW_TICK + drive_low * (1.0f - DECAY_LOW_TICK);

    if (drive_high > dsp->env_high) dsp->env_high = drive_high;
    else dsp->env_high = dsp->env_high * DECAY_HIGH_TICK + drive_high * (1.0f - DECAY_HIGH_TICK);

    if (dsp->env_low  < 0.008f)  dsp->env_low  = 0.0f;
    if (dsp->env_high < 0.0015f) dsp->env_high = 0.0f;

    dsp_update_outputs(dsp);
}

void haptics_dsp_process_grain(haptics_dsp_t *dsp, const float *samples, size_t count)
{
    if (!dsp || !samples || count == 0) return;

    double lp_z1 = dsp->lp_z1, lp_z2 = dsp->lp_z2;
    double hp_z1 = dsp->hp_l_z1, hp_z2 = dsp->hp_l_z2;
    double sum_low = 0.0, sum_high = 0.0;
    float peak_low = 0.0f, peak_high = 0.0f;
    size_t valid = 0;

    for (size_t i = 0; i < count; i++) {
        float s = samples[i];
        if (!(s == s) || s < -1.5f || s > 1.5f) continue;

        double low = biquad_step((double)s, &lp_z1, &lp_z2,
                                 LP85_B0, LP85_B1, LP85_B2, LP85_A1, LP85_A2);
        double high = biquad_step((double)s, &hp_z1, &hp_z2,
                                  HP105_B0, HP105_B1, HP105_B2, HP105_A1, HP105_A2);

        sum_low += low * low;
        sum_high += high * high;
        float al = fabsf((float)low);
        float ah = fabsf((float)high);
        if (al > peak_low) peak_low = al;
        if (ah > peak_high) peak_high = ah;
        valid++;
    }
    dsp->lp_z1 = lp_z1; dsp->lp_z2 = lp_z2;
    dsp->hp_l_z1 = hp_z1; dsp->hp_l_z2 = hp_z2;

    if (valid == 0) {
        haptics_dsp_decay_tick(dsp);
        return;
    }

    dsp_finish_grain(dsp,
                     (float)sqrt(sum_low  / (double)valid), peak_low,
                     (float)sqrt(sum_high / (double)valid), peak_high);
}

void haptics_dsp_process_stereo_grain(haptics_dsp_t *dsp, const float *interleaved_lr, size_t frames)
{
    if (!dsp || !interleaved_lr || frames == 0) return;

    double lp_z1 = dsp->lp_z1, lp_z2 = dsp->lp_z2;
    double hp_l_z1 = dsp->hp_l_z1, hp_l_z2 = dsp->hp_l_z2;
    double hp_r_z1 = dsp->hp_r_z1, hp_r_z2 = dsp->hp_r_z2;

    double sum_low = 0.0, sum_hi_l = 0.0, sum_hi_r = 0.0, sum_hi_side = 0.0;
    float peak_low = 0.0f, peak_hi_l = 0.0f, peak_hi_r = 0.0f;
    size_t valid = 0;

    for (size_t i = 0; i < frames; i++) {
        float l = interleaved_lr[2u * i];
        float r = interleaved_lr[2u * i + 1u];
        if (!(l == l) || l < -1.5f || l > 1.5f) l = 0.0f;
        if (!(r == r) || r < -1.5f || r > 1.5f) r = 0.0f;

        double mid = 0.5 * ((double)l + (double)r);
        double low = biquad_step(mid, &lp_z1, &lp_z2,
                                 LP85_B0, LP85_B1, LP85_B2, LP85_A1, LP85_A2);
        double hi_l = biquad_step((double)l, &hp_l_z1, &hp_l_z2,
                                  HP105_B0, HP105_B1, HP105_B2, HP105_A1, HP105_A2);
        double hi_r = biquad_step((double)r, &hp_r_z1, &hp_r_z2,
                                  HP105_B0, HP105_B1, HP105_B2, HP105_A1, HP105_A2);
        double hi_side = 0.5 * (hi_l - hi_r);

        sum_low     += low * low;
        sum_hi_l    += hi_l * hi_l;
        sum_hi_r    += hi_r * hi_r;
        sum_hi_side += hi_side * hi_side;

        float al = fabsf((float)low);
        float ahl = fabsf((float)hi_l);
        float ahr = fabsf((float)hi_r);
        if (al  > peak_low)  peak_low  = al;
        if (ahl > peak_hi_l) peak_hi_l = ahl;
        if (ahr > peak_hi_r) peak_hi_r = ahr;
        valid++;
    }

    dsp->lp_z1 = lp_z1; dsp->lp_z2 = lp_z2;
    dsp->hp_l_z1 = hp_l_z1; dsp->hp_l_z2 = hp_l_z2;
    dsp->hp_r_z1 = hp_r_z1; dsp->hp_r_z2 = hp_r_z2;

    if (valid == 0) {
        haptics_dsp_decay_tick(dsp);
        return;
    }

    float rms_hi_l = (float)sqrt(sum_hi_l / (double)valid);
    float rms_hi_r = (float)sqrt(sum_hi_r / (double)valid);
    float rms_hi_side = (float)sqrt(sum_hi_side / (double)valid);
    float rms_high = (rms_hi_r > rms_hi_l ? rms_hi_r : rms_hi_l) + 0.20f * rms_hi_side;
    float peak_high = peak_hi_r > peak_hi_l ? peak_hi_r : peak_hi_l;

    dsp_finish_grain(dsp, (float)sqrt(sum_low / (double)valid), peak_low, rms_high, peak_high);
}

void haptics_dsp_decay_tick(haptics_dsp_t *dsp)
{
    if (!dsp) return;
    dsp->rms_low_milli = 0;
    dsp->rms_high_milli = 0;
    dsp->base_low  *= 0.92f;
    dsp->base_high *= 0.90f;
    dsp->env_low   *= DECAY_LOW_TICK;
    dsp->env_high  *= DECAY_HIGH_TICK;
    if (dsp->env_low  < 0.025f) dsp->env_low  = 0.0f;
    if (dsp->env_high < 0.006f) dsp->env_high = 0.0f;
    dsp_update_outputs(dsp);
}

void haptics_fifo_reset(haptics_fifo_t *f)
{
    if (!f) return;
    f->head = 0;
    f->count = 0;
}

void haptics_fifo_push(haptics_fifo_t *f, uint8_t large, uint8_t small)
{
    if (!f) return;
    if (f->count >= HAPTICS_FIFO_MAX) {
        /* Drop oldest to cap latency on sustained burst writes */
        f->head = (uint8_t)((f->head + 1u) % HAPTICS_FIFO_CAP);
        f->count--;
    }
    uint8_t tail = (uint8_t)((f->head + f->count) % HAPTICS_FIFO_CAP);
    f->large[tail] = large;
    f->small[tail] = small;
    f->count++;
}

int haptics_fifo_peek(const haptics_fifo_t *f, uint8_t *large_out, uint8_t *small_out)
{
    if (!f || f->count == 0) return 0;
    if (large_out) *large_out = f->large[f->head];
    if (small_out) *small_out = f->small[f->head];
    return 1;
}

int haptics_fifo_pop(haptics_fifo_t *f, uint8_t *large_out, uint8_t *small_out)
{
    if (!f || f->count == 0) return 0;
    if (large_out) *large_out = f->large[f->head];
    if (small_out) *small_out = f->small[f->head];
    f->head = (uint8_t)((f->head + 1u) % HAPTICS_FIFO_CAP);
    f->count--;
    return 1;
}

int haptics_should_decay_idle_poll(int idle_polls, int batch_grains)
{
    /* Hold across normal 2.5 ms inter-grain polls for the game's batch size
     * (batch=1 -> 3 polls [7.5 ms], batch=4 -> 9 polls [22.5 ms]), then decay at ~5 ms rate. */
    if (batch_grains < 1) batch_grains = 1;
    if (batch_grains > 8) batch_grains = 8;
    int thresh = (batch_grains * 533 + 249) / 250;
    return idle_polls >= thresh && ((idle_polls - thresh) % 2 == 0);
}

int haptics_parse_shm_pid(const char *name)
{
    if (!name || strstr(name, "P6000") == NULL) return -1;
    const char *p = strstr(name, "SceAuOut2ChPShmP");
    if (!p) return -1;
    p += strlen("SceAuOut2ChPShmP");
    int pid = 0;
    int digits = 0;
    while (*p != '\0' && *p != 'C') {
        int v = -1;
        if (*p >= '0' && *p <= '9') v = *p - '0';
        else if (*p >= 'a' && *p <= 'f') v = *p - 'a' + 10;
        else if (*p >= 'A' && *p <= 'F') v = *p - 'A' + 10;
        else return -1;
        if (digits >= 7) return -1;
        pid = (pid << 4) | v;
        digits++;
        p++;
    }
    if (digits == 0 || *p != 'C') return -1;
    return pid;
}

/* ---- Runtime thread, config persistence, and PS5 orbis_audiod pool reader ---- */

#define HAPTICS_CFG_PATH  "/data/anypad/haptics.cfg"
#define LEVEL_STALE_MS    160

static pthread_mutex_t g_hap_lock = PTHREAD_MUTEX_INITIALIZER;
static haptics_dsp_t   g_dsp;
static int             g_dsp_inited = 0;
static volatile int    g_enabled = 1;
static volatile int    g_trigger_pct = 100;
static volatile int    g_worker_running = 0;
static pthread_t       g_worker_thread;
static volatile long   g_polled_at = 0;
static volatile uint8_t g_live_large = 0;
static volatile uint8_t g_live_small = 0;
static uint8_t          g_latched_large = 0;
static uint8_t          g_latched_small = 0;
static haptics_fifo_t   g_fifo;
static int              g_shm_batch_grains = 1;

static haptics_diag_t  g_diag;

static void ensure_init_locked(void)
{
    if (g_dsp_inited) return;
    haptics_dsp_init(&g_dsp);
    memset(&g_diag, 0, sizeof(g_diag));
    g_diag.enabled = 1;
    g_diag.gain_pct = 100;
    g_diag.gate_milli = 5;
    g_diag.sustain_pct = 45;
    g_diag.trigger_pct = 100;
    g_diag.agc_low_pct = 100;
    g_diag.agc_high_pct = 100;
    haptics_fifo_reset(&g_fifo);
    g_shm_batch_grains = 1;
    snprintf(g_diag.status_msg, sizeof(g_diag.status_msg), "waiting for rumble-capable pad");
    g_dsp_inited = 1;
}

#ifdef __PROSPERO__

#define AUD_REGION_TYPE   11
#define AUD_REGION_EXACT  0x64000u
#define AUD_REGION_MIN    0x20000u
#define AUD_REGION_MAX    0x400000u
#define AUD_SIG_DEFAULT   0x25000u
#define AUD_SIG0          0xffffffffu
#define AUD_SIG1          0x3f800000u   /* 1.0f */
#define AUD_SIG_TO_LIVE   0x21000u      /* +0x25000 -> +0x46000 */
#define AUD_LIVE_MAX_LEN  0xe000u

#define GRAIN_SAMP        256u
#define BUF_GRAINS        3u
#define BUF_SAMP          (GRAIN_SAMP * BUF_GRAINS)   /* 768 floats */
#define BUF_BYTES         (BUF_SAMP * 4u)             /* 0xC00 (3 KB) */
#define POOL_FIRST_OFF    0xC00u
#define MAX_POOL_SLOTS    18u

#define HAP_MODE_NONE        0
#define HAP_MODE_AUOUT2_SHM  1
#define HAP_MODE_LEGACY_POOL 2
#define SHM_MAX_BYTES        0x10000u
#define SHM_GRAIN_BYTES      0x800u     /* 256 stereo float32 frames (5.33 ms @ 48 kHz) */
#define SHM_MAX_GRAINS       (SHM_MAX_BYTES / SHM_GRAIN_BYTES)

static pid_t    g_aud_pid = -1;
static uint64_t g_live_va = 0;
static uint32_t g_live_len = 0;
static int      g_found = 0;
static int      g_mode = HAP_MODE_NONE;
static uint64_t g_shm_hash[SHM_MAX_GRAINS];
static uint32_t g_shm_cursor = 0;
static char     g_shm_name[64];
static int      g_shm_idle_polls = 0;
static uint32_t g_slot_a = POOL_FIRST_OFF;
static uint32_t g_slot_b = 0;
static uint64_t g_grain_hash_a[BUF_GRAINS];
static uint64_t g_grain_hash_b[BUF_GRAINS];
static int      g_silent_polls = 0;
static int      g_polls_since_scan = 9999;

static uint64_t hash_floats(const float *g, size_t nfloats)
{
    const uint8_t *p = (const uint8_t *)g;
    uint64_t h = 1469598103934665603ULL;
    for (size_t i = 0; i < nfloats * 4u; i += 4) {
        uint32_t w;
        memcpy(&w, p + i, 4);
        h ^= (uint64_t)w;
        h *= 1099511628211ULL;
    }
    return h;
}

static uint64_t hash_grain(const float *g)
{
    return hash_floats(g, GRAIN_SAMP);
}

static int read_dword(pid_t pid, uint64_t va, uint32_t *out)
{
    uint32_t v = 0;
    if (mdbg_copyout(pid, (intptr_t)va, &v, sizeof(v)) != 0) return -1;
    *out = v;
    return 0;
}

static int check_sig_at(pid_t pid, uint64_t base, uint32_t off)
{
    uint32_t s0 = 0, s1 = 0;
    if (read_dword(pid, base + off, &s0) != 0) return 0;
    if (s0 != AUD_SIG0) return 0;
    if (read_dword(pid, base + off + 0x10u, &s1) != 0) return 0;
    return s1 == AUD_SIG1;
}

static int locate_orbis_audiod(void)
{
    static char s_last_err[128] = "";
    static int s_dumped_map = 0;
    pid_t pid = g_aud_pid;
    if (pid <= 0) {
        pid = find_process_by_name("orbis_audiod.elf");
        if (pid <= 0) pid = find_process_by_name("orbis_audiod");
        g_aud_pid = pid;
    }
    if (pid <= 0) {
        pthread_mutex_lock(&g_hap_lock);
        snprintf(g_diag.status_msg, sizeof(g_diag.status_msg), "orbis_audiod process not found");
        pthread_mutex_unlock(&g_hap_lock);
        return 0;
    }

    int mib[4] = { CTL_KERN, KERN_PROC, KERN_PROC_VMMAP, pid };
    size_t size = 0;
    if (sysctl(mib, 4, NULL, &size, NULL, 0) != 0 || size == 0) {
        g_aud_pid = -1;
        return 0;
    }
    size = size * 2 + 16384;
    uint8_t *buf = (uint8_t *)malloc(size);
    if (!buf) return 0;
    if (sysctl(mib, 4, buf, &size, NULL, 0) != 0) {
        free(buf);
        g_aud_pid = -1;
        return 0;
    }

    /* Priority 0: Universal kernel vm_map_entry name scan (/SceAuOut2ChPShmP*P6000*)
     * Prospero stores the 32-byte segment name at +0x150 on FW >= 6.00 (+0x142 on < 6.00). */
    const size_t vme_name_off = ((kernel_get_fw_version() & 0xffff0000u) >= 0x6000000u) ? 0x150u : 0x142u;
    uint64_t shm_base = 0, shm_rsz = 0;
    int best_pid = -1;
    char shm_path[256];
    shm_path[0] = '\0';

    for (uint8_t *p = buf; p + 16 <= buf + size; ) {
        struct kinfo_vmentry *kv = (struct kinfo_vmentry *)p;
        if (kv->kve_structsize <= 0) break;
        if (p + kv->kve_structsize > buf + size) break;
        uint64_t start = (uint64_t)kv->kve_start;
        uint64_t rsz = (uint64_t)kv->kve_end - start;
        int pr = kv->kve_protection;
        int is_rw = (pr & KVME_PROT_READ) && (pr & KVME_PROT_WRITE);
        if (is_rw && start >= 0x200000000ULL && start < 0x300000000ULL &&
            rsz >= 0x2000u && rsz <= 0x40000u) {
            unsigned long vme = kernel_get_vmem_entry((int)pid, (unsigned long)start);
            uint8_t raw[0x180];
            if (vme != 0 && kernel_copyout((intptr_t)vme, raw, sizeof(raw)) == 0) {
                char path[33];
                memcpy(path, raw + vme_name_off, 32);
                path[32] = '\0';
                if (strstr(path, "SceAuOut2ChPShm") != NULL && strstr(path, "P6000") != NULL) {
                    int cand_pid = haptics_parse_shm_pid(path);
                    if (!shm_base || (cand_pid >= 0 && cand_pid > best_pid)) {
                        shm_base = start;
                        shm_rsz = rsz;
                        best_pid = cand_pid;
                        snprintf(shm_path, sizeof(shm_path), "%s", path);
                    }
                }
            }
        }
        p += kv->kve_structsize;
    }

    /* Priority 1: Structural SceAudioOut2 C0 haptics SHM match (FW 13.60 KERN_PROC_VMMAP omits kve_path) */
    if (!shm_base) {
        struct { int type; uint64_t start, end, size; } vms[256];
        int nvms = 0;
        for (uint8_t *p = buf; p + 16 <= buf + size && nvms < 256; ) {
            struct kinfo_vmentry *kv = (struct kinfo_vmentry *)p;
            if (kv->kve_structsize <= 0) break;
            if (p + kv->kve_structsize > buf + size) break;
            int pr = kv->kve_protection;
            if ((pr & KVME_PROT_READ) && (pr & KVME_PROT_WRITE)) {
                vms[nvms].type = (int)kv->kve_type;
                vms[nvms].start = (uint64_t)kv->kve_start;
                vms[nvms].end = (uint64_t)kv->kve_end;
                vms[nvms].size = vms[nvms].end - vms[nvms].start;
                nvms++;
            }
            p += kv->kve_structsize;
        }
        for (int k = 1; k < nvms - 1; k++) {
            if (vms[k].type != 1 ||
                vms[k].start < 0x200000000ULL || vms[k].start >= 0x300000000ULL)
                continue;
            if (vms[k].size < 0x4000u || vms[k].size > 0x10000u)
                continue;
            if (vms[k - 1].type == 1 && vms[k - 1].end == vms[k].start &&
                vms[k - 1].size >= 0x20000u && vms[k - 1].size <= 0x100000u &&
                vms[k + 1].type == 1 && vms[k + 1].start == vms[k].end &&
                vms[k + 1].size >= 0x100000u) {
                shm_base = vms[k].start;
                shm_rsz = vms[k].size;
                snprintf(shm_path, sizeof(shm_path), "SceAuOut2-Haptics@0x%lx",
                         (unsigned long)shm_base);
                if (vms[k].size == 0x4000u) break;
            }
        }
    }

    if (shm_base) {
        free(buf);
        uint32_t shm_len = shm_rsz > SHM_MAX_BYTES ? SHM_MAX_BYTES : (uint32_t)shm_rsz;
        if (g_mode == HAP_MODE_AUOUT2_SHM && g_found &&
            g_aud_pid == pid && g_live_va == shm_base && g_live_len == shm_len &&
            strcmp(g_shm_name, shm_path) == 0) {
            g_shm_idle_polls = 0;
            return 1;
        }
        g_aud_pid = pid;
        g_live_va = shm_base;
        g_live_len = shm_len;
        g_mode = HAP_MODE_AUOUT2_SHM;
        g_found = 1;
        g_shm_idle_polls = 0;
        g_shm_cursor = 0;
        memset(g_shm_hash, 0, sizeof(g_shm_hash));
        snprintf(g_shm_name, sizeof(g_shm_name), "%s", shm_path);

        log_line("haptics: locked %s (pid %d, 0x%lx, %u KB)",
                 g_shm_name, (int)pid, (unsigned long)shm_base, (unsigned)(shm_len / 1024u));

        pthread_mutex_lock(&g_hap_lock);
        haptics_dsp_reset_runtime(&g_dsp);
        haptics_fifo_reset(&g_fifo);
        g_shm_batch_grains = 1;
        g_live_large = 0;
        g_live_small = 0;
        g_latched_large = 0;
        g_latched_small = 0;
        g_diag.found = 1;
        g_diag.pid = (int)pid;
        g_diag.region_va = shm_base;
        g_diag.region_size = shm_rsz;
        g_diag.sig_off = 0;
        g_diag.live_off = 0;
        g_diag.active_slot_a = shm_len / SHM_GRAIN_BYTES;
        g_diag.active_slot_b = 0;
        g_diag.agc_low_pct = 100;
        g_diag.agc_high_pct = 100;
        snprintf(g_diag.status_msg, sizeof(g_diag.status_msg),
                 "locked %s (%u KB)", g_shm_name, (unsigned)(shm_len / 1024u));
        pthread_mutex_unlock(&g_hap_lock);
        return 1;
    }

    uint64_t best_base = 0, best_rsz = 0;
    uint32_t best_sig_off = 0;
    int best_score = -1;
    int rw_candidates = 0;
    int type11_candidates = 0;

    for (uint8_t *p = buf; p + 16 <= buf + size; ) {
        struct kinfo_vmentry *kv = (struct kinfo_vmentry *)p;
        if (kv->kve_structsize <= 0) break;
        uint64_t rsz = (uint64_t)kv->kve_end - (uint64_t)kv->kve_start;
        int pr = kv->kve_protection;
        int is_rw = (pr & KVME_PROT_READ) && (pr & KVME_PROT_WRITE);

        if (is_rw && rsz >= AUD_REGION_MIN && rsz <= AUD_REGION_MAX) {
            uint64_t base = (uint64_t)kv->kve_start;
            int type_ok = (kv->kve_type == AUD_REGION_TYPE);
            rw_candidates++;
            if (type_ok) type11_candidates++;

            /* 1. Fast path: check known +0x25000 signature offset */
            if (AUD_SIG_DEFAULT + AUD_SIG_TO_LIVE + BUF_BYTES * 2 <= rsz &&
                check_sig_at(pid, base, AUD_SIG_DEFAULT)) {
                int score = (type_ok ? 100 : 50) + (rsz == AUD_REGION_EXACT ? 50 : 0) + 25;
                if (score > best_score) {
                    best_score = score;
                    best_base = base;
                    best_rsz = rsz;
                    best_sig_off = AUD_SIG_DEFAULT;
                }
            } else if (best_score < 150) {
                /* 2. FW 13.60+ fallback: page-aligned signature scan across all RW regions */
                uint8_t page_hdr[32];
                for (uint32_t off = 0x1000u; off + AUD_SIG_TO_LIVE + BUF_BYTES * 2 <= rsz; off += 0x1000u) {
                    if (mdbg_copyout(pid, (intptr_t)(base + off), page_hdr, 20) == 0) {
                        uint32_t w0, w4;
                        memcpy(&w0, page_hdr, 4);
                        memcpy(&w4, page_hdr + 16, 4);
                        if (w0 == AUD_SIG0 && w4 == AUD_SIG1) {
                            int score = (type_ok ? 100 : 50) + (rsz == AUD_REGION_EXACT ? 40 : 0);
                            if (score > best_score) {
                                best_score = score;
                                best_base = base;
                                best_rsz = rsz;
                                best_sig_off = off;
                            }
                            break;
                        }
                    }
                }
            }
        }
        p += kv->kve_structsize;
    }

    if (!best_base && !s_dumped_map) {
        s_dumped_map = 1;
        int dumped = 0;
        log_line("haptics: dumping RW regions >= 0x%x of orbis_audiod pid %d (for FW 13.60 mapping):",
                 (unsigned)AUD_REGION_MIN, (int)pid);
        for (uint8_t *p = buf; p + 16 <= buf + size && dumped < 24; ) {
            struct kinfo_vmentry *kv = (struct kinfo_vmentry *)p;
            if (kv->kve_structsize <= 0) break;
            uint64_t rsz = (uint64_t)kv->kve_end - (uint64_t)kv->kve_start;
            int pr = kv->kve_protection;
            if ((pr & KVME_PROT_READ) && (pr & KVME_PROT_WRITE) && rsz >= AUD_REGION_MIN) {
                log_line("haptics:   map type=%d ssz=%d base=0x%lx size=0x%lx",
                         (int)kv->kve_type, kv->kve_structsize, (unsigned long)kv->kve_start, (unsigned long)rsz);
                dumped++;
            }
            p += kv->kve_structsize;
        }
    }
    free(buf);

    if (!best_base) {
        char err[128];
        snprintf(err, sizeof(err), "no signature in %d RW regions (%d type-11) of pid %d",
                 rw_candidates, type11_candidates, (int)pid);
        if (strcmp(err, s_last_err) != 0) {
            snprintf(s_last_err, sizeof(s_last_err), "%s", err);
            log_line("haptics: %s", err);
        }
        pthread_mutex_lock(&g_hap_lock);
        snprintf(g_diag.status_msg, sizeof(g_diag.status_msg), "%s", err);
        pthread_mutex_unlock(&g_hap_lock);
        return 0;
    }

    uint32_t live_off = best_sig_off + AUD_SIG_TO_LIVE;
    uint64_t avail = best_rsz - live_off;
    uint32_t live_len = avail > AUD_LIVE_MAX_LEN ? AUD_LIVE_MAX_LEN : (uint32_t)avail;

    g_aud_pid = pid;
    g_live_va = best_base + live_off;
    g_live_len = live_len;
    g_mode = HAP_MODE_LEGACY_POOL;
    g_found = 1;
    g_slot_a = POOL_FIRST_OFF;
    g_slot_b = 0;
    memset(g_grain_hash_a, 0, sizeof(g_grain_hash_a));
    memset(g_grain_hash_b, 0, sizeof(g_grain_hash_b));
    g_polls_since_scan = 9999;

    log_line("haptics: located orbis_audiod pid %d region 0x%lx (size 0x%lx, sig +0x%x, live +0x%x len 0x%x)",
             (int)pid, (unsigned long)best_base, (unsigned long)best_rsz,
             (unsigned)best_sig_off, (unsigned)live_off, (unsigned)live_len);

    pthread_mutex_lock(&g_hap_lock);
    g_diag.found = 1;
    g_diag.pid = (int)pid;
    g_diag.region_va = best_base;
    g_diag.region_size = best_rsz;
    g_diag.sig_off = best_sig_off;
    g_diag.live_off = live_off;
    snprintf(g_diag.status_msg, sizeof(g_diag.status_msg),
             "locked orbis_audiod pid %d (size 0x%lx, sig +0x%x, live +0x%x)",
             (int)pid, (unsigned long)best_rsz, (unsigned)best_sig_off, (unsigned)live_off);
    pthread_mutex_unlock(&g_hap_lock);
    return 1;
}

/* Scan the 56 KB pool window to pick the active L/R haptic mixer slot(s) */
static void rescan_active_slots(void)
{
    static float pool[AUD_LIVE_MAX_LEN / 4];
    uint32_t len = g_live_len > AUD_LIVE_MAX_LEN ? AUD_LIVE_MAX_LEN : g_live_len;
    for (uint32_t off = 0; off < len; off += 0x4000u) {
        uint32_t chunk = len - off > 0x4000u ? 0x4000u : (len - off);
        if (mdbg_copyout(g_aud_pid, (intptr_t)(g_live_va + off), (uint8_t *)pool + off, chunk) != 0) {
            g_found = 0;
            pthread_mutex_lock(&g_hap_lock);
            g_diag.found = 0;
            snprintf(g_diag.status_msg, sizeof(g_diag.status_msg), "read failed during scan; relocating");
            pthread_mutex_unlock(&g_hap_lock);
            return;
        }
    }

    float best_e = 0.0f, second_e = 0.0f;
    uint32_t best_off = 0, second_off = 0;
    uint64_t best_h0 = 0;

    for (uint32_t off = POOL_FIRST_OFF; off + BUF_BYTES <= len; off += BUF_BYTES) {
        const float *b = pool + (off / 4u);
        double e = 0.0;
        for (uint32_t i = 0; i < BUF_SAMP; i++) {
            float v = b[i];
            if (v == v && v > -1.5f && v < 1.5f) e += (double)v * (double)v;
        }
        float ef = (float)(e / (double)BUF_SAMP);
        if (ef > best_e) {
            second_e = best_e;
            second_off = best_off;
            best_e = ef;
            best_off = off;
            best_h0 = hash_grain(b);
        } else if (ef > second_e) {
            /* Keep second distinct active buffer (e.g. opposite L/R DualSense actuator channel) */
            if (hash_grain(b) != best_h0) {
                second_e = ef;
                second_off = off;
            }
        }
    }

    if (best_off >= POOL_FIRST_OFF && best_e > 1e-7f) {
        if (best_off != g_slot_a) {
            g_slot_a = best_off;
            memset(g_grain_hash_a, 0, sizeof(g_grain_hash_a));
        }
        uint32_t new_b = (second_off >= POOL_FIRST_OFF && second_e > best_e * 0.08f) ? second_off : 0;
        if (new_b != g_slot_b) {
            g_slot_b = new_b;
            memset(g_grain_hash_b, 0, sizeof(g_grain_hash_b));
        }
        pthread_mutex_lock(&g_hap_lock);
        g_diag.active_slot_a = g_slot_a / BUF_BYTES;
        g_diag.active_slot_b = g_slot_b ? (g_slot_b / BUF_BYTES) : 0;
        pthread_mutex_unlock(&g_hap_lock);
    }
    g_polls_since_scan = 0;
}

static void poll_auout2_shm_once(void)
{
    static float shm_buf[SHM_MAX_BYTES / 4u];
    uint32_t len = g_live_len > SHM_MAX_BYTES ? SHM_MAX_BYTES : g_live_len;
    uint32_t ngrains = len / SHM_GRAIN_BYTES;
    if (ngrains > SHM_MAX_GRAINS) ngrains = SHM_MAX_GRAINS;
    if (ngrains == 0) {
        g_found = 0;
        g_mode = HAP_MODE_NONE;
        debug_unlock();
        return;
    }

    if (mdbg_copyout(g_aud_pid, (intptr_t)g_live_va, shm_buf, len) != 0) {
        g_found = 0;
        g_mode = HAP_MODE_NONE;
        pthread_mutex_lock(&g_hap_lock);
        haptics_dsp_reset_runtime(&g_dsp);
        haptics_fifo_reset(&g_fifo);
        g_shm_batch_grains = 1;
        g_live_large = 0;
        g_live_small = 0;
        g_latched_large = 0;
        g_latched_small = 0;
        g_diag.found = 0;
        g_diag.agc_low_pct = 100;
        g_diag.agc_high_pct = 100;
        snprintf(g_diag.status_msg, sizeof(g_diag.status_msg), "SHM read failed; relocating");
        pthread_mutex_unlock(&g_hap_lock);
        debug_unlock();
        return;
    }

    int fresh = 0;

    pthread_mutex_lock(&g_hap_lock);
    uint32_t start = g_shm_cursor % ngrains;
    for (uint32_t step = 0; step < ngrains; step++) {
        uint32_t g = (start + step) % ngrains;
        const float *p = shm_buf + g * (GRAIN_SAMP * 2u);
        uint64_t h = hash_floats(p, GRAIN_SAMP * 2u);
        if (h == g_shm_hash[g]) continue;
        g_shm_hash[g] = h;
        g_shm_cursor = (g + 1u) % ngrains;

        haptics_dsp_process_stereo_grain(&g_dsp, p, GRAIN_SAMP);
        haptics_fifo_push(&g_fifo, g_dsp.out_large, g_dsp.out_small);
        g_diag.grains_processed++;
        fresh++;
    }

    if (fresh == 0) {
        g_shm_idle_polls++;
        if (g_fifo.count == 0 && haptics_should_decay_idle_poll(g_shm_idle_polls, g_shm_batch_grains)) {
            haptics_dsp_decay_tick(&g_dsp);
        }
    } else {
        if (fresh <= 8) g_shm_batch_grains = fresh;
        g_shm_idle_polls = 0;
    }

    g_live_large = g_dsp.out_large;
    g_live_small = g_dsp.out_small;
    g_polled_at = now_ms();
    g_diag.rms_low_milli = g_dsp.rms_low_milli;
    g_diag.rms_high_milli = g_dsp.rms_high_milli;
    uint8_t fl = 0, fs = 0;
    if (haptics_fifo_peek(&g_fifo, &fl, &fs)) {
        g_diag.hap_large = fl;
        g_diag.hap_small = fs;
    } else {
        g_diag.hap_large = g_live_large;
        g_diag.hap_small = g_live_small;
    }
    g_diag.agc_low_pct = (int)(g_dsp.agc_gain_low * 100.0f + 0.5f);
    g_diag.agc_high_pct = (int)(g_dsp.agc_gain_high * 100.0f + 0.5f);
    g_diag.active_slot_a = ngrains;
    pthread_mutex_unlock(&g_hap_lock);

    if (g_shm_idle_polls >= 960) {
        g_shm_idle_polls = 0;
        if (!locate_orbis_audiod()) {
            g_found = 0;
            g_mode = HAP_MODE_NONE;
            pthread_mutex_lock(&g_hap_lock);
            haptics_dsp_reset_runtime(&g_dsp);
            haptics_fifo_reset(&g_fifo);
            g_shm_batch_grains = 1;
            g_diag.found = 0;
            g_diag.agc_low_pct = 100;
            g_diag.agc_high_pct = 100;
            g_live_large = 0;
            g_live_small = 0;
            g_latched_large = 0;
            g_latched_small = 0;
            pthread_mutex_unlock(&g_hap_lock);
        }
    }
    debug_unlock();
}

static void poll_orbis_once(void)
{
    if (!debug_trylock()) return;   /* yield immediately if SceShellUI ptrace is running */

    if (!g_found) {
        elevate_privileges();
        locate_orbis_audiod();
        if (!g_found) {
            debug_unlock();
            return;
        }
    }

    if (g_mode == HAP_MODE_AUOUT2_SHM) {
        poll_auout2_shm_once();
        return;
    }

    if (g_polls_since_scan >= 50 || g_silent_polls >= 6) {
        rescan_active_slots();
        if (!g_found) {
            debug_unlock();
            return;
        }
    }
    g_polls_since_scan++;

    float buf_a[BUF_SAMP];
    float buf_b[BUF_SAMP];
    int have_b = (g_slot_b >= POOL_FIRST_OFF && g_slot_b + BUF_BYTES <= g_live_len);

    if (mdbg_copyout(g_aud_pid, (intptr_t)(g_live_va + g_slot_a), buf_a, BUF_BYTES) != 0) {
        g_found = 0;
        debug_unlock();
        return;
    }
    if (have_b && mdbg_copyout(g_aud_pid, (intptr_t)(g_live_va + g_slot_b), buf_b, BUF_BYTES) != 0) {
        have_b = 0;
    }
    debug_unlock();

    /* Process only freshly written 256-sample grains (if stereo pair active, combine L+R max instant amplitude) */
    float merged[GRAIN_SAMP];
    int fresh = 0;

    pthread_mutex_lock(&g_hap_lock);
    for (uint32_t g = 0; g < BUF_GRAINS; g++) {
        const float *ga = buf_a + g * GRAIN_SAMP;
        uint64_t ha = hash_grain(ga);
        int a_new = (ha != g_grain_hash_a[g]);
        g_grain_hash_a[g] = ha;

        int b_new = 0;
        const float *gb = NULL;
        if (have_b) {
            gb = buf_b + g * GRAIN_SAMP;
            uint64_t hb = hash_grain(gb);
            b_new = (hb != g_grain_hash_b[g]);
            g_grain_hash_b[g] = hb;
        }

        if (a_new || b_new) {
            if (a_new && b_new && gb) {
                for (uint32_t i = 0; i < GRAIN_SAMP; i++) {
                    float va = ga[i], vb = gb[i];
                    merged[i] = fabsf(vb) > fabsf(va) ? vb : va;
                }
                haptics_dsp_process_grain(&g_dsp, merged, GRAIN_SAMP);
            } else if (a_new) {
                haptics_dsp_process_grain(&g_dsp, ga, GRAIN_SAMP);
            } else if (gb) {
                haptics_dsp_process_grain(&g_dsp, gb, GRAIN_SAMP);
            }
            g_diag.grains_processed++;
            fresh++;
        }
    }

    if (fresh == 0) {
        g_silent_polls++;
        haptics_dsp_decay_tick(&g_dsp);
    } else if (g_dsp.rms_low_milli == 0 && g_dsp.rms_high_milli == 0) {
        g_silent_polls++;
    } else {
        g_silent_polls = 0;
    }

    g_live_large = g_dsp.out_large;
    g_live_small = g_dsp.out_small;
    g_polled_at = now_ms();
    g_diag.rms_low_milli = g_dsp.rms_low_milli;
    g_diag.rms_high_milli = g_dsp.rms_high_milli;
    g_diag.hap_large = g_live_large;
    g_diag.hap_small = g_live_small;
    pthread_mutex_unlock(&g_hap_lock);
}

#endif /* __PROSPERO__ */

static void *haptics_worker(void *arg)
{
    (void)arg;
    int idle_locate_ticks = 0;
    while (g_worker_running) {
        if (!g_enabled) {
            g_live_large = 0;
            g_live_small = 0;
            usleep(80000);
            continue;
        }
#ifdef __PROSPERO__
        if (usb_hotplug_rumble_pads() + bt_adapter_rumble_pads() <= 0) {
            g_live_large = 0;
            g_live_small = 0;
            /* Locate once in idle every ~5 s so dashboard diagnostics show FW 13.60 lock status */
            if (!g_found && ++idle_locate_ticks >= 62) {
                idle_locate_ticks = 0;
                if (debug_trylock()) {
                    elevate_privileges();
                    locate_orbis_audiod();
                    debug_unlock();
                }
            }
            usleep(80000);
            continue;
        }
        poll_orbis_once();
        if (!g_found) {
            usleep(250000); /* avoid starving debug_trylock when no haptics SHM exists yet */
            continue;
        }
#else
        (void)idle_locate_ticks;
#endif
        usleep(2500); /* 400 Hz (~1.25 ms avg pickup) for minimum impact latency */
    }
    return NULL;
}

void haptics_start(void)
{
    pthread_mutex_lock(&g_hap_lock);
    ensure_init_locked();
    pthread_mutex_unlock(&g_hap_lock);
    haptics_load_cfg();

    if (g_worker_running) return;
    g_worker_running = 1;
    if (pthread_create(&g_worker_thread, NULL, haptics_worker, NULL) != 0) {
        g_worker_running = 0;
        log_line("haptics: failed to start worker thread");
    } else {
        log_line("haptics: dual-band 48 kHz ERM engine started (gain=%d%%, gate=%d, sustain=%d%%, triggers=%d%%)",
                 g_diag.gain_pct, g_diag.gate_milli, g_diag.sustain_pct, g_diag.trigger_pct);
    }
}

void haptics_stop(void)
{
    if (!g_worker_running) return;
    g_worker_running = 0;
    pthread_join(g_worker_thread, NULL);
    g_live_large = 0;
    g_live_small = 0;
}

void haptics_get_levels(uint8_t *large_out, uint8_t *small_out)
{
    if (!g_enabled || (now_ms() - g_polled_at > LEVEL_STALE_MS)) {
        if (large_out) *large_out = 0;
        if (small_out) *small_out = 0;
        return;
    }
    if (large_out) *large_out = g_live_large;
    if (small_out) *small_out = g_live_small;
}

void haptics_peek_levels(uint8_t *large_out, uint8_t *small_out)
{
    pthread_mutex_lock(&g_hap_lock);
    if (!g_enabled || (now_ms() - g_polled_at > LEVEL_STALE_MS)) {
        pthread_mutex_unlock(&g_hap_lock);
        if (large_out) *large_out = 0;
        if (small_out) *small_out = 0;
        return;
    }
    uint8_t lg = 0, sm = 0;
    if (!haptics_fifo_peek(&g_fifo, &lg, &sm)) {
        lg = g_latched_large > g_live_large ? g_latched_large : g_live_large;
        sm = g_latched_small > g_live_small ? g_latched_small : g_live_small;
    }
    pthread_mutex_unlock(&g_hap_lock);
    if (large_out) *large_out = lg;
    if (small_out) *small_out = sm;
}

void haptics_consume_levels(uint8_t *large_out, uint8_t *small_out)
{
    pthread_mutex_lock(&g_hap_lock);
    if (!g_enabled || (now_ms() - g_polled_at > LEVEL_STALE_MS)) {
        haptics_fifo_reset(&g_fifo);
        g_latched_large = 0;
        g_latched_small = 0;
        pthread_mutex_unlock(&g_hap_lock);
        if (large_out) *large_out = 0;
        if (small_out) *small_out = 0;
        return;
    }
    uint8_t lg = 0, sm = 0;
    if (haptics_fifo_pop(&g_fifo, &lg, &sm)) {
        g_live_large = lg;
        g_live_small = sm;
    } else {
        lg = g_latched_large > g_live_large ? g_latched_large : g_live_large;
        sm = g_latched_small > g_live_small ? g_latched_small : g_live_small;
        g_latched_large = 0;
        g_latched_small = 0;
    }
    pthread_mutex_unlock(&g_hap_lock);
    if (large_out) *large_out = lg;
    if (small_out) *small_out = sm;
}

int haptics_trigger_pct(void)
{
    return g_trigger_pct;
}

void haptics_set_enabled(int on)
{
    pthread_mutex_lock(&g_hap_lock);
    ensure_init_locked();
    g_enabled = on ? 1 : 0;
    g_diag.enabled = g_enabled;
    if (!g_enabled) {
        haptics_fifo_reset(&g_fifo);
        g_shm_batch_grains = 1;
        g_dsp.env_low = g_dsp.env_high = 0.0f;
        g_dsp.out_large = g_dsp.out_small = 0;
        g_live_large = g_live_small = 0;
        g_latched_large = g_latched_small = 0;
    }
    pthread_mutex_unlock(&g_hap_lock);
}

int haptics_enabled(void)
{
    return g_enabled;
}

void haptics_set_tuning(int gain_pct, int gate_milli, int sustain_pct, int trigger_pct)
{
    pthread_mutex_lock(&g_hap_lock);
    ensure_init_locked();
    haptics_dsp_configure(&g_dsp, gain_pct, gate_milli, sustain_pct);
    if (gain_pct >= 20 && gain_pct <= 400) g_diag.gain_pct = gain_pct;
    if (gate_milli >= 0 && gate_milli <= 100) g_diag.gate_milli = gate_milli;
    if (sustain_pct >= 0 && sustain_pct <= 100) g_diag.sustain_pct = sustain_pct;
    if (trigger_pct >= 0 && trigger_pct <= 200) {
        g_trigger_pct = trigger_pct;
        g_diag.trigger_pct = trigger_pct;
    }
    pthread_mutex_unlock(&g_hap_lock);
}

void haptics_get_diag(haptics_diag_t *out)
{
    if (!out) return;
    pthread_mutex_lock(&g_hap_lock);
    ensure_init_locked();
    *out = g_diag;
    pthread_mutex_unlock(&g_hap_lock);
}

void haptics_save_cfg(void)
{
    haptics_diag_t d;
    haptics_get_diag(&d);
    FILE *f = fopen(HAPTICS_CFG_PATH ".tmp", "w");
    if (!f) return;
    fprintf(f, "enabled=%d\ngain_pct=%d\ngate_milli=%d\nsustain_pct=%d\ntrigger_pct=%d\n",
            d.enabled, d.gain_pct, d.gate_milli, d.sustain_pct, d.trigger_pct);
    if (fclose(f) == 0) rename(HAPTICS_CFG_PATH ".tmp", HAPTICS_CFG_PATH);
}

void haptics_load_cfg(void)
{
    FILE *f = fopen(HAPTICS_CFG_PATH, "r");
    if (!f) return;
    char line[64];
    int en = -1, gain = -1, gate = -1, sust = -1, trig = -1;
    while (fgets(line, sizeof(line), f)) {
        int v;
        if (sscanf(line, "enabled=%d", &v) == 1) en = v;
        else if (sscanf(line, "gain_pct=%d", &v) == 1) gain = v;
        else if (sscanf(line, "gate_milli=%d", &v) == 1) gate = v;
        else if (sscanf(line, "sustain_pct=%d", &v) == 1) sust = v;
        else if (sscanf(line, "trigger_pct=%d", &v) == 1) trig = v;
    }
    fclose(f);
    if (en >= 0) haptics_set_enabled(en);
    haptics_set_tuning(gain, gate, sust, trig);
}
