#include "pad_drivers.h"
#include "pad_rumble.h"
#include "trigger_effect.h"
#include "haptics.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Stub used only when linking haptics.c on host without usb_hotplug.c */
int usb_hotplug_rumble_pads(void) { return 0; }
int bt_adapter_rumble_pads(void) { return 0; }
int elevate_privileges(void) { return 1; }
int debug_trylock(void) { return 1; }
void debug_unlock(void) {}
pid_t find_process_by_name(const char *name) { (void)name; return -1; }

static void test_nova2_driver_lookup(void)
{
    /* Standby dongle (3537:2106) must NOT be claimed as a phantom pad */
    const pad_driver_t *standby = pad_driver_lookup(0x3537, 0x2106);
    assert(standby != NULL);
    assert(standby->type == CTRL_UNKNOWN);
    assert((standby->flags & PADDRV_IGNORE) != 0);

    /* Active 2.4G dongle (3537:1098) must match dedicated Nova 2 Lite XInput+Rumble driver */
    const pad_driver_t *nova = pad_driver_lookup(0x3537, 0x1098);
    assert(nova != NULL);
    assert(nova->type == CTRL_XBOX_XINPUT);
    assert(nova->conn == CONN_USB_DONGLE_24G);
    assert((nova->flags & PADDRV_XINPUT_LED_OUT) != 0);
    assert((nova->flags & PADDRV_RUMBLE_XINPUT) != 0);
    assert(strcmp(nova->name, "GameSir Nova 2 Lite (2.4G)") == 0);
}

static void test_dual_band_frequency_split(void)
{
    haptics_dsp_t dsp;
    float grain[HAPTICS_GRAIN_SAMPLES];

    /* 1. Low-frequency 55 Hz big hit / monster roar -> routes predominantly to heavy left ERM */
    haptics_dsp_init(&dsp);
    double phase = 0.0;
    for (int g = 0; g < 6; g++) {
        for (size_t i = 0; i < HAPTICS_GRAIN_SAMPLES; i++) {
            grain[i] = 0.28f * (float)sin(phase);
            phase += 2.0 * M_PI * 55.0 / 48000.0;
        }
        haptics_dsp_process_grain(&dsp, grain, HAPTICS_GRAIN_SAMPLES);
    }
    assert(dsp.out_large > 120);
    assert(dsp.out_large > dsp.out_small);

    /* 2. High-frequency 800 Hz sword slash / spark -> routes to light right ERM, heavy stays silent */
    haptics_dsp_init(&dsp);
    phase = 0.0;
    for (int g = 0; g < 4; g++) {
        for (size_t i = 0; i < HAPTICS_GRAIN_SAMPLES; i++) {
            grain[i] = 0.14f * (float)sin(phase);
            phase += 2.0 * M_PI * 800.0 / 48000.0;
        }
        haptics_dsp_process_grain(&dsp, grain, HAPTICS_GRAIN_SAMPLES);
    }
    assert(dsp.out_small > 100);
    assert(dsp.out_large == 0);

    /* 2b. Mid-low 160 Hz carving / light swing (2 grains @ 0.05f) -> small motor carries it, heavy stays silent */
    haptics_dsp_init(&dsp);
    phase = 0.0;
    for (int g = 0; g < 2; g++) {
        for (size_t i = 0; i < HAPTICS_GRAIN_SAMPLES; i++) {
            grain[i] = 0.05f * (float)sin(phase);
            phase += 2.0 * M_PI * 160.0 / 48000.0;
        }
        haptics_dsp_process_grain(&dsp, grain, HAPTICS_GRAIN_SAMPLES);
    }
    assert(dsp.out_large == 0);
    assert(dsp.out_small >= 40);

    /* 2c. Subtle UI menu click (1 grain, 600 Hz @ 0.015f) -> heavy motor stays silent, light tick stays gentle */
    haptics_dsp_init(&dsp);
    phase = 0.0;
    for (size_t i = 0; i < HAPTICS_GRAIN_SAMPLES; i++) {
        grain[i] = 0.015f * (float)sin(phase);
        phase += 2.0 * M_PI * 600.0 / 48000.0;
    }
    haptics_dsp_process_grain(&dsp, grain, HAPTICS_GRAIN_SAMPLES);
    assert(dsp.out_large == 0);
    assert(dsp.out_small < 45);

    /* 2d. Hard-panned stereo fine grain (L = 160 Hz @ 0.05f, R = 0) -> no -6 dB pan loss */
    float stereo[HAPTICS_GRAIN_SAMPLES * 2];
    haptics_dsp_init(&dsp);
    phase = 0.0;
    for (int g = 0; g < 2; g++) {
        for (size_t i = 0; i < HAPTICS_GRAIN_SAMPLES; i++) {
            stereo[2 * i] = 0.05f * (float)sin(phase);
            stereo[2 * i + 1] = 0.0f;
            phase += 2.0 * M_PI * 160.0 / 48000.0;
        }
        haptics_dsp_process_stereo_grain(&dsp, stereo, HAPTICS_GRAIN_SAMPLES);
    }
    assert(dsp.out_large == 0);
    assert(dsp.out_small >= 45);

    /* 2d2. Out-of-phase stereo side texture (L = -R, 180 Hz @ 0.04f) -> heavy stays silent, small pops */
    haptics_dsp_init(&dsp);
    phase = 0.0;
    for (int g = 0; g < 2; g++) {
        for (size_t i = 0; i < HAPTICS_GRAIN_SAMPLES; i++) {
            float s = 0.04f * (float)sin(phase);
            stereo[2 * i] = s;
            stereo[2 * i + 1] = -s;
            phase += 2.0 * M_PI * 180.0 / 48000.0;
        }
        haptics_dsp_process_stereo_grain(&dsp, stereo, HAPTICS_GRAIN_SAMPLES);
    }
    assert(dsp.out_large == 0);
    assert(dsp.out_small >= 45);

    /* 2e. Sustained fine-grain texture (12 grains of 200 Hz @ 0.025f) stays alive on small motor */
    haptics_dsp_init(&dsp);
    phase = 0.0;
    for (int g = 0; g < 12; g++) {
        for (size_t i = 0; i < HAPTICS_GRAIN_SAMPLES; i++) {
            grain[i] = 0.025f * (float)sin(phase);
            phase += 2.0 * M_PI * 200.0 / 48000.0;
        }
        haptics_dsp_process_grain(&dsp, grain, HAPTICS_GRAIN_SAMPLES);
    }
    assert(dsp.out_large == 0);
    assert(dsp.out_small >= 25);

    /* 3. Silence decay -> must return cleanly to 0 (no stuck motor buzz) */
    for (int t = 0; t < 40; t++) haptics_dsp_decay_tick(&dsp);
    assert(dsp.out_large == 0);
    assert(dsp.out_small == 0);
}

static void test_erm_stiction_overdrive_and_triggers(void)
{
    const pad_driver_t *nova = pad_driver_lookup(0x3537, 0x1098);
    pad_rumble_state_t st;
    pad_rumble_state_reset(&st);
    uint8_t off_eff[TRIGGER_EFFECT_LEN] = { 0x05 };
    pad_rumble_t out;
    uint8_t pkt[PAD_RUMBLE_MAX];

    /* Subtle 4% classic rumble (byte 10/255, < 24%) gets NO accel boost, still clears ERM floor */
    pad_rumble_mix(&st, 10, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
    uint8_t first_kick_pwm = out.large_pwm;
    assert(first_kick_pwm >= ERM_FLOOR_LARGE);

    /* Second tick at same subtle level matches tick 1 (no UI slam) */
    pad_rumble_mix(&st, 10, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
    assert(out.large_pwm == first_kick_pwm);

    /* Strong 40% hit (byte 100/255) gets strong velocity-deficit boost, settling lower as omega rises */
    pad_rumble_state_reset(&st);
    pad_rumble_mix(&st, 100, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
    uint8_t dead_stop_kick = out.large_pwm;
    for (int t = 0; t < 4; t++) pad_rumble_mix(&st, 100, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
    assert(dead_stop_kick >= out.large_pwm + 25);

    /* Rapid combo double-tap: brief 1-tick gap while shaft is spinning must NOT overshoot like a dead stop */
    pad_rumble_mix(&st, 0, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
    assert(out.large_pwm == 0);
    pad_rumble_mix(&st, 100, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
    assert(out.large_pwm < dead_stop_kick);

    /* Active-coast braking: spinning hard then dropping target commands PWM=0 while coasting, then catches */
    pad_rumble_state_reset(&st);
    for (int t = 0; t < 8; t++) pad_rumble_mix(&st, 200, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
    assert(out.large_pwm >= 150);
    pad_rumble_mix(&st, 40, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
    assert(out.large_pwm == 0);
    int caught = 0;
    for (int t = 0; t < 40; t++) {
        pad_rumble_mix(&st, 40, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
        if (out.large_pwm >= ERM_FLOOR_LARGE) { caught = 1; break; }
    }
    assert(caught == 1);

    /* Subtle UI click on small motor fires crisp 1-tick ballistic snap then cuts straight to 0 */
    pad_rumble_state_reset(&st);
    pad_rumble_mix(&st, 0, 0, off_eff, off_eff, 0, 0, 0, 25, 100, &out);
    assert(out.small_pwm >= ERM_FLOOR_SMALL);
    pad_rumble_mix(&st, 0, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
    assert(out.small_pwm == 0);

    /* Charge Blade Axe multi-hit: big slam -> brief dip -> follow-up phial hit must fire IMMEDIATELY */
    pad_rumble_state_reset(&st);
    for (int t = 0; t < 6; t++) pad_rumble_mix(&st, 200, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
    pad_rumble_mix(&st, 80, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
    pad_rumble_mix(&st, 130, 0, off_eff, off_eff, 0, 0, 0, 0, 100, &out);
    assert(out.large_pwm >= 100);

    /* Dual-stage heavy impact: heavy hit from low RPM fires 1-tick leading-edge snap on fast small motor */
    pad_rumble_state_reset(&st);
    pad_rumble_mix(&st, 0, 0, off_eff, off_eff, 0, 0, 150, 0, 100, &out);
    assert(out.small_pwm >= ERM_FLOOR_SMALL);
    for (int t = 0; t < 5; t++) pad_rumble_mix(&st, 0, 0, off_eff, off_eff, 0, 0, 150, 0, 100, &out);
    assert(out.small_pwm == 0);

    /* Wire packet for 3537:1098 is 8-byte XInput rumble */
    size_t n = pad_rumble_packet(nova, &out, 1, pkt);
    assert(n == 8);
    assert(pkt[0] == 0x00 && pkt[1] == 0x08 && pkt[3] == out.large_pwm && pkt[4] == out.small_pwm);

    /* Weapon adaptive trigger (MODE_WEAPON = 0x25, zones 2..5, strength 6):
     * entering zone fires 2-tick detent click, holding steady settles to 0! */
    pad_rumble_state_reset(&st);
    uint8_t weapon[TRIGGER_EFFECT_LEN] = { 0x25, 0x3c, 0x00, 6 };
    pad_rumble_mix(&st, 0, 0, off_eff, weapon, 0, 90, 0, 0, 100, &out);  /* tick 1: enter wall */
    assert(out.small_pwm >= ERM_FLOOR_SMALL);
    pad_rumble_mix(&st, 0, 0, off_eff, weapon, 0, 90, 0, 0, 100, &out);  /* tick 2 */
    assert(out.small_pwm >= ERM_FLOOR_SMALL);
    pad_rumble_mix(&st, 0, 0, off_eff, weapon, 0, 90, 0, 0, 100, &out);  /* tick 3: held steady -> silent! */
    assert(out.small_pwm == 0 && out.large_pwm == 0);
}

static void test_wilds_fast_pull(void)
{
    uint8_t wall[TRIGGER_EFFECT_LEN] = {0x22, 0x80, 1, 0x1d};
    uint8_t off[TRIGGER_EFFECT_LEN] = {5};
    pad_rumble_state_t st = {0};
    pad_rumble_t out;
    for (int i = 0; i < 10; i++) {
        int pos = i == 0 || i == 5 ? 0 : 255;
        pad_rumble_mix(&st, 0, 0, off, wall, 0, pos, 0, 0, 100, &out);
        assert(!!out.small_pwm == (i == 1 || i == 2 || i == 6 || i == 7));
        assert(!!out.large_pwm == (i == 1 || i == 6));
    }
    pad_rumble_state_reset(&st);
    pad_rumble_mix(&st, 0, 0, off, off, 255, 255, 0, 0, 100, &out);
    assert(!out.large_pwm && !out.small_pwm);
}

static void test_inter_grain_idle_decay(void)
{
    /* batch=1 (e.g. Wilds 256-frame grains): thresh=3 */
    assert(haptics_should_decay_idle_poll(0, 1) == 0);
    assert(haptics_should_decay_idle_poll(1, 1) == 0);
    assert(haptics_should_decay_idle_poll(2, 1) == 0);
    assert(haptics_should_decay_idle_poll(3, 1) == 1);
    assert(haptics_should_decay_idle_poll(4, 1) == 0);
    assert(haptics_should_decay_idle_poll(5, 1) == 1);

    /* batch=4 (e.g. Onimusha 1024-frame batches): thresh=9 */
    for (int i = 0; i <= 8; i++) assert(haptics_should_decay_idle_poll(i, 4) == 0);
    assert(haptics_should_decay_idle_poll(9, 4) == 1);
    assert(haptics_should_decay_idle_poll(10, 4) == 0);
    assert(haptics_should_decay_idle_poll(11, 4) == 1);
}

static void test_pacing_fifo(void)
{
    haptics_fifo_t f;
    uint8_t lg = 0, sm = 0;
    haptics_fifo_reset(&f);
    assert(haptics_fifo_peek(&f, &lg, &sm) == 0);
    assert(haptics_fifo_pop(&f, &lg, &sm) == 0);

    haptics_fifo_push(&f, 10, 20);
    haptics_fifo_push(&f, 30, 40);
    haptics_fifo_push(&f, 50, 60);
    haptics_fifo_push(&f, 70, 80);
    assert(haptics_fifo_peek(&f, &lg, &sm) == 1 && lg == 10 && sm == 20);
    assert(haptics_fifo_pop(&f, &lg, &sm) == 1 && lg == 10 && sm == 20);
    assert(haptics_fifo_pop(&f, &lg, &sm) == 1 && lg == 30 && sm == 40);
    assert(haptics_fifo_pop(&f, &lg, &sm) == 1 && lg == 50 && sm == 60);
    assert(haptics_fifo_pop(&f, &lg, &sm) == 1 && lg == 70 && sm == 80);
    assert(haptics_fifo_pop(&f, &lg, &sm) == 0);

    /* Bounded cap: pushing 16 entries keeps newest HAPTICS_FIFO_MAX (12) */
    for (int i = 0; i < 16; i++) haptics_fifo_push(&f, (uint8_t)(i + 1), (uint8_t)(i + 101));
    assert(f.count == HAPTICS_FIFO_MAX);
    assert(haptics_fifo_pop(&f, &lg, &sm) == 1 && lg == 5 && sm == 105);
}

static void test_shm_pid_companding_and_agc(void)
{
    /* 1. SHM PID parser */
    assert(haptics_parse_shm_pid("/SceAuOut2ChPShmPc4C0P60001") == 0xc4);
    assert(haptics_parse_shm_pid("/SceAuOut2ChPShmPa3C0P60000") == 0xa3);
    assert(haptics_parse_shm_pid("/SceAuOut2ChPShmPc4C0P0") == -1);
    assert(haptics_parse_shm_pid(NULL) == -1);

    /* 2. Quiet Onimusha light hit (6 grains of 240 Hz @ 0.010f, rms ~0.007) engages small motor,
     *    while idle floor (0.001f) stays strictly silent. */
    haptics_dsp_t dsp;
    float grain[HAPTICS_GRAIN_SAMPLES];
    haptics_dsp_init(&dsp);
    double phase = 0.0;
    for (int g = 0; g < 6; g++) {
        for (size_t i = 0; i < HAPTICS_GRAIN_SAMPLES; i++) {
            grain[i] = 0.010f * (float)sin(phase);
            phase += 2.0 * M_PI * 240.0 / 48000.0;
        }
        haptics_dsp_process_grain(&dsp, grain, HAPTICS_GRAIN_SAMPLES);
    }
    assert(dsp.out_large == 0);
    assert(dsp.out_small >= 26);

    haptics_dsp_init(&dsp);
    for (int g = 0; g < 6; g++) {
        for (size_t i = 0; i < HAPTICS_GRAIN_SAMPLES; i++) {
            grain[i] = 0.001f * (float)sin(phase);
            phase += 2.0 * M_PI * 240.0 / 48000.0;
        }
        haptics_dsp_process_grain(&dsp, grain, HAPTICS_GRAIN_SAMPLES);
    }
    assert(dsp.out_large == 0);
    assert(dsp.out_small == 0);

    /* 3. Bounded silence-frozen AGC + clean runtime reset preserving user tuning */
    haptics_dsp_init(&dsp);
    haptics_dsp_configure(&dsp, 120, 6, 50);
    phase = 0.0;
    for (int g = 0; g < 120; g++) {
        for (size_t i = 0; i < HAPTICS_GRAIN_SAMPLES; i++) {
            grain[i] = 0.04f * (float)sin(phase);
            phase += 2.0 * M_PI * 220.0 / 48000.0;
        }
        haptics_dsp_process_grain(&dsp, grain, HAPTICS_GRAIN_SAMPLES);
    }
    assert(dsp.agc_gain_high > 1.05f && dsp.agc_gain_high <= 1.65f);
    float frozen_high = dsp.agc_gain_high;
    for (int t = 0; t < 200; t++) haptics_dsp_decay_tick(&dsp);
    assert(dsp.agc_gain_high == frozen_high);

    haptics_dsp_reset_runtime(&dsp);
    assert(dsp.agc_gain_low == 1.0f);
    assert(dsp.agc_gain_high == 1.0f);
    assert(dsp.gain_pct == 120.0f);
    assert(dsp.gate == 0.006f);
    assert(dsp.sustain_pct == 50.0f);
}

static void test_gip_ds4_and_profiles(void)
{
    const pad_driver_t *nova = pad_driver_lookup(0x3537, 0x1098);
    const pad_driver_t *xbox = pad_driver_lookup(0x045e, 0x0b12);
    const pad_driver_t *ds4  = pad_driver_lookup(0x054c, 0x05c4);
    const pad_driver_t *hori = pad_driver_lookup(0x0f0d, 0x0055);
    assert(nova != NULL && xbox != NULL && ds4 != NULL && hori != NULL);

    pad_rumble_profile_t p_nova, p_xbox, p_ds4;
    pad_rumble_profile_for_driver(nova, &p_nova);
    pad_rumble_profile_for_driver(xbox, &p_xbox);
    pad_rumble_profile_for_driver(ds4,  &p_ds4);
    assert(p_nova.min_interval_ms == 5  && p_nova.express_ms == 2 && p_nova.has_impulse_triggers == 0);
    assert(p_xbox.min_interval_ms == 10 && p_xbox.express_ms == 0 && p_xbox.has_impulse_triggers == 1);
    assert(p_ds4.min_interval_ms  == 8  && p_ds4.express_ms  == 0 && p_ds4.has_impulse_triggers  == 0);

    /* GIP impulse trigger routing: vibration drives LT/RT without bleeding into grip motors */
    pad_rumble_state_t st;
    pad_rumble_state_reset(&st);
    uint8_t off_eff[TRIGGER_EFFECT_LEN] = { 0x05 };
    uint8_t vib_eff[TRIGGER_EFFECT_LEN] = { 0x26, 0xFF, 0x03, 0xFF, 0xFF, 0xFF, 0x3F, 0x00, 0x00, 10 };
    pad_rumble_t out;
    pad_rumble_mix_for_profile(&st, 0, 0, off_eff, vib_eff, 0, 128, 0, 0, 100, &p_xbox, &out);
    assert(out.r2 > 0 && out.l2 == 0);
    assert(out.large_pwm == 0 && out.small_pwm == 0);

    /* GIP 13-byte active packet */
    uint8_t pkt[PAD_RUMBLE_MAX];
    pad_rumble_t gr = { .large = 50, .small = 25, .l2 = 40, .r2 = 80, .large_pwm = 128, .small_pwm = 64 };
    size_t n = pad_rumble_packet(xbox, &gr, 7, pkt);
    assert(n == 13);
    assert(pkt[0] == 0x09 && pkt[1] == 0x00 && pkt[2] == 7 && pkt[3] == 0x09 && pkt[4] == 0x00 && pkt[5] == 0x0F);
    assert(pkt[6] == 40 && pkt[7] == 80 && pkt[8] == 50 && pkt[9] == 25);
    assert(pkt[10] == 0xFF && pkt[11] == 0x00 && pkt[12] == 0xEB);

    /* GIP 13-byte stop packet sends on_dur=0, repeat=0 */
    pad_rumble_t zero = { 0 };
    n = pad_rumble_packet(xbox, &zero, 8, pkt);
    assert(n == 13 && pkt[6] == 0 && pkt[7] == 0 && pkt[8] == 0 && pkt[9] == 0 && pkt[10] == 0 && pkt[12] == 0);

    /* DS4 32-byte USB output report 0x05 (motor-only valid_flag0=0x01, [4]=small, [5]=large) */
    n = pad_rumble_packet(ds4, &gr, 1, pkt);
    assert(n == 32);
    assert(pkt[0] == 0x05 && pkt[1] == 0x01 && pkt[2] == 0x00 && pkt[3] == 0x00);
    assert(pkt[4] == 64 && pkt[5] == 128);

    /* Horipad 4 FPS shares DS4 input protocol but has no motors -> returns 0 */
    assert(pad_rumble_packet(hori, &gr, 1, pkt) == 0);
}

int main(void)
{
    test_inter_grain_idle_decay();
    test_pacing_fifo();
    test_shm_pid_companding_and_agc();
    test_gip_ds4_and_profiles();
    test_wilds_fast_pull();
    test_nova2_driver_lookup();
    test_dual_band_frequency_split();
    test_erm_stiction_overdrive_and_triggers();
    printf("PASS test_nova2_haptics (driver IDs, dual-band crossover, ERM floor/overdrive, trigger detents)\n");
    return 0;
}
