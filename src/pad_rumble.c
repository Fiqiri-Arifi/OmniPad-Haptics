#include "pad_rumble.h"

#include <math.h>
#include <string.h>

void pad_rumble_state_reset(pad_rumble_state_t *st)
{
    if (st) memset(st, 0, sizeof(*st));
}

/* Smooth perceptual lift for classic 0..255 motor bytes -> 0..100% demand */
static int classic_to_pct(uint8_t raw)
{
    if (raw == 0) return 0;
    float norm = (float)raw / 255.0f;
    float lifted = powf(norm, 0.78f);
    int pct = (int)(lifted * 100.0f + 0.5f);
    return pct < 1 ? 1 : (pct > 100 ? 100 : pct);
}

/* Combine two 0..100 sources without masking when both fire together */
static int blend_pct(int a, int b)
{
    int hi = a > b ? a : b;
    int lo = a > b ? b : a;
    int sum = hi + (lo / 4);
    return sum > 100 ? 100 : sum;
}

/* Closed-loop virtual ERM velocity observer (dt = 5 ms @ 200 Hz):
 * - Active-Coast Brake: cuts PWM to 0 whenever modeled shaft speed exceeds target + brake_margin,
 *   letting mechanical friction brake at max physical rate until speed reaches target.
 * - Velocity-Deficit Feedforward: boosts torque proportional to (desired - omega) so cold starts
 *   snap instantly while rapid combo double-taps on a spinning shaft never overshoot. */
static uint8_t shape_erm_closed_loop(int pct, int prev_pct, int floor_pwm,
                                     float tau_up_ms, float tau_down_ms,
                                     float friction_tick, float brake_margin,
                                     float k_accel, int accel_min_pct,
                                     int kick_cap, float *omega)
{
    const float dt_ms = 5.0f;
    float w = omega ? *omega : 0.0f;
    float desired = (pct > 0) ? ((float)(pct > 100 ? 100 : pct) / 100.0f) : 0.0f;
    int rising = (pct > prev_pct + 4);
    int pwm = 0;

    /* Rising-edge-safe active-coast brake: brake tightly on deceleration without stuttering holds or muting rising hits */
    int should_brake = (pct <= 0) || (!rising && pct < prev_pct && (w > desired + brake_margin));

    if (!should_brake) {
        int span = 255 - floor_pwm;
        int raw_pwm = floor_pwm + ((pct > 100 ? 100 : pct) - 1) * span / 99;
        float u = desired;
        int boosted = 0;
        if (desired > w && pct >= accel_min_pct) {
            u += k_accel * (desired - w);
            boosted = 1;
        }
        if (u > 1.0f) u = 1.0f;
        pwm = floor_pwm + (int)(u * (float)span + 0.5f);
        if (pwm > 255) pwm = 255;
        if (boosted && pwm > raw_pwm && pwm > kick_cap) {
            pwm = (raw_pwm > kick_cap) ? raw_pwm : kick_cap;
        }
    }

    float u_eff = (pwm > 0) ? ((float)pwm / 255.0f) : 0.0f;
    if (u_eff > w) {
        w += (dt_ms / tau_up_ms) * (u_eff - w);
    } else {
        w += (dt_ms / tau_down_ms) * (u_eff - w);
        if (pwm == 0) w -= friction_tick;
    }
    if (w < 0.0f) w = 0.0f;
    if (w > 1.0f) w = 1.0f;
    if (omega) *omega = w;

    return (uint8_t)pwm;
}

void pad_rumble_profile_for_driver(const pad_driver_t *drv, pad_rumble_profile_t *out)
{
    if (!out) return;
    if (drv && (drv->flags & PADDRV_RUMBLE_GIP)) {
        /* Xbox One / Series GIP: real impulse triggers, 10 ms SDL3 rate cap, softer ERM floors */
        out->floor_large = 20;
        out->floor_small = 14;
        out->tau_up_large = 22.0f;
        out->tau_down_large = 48.0f;
        out->tau_up_small = 9.0f;
        out->tau_down_small = 19.0f;
        out->min_interval_ms = 10;
        out->express_ms = 0;
        out->has_impulse_triggers = 1;
        return;
    }
    if (drv && (drv->flags & PADDRV_RUMBLE_DS4)) {
        /* Sony DualShock 4 USB: 0x05 motor-only report at 125 Hz (8 ms), heavier left weight */
        out->floor_large = 18;
        out->floor_small = 14;
        out->tau_up_large = 26.0f;
        out->tau_down_large = 55.0f;
        out->tau_up_small = 9.0f;
        out->tau_down_small = 18.0f;
        out->min_interval_ms = 8;
        out->express_ms = 0;
        out->has_impulse_triggers = 0;
        return;
    }
    /* Default / XInput (hardware-verified on GameSir Nova 2 Lite 2.4G) */
    out->floor_large = ERM_FLOOR_LARGE;
    out->floor_small = ERM_FLOOR_SMALL;
    out->tau_up_large = 24.0f;
    out->tau_down_large = 52.0f;
    out->tau_up_small = 9.5f;
    out->tau_down_small = 20.0f;
    out->min_interval_ms = 5;
    out->express_ms = 2;
    out->has_impulse_triggers = 0;
}

void pad_rumble_mix_for_profile(pad_rumble_state_t *st,
                                uint8_t classic_large, uint8_t classic_small,
                                const uint8_t l2_effect[TRIGGER_EFFECT_LEN],
                                const uint8_t r2_effect[TRIGGER_EFFECT_LEN],
                                uint8_t l2_pos, uint8_t r2_pos,
                                uint8_t hap_large, uint8_t hap_small,
                                int trigger_mix_pct,
                                const pad_rumble_profile_t *prof,
                                pad_rumble_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    pad_rumble_profile_t def_prof;
    if (!prof) {
        pad_rumble_profile_for_driver(NULL, &def_prof);
        prof = &def_prof;
    }
    if (trigger_mix_pct < 0) trigger_mix_pct = 0;
    if (trigger_mix_pct > 200) trigger_mix_pct = 200;

    int lg = classic_to_pct(classic_large);
    int sm = classic_to_pct(classic_small);

    int h_lg = ((int)hap_large * 100 + 127) / 255;
    int h_sm = ((int)hap_small * 100 + 127) / 255;

    lg = blend_pct(lg, h_lg);
    sm = blend_pct(sm, h_sm);

    trigger_eval_t ev_l2, ev_r2;
    trigger_effect_eval(l2_effect, l2_pos, &ev_l2);
    trigger_effect_eval(r2_effect, r2_pos, &ev_r2);

    out->l2 = (ev_l2.kind == TRIG_KIND_RESIST && ev_l2.zone_active == 2) ? 0 : ev_l2.level;
    out->r2 = (ev_r2.kind == TRIG_KIND_RESIST && ev_r2.zone_active == 2) ? 0 : ev_r2.level;

    /* Translate DualSense Adaptive Triggers: physical impulse triggers on GIP, grip cues on 2-motor pads */
    if (trigger_mix_pct > 0) {
        if (prof->has_impulse_triggers) {
            int l2_out = 0, r2_out = 0;
            if (ev_l2.kind == TRIG_KIND_VIBRATE) l2_out = (ev_l2.level * trigger_mix_pct) / 100;
            else if (ev_l2.kind == TRIG_KIND_RESIST && ev_l2.zone_active == 1) l2_out = (ev_l2.level * trigger_mix_pct) / 100;
            if (ev_r2.kind == TRIG_KIND_VIBRATE) r2_out = (ev_r2.level * trigger_mix_pct) / 100;
            else if (ev_r2.kind == TRIG_KIND_RESIST && ev_r2.zone_active == 1) r2_out = (ev_r2.level * trigger_mix_pct) / 100;

            if (st) {
                if (ev_l2.kind == TRIG_KIND_RESIST && ev_l2.zone_active > st->l2_zone_state) {
                    int lvl = (ev_l2.level * 85 * trigger_mix_pct) / 10000;
                    if (lvl < 25) lvl = 25;
                    if (lvl > 100) lvl = 100;
                    if (lvl > l2_out) l2_out = lvl;
                }
                if (ev_r2.kind == TRIG_KIND_RESIST && ev_r2.zone_active > st->r2_zone_state) {
                    int lvl = (ev_r2.level * 90 * trigger_mix_pct) / 10000;
                    if (lvl < 25) lvl = 25;
                    if (lvl > 100) lvl = 100;
                    if (lvl > r2_out) r2_out = lvl;
                }
                st->l2_zone_state = ev_l2.zone_active;
                st->r2_zone_state = ev_r2.zone_active;
            }
            out->l2 = (uint8_t)(l2_out > 100 ? 100 : (l2_out < 0 ? 0 : l2_out));
            out->r2 = (uint8_t)(r2_out > 100 ? 100 : (r2_out < 0 ? 0 : r2_out));
        } else {
            int trig_vib = 0;
            if (ev_l2.kind == TRIG_KIND_VIBRATE && ev_l2.level > trig_vib) trig_vib = ev_l2.level;
            if (ev_r2.kind == TRIG_KIND_VIBRATE && ev_r2.level > trig_vib) trig_vib = ev_r2.level;

            if (trig_vib > 0) {
                int vib_sm = (trig_vib * 55 * trigger_mix_pct) / 10000;
                int vib_lg = (trig_vib * 18 * trigger_mix_pct) / 10000;
                sm = blend_pct(sm, vib_sm);
                lg = blend_pct(lg, vib_lg);
            }

            if (st) {
                /* Fire a 2-tick crisp tactile click when crossing into a resistance wall (0->1)
                 * or snapping past a weapon breakaway point (1->2), then stay quiet while held steady. */
                if (ev_l2.kind == TRIG_KIND_RESIST && ev_l2.zone_active > st->l2_zone_state) {
                    st->detent_ticks = 2;
                    int lvl = (ev_l2.level * 75 * trigger_mix_pct) / 10000;
                    st->detent_level = (uint8_t)(lvl < 18 ? 18 : (lvl > 70 ? 70 : lvl));
                }
                if (ev_r2.kind == TRIG_KIND_RESIST && ev_r2.zone_active > st->r2_zone_state) {
                    st->detent_ticks = 2;
                    int lvl = (ev_r2.level * 85 * trigger_mix_pct) / 10000;
                    if (lvl < 22) lvl = 22;
                    if (lvl > 80) lvl = 80;
                    if (lvl > st->detent_level) st->detent_level = (uint8_t)lvl;
                }
                st->l2_zone_state = ev_l2.zone_active;
                st->r2_zone_state = ev_r2.zone_active;

                if (st->detent_ticks > 0) {
                    sm = blend_pct(sm, st->detent_level);
                    /* Second tick (weapon snap) adds a subtle thud on the heavy weight */
                    if (st->detent_ticks == 2 && (ev_r2.zone_active == 2 || ev_l2.zone_active == 2)) {
                        lg = blend_pct(lg, st->detent_level / 2);
                    }
                    st->detent_ticks--;
                    if (st->detent_ticks == 0) st->detent_level = 0;
                }
            }
        }
    } else if (prof->has_impulse_triggers) {
        out->l2 = 0;
        out->r2 = 0;
    }

    out->large = (uint8_t)(lg > 100 ? 100 : lg);
    out->small = (uint8_t)(sm > 100 ? 100 : sm);

    float omega_lg = st ? st->omega_large : 0.0f;
    float omega_sm = st ? st->omega_small : 0.0f;
    int prev_lg_pct = st ? (int)st->prev_large_pct : 0;
    int prev_sm_pct = st ? (int)st->prev_small_pct : 0;

    /* Dual-stage impact crispness: fire a 1-tick leading-edge snap on the fast small motor
     * when a big hit arrives from low RPM OR jumps sharply over an ongoing rumble. */
    if ((omega_lg < 0.18f && out->large >= 30) ||
        (out->large >= 35 && out->large > prev_lg_pct + 18)) {
        int snap = out->large / 2;
        if (snap > 45) snap = 45;
        if (out->small < snap) out->small = (uint8_t)snap;
    }

    out->large_pwm = shape_erm_closed_loop(out->large, prev_lg_pct, prof->floor_large,
                                           prof->tau_up_large, prof->tau_down_large, 0.014f, 0.09f,
                                           1.05f, 24, 250, &omega_lg);
    out->small_pwm = shape_erm_closed_loop(out->small, prev_sm_pct, prof->floor_small,
                                           prof->tau_up_small, prof->tau_down_small, 0.022f, 0.06f,
                                           1.25f, 1, 225, &omega_sm);

    if (st) {
        st->omega_large = omega_lg;
        st->omega_small = omega_sm;
        st->prev_large_pwm = out->large_pwm;
        st->prev_small_pwm = out->small_pwm;
        st->prev_large_pct = out->large;
        st->prev_small_pct = out->small;
    }
}

void pad_rumble_mix(pad_rumble_state_t *st,
                    uint8_t classic_large, uint8_t classic_small,
                    const uint8_t l2_effect[TRIGGER_EFFECT_LEN],
                    const uint8_t r2_effect[TRIGGER_EFFECT_LEN],
                    uint8_t l2_pos, uint8_t r2_pos,
                    uint8_t hap_large, uint8_t hap_small,
                    int trigger_mix_pct,
                    pad_rumble_t *out)
{
    pad_rumble_mix_for_profile(st, classic_large, classic_small,
                               l2_effect, r2_effect, l2_pos, r2_pos,
                               hap_large, hap_small, trigger_mix_pct, NULL, out);
}

size_t pad_rumble_packet(const pad_driver_t *drv, const pad_rumble_t *r,
                         uint8_t seq, uint8_t out[PAD_RUMBLE_MAX])
{
    if (!drv || !r || !out) return 0;
    memset(out, 0, PAD_RUMBLE_MAX);

    if ((drv->flags & PADDRV_RUMBLE_XINPUT) && drv->type == CTRL_XBOX_XINPUT) {
        /* Standard 8-byte XInput interrupt OUT rumble command */
        out[0] = 0x00;
        out[1] = 0x08;
        out[2] = 0x00;
        out[3] = r->large_pwm;
        out[4] = r->small_pwm;
        return 8;
    }
    if (drv->flags & PADDRV_RUMBLE_GIP) {
        /* 13-byte Xbox One/Series GIP motor report (Linux xpad.c / SDL_hidapi_xboxone.c):
         * [5]=0x0F enables LT/RT/strong/weak, each 0..100. Send on_dur=0, repeat=0 on stop. */
        uint8_t strong = r->large_pwm ? (uint8_t)(((int)r->large_pwm * 100 + 127) / 255) : 0;
        uint8_t weak   = r->small_pwm ? (uint8_t)(((int)r->small_pwm * 100 + 127) / 255) : 0;
        if (r->large_pwm && strong == 0) strong = 1;
        if (r->small_pwm && weak == 0) weak = 1;
        uint8_t lt = r->l2 > 100 ? 100 : r->l2;
        uint8_t rt = r->r2 > 100 ? 100 : r->r2;
        int any_on = (lt || rt || strong || weak);
        out[0] = 0x09;
        out[1] = 0x00;
        out[2] = seq;
        out[3] = 0x09;
        out[4] = 0x00;
        out[5] = 0x0F;
        out[6] = lt;
        out[7] = rt;
        out[8] = strong;
        out[9] = weak;
        out[10] = any_on ? 0xFF : 0x00;
        out[11] = 0x00;
        out[12] = any_on ? 0xEB : 0x00;
        return 13;
    }
    if (drv->flags & PADDRV_RUMBLE_DS4) {
        /* 32-byte Sony DualShock 4 USB output report 0x05 (hid-playstation.c / SDL_hidapi_ps4.c):
         * valid_flag0=0x01 updates motors only without touching lightbar RGB. */
        out[0] = 0x05;
        out[1] = 0x01;
        out[2] = 0x00;
        out[3] = 0x00;
        out[4] = r->small_pwm;
        out[5] = r->large_pwm;
        return 32;
    }
    (void)seq;
    return 0;
}
