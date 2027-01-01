#ifndef PAD_RUMBLE_H
#define PAD_RUMBLE_H

/* Unified motor translator for asymmetric ERM pads (GameSir Nova 2 Lite) and GIP pads.
 *
 * Combines three PS5 DualSense feedback channels:
 *   1. Classic rumble motor bytes (large, small: 0..255) from scePadVirtualDeviceGetRemoteSetting
 *   2. Dual-band 48 kHz DualSense haptics (hap_large <135 Hz, hap_small >135 Hz: 0..255)
 *   3. Adaptive trigger effects (L2/R2 vibration -> grip buzz; weapon/resistance wall -> 32 ms detent click)
 *
 * Then applies ERM motor physics compensation for XInput pads:
 *   - Stiction floor: overcomes brush/shaft static friction so subtle 3-15% DualSense textures
 *     actually spin the motors instead of stalling silently below PWM ~30/255.
 *   - 1-tick (16 ms) spin-up overdrive kick when accelerating from rest (PWM == 0), cutting
 *     heavy-weight spin-up lag from ~45 ms down to ~15 ms. */

#include "pad_drivers.h"
#include "trigger_effect.h"

#include <stdint.h>
#include <stddef.h>

#define PAD_RUMBLE_NONE     0
#define PAD_RUMBLE_MOTORS   1
#define PAD_RUMBLE_TRIGGERS 2

#define PAD_RUMBLE_MAX      32

/*Nova 2 Lite ERM physical PWM stiction floors (0..255): below these the weight stalls silently */
#define ERM_FLOOR_LARGE     28
#define ERM_FLOOR_SMALL     18

typedef struct {
    int   floor_large;
    int   floor_small;
    float tau_up_large;
    float tau_down_large;
    float tau_up_small;
    float tau_down_small;
    int   min_interval_ms;
    int   express_ms;
    int   has_impulse_triggers;
} pad_rumble_profile_t;

typedef struct {
    uint8_t large;      /* logical heavy motor demand, 0..100 (for GIP / dashboard) */
    uint8_t small;      /* logical light motor demand, 0..100 */
    uint8_t l2, r2;     /* GIP trigger motors, 0..100 */
    uint8_t large_pwm;  /* shaped XInput ERM PWM byte, 0..255 (with stiction floor + overdrive) */
    uint8_t small_pwm;  /* shaped XInput ERM PWM byte, 0..255 */
} pad_rumble_t;

/* Explicit per-slot state for detent edge detection and closed-loop ERM velocity observer */
typedef struct {
    uint8_t prev_large_pwm;
    uint8_t prev_small_pwm;
    uint8_t prev_large_pct;
    uint8_t prev_small_pct;
    float   omega_large;
    float   omega_small;
    uint8_t l2_zone_state;
    uint8_t r2_zone_state;
    uint8_t detent_ticks;
    uint8_t detent_level;
} pad_rumble_state_t;

void pad_rumble_state_reset(pad_rumble_state_t *st);

/* Select ERM physics, rate cap, and impulse-trigger routing for a USB driver. */
void pad_rumble_profile_for_driver(const pad_driver_t *drv, pad_rumble_profile_t *out);

/* Mix all feedback sources into `out` using an explicit controller motor profile. */
void pad_rumble_mix_for_profile(pad_rumble_state_t *st,
                                uint8_t classic_large, uint8_t classic_small,
                                const uint8_t l2_effect[TRIGGER_EFFECT_LEN],
                                const uint8_t r2_effect[TRIGGER_EFFECT_LEN],
                                uint8_t l2_pos, uint8_t r2_pos,
                                uint8_t hap_large, uint8_t hap_small,
                                int trigger_mix_pct,
                                const pad_rumble_profile_t *prof,
                                pad_rumble_t *out);

/* Mix all feedback sources into `out`, updating per-slot `st` using the default XInput/Nova 2 Lite profile.
 * `trigger_mix_pct` (0..200, default 100) scales adaptive-trigger -> grip/impulse motor translation. */
void pad_rumble_mix(pad_rumble_state_t *st,
                    uint8_t classic_large, uint8_t classic_small,
                    const uint8_t l2_effect[TRIGGER_EFFECT_LEN],
                    const uint8_t r2_effect[TRIGGER_EFFECT_LEN],
                    uint8_t l2_pos, uint8_t r2_pos,
                    uint8_t hap_large, uint8_t hap_small,
                    int trigger_mix_pct,
                    pad_rumble_t *out);

/* Build wire packet for a USB controller's interrupt OUT endpoint. Returns packet length or 0. */
size_t pad_rumble_packet(const pad_driver_t *drv, const pad_rumble_t *r,
                         uint8_t seq, uint8_t out[PAD_RUMBLE_MAX]);

#endif /* PAD_RUMBLE_H */
