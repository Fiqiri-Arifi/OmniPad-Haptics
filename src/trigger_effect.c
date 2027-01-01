#include "trigger_effect.h"

#include <string.h>

enum {
    MODE_OFF         = 0x05,
    MODE_RESIST_RAW  = 0x01, /* 1: start pos, 2: force */
    MODE_SECTION_RAW = 0x02, /* 1: start pos, 2: end pos */
    MODE_VIBRATE_RAW = 0x06, /* 1: freq, 2: amplitude, 3: start pos */
    MODE_FEEDBACK    = 0x21, /* 1-2: 10-bit zone mask, 3-6: 3-bit strength per zone */
    MODE_SLOPE       = 0x22, /* 1-2: start/end zone mask, 3: strength */
    MODE_GALLOP      = 0x23, /* 1-2: start/end zone mask, 3: timing, 4: freq */
    MODE_WEAPON      = 0x25, /* 1-2: start/end zone mask, 3: strength */
    MODE_VIBRATION   = 0x26, /* 1-2: 10-bit zone mask, 3-6: 3-bit amp per zone, 9: freq */
    MODE_MACHINE     = 0x27  /* 1-2: start/end zone mask, 3: amp A (0..2) & B (3..5) */
};

#define ZONES       10
#define REST_POS    10
#define RESIST_MIN  18
#define RESIST_MAX  55
#define VIBRATE_MIN 25
#define VIBRATE_MAX 100

static uint8_t scale_resist(unsigned s7)
{
    return (uint8_t)(RESIST_MIN + (RESIST_MAX - RESIST_MIN) * (s7 & 7u) / 7u);
}

static uint8_t scale_vibrate(unsigned a7)
{
    return (uint8_t)(VIBRATE_MIN + (VIBRATE_MAX - VIBRATE_MIN) * (a7 & 7u) / 7u);
}

static int zone_span(unsigned mask, int *first, int *last)
{
    mask &= (1u << ZONES) - 1u;
    if (!mask) return 0;
    *first = __builtin_ctz(mask);
    *last = 31 - __builtin_clz(mask);
    return 1;
}

void trigger_effect_eval(const uint8_t e[TRIGGER_EFFECT_LEN], uint8_t pos, trigger_eval_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!e || pos < REST_POS) return;

    int zone = (int)pos * ZONES / 256;
    unsigned mask = (unsigned)e[1] | ((unsigned)e[2] << 8);
    uint32_t packed = (uint32_t)e[3] | ((uint32_t)e[4] << 8) |
                      ((uint32_t)e[5] << 16) | ((uint32_t)e[6] << 24);
    unsigned in_zone = (mask >> zone) & 1u;
    int first = 0, last = 0;

    switch (e[0]) {
    case MODE_FEEDBACK:
        if (in_zone) {
            out->kind = TRIG_KIND_RESIST;
            out->level = scale_resist(packed >> (3 * zone));
            out->zone_active = 1;
        }
        break;
    case MODE_WEAPON:
    case MODE_SLOPE:
        if (zone_span(mask, &first, &last)) {
            if (zone >= first && zone < last) {
                out->kind = TRIG_KIND_RESIST;
                out->level = scale_resist(e[3]);
                out->zone_active = 1;
            } else if (first < last && zone >= last) {
                /* A fast pull can skip the entire 0x22 wall between USB ticks. */
                out->kind = TRIG_KIND_RESIST;
                out->level = scale_resist(e[3]);
                out->zone_active = 2;
            }
        }
        break;
    case MODE_RESIST_RAW:
        if (pos >= e[1] && e[2] > 0) {
            out->kind = TRIG_KIND_RESIST;
            out->level = (uint8_t)(RESIST_MIN + (RESIST_MAX - RESIST_MIN) * e[2] / 255);
            out->zone_active = 1;
        }
        break;
    case MODE_SECTION_RAW:
        if (pos >= e[1] && pos <= e[2]) {
            out->kind = TRIG_KIND_RESIST;
            out->level = scale_resist(4);
            out->zone_active = 1;
        }
        break;
    case MODE_VIBRATION:
        if (in_zone && ((packed >> (3 * zone)) & 7u) > 0) {
            out->kind = TRIG_KIND_VIBRATE;
            out->level = scale_vibrate(packed >> (3 * zone));
            out->zone_active = 1;
        }
        break;
    case MODE_MACHINE:
        if (zone_span(mask, &first, &last) && zone >= first && zone <= last) {
            unsigned a = e[3] & 7u, b = (e[3] >> 3) & 7u;
            unsigned hi = a > b ? a : b;
            if (hi > 0) {
                out->kind = TRIG_KIND_VIBRATE;
                out->level = scale_vibrate(hi);
                out->zone_active = 1;
            }
        }
        break;
    case MODE_GALLOP:
        if (zone_span(mask, &first, &last) && zone >= first && zone <= last) {
            out->kind = TRIG_KIND_VIBRATE;
            out->level = scale_vibrate(4);
            out->zone_active = 1;
        }
        break;
    case MODE_VIBRATE_RAW:
        if (pos >= e[3] && e[2] > 0) {
            out->kind = TRIG_KIND_VIBRATE;
            out->level = (uint8_t)(VIBRATE_MIN + (VIBRATE_MAX - VIBRATE_MIN) * e[2] / 255);
            out->zone_active = 1;
        }
        break;
    case MODE_OFF:
    default:
        break;
    }
}

uint8_t trigger_effect_level(const uint8_t e[TRIGGER_EFFECT_LEN], uint8_t pos)
{
    trigger_eval_t ev;
    trigger_effect_eval(e, pos, &ev);
    if (ev.kind == TRIG_KIND_RESIST && ev.zone_active == 2) return 0;
    return ev.level;
}
