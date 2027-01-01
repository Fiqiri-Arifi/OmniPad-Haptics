#ifndef TRIGGER_EFFECT_H
#define TRIGGER_EFFECT_H

#include <stdint.h>

/* DualSense adaptive-trigger block as packed by scePadSetTriggerEffect:
 * byte 0 = mode, bytes 1..10 = mode parameters. */
#define TRIGGER_EFFECT_LEN 11

typedef enum {
    TRIG_KIND_NONE = 0,
    TRIG_KIND_RESIST = 1,   /* static wall / slope / weapon detent */
    TRIG_KIND_VIBRATE = 2   /* active oscillation (machine gun, bowgun, charge buzz) */
} trigger_effect_kind_t;

typedef struct {
    trigger_effect_kind_t kind;
    uint8_t               level;      /* 0..100 intensity at current trigger travel `pos` */
    uint8_t               zone_active;/* 1 while finger is inside the active resistance/weapon span */
} trigger_eval_t;

/* Evaluate one DualSense trigger effect at current trigger travel `pos` (0..255). */
void trigger_effect_eval(const uint8_t effect[TRIGGER_EFFECT_LEN], uint8_t pos, trigger_eval_t *out);

/* Convenience scalar level (0..100) for GIP trigger motors. */
uint8_t trigger_effect_level(const uint8_t effect[TRIGGER_EFFECT_LEN], uint8_t pos);

#endif /* TRIGGER_EFFECT_H */
