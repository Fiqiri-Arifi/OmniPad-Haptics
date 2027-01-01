#ifndef USB_HOTPLUG_H
#define USB_HOTPLUG_H

#include <stdint.h>
#include "pad_rumble.h"

int usb_hotplug_init(void);
void usb_hotplug_poll(long now);
void usb_hotplug_cleanup(void);

/* VID:PID of the USB device in a slot, known from the moment it is claimed; 0 if the slot has none */
int usb_hotplug_slot_ids(int slot, uint16_t *vid, uint16_t *pid);

/* How long the slot's USB pad may stay silent before its virtual pad is released; 0 = never */
long usb_hotplug_idle_release_ms(int slot);

/* Count of active USB pads that accept rumble packets */
int usb_hotplug_rumble_pads(void);

/* Trigger a manual motor test pulse on `slot` for `ms` milliseconds (0..5000) */
int usb_hotplug_test_rumble(int slot, uint8_t large_pwm, uint8_t small_pwm, int ms);

/* Last shaped rumble state sent to `slot` (for dashboard live telemetry) */
void usb_hotplug_get_rumble(int slot, pad_rumble_t *out);

#endif /* USB_HOTPLUG_H */
