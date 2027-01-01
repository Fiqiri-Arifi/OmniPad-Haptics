#ifndef VERSION_H
#define VERSION_H

#define ANYPAD_NAME             "OmniPad CE"
/* Test builds pass their own label and number (make -f tools/ps5.mk VERSION=... BUILD_NUM=...) */
#ifndef ANYPAD_VERSION
#define ANYPAD_VERSION          "1.7.7-nova2"
#endif
#ifndef ANYPAD_BUILD
#define ANYPAD_BUILD            142
#endif
#define ANYPAD_AUTHOR           "Diego Lima & PS5 Scene Community"
#define ANYPAD_DESCRIPTION      "USB, 2.4G dongle, Bluetooth & Dual-Band Haptics for PS5 (FW 7.00 - 14.42)"

/* Supported firmware bounds: 7.00 through 14.42 */
#define ANYPAD_MIN_FW           0x07000000  /* 7.00 */
#define ANYPAD_MAX_FW           0x1442FFFF  /* 14.42.xx */

/* 8810 avoids 8095 (Dump Forge) and patch-web.elf's proxy slot block (8099-8131+) */
#define ANYPAD_DEFAULT_PORT     8810
#define ANYPAD_TCP_STREAM_PORT  9045

#endif /* VERSION_H */
