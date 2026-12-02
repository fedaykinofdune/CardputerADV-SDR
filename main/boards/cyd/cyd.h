/* ESP32-2432S028R "Cheap Yellow Display": on-device spectrum UI for the
 * original-ESP32 backend on a 320x240 display with resistive touch. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "sdr_local.h"
#include "sdr_view.h"

/* ILI9341 (or the ST7789 of later batches) on HSPI, used landscape. */
#define CYD_LCD_W 320
#define CYD_LCD_H 240
#define CYD_STRIP_H 16
typedef struct {
    bool flip;   /* turn the picture by 180 degrees */
    bool invert; /* INVON: the inverted-colour (ST7789) panels need it */
    bool rgb;    /* RGB instead of BGR colour order */
} cyd_panel_t;
void cyd_lcd_init(const cyd_panel_t *p);
void cyd_lcd_panel(const cyd_panel_t *p); /* apply orientation and colours */
/* Two DMA scratch strips of CYD_LCD_W * CYD_STRIP_H pixels, handed out in
 * turn: fill the one returned, blit it, ask again. The other may still be
 * on the wire. */
uint16_t *cyd_lcd_strip(void);
/* Queues w*h big-endian RGB565 pixels from a cyd_lcd_strip() buffer. */
void cyd_lcd_blit(int x, int y, int w, int h, const uint16_t *pixels);
void cyd_lcd_flush(void); /* wait until nothing is on the wire */
void cyd_backlight(unsigned percent);

/* XPT2046 resistive touch: raw 12-bit readings of the two plates. */
void cyd_touch_init(void);
bool cyd_touch_raw(int *a, int *b); /* false: not pressed */

/* BOOT button (GPIO0, active low). */
bool cyd_boot_down(void);

/* RGB LED (active low, PWM). */
void cyd_led_init(void);
void cyd_led_set(uint8_t r, uint8_t g, uint8_t b);

/* Speaker (GPIO26, DAC2 into the board's amplifier): the DAC's own cosine
 * generator, about 130 Hz steps. hz 0 = silent. */
void cyd_tone(unsigned hz, unsigned volume /* 1..4 */);
