/* CYD 2432S028R XPT2046 resistive touch on its own pins, bit-banged in SPI
 * mode 0 at a few hundred kHz (the chip allows 2.5 MHz). Pressure decides
 * a touch; the PENIRQ line is not needed. Readout after Paul Stoffregen's
 * XPT2046_Touchscreen: a throwaway first sample, three per axis, the mean
 * of the closest two. */
#include <stdlib.h>
#include "cyd.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"

#define PIN_CLK 25
#define PIN_MOSI 32
#define PIN_MISO 39 /* input only */
#define PIN_CS 33
#define Z_THRESHOLD 350

void cyd_touch_init(void) {
    const gpio_config_t out = {.pin_bit_mask = (1ULL << PIN_CLK) | (1ULL << PIN_MOSI) | (1ULL << PIN_CS),
                               .mode = GPIO_MODE_OUTPUT};
    gpio_config(&out);
    const gpio_config_t in = {.pin_bit_mask = 1ULL << PIN_MISO, .mode = GPIO_MODE_INPUT};
    gpio_config(&in);
    gpio_set_level(PIN_CS, 1);
    gpio_set_level(PIN_CLK, 0);
}

/* Sends cmd, then clocks 16 bits back: the 12-bit result of cmd. */
static int xfer(uint8_t cmd) {
    for (int i = 7; i >= 0; i--) {
        gpio_set_level(PIN_MOSI, (cmd >> i) & 1);
        esp_rom_delay_us(1);
        gpio_set_level(PIN_CLK, 1);
        esp_rom_delay_us(1);
        gpio_set_level(PIN_CLK, 0);
    }
    gpio_set_level(PIN_MOSI, 0);
    unsigned v = 0;
    for (int i = 0; i < 16; i++) {
        esp_rom_delay_us(1);
        gpio_set_level(PIN_CLK, 1);
        v = (v << 1) | (unsigned)gpio_get_level(PIN_MISO);
        esp_rom_delay_us(1);
        gpio_set_level(PIN_CLK, 0);
    }
    return (int)((v >> 3) & 0xfff);
}

static int best_two(int a, int b, int c) {
    int ab = abs(a - b), bc = abs(b - c), ca = abs(c - a);
    if (ab <= bc && ab <= ca) return (a + b) / 2;
    if (bc <= ab && bc <= ca) return (b + c) / 2;
    return (a + c) / 2;
}

/* a: channel 001 (0x90), b: channel 101 (0xD0). Which plate is which
 * screen axis is left to the calibration. */
bool cyd_touch_raw(int *a, int *b) {
    gpio_set_level(PIN_CS, 0);
    int z = xfer(0xB1) + 4095 - xfer(0xC1); /* Z1, Z2; reference off, ADC on */
    bool pressed = z >= Z_THRESHOLD;
    if (pressed) {
        int s[6];
        (void)xfer(0x91); /* first sample after a channel switch is noisy */
        for (int i = 0; i < 3; i++) {s[i] = xfer(0x91); s[3 + i] = xfer(0xD1);}
        *a = best_two(s[0], s[1], s[2]);
        *b = best_two(s[3], s[4], s[5]);
        /* A plate reading at the rails means the finger lifted mid-read. */
        if (*a < 50 || *a > 4045 || *b < 50 || *b > 4045) pressed = false;
    }
    (void)xfer(0xD0); /* power down, PENIRQ enabled */
    gpio_set_level(PIN_CS, 1);
    return pressed;
}
