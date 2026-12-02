/* CYD 2432S028R: backlight, RGB LED, BOOT button and speaker tone. */
#include "cyd.h"
#include "driver/dac_cosine.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

#define PIN_BL 21     /* active high */
#define PIN_LED_R 4   /* LEDs active low */
#define PIN_LED_G 16
#define PIN_LED_B 17
#define PIN_BOOT 0    /* held at reset it enters download mode */

enum { CH_R, CH_G, CH_B, CH_BL };

static bool timer_ready;
static void ledc_timer(void) {
    if (timer_ready) return;
    const ledc_timer_config_t t = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = 5000, .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    timer_ready = true;
}

static void ledc_pin(int pin, ledc_channel_t ch, bool invert) {
    const ledc_channel_config_t c = {
        .gpio_num = pin, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = ch,
        .timer_sel = LEDC_TIMER_0, .duty = 0, .flags.output_invert = invert,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&c));
}

static void duty(ledc_channel_t ch, unsigned d) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, d);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

void cyd_backlight(unsigned percent) {
    static bool ready;
    if (!ready) {ledc_timer(); ledc_pin(PIN_BL, CH_BL, false); ready = true;}
    duty(CH_BL, percent >= 100 ? 255 : percent * 255 / 100);
}

void cyd_led_init(void) {
    ledc_timer();
    ledc_pin(PIN_LED_R, CH_R, true);
    ledc_pin(PIN_LED_G, CH_G, true);
    ledc_pin(PIN_LED_B, CH_B, true);
    const gpio_config_t in = {.pin_bit_mask = 1ULL << PIN_BOOT, .mode = GPIO_MODE_INPUT,
                              .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&in);
}

/* The red and blue dies outshine the green one (LVGL_CYD's correction). */
void cyd_led_set(uint8_t r, uint8_t g, uint8_t b) {
    static uint32_t prev = ~0u;
    const uint32_t now = (uint32_t)r | (uint32_t)g << 8 | (uint32_t)b << 16;
    if (now == prev) return;
    prev = now;
    duty(CH_R, r / 4);
    duty(CH_G, g);
    duty(CH_B, b * 2 / 5);
}

bool cyd_boot_down(void) { return gpio_get_level(PIN_BOOT) == 0; }

void cyd_tone(unsigned hz, unsigned volume) {
    static dac_cosine_handle_t tone;
    static unsigned cur_hz, cur_vol;
    if (hz == cur_hz && volume == cur_vol) return;
    if (tone) {dac_cosine_stop(tone); dac_cosine_del_channel(tone); tone = NULL;}
    cur_hz = hz; cur_vol = volume;
    if (!hz) return;
    static const dac_cosine_atten_t atten[] = {DAC_COSINE_ATTEN_DB_18, DAC_COSINE_ATTEN_DB_12,
                                               DAC_COSINE_ATTEN_DB_6, DAC_COSINE_ATTEN_DB_0};
    const dac_cosine_config_t c = {
        .chan_id = DAC_CHAN_1, /* GPIO26 */
        .freq_hz = hz, .clk_src = DAC_COSINE_CLK_SRC_DEFAULT,
        .atten = atten[volume < 1 ? 0 : volume > 4 ? 3 : volume - 1],
        .phase = DAC_COSINE_PHASE_0, .offset = 0, .flags.force_set_freq = true,
    };
    if (dac_cosine_new_channel(&c, &tone) != ESP_OK) {tone = NULL; return;}
    if (dac_cosine_start(tone) != ESP_OK) {dac_cosine_del_channel(tone); tone = NULL;}
}
