/* CYD 2432S028R display: ILI9341, or an ST7789 that takes the same start-up
 * on the inverted-colour batches, 240x320 used landscape on HSPI. The panel's
 * reset line is tied high, so it starts with a software reset. Only panel
 * IO is needed: init list, window, RAMWR. */
#include <stdatomic.h>
#include "cyd.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

/* HSPI's own IO_MUX pins, so 40 MHz needs no GPIO matrix. */
#define PIN_MOSI 13
#define PIN_SCLK 14
#define PIN_CS 15
#define PIN_DC 2
/* MADCTL: MV (landscape) + BGR; MX|MY turn it by 180 degrees. */
#define MAD_MV 0x20
#define MAD_MX 0x40
#define MAD_MY 0x80
#define MAD_BGR 0x08

static esp_lcd_panel_io_handle_t io;
static SemaphoreHandle_t done;
static atomic_int inflight;
static uint16_t *strips[2];
static const uint16_t *last;

static bool on_done(esp_lcd_panel_io_handle_t h, esp_lcd_panel_io_event_data_t *e, void *ctx) {
    (void)h; (void)e; (void)ctx;
    atomic_fetch_sub(&inflight, 1);
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(done, &woken);
    return woken == pdTRUE;
}

static void cmd(uint8_t c, const uint8_t *data, size_t n) { esp_lcd_panel_io_tx_param(io, c, data, n); }

void cyd_lcd_panel(const cyd_panel_t *p) {
    const uint8_t m = MAD_MV | (p->flip ? MAD_MX | MAD_MY : 0) | (p->rgb ? 0 : MAD_BGR);
    cmd(0x36, &m, 1);                         /* MADCTL */
    cmd(p->invert ? 0x21 : 0x20, NULL, 0);    /* INVON / INVOFF */
}

void cyd_lcd_init(const cyd_panel_t *p) {
    done = xSemaphoreCreateBinary();
    for (int i = 0; i < 2; i++) {
        strips[i] = heap_caps_malloc(CYD_LCD_W * CYD_STRIP_H * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        assert(strips[i]);
    }
    const spi_bus_config_t bus = {
        .mosi_io_num = PIN_MOSI, .miso_io_num = -1, .sclk_io_num = PIN_SCLK,
        .quadwp_io_num = -1, .quadhd_io_num = -1,
        .max_transfer_sz = CYD_LCD_W * CYD_STRIP_H * 2,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    const esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = PIN_CS, .dc_gpio_num = PIN_DC, .spi_mode = 0,
        .pclk_hz = 40 * 1000 * 1000, .trans_queue_depth = 4,
        .on_color_trans_done = on_done, .lcd_cmd_bits = 8, .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &io_cfg, &io));
    cmd(0x01, NULL, 0); /* SWRESET */
    vTaskDelay(pdMS_TO_TICKS(150));
    /* TFT_eSPI's ILI9341_2 start-up, the CYD community's setting for both
     * the ILI9341 and the ST7789 batches. */
    static const struct { uint8_t cmd, n, data[15]; } init[] = {
        {0xCF, 3, {0x00, 0xC1, 0x30}},
        {0xED, 4, {0x64, 0x03, 0x12, 0x81}},
        {0xE8, 3, {0x85, 0x00, 0x78}},
        {0xCB, 5, {0x39, 0x2C, 0x00, 0x34, 0x02}},
        {0xF7, 1, {0x20}},
        {0xEA, 2, {0x00, 0x00}},
        {0xC0, 1, {0x10}},                     /* PWCTR1 */
        {0xC1, 1, {0x00}},                     /* PWCTR2 */
        {0xC5, 2, {0x30, 0x30}},               /* VMCTR1 */
        {0xC7, 1, {0xB7}},                     /* VMCTR2 */
        {0x3A, 1, {0x55}},                     /* COLMOD: 16 bit */
        {0xB1, 2, {0x00, 0x1A}},               /* FRMCTR1 */
        {0xB6, 3, {0x08, 0x82, 0x27}},         /* DFUNCTR */
        {0xF2, 1, {0x00}},                     /* 3-gamma off */
        {0x26, 1, {0x01}},                     /* GAMSET */
        {0xE0, 15, {0x0F, 0x2A, 0x28, 0x08, 0x0E, 0x08, 0x54, 0xA9, 0x43, 0x0A, 0x0F, 0x00, 0x00, 0x00, 0x00}},
        {0xE1, 15, {0x00, 0x15, 0x17, 0x07, 0x11, 0x06, 0x2B, 0x56, 0x3C, 0x05, 0x10, 0x0F, 0x3F, 0x3F, 0x0F}},
    };
    for (unsigned i = 0; i < sizeof(init) / sizeof(init[0]); i++) cmd(init[i].cmd, init[i].data, init[i].n);
    cmd(0x11, NULL, 0); /* SLPOUT */
    vTaskDelay(pdMS_TO_TICKS(120));
    /* Gamma kick for the ST7789 batches (LVGL_CYD): select curve 2, then 1. */
    const uint8_t g2 = 2, g1 = 1;
    cmd(0x26, &g2, 1);
    vTaskDelay(pdMS_TO_TICKS(120));
    cmd(0x26, &g1, 1);
    cyd_lcd_panel(p);
    /* Clear before the display and backlight come on so no noise flashes. */
    for (int y = 0; y < CYD_LCD_H; y += CYD_STRIP_H) {
        uint16_t *b = cyd_lcd_strip();
        for (int i = 0; i < CYD_LCD_W * CYD_STRIP_H; i++) b[i] = 0;
        cyd_lcd_blit(0, y, CYD_LCD_W, CYD_STRIP_H, b);
    }
    cyd_lcd_flush();
    cmd(0x29, NULL, 0); /* DISPON */
    vTaskDelay(pdMS_TO_TICKS(20));
}

uint16_t *cyd_lcd_strip(void) { return last == strips[0] ? strips[1] : strips[0]; }

void cyd_lcd_blit(int x, int y, int w, int h, const uint16_t *pixels) {
    if (w <= 0 || h <= 0) return;
    const int x1 = x + w - 1, y1 = y + h - 1;
    const uint8_t ca[4] = {(uint8_t)(x >> 8), (uint8_t)x, (uint8_t)(x1 >> 8), (uint8_t)x1};
    const uint8_t ra[4] = {(uint8_t)(y >> 8), (uint8_t)y, (uint8_t)(y1 >> 8), (uint8_t)y1};
    /* tx_param waits for queued colour data, so the strip blitted before
     * this one is off the wire once CASET goes out: the caller may refill it. */
    cmd(0x2A, ca, 4); /* CASET */
    cmd(0x2B, ra, 4); /* RASET */
    atomic_fetch_add(&inflight, 1);
    if (esp_lcd_panel_io_tx_color(io, 0x2C, pixels, (size_t)w * h * 2) != ESP_OK) atomic_fetch_sub(&inflight, 1);
    last = pixels;
}

void cyd_lcd_flush(void) {
    for (int i = 0; atomic_load(&inflight) > 0 && i < 20; i++) xSemaphoreTake(done, pdMS_TO_TICKS(10));
}
