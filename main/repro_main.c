/*
 * SPDX-FileCopyrightText: 2026 esp32h4-gpspi-flash-cs2-repro contributors
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 *
 * ESP32-H4: an external flash (esp_flash) and two spi_master devices share GPSPI2. The bus lock gives the hardware
 * CS slots in registration order. gpspi_flash_ll_set_cs_pin() writes only misc.cs0_dis / cs1_dis, so when the LCD
 * is on CS2, misc.cs2_dis keeps the value of the last LCD transaction (0 = enabled) and the LCD is selected together
 * with the flash during every flash command.
 *
 * The selected LCD decodes the flash traffic. esp_lcd stops driving D/C after a color transfer
 * (lcd_spi_post_trans_color_cb), so D/C floats: right after a pixel write it is still high and the LCD takes the flash
 * bytes as pixels (no visible harm); once it has drifted low, the LCD takes them as commands, and the flash data gets
 * corrupted. REPRO_IDLE_MS is the wait between the LCD write and the flash operations.
 *
 * Phases, the devices are removed and added again between them:
 *   1. BUG               flash CS0, third device CS1 (hardware CS), LCD CS2; wait REPRO_IDLE_MS
 *   2. BUG_NO_IDLE       as BUG, no wait: D/C still high, the corruption does not show
 *   3. WORKAROUND_ORDER  flash CS0, LCD CS1, third device without hardware CS; wait REPRO_IDLE_MS
 *   4. WORKAROUND_REG    as BUG, plus misc.cs2_dis..cs5_dis = 1 before the flash operations
 *
 * Each iteration: one full screen LCD write (CASET / RASET, then RAMWR with the pixels over DMA, as a GUI flush does),
 * the wait, then erase, write and read back REPRO_TEST_LEN bytes of the flash. Two read-backs: "dirty" with the CS
 * bits as esp_flash leaves them, "clean" after misc.cs2_dis..cs5_dis = 1, so write and read errors are counted apart.
 *
 * The phases need the three devices (REPRO_ENABLE_FLASH / _LCD / _ASIC = 1, the default). With fewer, partial_run()
 * adds the enabled ones in the BUG order and loops forever (LCD redraw, wait, flash erase / write / read-back), for
 * diagnosis.
 */
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_flash_spi_init.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_lcd_io_spi.h"
#include "esp_lcd_panel_io.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "soc/spi_struct.h"

#include "repro_config.h"

static const char *TAG = "repro";

#define HOST          SPI2_HOST
#define SECTOR        4096u
#define WINDOW        (64u * 1024u) /* the test runs in the last 64 KB of the first 16 MB (3-byte addresses) */
#define ADDR_3B_LIMIT (16u * 1024u * 1024u)
#define CS_MASK       0x3Fu        /* misc[5:0] = cs0_dis .. cs5_dis, 1 = disabled */
#define CS_SLOTS      6
#define DEV_CLOCK_HZ  1000000
#define LCD_COLUMNS   128u
#define LCD_ROWS      160u         /* full ST7735 panel */
#define LCD_BYTES     (LCD_COLUMNS * LCD_ROWS * 2u)
#define BAD_SHOWN     4            /* mismatches printed per iteration */

#if REPRO_CAPTURE
#define FLASH_FREQ_MHZ 1
#define LCD_CLOCK_HZ   1000000
#else
#define FLASH_FREQ_MHZ REPRO_FLASH_FREQ_MHZ
#define LCD_CLOCK_HZ   REPRO_LCD_FREQ_HZ
#endif

_Static_assert((REPRO_TEST_LEN % SECTOR) == 0 && REPRO_TEST_LEN <= WINDOW, "REPRO_TEST_LEN: 4096 .. 65536, by 4096");

typedef enum {
    PHASE_BUG = 0,
    PHASE_BUG_NO_IDLE,
    PHASE_WORKAROUND_ORDER,
    PHASE_WORKAROUND_REG,
    PHASE_COUNT
} phase_t;

static const char *const PHASE_NAME[PHASE_COUNT] = { "BUG", "BUG_NO_IDLE", "WORKAROUND_ORDER", "WORKAROUND_REG" };

typedef struct {
    esp_flash_t *flash;
    spi_device_handle_t dev; /* third device: never transfers, only takes a CS slot */
    esp_lcd_panel_io_handle_t lcd;
} devices_t;

typedef struct {
    int bad_iterations;      /* iterations with at least one byte written wrong */
    uint32_t write_bad;      /* bytes written wrong (clean read vs pattern) */
    uint32_t read_bad;       /* bytes read wrong (dirty read vs clean read) */
    uint32_t total;          /* bytes written */
    int errors;              /* esp_flash calls that failed */
    int dc_low;              /* iterations with the LCD D/C low when the flash operations start */
    uint32_t cs_after_lcd;   /* misc[5:0] after the last LCD write */
    uint32_t cs_after_flash; /* misc[5:0] after the last flash erase + write */
} result_t;

static SemaphoreHandle_t s_lcd_done;
static uint16_t *s_pixels;
static uint8_t *s_pattern;
static uint8_t *s_dirty;
static uint8_t *s_clean;
static uint32_t s_offset;

static uint32_t cs_bits(void)
{
    return GPSPI2.misc.val & CS_MASK;
}

/* Lowest enabled slot of a misc[5:0] value, -1 when none */
static int enabled_slot(uint32_t bits)
{
    for (int slot = 0; slot < CS_SLOTS; slot++) {
        if ((bits & (1u << slot)) == 0) {
            return slot;
        }
    }
    return -1;
}

/* The bits gpspi_flash_ll_set_cs_pin() does not write */
static void disable_cs2_to_cs5(void)
{
    GPSPI2.misc.cs2_dis = 1;
    GPSPI2.misc.cs3_dis = 1;
    GPSPI2.misc.cs4_dis = 1;
    GPSPI2.misc.cs5_dis = 1;
}

static void pin_high(int pin)
{
    if (pin < 0) {
        return;
    }
    gpio_reset_pin((gpio_num_t)pin); /* drops the CS routing of the previous phase */
    gpio_set_level((gpio_num_t)pin, 1);
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_OUTPUT);
}

static bool lcd_color_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *edata, void *ctx)
{
    (void)io;
    (void)edata;
    (void)ctx;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_lcd_done, &woken);
    return woken == pdTRUE;
}

static void lcd_add(esp_lcd_panel_io_handle_t *lcd)
{
    const esp_lcd_panel_io_spi_config_t cfg = {
        .cs_gpio_num = REPRO_PIN_LCD_CS,
        .dc_gpio_num = REPRO_PIN_LCD_DC,
        .spi_mode = 0,
        .pclk_hz = LCD_CLOCK_HZ,
        .trans_queue_depth = 10,
        .on_color_trans_done = lcd_color_done,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)HOST, &cfg, lcd));
    gpio_input_enable((gpio_num_t)REPRO_PIN_LCD_DC); /* to read the D/C level; does not drive the pin */
}

static void lcd_cmd(esp_lcd_panel_io_handle_t lcd, int cmd, const uint8_t *param, size_t len, int delay_ms)
{
    ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(lcd, cmd, param, len));
    if (delay_ms > 0) {
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }
}

/* Minimal ST7735 start-up */
static void lcd_start(esp_lcd_panel_io_handle_t lcd)
{
    if (REPRO_PIN_LCD_RST >= 0) {
        gpio_set_level((gpio_num_t)REPRO_PIN_LCD_RST, 0);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level((gpio_num_t)REPRO_PIN_LCD_RST, 1);
        vTaskDelay(pdMS_TO_TICKS(120));
    }
    const uint8_t colmod = 0x05;       /* 16-bit pixels */
    lcd_cmd(lcd, 0x01, NULL, 0, 150);  /* SWRESET */
    lcd_cmd(lcd, 0x11, NULL, 0, 120);  /* SLPOUT */
    lcd_cmd(lcd, 0x3A, &colmod, 1, 0); /* COLMOD */
    lcd_cmd(lcd, 0x29, NULL, 0, 0);    /* DISPON */
}

/* One full screen write: CASET / RASET (polling), then RAMWR with the pixels (queued, DMA, in max_transfer_sz
 * chunks); waits for the end */
static void lcd_draw(esp_lcd_panel_io_handle_t lcd, uint16_t color)
{
    const uint8_t caset[4] = { 0, 0, 0, LCD_COLUMNS - 1 };
    const uint8_t raset[4] = { 0, 0, 0, LCD_ROWS - 1 };
    for (uint32_t i = 0; i < LCD_COLUMNS * LCD_ROWS; i++) {
        s_pixels[i] = color;
    }
    lcd_cmd(lcd, 0x2A, caset, sizeof(caset), 0);
    lcd_cmd(lcd, 0x2B, raset, sizeof(raset), 0);
    ESP_ERROR_CHECK(esp_lcd_panel_io_tx_color(lcd, 0x2C, s_pixels, LCD_BYTES));
    xSemaphoreTake(s_lcd_done, portMAX_DELAY);
}

static void flash_add(esp_flash_t **flash)
{
    const esp_flash_spi_device_config_t cfg = {
        .host_id = HOST,
        .cs_io_num = REPRO_PIN_FLASH_CS,
        .io_mode = SPI_FLASH_FASTRD,
        .cs_id = 0, /* ignored on SPI2: the bus lock gives the slot */
        .freq_mhz = FLASH_FREQ_MHZ,
    };
    ESP_ERROR_CHECK(spi_bus_add_flash_device(flash, &cfg));
    const esp_err_t err = esp_flash_init(*flash);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "external flash on CS GPIO %d does not answer: %s", REPRO_PIN_FLASH_CS, esp_err_to_name(err));
        for (;;) {
            vTaskDelay(portMAX_DELAY);
        }
    }
}

static void devices_add(phase_t phase, devices_t *d)
{
    pin_high(REPRO_PIN_FLASH_CS);
    pin_high(REPRO_PIN_DEV_CS);
    pin_high(REPRO_PIN_LCD_CS);
    disable_cs2_to_cs5(); /* start every phase from the same CS bits */

    flash_add(&d->flash); /* first in every phase: CS0 */
    spi_device_interface_config_t dev_cfg = {
        .mode = 0,
        .clock_speed_hz = DEV_CLOCK_HZ,
        .queue_size = 1,
    };
    if (phase == PHASE_WORKAROUND_ORDER) {
        lcd_add(&d->lcd);          /* CS1 */
        dev_cfg.spics_io_num = -1; /* no hardware CS: the bus lock gives it the top slot, no CS signal */
        ESP_ERROR_CHECK(spi_bus_add_device(HOST, &dev_cfg, &d->dev));
    } else {
        dev_cfg.spics_io_num = REPRO_PIN_DEV_CS;
        ESP_ERROR_CHECK(spi_bus_add_device(HOST, &dev_cfg, &d->dev)); /* CS1 */
        lcd_add(&d->lcd);                                             /* CS2 */
    }
}

static void devices_remove(devices_t *d)
{
    ESP_ERROR_CHECK(esp_lcd_panel_io_del(d->lcd));
    ESP_ERROR_CHECK(spi_bus_remove_device(d->dev));
    ESP_ERROR_CHECK(spi_bus_remove_flash_device(d->flash));
    memset(d, 0, sizeof(*d));
}

static void fill_pattern(uint32_t seed)
{
    uint32_t x = seed * 2654435761u + 1u;
    for (uint32_t i = 0; i < REPRO_TEST_LEN; i++) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        s_pattern[i] = (uint8_t)x;
    }
}

/* Counts the differences, logs the first BAD_SHOWN of them when show is set */
static uint32_t compare(const uint8_t *expected, const uint8_t *actual, bool show)
{
    uint32_t bad = 0;
    for (uint32_t i = 0; i < REPRO_TEST_LEN; i++) {
        if (expected[i] != actual[i]) {
            if (show && bad < BAD_SHOWN) {
                ESP_LOGW(TAG, "    byte %5" PRIu32 ": wrote %02x, read %02x", i, expected[i], actual[i]);
            }
            bad++;
        }
    }
    return bad;
}

static void run_phase(phase_t phase, result_t *r)
{
    static const uint16_t colors[] = { 0x00F8, 0xE007, 0x1F00 }; /* red, green, blue (RGB565, bytes swapped) */
    const int idle_ms = (phase == PHASE_BUG_NO_IDLE) ? 0 : REPRO_IDLE_MS;
    devices_t d = { 0 };
    devices_add(phase, &d);
    lcd_start(d.lcd);
    ESP_LOGI(TAG, "phase %d %s: %s, wait %d ms", phase + 1, PHASE_NAME[phase],
             (phase == PHASE_WORKAROUND_ORDER) ? "flash CS0, LCD CS1, third device without hardware CS"
                                                : "flash CS0, third device CS1, LCD CS2", idle_ms);
    memset(r, 0, sizeof(*r));

    for (int i = 0; i < REPRO_ITERATIONS; i++) {
        fill_pattern(((uint32_t)phase << 16) | (uint32_t)i);
        lcd_draw(d.lcd, colors[i % 3]);
        r->cs_after_lcd = cs_bits();
        if (idle_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(idle_ms));
        }
        const int dc = gpio_get_level((gpio_num_t)REPRO_PIN_LCD_DC);
        r->dc_low += (dc == 0) ? 1 : 0;

        if (phase == PHASE_WORKAROUND_REG) {
            disable_cs2_to_cs5();
        }
        esp_err_t err = esp_flash_erase_region(d.flash, s_offset, REPRO_TEST_LEN);
        if (err == ESP_OK) {
            err = esp_flash_write(d.flash, s_pattern, s_offset, REPRO_TEST_LEN);
        }
        r->cs_after_flash = cs_bits();
        if (err == ESP_OK) {
            err = esp_flash_read(d.flash, s_dirty, s_offset, REPRO_TEST_LEN); /* CS bits as esp_flash leaves them */
        }
        disable_cs2_to_cs5();
        if (err == ESP_OK) {
            err = esp_flash_read(d.flash, s_clean, s_offset, REPRO_TEST_LEN); /* only CS0 can be selected */
        }
        if (err != ESP_OK) {
            r->errors++;
            ESP_LOGE(TAG, "[%s %d] flash error: %s", PHASE_NAME[phase], i + 1, esp_err_to_name(err));
            continue;
        }

        ESP_LOGI(TAG, "[%s %d/%d] misc[5:0] after LCD write 0x%02" PRIx32 ", after flash write 0x%02" PRIx32
                 ", LCD D/C %d", PHASE_NAME[phase], i + 1, REPRO_ITERATIONS, r->cs_after_lcd, r->cs_after_flash, dc);
        const uint32_t write_bad = compare(s_pattern, s_clean, true);
        const uint32_t read_bad = compare(s_clean, s_dirty, false);
        ESP_LOGI(TAG, "    bytes wrong: written %" PRIu32 " / %u, read %" PRIu32, write_bad, REPRO_TEST_LEN, read_bad);
        r->write_bad += write_bad;
        r->read_bad += read_bad;
        r->total += REPRO_TEST_LEN;
        r->bad_iterations += (write_bad > 0) ? 1 : 0;
    }
    devices_remove(&d);
}

/* Not all devices enabled: no phases. Adds the enabled devices in the BUG order (flash CS0, third device, LCD), then
 * forever: LCD redraw, wait REPRO_IDLE_MS, flash erase / write / read-back. Never returns. */
static void partial_run(void)
{
    static const uint16_t colors[] = { 0x00F8, 0xE007, 0x1F00 }; /* red, green, blue (RGB565, bytes swapped) */
    devices_t d = { 0 };
    pin_high(REPRO_PIN_FLASH_CS);
    pin_high(REPRO_PIN_DEV_CS);
    pin_high(REPRO_PIN_LCD_CS);
    disable_cs2_to_cs5();
    if (REPRO_ENABLE_FLASH) {
        flash_add(&d.flash);
    }
    if (REPRO_ENABLE_ASIC) {
        const spi_device_interface_config_t dev_cfg = {
            .mode = 0,
            .clock_speed_hz = DEV_CLOCK_HZ,
            .queue_size = 1,
            .spics_io_num = REPRO_PIN_DEV_CS,
        };
        ESP_ERROR_CHECK(spi_bus_add_device(HOST, &dev_cfg, &d.dev));
    }
    if (REPRO_ENABLE_LCD) {
        lcd_add(&d.lcd);
        lcd_start(d.lcd);
    }
    ESP_LOGI(TAG, "no phases: flash %d, third device %d, LCD %d (%d Hz); every %d ms", REPRO_ENABLE_FLASH,
             REPRO_ENABLE_ASIC, REPRO_ENABLE_LCD, LCD_CLOCK_HZ, REPRO_IDLE_MS);

    for (uint32_t i = 0;; i++) {
        if (REPRO_ENABLE_LCD) {
            lcd_draw(d.lcd, colors[i % 3]);
        }
        const uint32_t cs_after_lcd = cs_bits();
        vTaskDelay(pdMS_TO_TICKS(REPRO_IDLE_MS));
        uint32_t write_bad = 0;
        if (REPRO_ENABLE_FLASH) {
            fill_pattern(i);
            esp_err_t err = esp_flash_erase_region(d.flash, s_offset, REPRO_TEST_LEN);
            if (err == ESP_OK) {
                err = esp_flash_write(d.flash, s_pattern, s_offset, REPRO_TEST_LEN);
            }
            if (err == ESP_OK) {
                err = esp_flash_read(d.flash, s_clean, s_offset, REPRO_TEST_LEN);
            }
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "[%" PRIu32 "] flash error: %s", i + 1, esp_err_to_name(err));
            } else {
                write_bad = compare(s_pattern, s_clean, true);
            }
        }
        ESP_LOGI(TAG, "[%" PRIu32 "] misc[5:0] after LCD 0x%02" PRIx32 ", now 0x%02" PRIx32 ", flash bytes wrong %" PRIu32
                 " / %d", i + 1, cs_after_lcd, cs_bits(), write_bad, REPRO_ENABLE_FLASH ? REPRO_TEST_LEN : 0);
    }
}

static void print_result(phase_t phase, const result_t *r)
{
    ESP_LOGI(TAG,
             "RESULT %-16s lcd_cs_slot=%d cs_after_lcd=0x%02" PRIx32 " cs_after_flash=0x%02" PRIx32
             " cs2_enabled_in_flash_ops=%s dc_low=%d/%d bad_iterations=%d/%d write_bad_bytes=%" PRIu32 "/%" PRIu32
             " read_bad_bytes=%" PRIu32 " errors=%d",
             PHASE_NAME[phase], enabled_slot(r->cs_after_lcd), r->cs_after_lcd, r->cs_after_flash,
             ((r->cs_after_flash & (1u << 2)) == 0) ? "yes" : "no", r->dc_low, REPRO_ITERATIONS, r->bad_iterations,
             REPRO_ITERATIONS, r->write_bad, r->total, r->read_bad, r->errors);
}

void app_main(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    ESP_LOGI(TAG, "ESP-IDF %s, chip rev v%d.%d", esp_get_idf_version(), chip.revision / 100, chip.revision % 100);
    ESP_LOGI(TAG, "SPI2 SCLK %d MOSI %d MISO %d; CS GPIO: flash %d, third device %d, LCD %d (D/C %d, RST %d)",
             REPRO_PIN_SCLK, REPRO_PIN_MOSI, REPRO_PIN_MISO, REPRO_PIN_FLASH_CS, REPRO_PIN_DEV_CS, REPRO_PIN_LCD_CS,
             REPRO_PIN_LCD_DC, REPRO_PIN_LCD_RST);

    s_lcd_done = xSemaphoreCreateBinary();
    s_pixels = heap_caps_malloc(LCD_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    s_pattern = heap_caps_malloc(REPRO_TEST_LEN, MALLOC_CAP_DEFAULT);
    s_dirty = heap_caps_malloc(REPRO_TEST_LEN, MALLOC_CAP_DEFAULT);
    s_clean = heap_caps_malloc(REPRO_TEST_LEN, MALLOC_CAP_DEFAULT);
    assert(s_lcd_done && s_pixels && s_pattern && s_dirty && s_clean);

    pin_high(REPRO_PIN_LCD_RST);
    pin_high(REPRO_PIN_LCD_BL);
    const spi_bus_config_t bus = {
        .sclk_io_num = REPRO_PIN_SCLK,
        .mosi_io_num = REPRO_PIN_MOSI,
        .miso_io_num = REPRO_PIN_MISO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 16384,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(HOST, &bus, SPI_DMA_CH_AUTO));

    if (REPRO_ENABLE_FLASH) {
        /* flash size and test offset, the flash alone on the bus */
        esp_flash_t *probe = NULL;
        pin_high(REPRO_PIN_DEV_CS);
        pin_high(REPRO_PIN_LCD_CS);
        flash_add(&probe);
        uint32_t jedec = 0;
        uint32_t size = 0;
        ESP_ERROR_CHECK(esp_flash_read_id(probe, &jedec));
        ESP_ERROR_CHECK(esp_flash_get_size(probe, &size));
        ESP_ERROR_CHECK(spi_bus_remove_flash_device(probe));
        s_offset = ((size < ADDR_3B_LIMIT) ? size : ADDR_3B_LIMIT) - WINDOW;
        ESP_LOGI(TAG, "flash JEDEC %06" PRIx32 ", %" PRIu32 " KB, %d MHz; LCD %d Hz; test: %d x %d bytes at 0x%06" PRIx32
                 " (erased and written)", jedec, size / 1024, FLASH_FREQ_MHZ, LCD_CLOCK_HZ, REPRO_ITERATIONS,
                 REPRO_TEST_LEN, s_offset);
    }
    if (!(REPRO_ENABLE_FLASH && REPRO_ENABLE_LCD && REPRO_ENABLE_ASIC)) {
        partial_run();
    }

    for (int s = REPRO_START_DELAY_S; s > 0; s--) {
        ESP_LOGI(TAG, "start in %d s", s);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    result_t results[PHASE_COUNT];
    for (int p = 0; p < PHASE_COUNT; p++) {
        run_phase((phase_t)p, &results[p]);
    }
    for (int p = 0; p < PHASE_COUNT; p++) {
        print_result((phase_t)p, &results[p]);
    }
    const bool reproduced = results[PHASE_BUG].write_bad > 0 && results[PHASE_WORKAROUND_ORDER].write_bad == 0 &&
                            results[PHASE_WORKAROUND_REG].write_bad == 0;
    ESP_LOGI(TAG, "bug reproduced: %s", reproduced ? "yes" : "no");
}
