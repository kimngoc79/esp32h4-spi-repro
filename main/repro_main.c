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
 * Test: flash CS0, LCD CS1 with the defaults; flash CS0, third device CS1 (hardware CS), LCD CS2 with
 * REPRO_ENABLE_ASIC = 1. Each iteration: one full screen LCD write (CASET / RASET, then RAMWR with the pixels over DMA, as a GUI flush does),
 * the wait, then erase, write and read back REPRO_TEST_LEN bytes of the flash. Two read-backs: "dirty" with the CS
 * bits as esp_flash leaves them, "clean" after misc.cs2_dis..cs5_dis = 1, so write and read errors are counted apart.
 *
 * REPRO_ENABLE_FLASH / _LCD / _ASIC turn each device on or off; a device turned off is not added and its steps are
 * skipped.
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
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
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

typedef struct {
    esp_flash_t *flash;
    spi_device_handle_t dev; /* third device: never transfers, only takes a CS slot */
    esp_lcd_panel_io_handle_t lcd_io;
    esp_lcd_panel_handle_t lcd;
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
    gpio_reset_pin((gpio_num_t)pin);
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

/* Panel IO + panel driver, as in the IDF spi_lcd_touch example. IDF has no ST7735 driver; the ST7789 one uses the same
 * CASET / RASET / RAMWR / MADCTL / COLMOD commands. */
static void lcd_add(esp_lcd_panel_io_handle_t *io, esp_lcd_panel_handle_t *panel)
{
    const esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = REPRO_PIN_LCD_DC,
        .cs_gpio_num = REPRO_PIN_LCD_CS,
        .pclk_hz = LCD_CLOCK_HZ,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)HOST, &io_cfg, io));

    const esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = REPRO_PIN_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(*io, &panel_cfg, panel));

    const esp_lcd_panel_io_callbacks_t cbs = {
        .on_color_trans_done = lcd_color_done,
    };
    ESP_ERROR_CHECK(esp_lcd_panel_io_register_event_callbacks(*io, &cbs, NULL));
    gpio_input_enable((gpio_num_t)REPRO_PIN_LCD_DC); /* to read the D/C level; does not drive the pin */
}

static void lcd_start(esp_lcd_panel_handle_t panel)
{
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    vTaskDelay(pdMS_TO_TICKS(120)); /* SLPOUT is not accepted for 120 ms after a reset */
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel, true));
}

/* Full screen draw: esp_lcd_panel_draw_bitmap() sends CASET / RASET, then queues RAMWR + pixels over DMA
 * (esp_lcd_panel_io_tx_color) and returns; on_color_trans_done signals the end of the DMA transfer. */
static void lcd_draw(esp_lcd_panel_handle_t panel, uint16_t color)
{
    for (uint32_t i = 0; i < LCD_COLUMNS * LCD_ROWS; i++) {
        s_pixels[i] = color;
    }
    ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel, 0, 0, LCD_COLUMNS, LCD_ROWS, s_pixels));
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

/* Adds the enabled devices in the order flash, third device, LCD: CS0, CS1, CS2 with all three (the bus lock gives
 * the slots in registration order) */
static void devices_add(devices_t *d)
{
    pin_high(REPRO_PIN_FLASH_CS);
    pin_high(REPRO_PIN_DEV_CS);
    pin_high(REPRO_PIN_LCD_CS);
    disable_cs2_to_cs5();

    if (REPRO_ENABLE_FLASH) {
        flash_add(&d->flash);
    }
    if (REPRO_ENABLE_ASIC) {
        const spi_device_interface_config_t dev_cfg = {
            .mode = 0,
            .clock_speed_hz = DEV_CLOCK_HZ,
            .queue_size = 1,
            .spics_io_num = REPRO_PIN_DEV_CS,
        };
        ESP_ERROR_CHECK(spi_bus_add_device(HOST, &dev_cfg, &d->dev));
    }
    if (REPRO_ENABLE_LCD) {
        lcd_add(&d->lcd_io, &d->lcd);
    }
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

static void run_test(const devices_t *d, result_t *r)
{
    static const uint16_t colors[] = { 0x00F8, 0xE007, 0x1F00 }; /* red, green, blue (RGB565, bytes swapped) */
    ESP_LOGI(TAG, "test: flash %d, third device %d, LCD %d (%d Hz); wait %d ms", REPRO_ENABLE_FLASH, REPRO_ENABLE_ASIC,
             REPRO_ENABLE_LCD, LCD_CLOCK_HZ, REPRO_IDLE_MS);
    memset(r, 0, sizeof(*r));

    for (int i = 0; i < REPRO_ITERATIONS; i++) {
        if (REPRO_ENABLE_LCD) {
            lcd_draw(d->lcd, colors[i % 3]);
        }
        r->cs_after_lcd = cs_bits();
        vTaskDelay(pdMS_TO_TICKS(REPRO_IDLE_MS));
        const int dc = gpio_get_level((gpio_num_t)REPRO_PIN_LCD_DC);
        r->dc_low += (dc == 0) ? 1 : 0;
        if (!REPRO_ENABLE_FLASH) {
            ESP_LOGI(TAG, "[%d/%d] misc[5:0] after LCD write 0x%02" PRIx32 ", LCD D/C %d", i + 1, REPRO_ITERATIONS,
                     r->cs_after_lcd, dc);
            continue;
        }

        fill_pattern((uint32_t)i);

        esp_err_t err = esp_flash_erase_region(d->flash, s_offset, REPRO_TEST_LEN);
        if (err == ESP_OK) {
            err = esp_flash_write(d->flash, s_pattern, s_offset, REPRO_TEST_LEN);
        }
        r->cs_after_flash = cs_bits();
        if (err == ESP_OK) {
            err = esp_flash_read(d->flash, s_dirty, s_offset, REPRO_TEST_LEN); /* CS bits as esp_flash leaves them */
        }
        disable_cs2_to_cs5();
        if (err == ESP_OK) {
            err = esp_flash_read(d->flash, s_clean, s_offset, REPRO_TEST_LEN); /* only CS0 can be selected */
        }
        if (err != ESP_OK) {
            r->errors++;
            ESP_LOGE(TAG, "[%d] flash error: %s", i + 1, esp_err_to_name(err));
            continue;
        }

        ESP_LOGI(TAG, "[%d/%d] misc[5:0] after LCD write 0x%02" PRIx32 ", after flash write 0x%02" PRIx32
                 ", LCD D/C %d", i + 1, REPRO_ITERATIONS, r->cs_after_lcd, r->cs_after_flash, dc);
        const uint32_t write_bad = compare(s_pattern, s_clean, true);
        const uint32_t read_bad = compare(s_clean, s_dirty, false);
        ESP_LOGI(TAG, "    bytes wrong: written %" PRIu32 " / %u, read %" PRIu32, write_bad, REPRO_TEST_LEN, read_bad);
        r->write_bad += write_bad;
        r->read_bad += read_bad;
        r->total += REPRO_TEST_LEN;
        r->bad_iterations += (write_bad > 0) ? 1 : 0;
    }
}

static void print_result(const result_t *r)
{
    ESP_LOGI(TAG,
             "RESULT lcd_cs_slot=%d cs_after_lcd=0x%02" PRIx32 " cs_after_flash=0x%02" PRIx32
             " cs2_enabled_in_flash_ops=%s dc_low=%d/%d bad_iterations=%d/%d write_bad_bytes=%" PRIu32 "/%" PRIu32
             " read_bad_bytes=%" PRIu32 " errors=%d",
             enabled_slot(r->cs_after_lcd), r->cs_after_lcd, r->cs_after_flash,
             ((r->cs_after_flash & (1u << 2)) == 0) ? "yes" : "no", r->dc_low, REPRO_ITERATIONS, r->bad_iterations,
             REPRO_ITERATIONS, r->write_bad, r->total, r->read_bad, r->errors);
}

void app_main(void)
{
    for (int s = REPRO_START_DELAY_S; s > 0; s--) {
        ESP_LOGI(TAG, "start in %d s", s);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    ESP_LOGI(TAG, "ESP-IDF %s, chip rev v%d.%d", esp_get_idf_version(), chip.revision / 100, chip.revision % 100);
    ESP_LOGI(TAG, "SPI2 SCLK %d MOSI %d MISO %d; CS GPIO: flash %d, third device %d, LCD %d (D/C %d, RST %d)",
             REPRO_PIN_SCLK, REPRO_PIN_MOSI, REPRO_PIN_MISO, REPRO_PIN_FLASH_CS, REPRO_PIN_DEV_CS, REPRO_PIN_LCD_CS,
             REPRO_PIN_LCD_DC, REPRO_PIN_LCD_RST);

    s_lcd_done = xSemaphoreCreateBinary();
    s_pattern = heap_caps_malloc(REPRO_TEST_LEN, MALLOC_CAP_DEFAULT);
    s_dirty = heap_caps_malloc(REPRO_TEST_LEN, MALLOC_CAP_DEFAULT);
    s_clean = heap_caps_malloc(REPRO_TEST_LEN, MALLOC_CAP_DEFAULT);
    assert(s_lcd_done && s_pattern && s_dirty && s_clean);

    pin_high(REPRO_PIN_LCD_BL);
    const spi_bus_config_t bus = {
        .sclk_io_num = REPRO_PIN_SCLK,
        .mosi_io_num = REPRO_PIN_MOSI,
        .miso_io_num = REPRO_PIN_MISO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_BYTES,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(HOST, &bus, SPI_DMA_CH_AUTO));
    s_pixels = spi_bus_dma_memory_alloc(HOST, LCD_BYTES, 0);
    assert(s_pixels);

    devices_t d = { 0 };
    devices_add(&d);
    if (REPRO_ENABLE_FLASH) {
        uint32_t jedec = 0;
        uint32_t size = 0;
        ESP_ERROR_CHECK(esp_flash_read_id(d.flash, &jedec)); /* before the LCD transfers: CS2 still disabled */
        ESP_ERROR_CHECK(esp_flash_get_size(d.flash, &size));
        s_offset = ((size < ADDR_3B_LIMIT) ? size : ADDR_3B_LIMIT) - WINDOW;
        ESP_LOGI(TAG, "flash JEDEC %06" PRIx32 ", %" PRIu32 " KB, %d MHz; test: %d x %d bytes at 0x%06" PRIx32
                 " (erased and written)", jedec, size / 1024, FLASH_FREQ_MHZ, REPRO_ITERATIONS, REPRO_TEST_LEN,
                 s_offset);
    }
    if (REPRO_ENABLE_LCD) {
        lcd_start(d.lcd);
    }

    result_t result;
    run_test(&d, &result);
    print_result(&result);
    if (REPRO_ENABLE_FLASH) {
        ESP_LOGI(TAG, "bug reproduced: %s", (result.write_bad > 0) ? "yes" : "no");
    }
}
