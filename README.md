# ESP32-H4: `esp_flash` on GPSPI2 leaves CS2..CS5 enabled, flash writes get corrupted

A minimal ESP-IDF project that reproduces data corruption of an external SPI flash (`esp_flash`) on GPSPI2 when an
LCD (`esp_lcd` SPI panel IO) on the same bus gets the hardware CS slot 2.

**How to build, run and read the results: [docs/run-guide.html](docs/run-guide.html)** (open it in a browser).

## The bug

- The SPI bus lock gives the hardware CS slots in registration order: here flash CS0, a second device CS1, LCD CS2.
- `spi_ll_master_select_cs()` writes `misc.cs0_dis` .. `cs5_dis`. `gpspi_flash_ll_set_cs_pin()`
  (`components/esp_hal_mspi/esp32h4/include/hal/gpspi_flash_ll.h`) writes only `cs0_dis` and `cs1_dis`, although
  `spi_flash_hal_init()` accepts `cs_num` up to 5 on SPI2.
- After an LCD transaction the flash commands run with `misc[5:0] = 0x3a`: **CS0 and CS2 both asserted**. The LCD
  decodes the flash traffic; once its D/C line has drifted low (`esp_lcd` stops driving it after a color transfer), it
  takes the bytes as commands and can drive the shared data line; on our board the flash page programs are corrupted.

## Quick start

ESP-IDF master `383dda6c182e3dabf6355160166fe007df775629` (v6.2-dev):

```
idf.py --preview set-target esp32h4
idf.py -p PORT build flash monitor
```

After about 30 s the log ends with `bug reproduced: yes`. Pins and settings are in `main/repro_config.h`.

> **Warning:** the demo erases and writes the external flash (8 KB in the last 64 KB of its first 16 MB).

> [!IMPORTANT]
> **With master `ad20ded62a` (v6.3-dev) the LCD does not take the pixel data on our board, so the demo cannot show the
> corruption there; see section 2 of the guide.**

## Contents

| Path | |
|---|---|
| `main/` | The demo: one test, flash CS0, third device CS1, LCD CS2; `REPRO_ENABLE_FLASH` / `_LCD` / `_ASIC` turn each device on or off (see the guide, section 1.4) |
| `docs/run-guide.html` | Build, run, expected results, logic analyzer captures |
| `results/run_2026-11-28.txt` | Reference log on ESP-IDF `383dda6c`, taken with an earlier four-phase version of the demo: its `RESULT BUG` line is the current test, the three other phases were controls |
| `patch/gpspi_flash_ll-esp32h4-cs2-cs5.patch` | Proposed fix: write `cs2_dis..cs5_dis` too, as `spi_ll_master_select_cs()` does (reference only, the demo builds on an unmodified ESP-IDF) |

Tested on an ESP32-H4-WROOM-1 (ESP32-H4HR2, chip rev v0.2), external flash JEDEC `684019` (32 MB), ST7735 LCD
128x160.

## Workarounds

- Register the LCD before any other spi_master device that has a hardware CS, so that it gets CS1.
- Or set `misc.cs2_dis..cs5_dis = 1` before the flash operations.

## License

`Unlicense OR CC0-1.0`, like the ESP-IDF examples. See [LICENSE](LICENSE).
