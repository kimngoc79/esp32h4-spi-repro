# ESP32-H4: external flash (`esp_flash`) fails after an LCD write on the same GPSPI2 bus

A minimal ESP-IDF project that shows an external SPI flash (`esp_flash`) failing on GPSPI2 once an LCD (`esp_lcd` SPI
panel IO) on the same bus has been written.

**How to build, run and read the results: [docs/run-guide.html](docs/run-guide.html)** (open it in a browser).

## The bug on ESP-IDF master `463927619a`

ESP-IDF master `463927619a45a72df32cec6eb09ca8b47e2f3f77` (v6.3-dev). **The first flash erase after a full screen LCD
write never returns**: `task_wdt` fires every 5 s with the main task in `spi_flash_hal_gpspi_poll_cmd_done()`, called
from `esp_flash_erase_region()`. The test never reaches its `RESULT` line.

| Configuration | Flash | LCD | Result |
|---|---|---|---|
| Default: flash CS0, LCD CS1 | 1 MHz | 1 MHz | hang in the first flash erase |
| CS2: flash CS0, third device CS1, LCD CS2 | 24 MHz | 1 MHz | hang in the first flash erase |

The same hang shows with the LCD on CS1 or on CS2, and with the flash at 1 MHz or 24 MHz. Reading the flash JEDEC ID
before any LCD transfer works.

## Earlier result on ESP-IDF `383dda6c`

On ESP-IDF master `383dda6c182e3dabf6355160166fe007df775629` (v6.2-dev), in the CS2 configuration, the flash does not
hang but **the data written to the flash is corrupted**: 10/10 iterations with bytes written wrong, every wrong bit a
`1` read as `0`. A logic analyzer shows the LCD chip select asserted together with the flash chip select on every
flash command (guide, section 2).

## Quick start

With the `463927619a` environment loaded:

```
idf.py --preview set-target esp32h4
idf.py -p PORT build flash monitor
```

Pins and settings are in `main/repro_config.h`. The app counts down `REPRO_START_DELAY_S` (10 s) at boot, before any
SPI init, to leave time to open the monitor or arm a logic analyzer.

> **Warning:** the demo erases and writes the external flash (8 KB in the last 64 KB of its first 16 MB).

| Macro | Default | CS2 configuration |
|---|---|---|
| `REPRO_ENABLE_ASIC` | `0`: flash CS0, LCD CS1 | `1`: flash CS0, third device CS1, LCD CS2 |
| `REPRO_FLASH_FREQ_MHZ` | `1` | `24` |

## Contents

| Path | |
|---|---|
| `main/` | The demo: one test; `REPRO_ENABLE_FLASH` / `_LCD` / `_ASIC` turn each device on or off (see the guide, section 1.4) |
| `docs/run-guide.html` | Build, run, results on `463927619a`, earlier results on `383dda6c`, logic analyzer capture |
| `results/run_2026-11-28.txt` | Log on ESP-IDF `383dda6c`, taken with an earlier four-phase version of the demo: its `RESULT BUG` line is the CS2 configuration |

Tested on an ESP32-H4-WROOM-1 (ESP32-H4HR2, chip rev v0.2), external flash JEDEC `684019` (32 MB), ST7735 LCD
128x160.

## License

`Unlicense OR CC0-1.0`, like the ESP-IDF examples. See [LICENSE](LICENSE).
