# ESP32-H4: `esp_flash` on GPSPI2 leaves CS2..CS5 enabled, flash writes get corrupted

A minimal ESP-IDF project that reproduces data corruption of an external SPI flash (`esp_flash`) on GPSPI2 when an
LCD (`esp_lcd` SPI panel IO) on the same bus has the hardware CS slot 2.

Tested with ESP-IDF master `383dda6c` (v6.2-dev) on an ESP32-H4-WROOM-1 (ESP32-H4HR2, chip rev v0.2), external flash
JEDEC `684019` (32 MB), ST7735 LCD 128x160.

## Summary

1. The SPI bus lock gives the hardware CS slots in registration order. Here: flash CS0, a second spi_master device
   with a hardware CS on CS1, LCD on CS2.
2. `spi_ll_master_select_cs()` (`components/esp_hal_gpspi/esp32h4/include/hal/spi_ll.h`) writes `misc.cs0_dis` ..
   `misc.cs5_dis`. `gpspi_flash_ll_set_cs_pin()` (`components/esp_hal_mspi/esp32h4/include/hal/gpspi_flash_ll.h`)
   writes only `misc.cs0_dis` and `misc.cs1_dis`, although `spi_flash_hal_init()` accepts
   `cs_num < SPI_LL_PERIPH_CS_NUM(SPI2) = 6`.
3. So after an LCD transaction (`misc[5:0] = 0x3b`, CS2 enabled), the next flash commands run with
   `misc[5:0] = 0x3a`: **CS0 and CS2 are both asserted**, and the LCD sees every flash command.
4. What the LCD does with them depends on its D/C line. `esp_lcd` stops driving D/C after a color transfer
   (`lcd_spi_post_trans_color_cb()` calls `gpio_ll_output_disable()`), so D/C floats:
   - right after a pixel write, D/C is still high: the LCD takes the flash bytes as pixel data, nothing visible
     happens;
   - after about 2 s without LCD traffic, D/C has drifted low: the LCD takes the flash bytes as **commands**, drives
     the shared data line, and the flash page programs and reads are corrupted. Every wrong bit seen is a `1` read as
     `0`.

   A GUI that redraws only on change leaves the LCD idle for seconds, which is how we found it.

The other targets' `gpspi_flash_ll.h` have the same two lines.

## Results

`results/run_2026-11-16.txt`, 10 iterations of 8192 bytes per phase:

| Phase | CS slots | Wait after the LCD write | `misc[5:0]` after LCD / after flash | LCD D/C at the flash ops | Iterations with bytes written wrong | Bytes written wrong |
|---|---|---|---|---|---|---|
| `BUG` | flash 0, device 1, LCD 2 | 2 s | `0x3b` / `0x3a` | low 10/10 | **10/10** | **19051 / 81920 (23.3 %)** |
| `BUG_NO_IDLE` | flash 0, device 1, LCD 2 | 0 | `0x3b` / `0x3a` | high 10/10 | 0/10 | 0 |
| `WORKAROUND_ORDER` | flash 0, LCD 1, device none | 2 s | `0x3d` / `0x3e` | low 10/10 | 0/10 | 0 |
| `WORKAROUND_REG` | flash 0, device 1, LCD 2 + `cs2_dis..cs5_dis = 1` | 2 s | `0x3b` / `0x3e` | low 10/10 | 0/10 | 0 |

`BUG_NO_IDLE` shows why a quick test can miss it: CS2 is still enabled during the flash commands (`0x3a`), but D/C is
still high. In both workarounds D/C is low too, and nothing is corrupted: the LCD is no longer selected.

The panel itself shows it as well: during `BUG` it goes dark after the first frame, because the random flash data
holds LCD commands such as `0x28` (DISPOFF), `0x10` (SLPIN) or `0x01` (SWRESET). It comes back in the next phases,
which reset and start the LCD again.

One `BUG` iteration:

```
I (3719) repro: phase 1 BUG: flash CS0, third device CS1, LCD CS2, wait 2000 ms
I (5823) repro: [BUG 1/10] misc[5:0] after LCD write 0x3b, after flash write 0x3a, LCD D/C 0
W (5823) repro:     byte    36: wrote fa, read 82
W (5825) repro:     byte    40: wrote f1, read f0
W (5829) repro:     byte    41: wrote 1a, read 0a
W (5834) repro:     byte    46: wrote 45, read 41
I (5840) repro:     bytes wrong: written 2196 / 8192, read 7926
```

Summary lines:

```
I (69323) repro: RESULT BUG              lcd_cs_slot=2 cs_after_lcd=0x3b cs_after_flash=0x3a cs2_enabled_in_flash_ops=yes dc_low=10/10 bad_iterations=10/10 write_bad_bytes=19051/81920 read_bad_bytes=79512 errors=0
I (69341) repro: RESULT BUG_NO_IDLE      lcd_cs_slot=2 cs_after_lcd=0x3b cs_after_flash=0x3a cs2_enabled_in_flash_ops=yes dc_low=0/10 bad_iterations=0/10 write_bad_bytes=0/81920 read_bad_bytes=0 errors=0
I (69359) repro: RESULT WORKAROUND_ORDER lcd_cs_slot=1 cs_after_lcd=0x3d cs_after_flash=0x3e cs2_enabled_in_flash_ops=no dc_low=10/10 bad_iterations=0/10 write_bad_bytes=0/81920 read_bad_bytes=0 errors=0
I (69377) repro: RESULT WORKAROUND_REG   lcd_cs_slot=2 cs_after_lcd=0x3b cs_after_flash=0x3e cs2_enabled_in_flash_ops=no dc_low=10/10 bad_iterations=0/10 write_bad_bytes=0/81920 read_bad_bytes=0 errors=0
I (69395) repro: bug reproduced: yes
```

## What the demo does

The four phases run one after the other; the devices are removed and added again between them, and every phase
starts with `misc.cs2_dis..cs5_dis = 1`.

Each iteration:
1. Full screen LCD write as a GUI flush does: `CASET` / `RASET` (polling), then `RAMWR` with 128x160 pixels (40 KB,
   queued, DMA, in 16 KB chunks). The panel turns red, green, blue.
2. Wait `REPRO_IDLE_MS` (2 s; 0 in `BUG_NO_IDLE`), then read the LCD D/C level (input only, not driven).
3. Erase, write and read back 8 KB of the flash, in the last 64 KB of its first 16 MB.
4. Two read-backs: *dirty* with the CS bits as `esp_flash` leaves them, *clean* after `misc.cs2_dis..cs5_dis = 1`.
   "Bytes written wrong" compares the clean read with the pattern; "read" compares the dirty read with the clean one.

The second device (CS GPIO 20) never transfers. It only takes the CS1 slot, so that the LCD lands on CS2.

> **Warning:** the demo erases and writes 64 KB of the external flash. Use a flash with no data you need.

## Hardware

Any ESP32-H4 board with, on GPSPI2:
- an SPI NOR flash that `esp_flash_init()` detects, and
- an SPI LCD (ST7735 or similar) with a D/C line, sharing SCLK / MOSI / MISO with the flash.

Pins are `REPRO_PIN_*` in `main/repro_config.h`:

| Signal | GPIO |
|---|---|
| SCLK / MOSI / MISO | 16 / 17 / 15 |
| Flash CS | 3 |
| Second device CS | 20 |
| LCD CS / D/C / RST / backlight (high = on) | 34 / 36 / 35 / 37 |

Without an LCD the corruption does not show, but `cs_after_flash = 0x3a` and a logic analyzer on the CS2 pin show the
second chip select going low during the flash commands.

## Build and run

The ESP32-H4 is a preview target on master:

```
idf.py --preview set-target esp32h4
idf.py build flash monitor
```

Settings (clocks, iterations, test length, wait, pins) are `#define`s in `main/repro_config.h`. `REPRO_CAPTURE 1` runs
the flash and the LCD at 1 MHz, for a logic analyzer at 24 MS/s; the bug does not depend on the clock.

## Workarounds

- Register the LCD before any other spi_master device that has a hardware CS, so that it gets CS1 (`WORKAROUND_ORDER`).
- Or set `misc.cs2_dis..cs5_dis = 1` before the flash operations (`WORKAROUND_REG`).

## Proposed fix

[`patch/gpspi_flash_ll-esp32h4-cs2-cs5.patch`](patch/gpspi_flash_ll-esp32h4-cs2-cs5.patch): make
`gpspi_flash_ll_set_cs_pin()` write `cs2_dis..cs5_dis` too, as `spi_ll_master_select_cs()` does. Reference only: the
demo builds on an unmodified ESP-IDF.

## License

`Unlicense OR CC0-1.0`, like the ESP-IDF examples. See [LICENSE](LICENSE).
