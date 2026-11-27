/*
 * SPDX-FileCopyrightText: 2026 esp32h4-gpspi-flash-cs2-repro contributors
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 *
 * Reproducer settings: edit and rebuild.
 */
#pragma once

/* 1: flash and LCD at 1 MHz, so a 24 MS/s logic analyzer can decode the bytes. The bug does not depend on the clock. */
#define REPRO_CAPTURE 0

/* Devices on the bus, 1 = added, 0 = not added (its CS held high). All three: the four phases. Otherwise no phases:
 * the enabled devices are added in the BUG order (flash, third device / ASIC, LCD) and, forever, the LCD is redrawn,
 * REPRO_IDLE_MS waited, and the flash erased, written and read back. */
#define REPRO_ENABLE_FLASH 1
#define REPRO_ENABLE_LCD   1
#define REPRO_ENABLE_ASIC  1 /* the third device (CS GPIO REPRO_PIN_DEV_CS), never transfers */

#define REPRO_FLASH_FREQ_MHZ 24       /* external flash clock (SPI2 source 48 MHz, integer divider) */
#define REPRO_LCD_FREQ_HZ    1000000  /* LCD clock */

#define REPRO_ITERATIONS    10   /* iterations per phase */
#define REPRO_IDLE_MS       2000 /* wait between the LCD write and the flash operations (LCD D/C floats low) */
#define REPRO_TEST_LEN      8192 /* bytes erased, written and read back per iteration (multiple of 4096) */
#define REPRO_START_DELAY_S 3    /* delay before the first phase, time to arm a logic analyzer */

/* Pins */
#define REPRO_PIN_SCLK     16
#define REPRO_PIN_MOSI     17
#define REPRO_PIN_MISO     15
#define REPRO_PIN_FLASH_CS 3
#define REPRO_PIN_DEV_CS   20 /* third device: never transfers, only takes the CS1 slot */
#define REPRO_PIN_LCD_CS   34
#define REPRO_PIN_LCD_DC   36
#define REPRO_PIN_LCD_RST  35 /* -1: none */
#define REPRO_PIN_LCD_BL   37 /* backlight, driven high; -1: none */
