# SPDX-FileCopyrightText: 2026 esp32h4-gpspi-flash-cs2-repro contributors
# SPDX-License-Identifier: Unlicense OR CC0-1.0
idf_component_register(SRCS "repro_main.c"
                       PRIV_REQUIRES esp_driver_spi esp_driver_gpio esp_lcd spi_flash)
