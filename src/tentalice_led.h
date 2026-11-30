/*
 * Copyright (c) 2026 Cerbekos
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define TENTALICE_BEIGE_R 127
#define TENTALICE_BEIGE_G 101
#define TENTALICE_BEIGE_B 28

#define TENTALICE_ORANGE_R 127
#define TENTALICE_ORANGE_G 42
#define TENTALICE_ORANGE_B 0

#define TENTALICE_RED_R 127
#define TENTALICE_RED_G 0
#define TENTALICE_RED_B 0

#define TENTALICE_STRIP_TAKEOVER_DELAY_MS 20

bool tentalice_battery_led_is_active(void);
bool tentalice_bt_led_is_active(void);
void tentalice_bt_led_cancel(void);
bool tentalice_led_pause(void);
void tentalice_led_resume(void);
void tentalice_led_refresh(void);
