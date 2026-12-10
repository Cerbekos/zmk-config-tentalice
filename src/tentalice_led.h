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

#define TENTALICE_LED_SETTINGS_LAYER 7
#define TENTALICE_LED_SETTING_BASE 34
#define TENTALICE_USER_LAYER_COUNT 6

#define TENTALICE_LED_DEFAULT_BRIGHTNESS 50U
#define TENTALICE_LED_DEFAULT_LAYER_0 0x000000U
#define TENTALICE_LED_DEFAULT_LAYER_1 0xFF0000U
#define TENTALICE_LED_DEFAULT_LAYER_2 0x00FF00U
#define TENTALICE_LED_DEFAULT_LAYER_3 0xFFFF00U
#define TENTALICE_LED_DEFAULT_LAYER_4 0x0000FFU
#define TENTALICE_LED_DEFAULT_LAYER_5 0x8000FFU
#define TENTALICE_LED_DEFAULT_MOD_SHIFT 0xFF4000U
#define TENTALICE_LED_DEFAULT_MOD_CTRL 0x00FFFFU
#define TENTALICE_LED_DEFAULT_MOD_ALT 0xFF00FFU
#define TENTALICE_LED_DEFAULT_MOD_GUI 0x80FF00U

bool tentalice_battery_led_is_active(void);
bool tentalice_bt_led_is_active(void);
void tentalice_bt_led_cancel(void);
bool tentalice_led_pause(void);
void tentalice_led_resume(void);
void tentalice_led_refresh(void);
