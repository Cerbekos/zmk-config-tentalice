/*
 * Copyright (c) 2026 Cerbekos
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#define DT_DRV_COMPAT zmk_behavior_bt_led

#include <zephyr/device.h>
#include <zephyr/drivers/led_strip.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <drivers/behavior.h>
#include <dt-bindings/zmk/bt.h>
#include <zmk/behavior.h>
#include <zmk/ble.h>
#include <zmk/workqueue.h>

#include "tentalice_led.h"

LOG_MODULE_REGISTER(tentalice_bt_led, CONFIG_ZMK_LOG_LEVEL);

#define STRIP_CHOSEN DT_CHOSEN(zmk_underglow)
#define STRIP_NUM_PIXELS DT_PROP(STRIP_CHOSEN, chain_length)
#define BLINK_COUNT 3
#define BLINK_INTERVAL K_MSEC(250)
#define STRIP_TAKEOVER_DELAY K_MSEC(TENTALICE_STRIP_TAKEOVER_DELAY_MS)

BUILD_ASSERT(STRIP_NUM_PIXELS == 4, "Tentalice Bluetooth LED feedback requires exactly four LEDs");

static const struct device *const led_strip = DEVICE_DT_GET(STRIP_CHOSEN);
static struct led_rgb pixels[STRIP_NUM_PIXELS];
static uint8_t blink_led_mask;
static struct led_rgb blink_color;
static uint8_t completed_blinks;
static bool blink_led_is_on;
static bool blink_active;

bool tentalice_bt_led_is_active(void) { return blink_active; }

static void blink_work_handler(struct k_work *work);

K_WORK_DELAYABLE_DEFINE(blink_work, blink_work_handler);

void tentalice_bt_led_cancel(void) {
    if (!blink_active) {
        return;
    }
    k_work_cancel_delayable(&blink_work);
    blink_active = false;
    blink_led_is_on = false;
}

static int update_pixels(void) {
    int err = led_strip_update_rgb(led_strip, pixels, STRIP_NUM_PIXELS);
    if (err < 0) {
        LOG_ERR("Failed to update Bluetooth indicator LED: %d", err);
    }
    return err;
}

static void set_blink_leds(bool on) {
    struct led_rgb off = {.r = 0, .g = 0, .b = 0};

    for (size_t i = 0; i < ARRAY_SIZE(pixels); i++) {
        bool lit = on && ((blink_led_mask & BIT(i)) != 0);
        pixels[i] = lit ? blink_color : off;
    }
    blink_led_is_on = on;
}

static void finish_blink(void) {
    blink_active = false;
    blink_led_is_on = false;
    tentalice_led_resume();
}

static void blink_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    if (!blink_active) {
        return;
    }

    set_blink_leds(!blink_led_is_on);
    int err = update_pixels();
    if (err) {
        finish_blink();
        return;
    }

    if (!blink_led_is_on && ++completed_blinks >= BLINK_COUNT) {
        finish_blink();
        return;
    }

    err = k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &blink_work, BLINK_INTERVAL);
    if (err < 0) {
        LOG_ERR("Failed to schedule Bluetooth indicator blink: %d", err);
        finish_blink();
    }
}

static int start_blink(uint8_t led_mask, struct led_rgb color) {
    if (!device_is_ready(led_strip)) {
        LOG_ERR("Underglow LED strip is not ready");
        return -ENODEV;
    }

    if (tentalice_battery_led_is_active()) {
        return 0;
    }

    bool took_over = false;
    if (blink_active) {
        k_work_cancel_delayable(&blink_work);
    } else {
        took_over = tentalice_led_pause();
        blink_active = true;
    }

    blink_led_mask = led_mask;
    blink_color = color;
    completed_blinks = 0;
    blink_led_is_on = false;

    int err = k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &blink_work,
                                          took_over ? STRIP_TAKEOVER_DELAY : K_NO_WAIT);
    if (err < 0) {
        LOG_ERR("Failed to start Bluetooth indicator blink: %d", err);
        finish_blink();
        return err;
    }
    return 0;
}

static int run_bluetooth_command(struct zmk_behavior_binding *binding, uint8_t *led_mask,
                                 struct led_rgb *color) {
    const struct led_rgb beige = {
        .r = TENTALICE_BEIGE_R,
        .g = TENTALICE_BEIGE_G,
        .b = TENTALICE_BEIGE_B,
    };
    const struct led_rgb orange = {
        .r = TENTALICE_ORANGE_R,
        .g = TENTALICE_ORANGE_G,
        .b = TENTALICE_ORANGE_B,
    };
    const struct led_rgb red = {
        .r = TENTALICE_RED_R,
        .g = TENTALICE_RED_G,
        .b = TENTALICE_RED_B,
    };

    switch (binding->param1) {
    case BT_SEL_CMD:
        if (binding->param2 >= 5) {
            return -EINVAL;
        }
        *led_mask = (binding->param2 < STRIP_NUM_PIXELS) ? (uint8_t)BIT(binding->param2)
                                                         : (uint8_t)BIT_MASK(STRIP_NUM_PIXELS);
        *color = beige;
        return zmk_ble_prof_select((uint8_t)binding->param2);
    case BT_CLR_CMD:
        *led_mask = (uint8_t)BIT_MASK(STRIP_NUM_PIXELS);
        *color = orange;
        zmk_ble_clear_bonds();
        return 0;
    case BT_CLR_ALL_CMD:
        *led_mask = (uint8_t)BIT_MASK(STRIP_NUM_PIXELS);
        *color = red;
        zmk_ble_clear_all_bonds();
        return 0;
    default:
        LOG_ERR("Unsupported Bluetooth LED command: %u", binding->param1);
        return -ENOTSUP;
    }
}

static int bt_led_binding_pressed(struct zmk_behavior_binding *binding,
                                  struct zmk_behavior_binding_event event) {
    ARG_UNUSED(event);

    uint8_t led_mask = 0;
    struct led_rgb color = {0};
    int command_err = run_bluetooth_command(binding, &led_mask, &color);
    int blink_err = led_mask != 0 ? start_blink(led_mask, color) : 0;

    return command_err ? command_err : blink_err;
}

static int bt_led_binding_released(struct zmk_behavior_binding *binding,
                                   struct zmk_behavior_binding_event event) {
    ARG_UNUSED(binding);
    ARG_UNUSED(event);
    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api bt_led_driver_api = {
    .binding_pressed = bt_led_binding_pressed,
    .binding_released = bt_led_binding_released,
};

BEHAVIOR_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL,
                        CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &bt_led_driver_api);
