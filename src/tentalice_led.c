/*
 * Copyright (c) 2026 Cerbekos
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/led_strip.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <zmk/activity.h>
#include <zmk/battery.h>
#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/keymap.h>
#include <zmk/rgb_underglow.h>
#include <zmk/usb.h>
#include <zmk/workqueue.h>

#include "tentalice_led.h"

LOG_MODULE_REGISTER(tentalice_led, CONFIG_ZMK_LOG_LEVEL);

#define STRIP_CHOSEN DT_CHOSEN(zmk_underglow)
#define STRIP_NUM_PIXELS DT_PROP(STRIP_CHOSEN, chain_length)
#define CHG_GPIO_NODE DT_NODELABEL(gpio0)
#define CHG_GPIO_PIN 17

#define CHARGING_HOLD_INTERVAL K_MSEC(2000)
#define CHARGING_SWEEP_INTERVAL K_MSEC(180)
#define CHARGING_YIELD_POLL_INTERVAL K_MSEC(150)
#define CHARGE_RECHECK_INTERVAL K_MSEC(5000)
#define STRIP_TAKEOVER_DELAY K_MSEC(TENTALICE_STRIP_TAKEOVER_DELAY_MS)
#define INIT_CHECK_DELAY K_MSEC(500)

BUILD_ASSERT(STRIP_NUM_PIXELS == 4, "Tentalice LED indicator requires exactly four LEDs");

/*
 * Charging bar from index 0 to index 3 (half-brightness beige on all four LEDs).
 */
#define CHARGING_PIXEL                                                                             \
    {                                                                                              \
        .r = TENTALICE_BEIGE_R / 2,                                                                \
        .g = TENTALICE_BEIGE_G / 2,                                                                \
        .b = TENTALICE_BEIGE_B / 2,                                                                \
    }

static const struct led_rgb charging_pixels[STRIP_NUM_PIXELS] = {
    CHARGING_PIXEL,
    CHARGING_PIXEL,
    CHARGING_PIXEL,
    CHARGING_PIXEL,
};

static const struct led_rgb off_pixels[STRIP_NUM_PIXELS];

static const struct device *const led_strip = DEVICE_DT_GET(STRIP_CHOSEN);
static const struct device *const chg_gpio = DEVICE_DT_GET(CHG_GPIO_NODE);

static bool charging_active;
static bool charging_yielding;
static bool underglow_before_charging;
static bool strip_sleep_off;
static int8_t charging_sweep_step = -1;

static bool overlay_paused;
static bool resume_underglow;

static void strip_work_handler(struct k_work *work);
static void charge_poll_work_handler(struct k_work *work);
static void init_work_handler(struct k_work *work);

K_WORK_DELAYABLE_DEFINE(strip_work, strip_work_handler);
K_WORK_DELAYABLE_DEFINE(charge_poll_work, charge_poll_work_handler);
K_WORK_DELAYABLE_DEFINE(init_work, init_work_handler);

static bool is_usb_powered(void) {
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
    return zmk_usb_is_powered();
#else
    return false;
#endif
}

#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
static void release_chg_pin_if_unpowered(void) {
    if (!is_usb_powered() && device_is_ready(chg_gpio)) {
        gpio_pin_configure(chg_gpio, CHG_GPIO_PIN, GPIO_DISCONNECTED);
    }
}
#endif

static bool is_battery_charging(void) {
    if (!is_usb_powered()) {
        return false;
    }
    if (!device_is_ready(chg_gpio)) {
        return false;
    }

    int err = gpio_pin_configure(chg_gpio, CHG_GPIO_PIN, GPIO_INPUT | GPIO_PULL_UP);
    if (err < 0) {
        LOG_ERR("Failed to configure CHG GPIO: %d", err);
        return false;
    }

    int val = gpio_pin_get(chg_gpio, CHG_GPIO_PIN);
    if (val < 0) {
        LOG_ERR("Failed to read CHG GPIO: %d", val);
        return false;
    }

    return val == 0;
}

static bool get_underglow_state(void) {
    bool underglow_on = false;
    int err = zmk_rgb_underglow_get_state(&underglow_on);
    if (err) {
        LOG_ERR("Failed to read underglow state: %d", err);
        return false;
    }
    return underglow_on;
}

static void write_strip_pixels(const struct led_rgb *source) {
    if (!device_is_ready(led_strip)) {
        LOG_ERR("Underglow LED strip is not ready");
        return;
    }

    struct led_rgb pixels[STRIP_NUM_PIXELS];
    for (size_t i = 0; i < STRIP_NUM_PIXELS; i++) {
        pixels[i] = source[i];
    }

    int err = led_strip_update_rgb(led_strip, pixels, STRIP_NUM_PIXELS);
    if (err < 0) {
        LOG_ERR("Failed to update strip LEDs: %d", err);
    }
}

static void stop_charging_display(bool schedule_recheck) {
    k_work_cancel_delayable(&strip_work);
    k_work_cancel_delayable(&charge_poll_work);

    bool was_active = charging_active;
    bool was_yielding = charging_yielding;
    bool restore_ug = underglow_before_charging;

    charging_active = false;
    charging_yielding = false;
    underglow_before_charging = false;
    strip_sleep_off = false;
    charging_sweep_step = -1;

    if (was_active && !was_yielding) {
        if (restore_ug) {
            int err = zmk_rgb_underglow_on();
            if (err) {
                LOG_ERR("Failed to restore underglow after charging: %d", err);
            }
        } else {
            write_strip_pixels(off_pixels);
        }
    }

    if (schedule_recheck && is_usb_powered() && zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE) {
        k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &charge_poll_work,
                                    CHARGE_RECHECK_INTERVAL);
    }
}

static void start_charging_display(bool preserve_saved_underglow) {
    k_work_cancel_delayable(&strip_work);
    k_work_cancel_delayable(&charge_poll_work);

    bool underglow_on = get_underglow_state();
    if (!preserve_saved_underglow) {
        underglow_before_charging = underglow_on;
    }

    if (underglow_on) {
        int err = zmk_rgb_underglow_off();
        if (err) {
            LOG_ERR("Failed to pause underglow for charging indicator: %d", err);
            return;
        }
    }

    charging_active = true;
    charging_yielding = false;
    charging_sweep_step = -1;
    strip_sleep_off = (zmk_activity_get_state() == ZMK_ACTIVITY_SLEEP);

    k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                underglow_on ? STRIP_TAKEOVER_DELAY : K_NO_WAIT);
}

static void render_charging_frame(void) {
    if (!is_battery_charging()) {
        stop_charging_display(true);
        return;
    }

    uint8_t charge = zmk_battery_state_of_charge();
    if (charge > 100) {
        charge = 100;
    }
    size_t lit_pixels = (charge * STRIP_NUM_PIXELS + 99) / 100;
    if (lit_pixels == 0) {
        lit_pixels = 1;
    }

    struct led_rgb pixels[STRIP_NUM_PIXELS];
    for (size_t i = 0; i < STRIP_NUM_PIXELS; i++) {
        bool on = i < lit_pixels;
        if (on && charging_sweep_step >= 0 && i == (size_t)charging_sweep_step) {
            on = false;
        }
        pixels[i] = on ? charging_pixels[i] : off_pixels[i];
    }

    write_strip_pixels(pixels);

    if (charging_sweep_step < 0) {
        charging_sweep_step = 0;
        k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                    CHARGING_HOLD_INTERVAL);
    } else if ((size_t)(charging_sweep_step + 1) < lit_pixels) {
        charging_sweep_step++;
        k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                    CHARGING_SWEEP_INTERVAL);
    } else {
        charging_sweep_step = -1;
        k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                    CHARGING_SWEEP_INTERVAL);
    }
}

static void strip_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    if (overlay_paused || tentalice_battery_led_is_active() || tentalice_bt_led_is_active()) {
        return;
    }

    if (!charging_active) {
        return;
    }

    if (!is_battery_charging()) {
        stop_charging_display(true);
        return;
    }

    /*
     * Yield to ZMK RGB underglow whenever a user key/macro (e.g. rlt or rmt macros)
     * turns underglow on, and resume once underglow turns back off.
     */
    if (get_underglow_state()) {
        charging_yielding = true;
        underglow_before_charging = false;
        k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                    CHARGING_YIELD_POLL_INTERVAL);
        return;
    }

    if (charging_yielding) {
        charging_yielding = false;
        charging_sweep_step = -1;
        k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                    STRIP_TAKEOVER_DELAY);
        return;
    }

    if (strip_sleep_off) {
        write_strip_pixels(off_pixels);
        return;
    }

    render_charging_frame();
}

static void charge_poll_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    if (overlay_paused || tentalice_battery_led_is_active() || tentalice_bt_led_is_active()) {
        return;
    }

    if (charging_active || zmk_activity_get_state() != ZMK_ACTIVITY_ACTIVE) {
        return;
    }

    if (!is_usb_powered()) {
        return;
    }

    if (is_battery_charging()) {
        tentalice_led_refresh();
        return;
    }

    k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &charge_poll_work,
                                CHARGE_RECHECK_INTERVAL);
}

static void init_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    tentalice_led_refresh();
}

bool tentalice_led_pause(void) {
    k_work_cancel_delayable(&strip_work);
    k_work_cancel_delayable(&charge_poll_work);

    bool underglow_on = get_underglow_state();
    if (!overlay_paused) {
        resume_underglow = underglow_on;
        overlay_paused = true;
    } else if (underglow_on) {
        resume_underglow = true;
    }

    if (underglow_on) {
        int err = zmk_rgb_underglow_off();
        if (err) {
            LOG_ERR("Failed to pause underglow: %d", err);
        }
    }

    return underglow_on;
}

void tentalice_led_resume(void) {
    if (tentalice_battery_led_is_active() || tentalice_bt_led_is_active()) {
        return;
    }

    bool restore_ug = resume_underglow;
    resume_underglow = false;
    overlay_paused = false;

    if (restore_ug) {
        int err = zmk_rgb_underglow_on();
        if (err) {
            LOG_ERR("Failed to resume underglow: %d", err);
        }

        if (is_battery_charging()) {
            charging_active = true;
            charging_yielding = true;
            k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                        CHARGING_YIELD_POLL_INTERVAL);
        } else {
            charging_active = false;
            charging_yielding = false;
            underglow_before_charging = false;
            if (is_usb_powered() && zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE) {
                k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &charge_poll_work,
                                            CHARGE_RECHECK_INTERVAL);
            }
        }
        return;
    }

    if (is_battery_charging()) {
        start_charging_display(charging_active);
        return;
    }

    if (charging_active) {
        charging_yielding = false;
        stop_charging_display(true);
    } else {
        write_strip_pixels(off_pixels);
        if (is_usb_powered() && zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE) {
            k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &charge_poll_work,
                                        CHARGE_RECHECK_INTERVAL);
        }
    }
}

void tentalice_led_refresh(void) {
    if (overlay_paused || tentalice_battery_led_is_active() || tentalice_bt_led_is_active()) {
        return;
    }

    if (is_battery_charging()) {
        if (!charging_active) {
            start_charging_display(false);
        } else if (!charging_yielding && !strip_sleep_off) {
            charging_sweep_step = -1;
            k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work, K_NO_WAIT);
        }
        return;
    }

    if (charging_active) {
        stop_charging_display(true);
        return;
    }

    k_work_cancel_delayable(&charge_poll_work);
    if (is_usb_powered() && zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE) {
        k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &charge_poll_work,
                                    CHARGE_RECHECK_INTERVAL);
    }
}

static int tentalice_led_listener(const zmk_event_t *eh) {
    if (as_zmk_layer_state_changed(eh) != NULL) {
        zmk_keymap_layer_index_t layer_index = zmk_keymap_highest_layer_active();
        if (overlay_paused) {
            /*
             * If the user released a momentary layer-color key (e.g. rlt_violet)
             * while an overlay indicator was running, do not re-enable underglow on resume.
             */
            if (layer_index == 0) {
                resume_underglow = false;
            }
            return ZMK_EV_EVENT_BUBBLE;
        }

        if (charging_active) {
            k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                        STRIP_TAKEOVER_DELAY);
        }
        return ZMK_EV_EVENT_BUBBLE;
    }

#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
    if (as_zmk_usb_conn_state_changed(eh) != NULL) {
        release_chg_pin_if_unpowered();
        tentalice_led_refresh();
        return ZMK_EV_EVENT_BUBBLE;
    }
#endif

    if (as_zmk_battery_state_changed(eh) != NULL) {
        if (charging_active && !charging_yielding && !strip_sleep_off && !overlay_paused &&
            !tentalice_battery_led_is_active() && !tentalice_bt_led_is_active()) {
            charging_sweep_step = -1;
            k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work, K_NO_WAIT);
        }
        return ZMK_EV_EVENT_BUBBLE;
    }

    const struct zmk_activity_state_changed *activity = as_zmk_activity_state_changed(eh);
    if (activity != NULL) {
        if (activity->state == ZMK_ACTIVITY_ACTIVE) {
            if (charging_active) {
                strip_sleep_off = false;
                charging_sweep_step = -1;
                if (!overlay_paused && !tentalice_battery_led_is_active() &&
                    !tentalice_bt_led_is_active()) {
                    k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                                K_NO_WAIT);
                }
            } else if (is_usb_powered() && !overlay_paused && !tentalice_battery_led_is_active() &&
                       !tentalice_bt_led_is_active()) {
                k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &charge_poll_work,
                                            CHARGE_RECHECK_INTERVAL);
            }
        } else {
            k_work_cancel_delayable(&charge_poll_work);
            if (charging_active && activity->state == ZMK_ACTIVITY_SLEEP) {
                strip_sleep_off = true;
                if (!overlay_paused && !tentalice_battery_led_is_active() &&
                    !tentalice_bt_led_is_active()) {
                    k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                                K_NO_WAIT);
                }
            }
        }
    }

    return ZMK_EV_EVENT_BUBBLE;
}

static int tentalice_led_init(void) {
    k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &init_work, INIT_CHECK_DELAY);
    return 0;
}

SYS_INIT(tentalice_led_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

ZMK_LISTENER(tentalice_led, tentalice_led_listener);
ZMK_SUBSCRIPTION(tentalice_led, zmk_layer_state_changed);
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
ZMK_SUBSCRIPTION(tentalice_led, zmk_usb_conn_state_changed);
#endif
ZMK_SUBSCRIPTION(tentalice_led, zmk_battery_state_changed);
ZMK_SUBSCRIPTION(tentalice_led, zmk_activity_state_changed);
