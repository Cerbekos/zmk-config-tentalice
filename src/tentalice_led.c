/*
 * Copyright (c) 2026 Cerbekos
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/led_strip.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <dt-bindings/zmk/hid_usage.h>
#include <dt-bindings/zmk/hid_usage_pages.h>
#include <dt-bindings/zmk/modifiers.h>
#include <zmk/activity.h>
#include <zmk/battery.h>
#include <zmk/behavior.h>
#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/keycode_state_changed.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/hid.h>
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
#define USB_POLL_INTERVAL K_MSEC(2000)
#define STRIP_TAKEOVER_DELAY K_MSEC(TENTALICE_STRIP_TAKEOVER_DELAY_MS)
#define INIT_CHECK_DELAY K_MSEC(500)

BUILD_ASSERT(STRIP_NUM_PIXELS == 4, "Tentalice LED indicator requires exactly four LEDs");

enum led_setting_id {
    SETTING_LED_BRIGHTNESS = TENTALICE_LED_SETTING_BASE,
    SETTING_LED_LAYER_0,
    SETTING_LED_LAYER_1,
    SETTING_LED_LAYER_2,
    SETTING_LED_LAYER_3,
    SETTING_LED_LAYER_4,
    SETTING_LED_LAYER_5,
    SETTING_LED_MOD_SHIFT,
    SETTING_LED_MOD_CTRL,
    SETTING_LED_MOD_ALT,
    SETTING_LED_MOD_GUI,
};

struct mod_color_entry {
    uint8_t mask;
    uint8_t setting_id;
    uint32_t fallback_rgb;
};

static const uint32_t default_layer_colors[TENTALICE_USER_LAYER_COUNT] = {
    TENTALICE_LED_DEFAULT_LAYER_0,
    TENTALICE_LED_DEFAULT_LAYER_1,
    TENTALICE_LED_DEFAULT_LAYER_2,
    TENTALICE_LED_DEFAULT_LAYER_3,
    TENTALICE_LED_DEFAULT_LAYER_4,
    TENTALICE_LED_DEFAULT_LAYER_5,
};

static const struct mod_color_entry mod_color_entries[] = {
    {MOD_LSFT | MOD_RSFT, SETTING_LED_MOD_SHIFT, TENTALICE_LED_DEFAULT_MOD_SHIFT},
    {MOD_LCTL | MOD_RCTL, SETTING_LED_MOD_CTRL, TENTALICE_LED_DEFAULT_MOD_CTRL},
    {MOD_LALT | MOD_RALT, SETTING_LED_MOD_ALT, TENTALICE_LED_DEFAULT_MOD_ALT},
    {MOD_LGUI | MOD_RGUI, SETTING_LED_MOD_GUI, TENTALICE_LED_DEFAULT_MOD_GUI},
};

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

static bool indicator_active;
static bool charging_active;
static bool charging_yielding;
static bool underglow_saved;
static int8_t charging_sweep_step = -1;

static bool overlay_paused;

static uint8_t last_mod_mask;
static bool prefer_mod;

static struct led_rgb last_pixels[STRIP_NUM_PIXELS];
static bool last_pixels_valid;

static void strip_work_handler(struct k_work *work);
static void usb_poll_work_handler(struct k_work *work);
static void init_work_handler(struct k_work *work);

K_WORK_DELAYABLE_DEFINE(strip_work, strip_work_handler);
K_WORK_DELAYABLE_DEFINE(usb_poll_work, usb_poll_work_handler);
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

static uint32_t led_setting_value(uint8_t id, uint32_t fallback) {
    uint16_t binding_index = (uint16_t)(id - TENTALICE_LED_SETTING_BASE);
    const struct zmk_behavior_binding *binding =
        zmk_keymap_get_layer_binding_at_idx(TENTALICE_LED_SETTINGS_LAYER, binding_index);
    if (!binding || !binding->behavior_dev ||
        strcmp(binding->behavior_dev, "tentalice_setting") != 0 || binding->param1 != id) {
        return fallback;
    }
    return binding->param2;
}

static uint32_t active_modifier_rgb(void) {
    zmk_mod_flags_t mods = zmk_hid_get_explicit_mods();
    if (mods == 0) {
        return 0;
    }

    if (last_mod_mask != 0 && (mods & last_mod_mask) != 0) {
        for (size_t i = 0; i < ARRAY_SIZE(mod_color_entries); i++) {
            if ((last_mod_mask & mod_color_entries[i].mask) != 0) {
                uint32_t rgb = led_setting_value(mod_color_entries[i].setting_id,
                                                 mod_color_entries[i].fallback_rgb) &
                               0xFFFFFFU;
                if (rgb != 0) {
                    return rgb;
                }
            }
        }
    }

    for (size_t i = 0; i < ARRAY_SIZE(mod_color_entries); i++) {
        if ((mods & mod_color_entries[i].mask) != 0) {
            uint32_t rgb = led_setting_value(mod_color_entries[i].setting_id,
                                             mod_color_entries[i].fallback_rgb) &
                           0xFFFFFFU;
            if (rgb != 0) {
                return rgb;
            }
        }
    }

    return 0;
}

static bool get_indicator_color(struct led_rgb *out_color) {
    if (zmk_activity_get_state() != ZMK_ACTIVITY_ACTIVE) {
        return false;
    }

    uint32_t brightness =
        MIN(led_setting_value(SETTING_LED_BRIGHTNESS, TENTALICE_LED_DEFAULT_BRIGHTNESS), 100U);
    if (brightness == 0) {
        return false;
    }

    zmk_keymap_layer_index_t layer = zmk_keymap_highest_layer_active();
    uint32_t layer_rgb = 0;
    if (layer < TENTALICE_USER_LAYER_COUNT) {
        layer_rgb = led_setting_value((uint8_t)(SETTING_LED_LAYER_0 + layer),
                                      default_layer_colors[layer]) &
                    0xFFFFFFU;
    }

    uint32_t mod_rgb = active_modifier_rgb();
    uint32_t rgb = 0;
    if (layer > 0 && layer_rgb != 0 && mod_rgb != 0) {
        rgb = prefer_mod ? mod_rgb : layer_rgb;
    } else if (layer > 0 && layer_rgb != 0) {
        rgb = layer_rgb;
    } else if (mod_rgb != 0) {
        rgb = mod_rgb;
    } else if (layer == 0 && layer_rgb != 0) {
        rgb = layer_rgb;
    }

    if (rgb == 0) {
        return false;
    }

    *out_color = (struct led_rgb){
        .r = (uint8_t)((((rgb >> 16) & 0xFFU) * brightness) / 100U),
        .g = (uint8_t)((((rgb >> 8) & 0xFFU) * brightness) / 100U),
        .b = (uint8_t)(((rgb & 0xFFU) * brightness) / 100U),
    };
    return true;
}

static bool pixels_equal(const struct led_rgb *a, const struct led_rgb *b) {
    for (size_t i = 0; i < STRIP_NUM_PIXELS; i++) {
        if (a[i].r != b[i].r || a[i].g != b[i].g || a[i].b != b[i].b) {
            return false;
        }
    }
    return true;
}

static void write_strip_pixels(const struct led_rgb *source) {
    if (!device_is_ready(led_strip)) {
        LOG_ERR("Underglow LED strip is not ready");
        return;
    }

    if (last_pixels_valid && pixels_equal(last_pixels, source)) {
        return;
    }

    struct led_rgb pixels[STRIP_NUM_PIXELS];
    for (size_t i = 0; i < STRIP_NUM_PIXELS; i++) {
        pixels[i] = source[i];
    }

    int err = led_strip_update_rgb(led_strip, pixels, STRIP_NUM_PIXELS);
    if (err < 0) {
        LOG_ERR("Failed to update strip LEDs: %d", err);
        last_pixels_valid = false;
        return;
    }

    for (size_t i = 0; i < STRIP_NUM_PIXELS; i++) {
        last_pixels[i] = source[i];
    }
    last_pixels_valid = true;
}

static void write_solid_color(struct led_rgb color) {
    struct led_rgb pixels[STRIP_NUM_PIXELS] = {color, color, color, color};
    write_strip_pixels(pixels);
}

static void schedule_usb_poll_if_needed(void) {
    if (is_usb_powered() && zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE) {
        k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &usb_poll_work,
                                    USB_POLL_INTERVAL);
    } else {
        k_work_cancel_delayable(&usb_poll_work);
    }
}

static void render_charging_frame(void) {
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

    if (zmk_activity_get_state() == ZMK_ACTIVITY_SLEEP) {
        indicator_active = false;
        charging_active = false;
        charging_yielding = false;
        underglow_saved = false;
        charging_sweep_step = -1;
        k_work_cancel_delayable(&usb_poll_work);
        write_strip_pixels(off_pixels);
        return;
    }

    struct led_rgb indicator_color = {0};
    if (get_indicator_color(&indicator_color)) {
        charging_active = false;
        charging_yielding = false;
        charging_sweep_step = -1;

        if (get_underglow_state()) {
            underglow_saved = true;
            int err = zmk_rgb_underglow_off();
            if (err) {
                LOG_ERR("Failed to pause underglow for indicator: %d", err);
                return;
            }
            last_pixels_valid = false;
            indicator_active = true;
            k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                        STRIP_TAKEOVER_DELAY);
            return;
        }

        indicator_active = true;
        write_solid_color(indicator_color);
        schedule_usb_poll_if_needed();
        return;
    }

    if (indicator_active) {
        indicator_active = false;
        if (underglow_saved && !is_battery_charging()) {
            underglow_saved = false;
            last_pixels_valid = false;
            int err = zmk_rgb_underglow_on();
            if (err) {
                LOG_ERR("Failed to restore underglow after indicator: %d", err);
            }
            schedule_usb_poll_if_needed();
            return;
        }
    }

    if (is_battery_charging()) {
        k_work_cancel_delayable(&usb_poll_work);
        if (!charging_active) {
            bool underglow_on = get_underglow_state();
            if (underglow_on) {
                underglow_saved = true;
                int err = zmk_rgb_underglow_off();
                if (err) {
                    LOG_ERR("Failed to pause underglow for charging indicator: %d", err);
                    return;
                }
                last_pixels_valid = false;
            }
            charging_active = true;
            charging_yielding = false;
            charging_sweep_step = -1;
            if (underglow_on) {
                k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                            STRIP_TAKEOVER_DELAY);
                return;
            }
        } else if (get_underglow_state()) {
            charging_yielding = true;
            underglow_saved = false;
            last_pixels_valid = false;
            k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                        CHARGING_YIELD_POLL_INTERVAL);
            return;
        } else if (charging_yielding) {
            charging_yielding = false;
            charging_sweep_step = -1;
            last_pixels_valid = false;
            k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work,
                                        STRIP_TAKEOVER_DELAY);
            return;
        }

        render_charging_frame();
        return;
    }

    charging_active = false;
    charging_yielding = false;
    charging_sweep_step = -1;

    if (underglow_saved) {
        underglow_saved = false;
        last_pixels_valid = false;
        int err = zmk_rgb_underglow_on();
        if (err) {
            LOG_ERR("Failed to restore underglow: %d", err);
        }
    } else if (!get_underglow_state()) {
        write_strip_pixels(off_pixels);
    }

    schedule_usb_poll_if_needed();
}

static void usb_poll_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    if (overlay_paused || tentalice_battery_led_is_active() || tentalice_bt_led_is_active()) {
        return;
    }

    if (!is_usb_powered() || zmk_activity_get_state() != ZMK_ACTIVITY_ACTIVE) {
        return;
    }

    tentalice_led_refresh();
}

static void init_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    tentalice_led_refresh();
}

bool tentalice_led_pause(void) {
    k_work_cancel_delayable(&strip_work);
    k_work_cancel_delayable(&usb_poll_work);

    bool underglow_on = get_underglow_state();
    overlay_paused = true;
    last_pixels_valid = false;

    if (underglow_on) {
        underglow_saved = true;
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

    overlay_paused = false;
    last_pixels_valid = false;
    tentalice_led_refresh();
}

void tentalice_led_refresh(void) {
    if (overlay_paused || tentalice_battery_led_is_active() || tentalice_bt_led_is_active()) {
        return;
    }

    k_work_reschedule_for_queue(zmk_workqueue_lowprio_work_q(), &strip_work, K_NO_WAIT);
}

static int tentalice_led_listener(const zmk_event_t *eh) {
    const struct zmk_layer_state_changed *layer_ev = as_zmk_layer_state_changed(eh);
    if (layer_ev != NULL) {
        if (layer_ev->state && layer_ev->layer > 0 &&
            layer_ev->layer < TENTALICE_USER_LAYER_COUNT) {
            prefer_mod = false;
        }
        tentalice_led_refresh();
        return ZMK_EV_EVENT_BUBBLE;
    }

    const struct zmk_keycode_state_changed *kc = as_zmk_keycode_state_changed(eh);
    if (kc != NULL) {
        uint8_t mod_mask = kc->explicit_modifiers;
        if (kc->usage_page == HID_USAGE_KEY &&
            kc->keycode >= HID_USAGE_KEY_KEYBOARD_LEFTCONTROL &&
            kc->keycode <= HID_USAGE_KEY_KEYBOARD_RIGHT_GUI) {
            mod_mask |= (uint8_t)BIT(kc->keycode - HID_USAGE_KEY_KEYBOARD_LEFTCONTROL);
        }
        if (mod_mask != 0) {
            if (kc->state) {
                last_mod_mask = mod_mask;
                prefer_mod = true;
            }
            tentalice_led_refresh();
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
        if (charging_active && !charging_yielding) {
            charging_sweep_step = -1;
            tentalice_led_refresh();
        }
        return ZMK_EV_EVENT_BUBBLE;
    }

    if (as_zmk_activity_state_changed(eh) != NULL) {
        charging_sweep_step = -1;
        tentalice_led_refresh();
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
ZMK_SUBSCRIPTION(tentalice_led, zmk_keycode_state_changed);
#if IS_ENABLED(CONFIG_USB_DEVICE_STACK)
ZMK_SUBSCRIPTION(tentalice_led, zmk_usb_conn_state_changed);
#endif
ZMK_SUBSCRIPTION(tentalice_led, zmk_battery_state_changed);
ZMK_SUBSCRIPTION(tentalice_led, zmk_activity_state_changed);
