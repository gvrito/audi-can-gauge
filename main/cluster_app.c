#include "freertos/FreeRTOS.h"
#include "esp_err.h"
#include "esp_log.h"
#include "lvgl.h"
#include "ui.h"
#include "cluster_app.h"
#include "nvs.h"
#include "odometer/odometer.h"
#include "acceleration_timer.h"
#include "cluster_telemetry.h"
#include "diagnostics_page.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define GAUGE_UI_UPDATE_PERIOD_MS 20U
#define TACH_FLASH_HALF_PERIOD_MS 100U
#define RPM_LIMIT_MIN 4000U
#define RPM_LIMIT_MAX UI_TACH_MAX_RPM
#define RPM_LIMIT_STEP 100U
#define RPM_LIMIT_NAMESPACE "gauge"
#define RPM_LIMIT_KEY "rev_limit"

static const char *TAG = "cluster_app";
// rpm_rev_limit is active; selected_rpm_limit is the value being edited.
static uint16_t rpm_rev_limit = UI_TACH_REDLINE_RPM;
static uint16_t selected_rpm_limit = UI_TACH_REDLINE_RPM;
static bool rev_limit_adjusting;
static bool boost_peak_view;
static bool temperature_peak_view;
static bool boost_peak_valid;
static bool temperature_peaks_valid;
static float session_peak_boost_psi;
static float session_peak_coolant_c;
static float session_peak_oil_c;

// Rev limits are stored in NVS and must stay within the tachometer scale.
static bool valid_rpm_limit(uint16_t rpm)
{
    return rpm >= RPM_LIMIT_MIN && rpm <= RPM_LIMIT_MAX &&
           (rpm - RPM_LIMIT_MIN) % RPM_LIMIT_STEP == 0;
}

static void load_rpm_limit(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(RPM_LIMIT_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Cannot open rev-limit settings: %s", esp_err_to_name(err));
        return;
    }

    // A missing or invalid saved value leaves the compiled default in place.
    uint16_t stored_limit;
    err = nvs_get_u16(handle, RPM_LIMIT_KEY, &stored_limit);
    nvs_close(handle);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "No saved rev limit; using %u RPM", (unsigned)rpm_rev_limit);
        return;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Cannot read rev limit: %s", esp_err_to_name(err));
        return;
    }
    if (!valid_rpm_limit(stored_limit)) {
        ESP_LOGW(TAG, "Ignoring invalid saved rev limit: %u RPM", (unsigned)stored_limit);
        return;
    }

    rpm_rev_limit = stored_limit;
    ESP_LOGI(TAG, "Loaded rev limit: %u RPM", (unsigned)rpm_rev_limit);
}

static esp_err_t save_rpm_limit(uint16_t rpm)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(RPM_LIMIT_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Cannot open rev-limit settings: %s", esp_err_to_name(err));
        return err;
    }

    // NVS changes become persistent only after nvs_commit succeeds.
    err = nvs_set_u16(handle, RPM_LIMIT_KEY, rpm);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Cannot save rev limit: %s", esp_err_to_name(err));
    }
    return err;
}

static void rpm_limit_long_press_event(lv_event_t *event)
{
    (void)event;

    // The first long press opens adjustment; the next one saves the value.
    if (!rev_limit_adjusting) {
        selected_rpm_limit = rpm_rev_limit;
        rev_limit_adjusting = true;
        ui_set_rev_limit_adjustment(true, selected_rpm_limit, false);
        return;
    }

    if (save_rpm_limit(selected_rpm_limit) != ESP_OK) {
        ui_set_rev_limit_adjustment(true, selected_rpm_limit, true);
        return;
    }

    rpm_rev_limit = selected_rpm_limit;
    rev_limit_adjusting = false;
    ui_set_rev_limit_adjustment(false, rpm_rev_limit, false);
}

static void adjust_rpm_limit_event(lv_event_t *event)
{
    if (!rev_limit_adjusting) {
        return;
    }

    // The two UI buttons change the setting in fixed 100-RPM steps.
    lv_obj_t *button = lv_event_get_target(event);
    if (button == ui_rev_limit_minus_button && selected_rpm_limit > RPM_LIMIT_MIN) {
        selected_rpm_limit -= RPM_LIMIT_STEP;
    } else if (button == ui_rev_limit_plus_button && selected_rpm_limit < RPM_LIMIT_MAX) {
        selected_rpm_limit += RPM_LIMIT_STEP;
    } else {
        return;
    }

    rpm_rev_limit = selected_rpm_limit;
    ui_set_rev_limit(rpm_rev_limit);
    ui_set_rev_limit_adjustment(true, selected_rpm_limit, false);
}

static void boost_peak_long_press_event(lv_event_t *event)
{
    (void)event;
    boost_peak_view = !boost_peak_view;
    ui_set_peak_mode(boost_peak_view, temperature_peak_view);
}

static void temperature_peak_long_press_event(lv_event_t *event)
{
    (void)event;
    temperature_peak_view = !temperature_peak_view;
    ui_set_peak_mode(boost_peak_view, temperature_peak_view);
}

static void update_value_label(lv_obj_t *label, const char *value)
{
    // Avoid invalidating and redrawing a label when its text has not changed.
    if (strcmp(lv_label_get_text(label), value) != 0) {
        lv_label_set_text(label, value);
    }
}

static void update_alert_color(lv_obj_t *label, bool flash_red, bool *is_red)
{
    // LVGL style changes are needed only when the warning changes state.
    if (flash_red == *is_red) {
        return;
    }

    lv_obj_set_style_text_color(label,
                                flash_red ? lv_color_hex(0xF20D18) : lv_color_white(),
                                LV_PART_MAIN);
    *is_red = flash_red;
}

static void gauge_timer(lv_timer_t *timer)
{
    (void)timer;

    // This LVGL timer runs every 20 ms and turns the latest telemetry into UI.
    static bool oil_temp_is_red;
    static bool lambda_is_red;
    static int32_t last_boost_psi = INT32_MIN;
    static int32_t last_engine_rpm = INT32_MIN;
    static int32_t last_coolant_temp = INT32_MIN;
    static int32_t last_oil_temp = INT32_MIN;
    char value[16];

    // Update the displayed peak without replacing the live CAN reading.
    int boost_psi;
    float boost_display_psi = g_gauge_data.boost_psi;
    bool boost_display_valid = g_gauge_data.boost_valid;
    // Peak values live only in RAM, so they reset when the device restarts.
    if (g_gauge_data.boost_valid &&
        (!boost_peak_valid || g_gauge_data.boost_psi > session_peak_boost_psi)) {
        session_peak_boost_psi = g_gauge_data.boost_psi;
        boost_peak_valid = true;
    }
    if (boost_peak_view) {
        boost_display_valid = boost_peak_valid;
        if (boost_peak_valid) {
            boost_display_psi = session_peak_boost_psi;
        }
    }
    boost_psi = boost_display_valid ? (int)lroundf(boost_display_psi) : 0;
    // The needle must stay inside the boost meter's configured -15 to 30 PSI range.
    if (boost_psi < -15) boost_psi = -15;
    if (boost_psi > 30) boost_psi = 30;
    if (boost_psi != last_boost_psi) {
        lv_meter_set_indicator_value(ui_boost_meter, ui_boost_needle, boost_psi);
        last_boost_psi = boost_psi;
    }
    if (boost_display_valid) {
        snprintf(value, sizeof(value), "%.1f", boost_display_psi);
    } else {
        snprintf(value, sizeof(value), "--.-");
    }
    update_value_label(ui_label_boost_value, value);

    // A missing engine-speed response renders as zero RPM, as before.
    uint16_t displayed_rpm = g_gauge_data.can_engine_rpm_valid
                                 ? g_gauge_data.can_engine_rpm
                                 : 0;
    uint8_t displayed_gear = g_gauge_data.can_gear;
    bool displayed_gear_valid = g_gauge_data.can_gear_valid;

    int32_t engine_rpm = displayed_rpm;
    // Keep the arc within the UI's configured 0-7000 RPM scale.
    if (engine_rpm > UI_TACH_MAX_RPM) engine_rpm = UI_TACH_MAX_RPM;
    if (engine_rpm != last_engine_rpm) {
        lv_meter_set_indicator_end_value(ui_tach_meter, ui_tach_progress, engine_rpm);
        last_engine_rpm = engine_rpm;
    }

    bool lambda_mode = ui_is_lambda_mode();
    // The UI can show lambda directly or convert it to gasoline AFR (14.7:1).
    if (g_gauge_data.lambda_valid) {
        if (lambda_mode) {
            snprintf(value, sizeof(value), "%.3f", g_gauge_data.lambda);
        } else {
            snprintf(value, sizeof(value), "%.1f", g_gauge_data.lambda * 14.7f);
        }
    } else {
        if (lambda_mode) {
            snprintf(value, sizeof(value), "--.---");
        } else {
            snprintf(value, sizeof(value), "--.-");
        }
    }
    update_value_label(ui_label_mixture_value, value);

    if (g_gauge_data.lambda_target_valid) {
        if (lambda_mode) {
            snprintf(value, sizeof(value), "%.3f", g_gauge_data.lambda_target);
        } else {
            snprintf(value, sizeof(value), "%.1f", g_gauge_data.lambda_target * 14.7f);
        }
    } else {
        if (lambda_mode) {
            snprintf(value, sizeof(value), "--.---");
        } else {
            snprintf(value, sizeof(value), "--.-");
        }
    }
    update_value_label(ui_label_target_value, value);

    // CAN temperature values are stored in Fahrenheit for the UART packet.
    float coolant_temp_c = (g_gauge_data.water_temp_f - 32.0f) * (5.0f / 9.0f);
    float oil_temp_c = (g_gauge_data.oil_temp_f - 32.0f) * (5.0f / 9.0f);
    if (g_gauge_data.temperatures_valid) {
        if (!temperature_peaks_valid) {
            // The first valid sample is the starting peak for this session.
            session_peak_coolant_c = coolant_temp_c;
            session_peak_oil_c = oil_temp_c;
            temperature_peaks_valid = true;
        } else {
            if (coolant_temp_c > session_peak_coolant_c) {
                session_peak_coolant_c = coolant_temp_c;
            }
            if (oil_temp_c > session_peak_oil_c) {
                session_peak_oil_c = oil_temp_c;
            }
        }

        float displayed_coolant_temp_c =
            temperature_peak_view ? session_peak_coolant_c : coolant_temp_c;
        snprintf(value, sizeof(value), "%.0f", displayed_coolant_temp_c);
        int32_t coolant_needle_value = (int32_t)lroundf(displayed_coolant_temp_c);
        if (coolant_needle_value < 70) coolant_needle_value = 70;
        if (coolant_needle_value > 120) coolant_needle_value = 120;
        if (coolant_needle_value != last_coolant_temp) {
            lv_meter_set_indicator_value(ui_coolant_temp_meter, ui_coolant_temp_needle,
                                         coolant_needle_value);
            last_coolant_temp = coolant_needle_value;
        }
    } else {
        snprintf(value, sizeof(value), "--");
    }
    update_value_label(ui_label_coolant_temp_value, value);

    if (g_gauge_data.temperatures_valid) {
        float displayed_oil_temp_c =
            temperature_peak_view ? session_peak_oil_c : oil_temp_c;
        snprintf(value, sizeof(value), "%.0f", displayed_oil_temp_c);
        int32_t oil_needle_value = (int32_t)lroundf(displayed_oil_temp_c);
        if (oil_needle_value < 60) oil_needle_value = 60;
        if (oil_needle_value > 140) oil_needle_value = 140;
        if (oil_needle_value != last_oil_temp) {
            lv_meter_set_indicator_value(ui_oil_temp_meter, ui_oil_temp_needle,
                                         oil_needle_value);
            last_oil_temp = oil_needle_value;
        }
    } else {
        snprintf(value, sizeof(value), "--");
    }
    update_value_label(ui_label_oil_temp_value, value);

    if (displayed_gear_valid) {
        if (displayed_gear == 0) {
            snprintf(value, sizeof(value), "N");
            lv_obj_set_style_text_color(ui_label_gear_value,
                                        lv_color_hex(0x00C853), LV_PART_MAIN);
        } else {
            snprintf(value, sizeof(value), "%u", (unsigned)displayed_gear);
            lv_obj_set_style_text_color(ui_label_gear_value,
                                        lv_color_hex(0xF2F2EF), LV_PART_MAIN);
        }
    } else {
        snprintf(value, sizeof(value), "--");
        lv_obj_set_style_text_color(ui_label_gear_value,
                                    lv_color_hex(0xB6B8BA), LV_PART_MAIN);
    }
    update_value_label(ui_label_gear_value, value);

    // Use LVGL's tick counter for blink timing instead of delaying this timer.
    // Temperature/mixture alerts blink more slowly than the redline background.
    bool flash_on = (lv_tick_get() / 500U) % 2U == 0;
    bool tach_flash_on = (lv_tick_get() / TACH_FLASH_HALF_PERIOD_MS) % 2U == 0;
    static bool tach_background_is_red;
    bool flash_tach_background = displayed_rpm >= rpm_rev_limit && tach_flash_on;
    if (flash_tach_background != tach_background_is_red) {
        if (flash_tach_background) {
            lv_obj_clear_flag(ui_tach_background, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(ui_tach_background, LV_OBJ_FLAG_HIDDEN);
        }
        tach_background_is_red = flash_tach_background;
    }

    update_alert_color(ui_label_oil_temp_value,
                       g_gauge_data.temperatures_valid && oil_temp_c > 130.0f && flash_on,
                       &oil_temp_is_red);
    // AFR 13:1 is lambda 13/14.7; show the mixture warning only under boost.
    bool lean_under_boost = g_gauge_data.lambda_valid && g_gauge_data.boost_psi > 7.0f &&
                            g_gauge_data.lambda > (13.0f / 14.7f);
    update_alert_color(ui_label_mixture_value, lean_under_boost && flash_on, &lambda_is_red);

    acceleration_timer_update(g_gauge_data.speed_valid, g_gauge_data.speed_kph);
    diagnostics_page_update();
}

void cluster_app_start(void)
{
    // Load persistent settings before building the UI, then attach its controls.
    odometer_init();
    load_rpm_limit();
    ui_init();
    ui_set_rev_limit(rpm_rev_limit);
    ui_set_peak_mode(false, false);
    lv_obj_add_flag(ui_rpm_page, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(ui_rpm_page, rpm_limit_long_press_event,
                        LV_EVENT_LONG_PRESSED, NULL);
    lv_obj_add_event_cb(ui_rev_limit_panel, rpm_limit_long_press_event,
                        LV_EVENT_LONG_PRESSED, NULL);
    lv_obj_add_event_cb(ui_rev_limit_minus_button, adjust_rpm_limit_event,
                        LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(ui_rev_limit_plus_button, adjust_rpm_limit_event,
                        LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(ui_boost_page, boost_peak_long_press_event,
                        LV_EVENT_LONG_PRESSED, NULL);
    lv_obj_add_event_cb(ui_temperature_page, temperature_peak_long_press_event,
                        LV_EVENT_LONG_PRESSED, NULL);
    diagnostics_page_bind_events();
    lv_timer_create(gauge_timer, GAUGE_UI_UPDATE_PERIOD_MS, NULL);

    // Start CAN/UART work only after the UI and odometer are ready.
    cluster_telemetry_start();
}
