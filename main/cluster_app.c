#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lvgl.h"
#include "ui.h"
#include "cluster_app.h"
#include "driver/uart.h"
#include "nvs.h"
#include "odometer/odometer.h"
#include "canbus.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define UART_TX_PIN 17
#define UART1_TX_PIN 18
#define UART_PORT UART_NUM_1
#define UART1_PORT UART_NUM_2
#define GAUGE_PKT_SOF 0xA5
#define GAUGE_PKT_LEN 26
#define UART_TX_BUF_SIZE 256
#define UART_BAUD_RATE 2000000
#define GAUGE_UI_UPDATE_PERIOD_MS 20U
#define TACH_FLASH_HALF_PERIOD_MS 100U
#define RPM_LIMIT_MIN 4000U
#define RPM_LIMIT_MAX UI_TACH_MAX_RPM
#define RPM_LIMIT_STEP 100U
#define RPM_LIMIT_NAMESPACE "gauge"
#define RPM_LIMIT_KEY "rev_limit"

static const char *TAG = "cluster_app";
typedef struct {
    float oil_temp_f;
    float water_temp_f;
    float fuel_pressure_psi;
    float fuel_level_pct;
    float lambda;
    float lambda_target;
    bool temperatures_valid;
    bool boost_valid;
    bool lambda_valid;
    bool lambda_target_valid;
    uint16_t engine_rpm;
    uint8_t gear;
    bool engine_rpm_valid;
    bool gear_valid;
    float boost_psi;
} gauge_data_t;

typedef struct __attribute__((packed)) {
    uint16_t oil_temp;
    uint16_t water_temp;
    uint16_t oil_pressure;
    uint16_t fuel_pressure;
    uint16_t fuel_level;
    uint16_t afr;
    int16_t boost;
    uint32_t lap_time_ms;
    int32_t lap_delta_ms;
} gauge_payload_t;

static gauge_data_t g_gauge_data;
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
    if (strcmp(lv_label_get_text(label), value) != 0) {
        lv_label_set_text(label, value);
    }
}

static void update_alert_color(lv_obj_t *label, bool flash_red, bool *is_red)
{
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

    static bool oil_temp_is_red;
    static bool lambda_is_red;
    static int32_t last_boost_psi = INT32_MIN;
    static int32_t last_engine_rpm = INT32_MIN;
    static int32_t last_coolant_temp = INT32_MIN;
    static int32_t last_oil_temp = INT32_MIN;
    char value[16];

    int boost_psi;
    float boost_display_psi = g_gauge_data.boost_psi;
    bool boost_display_valid = g_gauge_data.boost_valid;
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

    uint16_t displayed_rpm = g_gauge_data.engine_rpm_valid ? g_gauge_data.engine_rpm : 0;
    uint8_t displayed_gear = g_gauge_data.gear;
    bool displayed_gear_valid = g_gauge_data.gear_valid;

    int32_t engine_rpm = displayed_rpm;
    if (engine_rpm > UI_TACH_MAX_RPM) engine_rpm = UI_TACH_MAX_RPM;
    if (engine_rpm != last_engine_rpm) {
        lv_meter_set_indicator_end_value(ui_tach_meter, ui_tach_progress, engine_rpm);
        last_engine_rpm = engine_rpm;
    }

    bool lambda_mode = ui_is_lambda_mode();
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

    float coolant_temp_c = (g_gauge_data.water_temp_f - 32.0f) * (5.0f / 9.0f);
    float oil_temp_c = (g_gauge_data.oil_temp_f - 32.0f) * (5.0f / 9.0f);
    if (g_gauge_data.temperatures_valid) {
        if (!temperature_peaks_valid) {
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
        snprintf(value, sizeof(value), "%u", (unsigned)displayed_gear);
    } else {
        snprintf(value, sizeof(value), "--");
    }
    update_value_label(ui_label_gear_value, value);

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
    bool lean_under_boost = g_gauge_data.lambda_valid && g_gauge_data.boost_psi > 7.0f &&
                            g_gauge_data.lambda > (13.0f / 14.7f);
    update_alert_color(ui_label_mixture_value, lean_under_boost && flash_on, &lambda_is_red);
}

static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;

    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                  : (uint16_t)(crc << 1);
        }
    }

    return crc;
}

static void uart_init(uart_port_t uart_num, int tx_pin, int rx_pin, int buffer_size, int baud)
{
    uart_config_t config = {
        .baud_rate = baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    ESP_ERROR_CHECK(uart_driver_install(uart_num, buffer_size, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(uart_num, &config));
    ESP_ERROR_CHECK(uart_set_pin(uart_num, tx_pin, rx_pin,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

static void save_miles_task(void *arg)
{
    (void)arg;
    while (true) {
        odometer_periodic_save();
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

static void can_mapping_task(void *arg)
{
    (void)arg;
    int64_t last_tx_ms = 0;
    int64_t last_odo_ms = esp_timer_get_time() / 1000;
    float fractional_meters = 0.0f;

    while (true) {
        int64_t now_ms = esp_timer_get_time() / 1000;

        if (now_ms - last_odo_ms >= 1000) {
            int64_t elapsed_ms = now_ms - last_odo_ms;
            last_odo_ms = now_ms;

            fractional_meters += can_data.speed_kph * ((float)elapsed_ms / 3600.0f);
            uint32_t whole_meters = (uint32_t)fractional_meters;
            if (whole_meters > 0) {
                odometer_add_meters(whole_meters);
                fractional_meters -= whole_meters;
            }
        }

        g_gauge_data.water_temp_f = can_data.coolant_temp_f;
        g_gauge_data.oil_temp_f = can_data.oil_temp_f;
        g_gauge_data.boost_psi = can_data.boost_psi;
        g_gauge_data.boost_valid = can_data.boost_valid;
        g_gauge_data.lambda = can_data.lambda;
        g_gauge_data.lambda_target = can_data.lambda_target;
        g_gauge_data.temperatures_valid = can_data.temperatures_valid;
        g_gauge_data.lambda_valid = can_data.lambda_valid;
        g_gauge_data.lambda_target_valid = can_data.lambda_target_valid;
        g_gauge_data.engine_rpm = can_data.engine_rpm;
        g_gauge_data.gear = can_data.gear;
        g_gauge_data.engine_rpm_valid = can_data.engine_rpm_valid;
        g_gauge_data.gear_valid = can_data.gear_valid;

        if (now_ms - last_tx_ms >= 20) {
            last_tx_ms = now_ms;

            static uint8_t sequence = 0;
            uint8_t packet[GAUGE_PKT_LEN] = {0};
            packet[0] = GAUGE_PKT_SOF;
            packet[1] = sequence++;

            gauge_payload_t *payload = (gauge_payload_t *)&packet[2];
            payload->oil_temp = (uint16_t)(g_gauge_data.oil_temp_f * 10.0f);
            payload->water_temp = (uint16_t)(g_gauge_data.water_temp_f * 10.0f);
            payload->oil_pressure = 0;
            payload->fuel_pressure = (uint16_t)(g_gauge_data.fuel_pressure_psi * 10.0f);
            payload->fuel_level = (uint16_t)(g_gauge_data.fuel_level_pct * 10.0f);
            payload->afr = g_gauge_data.lambda_valid
                               ? (uint16_t)(g_gauge_data.lambda * 14.7f * 10.0f)
                               : 0;
            payload->boost = (int16_t)(g_gauge_data.boost_psi * 10.0f);
            payload->lap_time_ms = 0;
            payload->lap_delta_ms = 0;

            uint16_t crc = crc16_ccitt(&packet[1], GAUGE_PKT_LEN - 3);
            memcpy(&packet[GAUGE_PKT_LEN - 2], &crc, sizeof(crc));

            uart_write_bytes(UART_PORT, packet, GAUGE_PKT_LEN);
            uart_write_bytes(UART1_PORT, packet, GAUGE_PKT_LEN);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void cluster_app_start(void)
{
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
    lv_timer_create(gauge_timer, GAUGE_UI_UPDATE_PERIOD_MS, NULL);

    uart_init(UART_PORT, UART_TX_PIN, UART_PIN_NO_CHANGE, UART_TX_BUF_SIZE, UART_BAUD_RATE);
    uart_init(UART1_PORT, UART1_TX_PIN, UART_PIN_NO_CHANGE, UART_TX_BUF_SIZE, UART_BAUD_RATE);

    canbus_init();
    xTaskCreatePinnedToCore(canbus_task, "can_rx", 4096, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(can_mapping_task, "can_mapping_task", 4096, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(save_miles_task, "save_miles_task", 2048, NULL, 4, NULL, 0);
}
