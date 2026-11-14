#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lvgl.h"
#include "ui.h"
#include "cluster_app.h"
#include "esp_adc/adc_oneshot.h"
#include "driver/uart.h"
#include "odometer/odometer.h"
#include "canbus.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define AFR_ADC_CHANNEL ADC_CHANNEL_7
#define ADC_MAX 4095.0f
#define ADC_VREF 3.7f
#define AFR_DIVIDER_GAIN ((68.0f + 33.0f) / 33.0f)
#define AFR_OFFSET 0.7f
#define AFR_FILTER_ALPHA 0.3f
#define AFR_SAMPLE_COUNT 8
#define AFR_UPDATE_PERIOD_MS 20

#define UART_TX_PIN 17
#define UART1_TX_PIN 18
#define UART_PORT UART_NUM_1
#define UART1_PORT UART_NUM_2
#define GAUGE_PKT_SOF 0xA5
#define GAUGE_PKT_LEN 26
#define UART_TX_BUF_SIZE 256
#define UART_BAUD_RATE 2000000

typedef struct {
    float oil_temp_f;
    float water_temp_f;
    float oil_pressure_psi;
    float fuel_pressure_psi;
    float fuel_level_pct;
    float afr;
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

static const char *TAG = "CLUSTER_APP";
static gauge_data_t g_gauge_data;
static adc_oneshot_unit_handle_t afr_adc_handle;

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

    static bool oil_pressure_is_red;
    static bool oil_temp_is_red;
    static bool afr_is_red;
    char value[16];

    int boost_psi = (int)lroundf(g_gauge_data.boost_psi);
    if (boost_psi < -15) boost_psi = -15;
    if (boost_psi > 30) boost_psi = 30;
    lv_meter_set_indicator_value(ui_boost_meter, ui_boost_needle, boost_psi);

    snprintf(value, sizeof(value), "%.1f", g_gauge_data.afr);
    update_value_label(ui_label_afr_value, value);

    snprintf(value, sizeof(value), "%.1f", g_gauge_data.oil_pressure_psi);
    update_value_label(ui_label_oil_pressure_value, value);

    float oil_temp_c = (g_gauge_data.oil_temp_f - 32.0f) * (5.0f / 9.0f);
    snprintf(value, sizeof(value), "%.0f", oil_temp_c);
    update_value_label(ui_label_oil_temp_value, value);

    bool flash_on = (lv_tick_get() / 500U) % 2U == 0;
    update_alert_color(ui_label_oil_pressure_value,
                       g_gauge_data.oil_pressure_psi < 10.0f && flash_on,
                       &oil_pressure_is_red);
    update_alert_color(ui_label_oil_temp_value,
                       (oil_temp_c > 110.0f || oil_temp_c < 30.0f) && flash_on,
                       &oil_temp_is_red);
    update_alert_color(ui_label_afr_value,
                       g_gauge_data.boost_psi > 7.0f && g_gauge_data.afr > 13.0f && flash_on,
                       &afr_is_red);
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

static void afr_adc_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };
    adc_oneshot_chan_cfg_t channel_config = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12
    };

    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_config, &afr_adc_handle));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(afr_adc_handle, AFR_ADC_CHANNEL, &channel_config));
}

static void afr_adc_task(void *arg)
{
    (void)arg;
    float filtered_afr = 14.7f;

    while (true) {
        uint32_t raw_sum = 0;
        bool sample_valid = true;

        for (uint8_t sample = 0; sample < AFR_SAMPLE_COUNT; sample++) {
            int raw;
            esp_err_t err = adc_oneshot_read(afr_adc_handle, AFR_ADC_CHANNEL, &raw);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "AFR ADC read failed: %s", esp_err_to_name(err));
                sample_valid = false;
                break;
            }
            raw_sum += (uint32_t)raw;
        }

        if (sample_valid) {
            float raw_average = (float)raw_sum / AFR_SAMPLE_COUNT;
            float adc_voltage = (raw_average / ADC_MAX) * ADC_VREF;
            float wideband_voltage = adc_voltage * AFR_DIVIDER_GAIN;
            float afr = (2.3750f * wideband_voltage) + 7.3125f + AFR_OFFSET;

            if (afr < 7.0f) afr = 7.0f;
            if (afr > 22.0f) afr = 22.0f;

            filtered_afr += AFR_FILTER_ALPHA * (afr - filtered_afr);
            can_data.air_fuel_ratio = filtered_afr;
        }

        vTaskDelay(pdMS_TO_TICKS(AFR_UPDATE_PERIOD_MS));
    }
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
        g_gauge_data.oil_pressure_psi = can_data.oil_pressure_psi;
        g_gauge_data.boost_psi = can_data.boost_psi;
        g_gauge_data.afr = can_data.air_fuel_ratio;

        if (now_ms - last_tx_ms >= 20) {
            last_tx_ms = now_ms;

            static uint8_t sequence = 0;
            uint8_t packet[GAUGE_PKT_LEN] = {0};
            packet[0] = GAUGE_PKT_SOF;
            packet[1] = sequence++;

            gauge_payload_t *payload = (gauge_payload_t *)&packet[2];
            payload->oil_temp = (uint16_t)(g_gauge_data.oil_temp_f * 10.0f);
            payload->water_temp = (uint16_t)(g_gauge_data.water_temp_f * 10.0f);
            payload->oil_pressure = (uint16_t)(g_gauge_data.oil_pressure_psi * 10.0f);
            payload->fuel_pressure = (uint16_t)(g_gauge_data.fuel_pressure_psi * 10.0f);
            payload->fuel_level = (uint16_t)(g_gauge_data.fuel_level_pct * 10.0f);
            payload->afr = (uint16_t)(g_gauge_data.afr * 10.0f);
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
    afr_adc_init();
    odometer_init();
    ui_init();
    lv_timer_create(gauge_timer, 10, NULL);

    uart_init(UART_PORT, UART_TX_PIN, UART_PIN_NO_CHANGE, UART_TX_BUF_SIZE, UART_BAUD_RATE);
    uart_init(UART1_PORT, UART1_TX_PIN, UART_PIN_NO_CHANGE, UART_TX_BUF_SIZE, UART_BAUD_RATE);

    canbus_init();
    xTaskCreatePinnedToCore(canbus_task, "can_rx", 4096, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(can_mapping_task, "can_mapping_task", 4096, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(afr_adc_task, "afr_adc_task", 3072, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(save_miles_task, "save_miles_task", 2048, NULL, 4, NULL, 0);
}
