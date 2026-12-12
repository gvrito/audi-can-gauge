#include "cluster_telemetry.h"

#include "canbus.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "odometer/odometer.h"

#include <stdint.h>
#include <string.h>

#define UART_TX_PIN 17
#define UART_SECONDARY_TX_PIN 18
#define UART_PRIMARY_PORT UART_NUM_1
#define UART_SECONDARY_PORT UART_NUM_2
#define GAUGE_PACKET_START 0xA5
#define GAUGE_PACKET_SIZE 26
#define UART_TX_BUFFER_SIZE 256
#define UART_BAUD_RATE 2000000

// These fields occupy packet bytes 2 through 23; the final two bytes hold CRC.
// The field order and scaling are part of the existing UART protocol.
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

cluster_gauge_data_t g_gauge_data;

static uint16_t calculate_crc16_ccitt(const uint8_t *data, uint16_t length)
{
    // CRC-16/CCITT-FALSE: initial value 0xFFFF and polynomial 0x1021.
    uint16_t crc = 0xFFFF;

    for (uint16_t index = 0; index < length; index++) {
        crc ^= (uint16_t)data[index] << 8;
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                  : (uint16_t)(crc << 1);
        }
    }

    return crc;
}

static void initialize_uart(uart_port_t port, int tx_pin)
{
    // The gauge output is transmit-only; no UART receive pin is required.
    const uart_config_t config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    ESP_ERROR_CHECK(uart_driver_install(port, UART_TX_BUFFER_SIZE, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(port, &config));
    ESP_ERROR_CHECK(uart_set_pin(port, tx_pin, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

static void odometer_save_task(void *arg)
{
    (void)arg;

    while (true) {
        // The odometer module writes to flash only after enough distance accrues.
        odometer_periodic_save();
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

static void copy_can_signals_to_gauge_data(void)
{
    // CAN owns raw vehicle data; this struct is the application-facing copy
    // read by the UI and used to build the UART packet.
    g_gauge_data.water_temp_f = can_data.coolant_temp_f;
    g_gauge_data.oil_temp_f = can_data.oil_temp_f;
    g_gauge_data.speed_kph = can_data.speed_kph;
    g_gauge_data.boost_psi = can_data.boost_psi;
    g_gauge_data.boost_valid = can_data.boost_valid;
    g_gauge_data.speed_valid = can_data.speed_valid;
    g_gauge_data.lambda = can_data.lambda;
    g_gauge_data.lambda_target = can_data.lambda_target;
    g_gauge_data.temperatures_valid = can_data.temperatures_valid;
    g_gauge_data.lambda_valid = can_data.lambda_valid;
    g_gauge_data.lambda_target_valid = can_data.lambda_target_valid;
    g_gauge_data.mode22_engine_rpm = can_data.mode22_engine_rpm;
    g_gauge_data.mode22_gear = can_data.mode22_gear;
    g_gauge_data.mode22_engine_rpm_valid = can_data.mode22_engine_rpm_valid;
    g_gauge_data.mode22_gear_valid = can_data.mode22_gear_valid;
    g_gauge_data.can_engine_rpm = can_data.can_engine_rpm;
    g_gauge_data.can_gear = can_data.can_gear;
    g_gauge_data.can_engine_rpm_valid = can_data.can_engine_rpm_valid;
    g_gauge_data.can_gear_valid = can_data.can_gear_valid;
}

static void add_distance_from_speed(int64_t elapsed_ms, float *fractional_meters)
{
    if (!can_data.speed_valid) {
        return;
    }

    // km/h multiplied by elapsed milliseconds produces distance in meters
    // when divided by 3,600.
    *fractional_meters += can_data.speed_kph * ((float)elapsed_ms / 3600.0f);

    uint32_t whole_meters = (uint32_t)*fractional_meters;
    if (whole_meters > 0) {
        odometer_add_meters(whole_meters);
        *fractional_meters -= whole_meters;
    }
}

static void send_gauge_packet(uint8_t sequence)
{
    uint8_t packet[GAUGE_PACKET_SIZE] = {0};
    packet[0] = GAUGE_PACKET_START;
    packet[1] = sequence;

    // The packed struct maps directly onto bytes 2-23 of the wire packet.
    gauge_payload_t *payload = (gauge_payload_t *)&packet[2];
    // Temperature, pressure, fuel, AFR, and boost values use tenths of a unit.
    payload->oil_temp = (uint16_t)(g_gauge_data.oil_temp_f * 10.0f);
    payload->water_temp = (uint16_t)(g_gauge_data.water_temp_f * 10.0f);
    // These sources are not implemented, so keep their packet fields at zero.
    payload->oil_pressure = 0;
    payload->fuel_pressure = (uint16_t)(g_gauge_data.fuel_pressure_psi * 10.0f);
    payload->fuel_level = (uint16_t)(g_gauge_data.fuel_level_pct * 10.0f);
    payload->afr = g_gauge_data.lambda_valid
                       ? (uint16_t)(g_gauge_data.lambda * 14.7f * 10.0f)
                       : 0;
    payload->boost = (int16_t)(g_gauge_data.boost_psi * 10.0f);
    payload->lap_time_ms = 0;
    payload->lap_delta_ms = 0;

    // Protect the sequence and payload, but not the start byte or CRC itself.
    uint16_t crc = calculate_crc16_ccitt(&packet[1], GAUGE_PACKET_SIZE - 3);
    memcpy(&packet[GAUGE_PACKET_SIZE - 2], &crc, sizeof(crc));

    uart_write_bytes(UART_PRIMARY_PORT, packet, GAUGE_PACKET_SIZE);
    uart_write_bytes(UART_SECONDARY_PORT, packet, GAUGE_PACKET_SIZE);
}

static void gauge_data_task(void *arg)
{
    (void)arg;
    int64_t last_packet_ms = 0;
    int64_t last_odometer_update_ms = esp_timer_get_time() / 1000;
    float fractional_meters = 0.0f;
    uint8_t sequence = 0;

    while (true) {
        int64_t now_ms = esp_timer_get_time() / 1000;

        // Integrate speed once per second while preserving fractions of a meter.
        if (now_ms - last_odometer_update_ms >= 1000) {
            int64_t elapsed_ms = now_ms - last_odometer_update_ms;
            last_odometer_update_ms = now_ms;
            add_distance_from_speed(elapsed_ms, &fractional_meters);
        }

        copy_can_signals_to_gauge_data();

        // Wake about every 10 ms and send the unchanged packet about 50 times/sec.
        if (now_ms - last_packet_ms >= 20) {
            last_packet_ms = now_ms;
            send_gauge_packet(sequence++);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void cluster_telemetry_start(void)
{
    initialize_uart(UART_PRIMARY_PORT, UART_TX_PIN);
    initialize_uart(UART_SECONDARY_PORT, UART_SECONDARY_TX_PIN);

    // Start the receiver first so the two application tasks can use its data.
    canbus_init();
    xTaskCreatePinnedToCore(canbus_task, "can_rx", 4096, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(gauge_data_task, "gauge_data", 4096, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(odometer_save_task, "odometer_save", 2048, NULL, 4, NULL, 0);
}
