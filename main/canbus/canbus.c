#include "canbus.h"

#include "driver/twai.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include <stddef.h>

static const char *TAG = "CANBUS";
static int64_t temperatures_last_update_us;

static const int can_rates[] = {
    1000000,
    500000,
    250000,
    125000
};

#define NUM_RATES (sizeof(can_rates)/sizeof(can_rates[0]))


// =======================================================
// GPIO CONFIG
// =======================================================

#define CAN_TX GPIO_NUM_43
#define CAN_RX GPIO_NUM_44
#define ENGINE_ECU_REQUEST_ID 0x7E0
#define ENGINE_ECU_RESPONSE_ID 0x7E8
#define MODE22_ENGINE_SPEED_DID 0xF40C
#define MODE22_GEAR_DID 0x210F
#define MODE22_LAMBDA_DID 0x10C0
#define MODE22_LAMBDA_TARGET_DID 0xF444
#define MODE22_QUERY_INTERVAL_US 100000
#define MODE22_RESPONSE_TIMEOUT_US 300000
#define MODE22_DATA_TIMEOUT_US 1000000
#define CAN_SIGNAL_DATA_TIMEOUT_US 1000000
#define BAR_TO_PSI 14.5037738f
#define ATMOSPHERIC_PRESSURE_BAR 1.0f

// =======================================================
// GLOBAL DATA
// =======================================================

volatile can_dash_data_t can_data = {0};

// =======================================================
// VW MLB FRAME DECODER
// =======================================================

static uint32_t extract_little_endian(const uint8_t *data, uint8_t start_bit, uint8_t bit_length)
{
    uint32_t value = 0;

    for (uint8_t bit = 0; bit < bit_length; bit++) {
        uint8_t source_bit = start_bit + bit;
        value |= (uint32_t)((data[source_bit / 8] >> (source_bit % 8)) & 1U) << bit;
    }

    return value;
}

void process_can_frame(uint32_t id, const uint8_t *data, uint8_t data_length)
{
    if (data == NULL || data_length < 8) {
        return;
    }

    switch (id) {
        case 0x100: // ESP_01: ESP_v_Signal, 0.01 km/h per bit
            can_data.speed_kph = extract_little_endian(data, 32, 16) * 0.01f;
            break;

        case 0x107: // Motor_04: charge pressure in bar
            can_data.boost_psi = (
                extract_little_endian(data, 39, 9) * 0.01f - ATMOSPHERIC_PRESSURE_BAR
            ) * BAR_TO_PSI;
            can_data.boost_valid = true;
            break;

        case 0x640: { // Motor_07: oil and coolant temperatures in Celsius
            int32_t oil_temp_c = (int32_t)extract_little_endian(data, 16, 8) - 60;
            uint32_t coolant_temp_raw = extract_little_endian(data, 24, 8);
            can_data.oil_temp_f = oil_temp_c * 1.8f + 32.0f;
            can_data.coolant_temp_f = (coolant_temp_raw * 0.75f - 48.0f) * 1.8f + 32.0f;
            temperatures_last_update_us = esp_timer_get_time();
            can_data.temperatures_valid = true;
            break;
        }
    }
}

static bool process_mode22_response(const twai_message_t *message, uint16_t expected_did)
{
    if (message->identifier != ENGINE_ECU_RESPONSE_ID || message->extd || message->rtr ||
        message->data_length_code < 7 || (message->data[0] & 0xF0U) != 0 ||
        (message->data[0] & 0x0FU) < 5 || message->data[1] != 0x62 ||
        (((uint16_t)message->data[2] << 8) | message->data[3]) != expected_did) {
        return false;
    }

    uint16_t raw = ((uint16_t)message->data[4] << 8) | message->data[5];
    switch (expected_did) {
        case MODE22_ENGINE_SPEED_DID: {
            uint32_t rpm = raw / 4U;
            if (rpm > 10000U) {
                ESP_LOGW(TAG, "Ignoring out-of-range engine speed: %lu rpm",
                         (unsigned long)rpm);
                return false;
            }
            can_data.engine_rpm = (uint16_t)rpm;
            can_data.engine_rpm_valid = true;
            break;
        }

        case MODE22_GEAR_DID:
            if (raw > 6U) {
                ESP_LOGW(TAG, "Ignoring out-of-range gear value: %u", (unsigned)raw);
                return false;
            }
            can_data.gear = (uint8_t)raw;
            can_data.gear_valid = true;
            break;

        case MODE22_LAMBDA_DID: {
            float lambda = (float)raw / 1024.0f;
            if (lambda <= 0.0f || lambda > 2.0f) {
                ESP_LOGW(TAG, "Ignoring out-of-range Mode 22 value for DID 0x%04X: %.3f",
                         expected_did, lambda);
                return false;
            }
            can_data.lambda = lambda;
            can_data.lambda_valid = true;
            break;
        }

        case MODE22_LAMBDA_TARGET_DID: {
            float lambda_target = (float)raw / 32768.0f;
            if (lambda_target <= 0.0f || lambda_target > 2.0f) {
                ESP_LOGW(TAG, "Ignoring out-of-range Mode 22 value for DID 0x%04X: %.3f",
                         expected_did, lambda_target);
                return false;
            }
            can_data.lambda_target = lambda_target;
            can_data.lambda_target_valid = true;
            break;
        }

        default:
            return false;
    }

    return true;
}


static twai_timing_config_t get_timing(int bitrate){
    twai_timing_config_t t;

    switch (bitrate){
        case 1000000:
            t = (twai_timing_config_t)TWAI_TIMING_CONFIG_1MBITS();
            break;

        case 500000:
            t = (twai_timing_config_t)TWAI_TIMING_CONFIG_500KBITS();
            break;

        case 250000:
            t = (twai_timing_config_t)TWAI_TIMING_CONFIG_250KBITS();
            break;

        case 125000:
            t = (twai_timing_config_t)TWAI_TIMING_CONFIG_125KBITS();
            break;

        default:
            t = (twai_timing_config_t)TWAI_TIMING_CONFIG_500KBITS();
            break;
    }

    return t;
}


int detect_can_bitrate()
{
    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);

    twai_filter_config_t f_config =
        TWAI_FILTER_CONFIG_ACCEPT_ALL();

    twai_message_t msg;

    for (int i = 0; i < NUM_RATES; i++){
        int rate = can_rates[i];

        twai_timing_config_t t_config = get_timing(rate);

        ESP_LOGI(TAG, "Trying CAN bitrate %d", rate);

        ESP_ERROR_CHECK(twai_driver_install(&g_config, &t_config, &f_config));
        ESP_ERROR_CHECK(twai_start());

        int frames = 0;
        int timeout = 20;

        while (timeout--){
            if (twai_receive(&msg, pdMS_TO_TICKS(10)) == ESP_OK){
                if (msg.extd || msg.rtr)
                    continue;

                frames++;

                if (frames >= 3){
                    ESP_LOGI(TAG, "Detected CAN bitrate %d", rate);

                    twai_stop();
                    twai_driver_uninstall();

                    return rate;
                }
            }
        }

        twai_stop();
        twai_driver_uninstall();
    }

    ESP_LOGW(TAG, "CAN bitrate detection failed, defaulting to 500k");

    return 500000;
}


// =======================================================
// CAN INIT
// =======================================================

void canbus_init(void)
{
    int bitrate = detect_can_bitrate();

    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);

    twai_timing_config_t t_config = get_timing(bitrate);

    twai_filter_config_t f_config =
        TWAI_FILTER_CONFIG_ACCEPT_ALL();

    ESP_ERROR_CHECK(twai_driver_install(&g_config, &t_config, &f_config));
    ESP_ERROR_CHECK(twai_start());

    ESP_LOGI(TAG, "CAN initialized at %d", bitrate);
}


// =======================================================
// CAN RECEIVE TASK
// =======================================================

void canbus_task(void *arg){
    (void)arg;
    twai_message_t message;
    const uint16_t dids[] = {
        MODE22_ENGINE_SPEED_DID,
        MODE22_GEAR_DID,
        MODE22_LAMBDA_DID,
        MODE22_LAMBDA_TARGET_DID
    };
    size_t next_did = 0;
    size_t pending_did_index = 0;
    uint16_t pending_did = 0;
    bool waiting_for_response = false;
    bool timeout_logged[4] = {false, false, false, false};
    bool negative_response_logged[4] = {false, false, false, false};
    int64_t next_query_us = 0;
    int64_t response_deadline_us = 0;
    int64_t engine_rpm_last_update_us = 0;
    int64_t gear_last_update_us = 0;
    int64_t lambda_last_update_us = 0;
    int64_t lambda_target_last_update_us = 0;

    while (1){
        int64_t now_us = esp_timer_get_time();
        if (twai_receive(&message, pdMS_TO_TICKS(10)) == ESP_OK) {
            if (message.identifier == ENGINE_ECU_RESPONSE_ID &&
                process_mode22_response(&message, pending_did)) {
                switch (pending_did) {
                    case MODE22_ENGINE_SPEED_DID:
                        engine_rpm_last_update_us = now_us;
                        break;
                    case MODE22_GEAR_DID:
                        gear_last_update_us = now_us;
                        break;
                    case MODE22_LAMBDA_DID:
                        lambda_last_update_us = now_us;
                        break;
                    case MODE22_LAMBDA_TARGET_DID:
                        lambda_target_last_update_us = now_us;
                        break;
                }
                timeout_logged[pending_did_index] = false;
                negative_response_logged[pending_did_index] = false;
                waiting_for_response = false;
                next_query_us = now_us + MODE22_QUERY_INTERVAL_US;
            } else if (waiting_for_response &&
                       message.identifier == ENGINE_ECU_RESPONSE_ID &&
                       !message.extd && !message.rtr &&
                       message.data_length_code >= 4 &&
                       (message.data[0] & 0x0FU) >= 3 &&
                       message.data[1] == 0x7F && message.data[2] == 0x22) {
                if (!negative_response_logged[pending_did_index]) {
                    ESP_LOGW(TAG, "ECU rejected Mode 22 DID 0x%04X (NRC 0x%02X)",
                             pending_did, message.data[3]);
                    negative_response_logged[pending_did_index] = true;
                }
                waiting_for_response = false;
                next_query_us = now_us + MODE22_RESPONSE_TIMEOUT_US;
            } else if (!message.extd && !message.rtr) {
                process_can_frame(message.identifier, message.data, message.data_length_code);
            }
        }

        now_us = esp_timer_get_time();
        if (temperatures_last_update_us == 0 ||
            now_us - temperatures_last_update_us > CAN_SIGNAL_DATA_TIMEOUT_US) {
            can_data.temperatures_valid = false;
        }
        if (engine_rpm_last_update_us == 0 ||
            now_us - engine_rpm_last_update_us > MODE22_DATA_TIMEOUT_US) {
            can_data.engine_rpm_valid = false;
        }
        if (gear_last_update_us == 0 ||
            now_us - gear_last_update_us > MODE22_DATA_TIMEOUT_US) {
            can_data.gear_valid = false;
        }

        if (waiting_for_response && now_us >= response_deadline_us) {
            if (!timeout_logged[pending_did_index]) {
                ESP_LOGW(TAG, "No Mode 22 response for DID 0x%04X", pending_did);
                timeout_logged[pending_did_index] = true;
            }
            waiting_for_response = false;
            next_query_us = now_us;
        }

        if (!waiting_for_response && now_us >= next_query_us) {
            pending_did_index = next_did;
            pending_did = dids[pending_did_index];
            next_did = (pending_did_index + 1) % (sizeof(dids) / sizeof(dids[0]));

            twai_message_t request = {0};
            request.identifier = ENGINE_ECU_REQUEST_ID;
            request.data_length_code = 8;
            request.data[0] = 0x03;
            request.data[1] = 0x22;
            request.data[2] = (uint8_t)(pending_did >> 8);
            request.data[3] = (uint8_t)pending_did;

            if (twai_transmit(&request, 0) == ESP_OK) {
                waiting_for_response = true;
                response_deadline_us = now_us + MODE22_RESPONSE_TIMEOUT_US;
                next_query_us = now_us + MODE22_QUERY_INTERVAL_US;
            } else {
                ESP_LOGW(TAG, "Failed to queue Mode 22 request for DID 0x%04X", pending_did);
                next_query_us = now_us + MODE22_QUERY_INTERVAL_US;
            }
        }

        if (lambda_last_update_us == 0 || now_us - lambda_last_update_us > MODE22_DATA_TIMEOUT_US) {
            can_data.lambda_valid = false;
        }
        if (lambda_target_last_update_us == 0 ||
            now_us - lambda_target_last_update_us > MODE22_DATA_TIMEOUT_US) {
            can_data.lambda_target_valid = false;
        }
    }
}