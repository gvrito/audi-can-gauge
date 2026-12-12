#include "canbus.h"

#include "driver/twai.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include <stddef.h>
#include <string.h>

static const char *TAG = "CANBUS";
static int64_t temperatures_last_update_us;
static int64_t speed_last_update_us;
static int64_t mode22_engine_rpm_last_update_us;
static int64_t mode22_gear_last_update_us;
static int64_t can_engine_rpm_last_update_us;
static int64_t can_gear_last_update_us;
static portMUX_TYPE dtc_mux = portMUX_INITIALIZER_UNLOCKED;
static can_dtc_snapshot_t dtc_snapshot;
static bool dtc_scan_request_pending;

static const int can_bitrates[] = {
    1000000,
    500000,
    250000,
    125000
};

#define CAN_TX GPIO_NUM_43
#define CAN_RX GPIO_NUM_44
#define CAN_ID_SPEED 0x100
#define CAN_ID_GEAR 0x104
#define CAN_ID_ENGINE_SPEED 0x105
#define CAN_ID_BOOST 0x107
#define CAN_ID_TEMPERATURES 0x640

// Standard diagnostic request IDs and the normal 11-bit ECU response range.
#define ENGINE_ECU_REQUEST_ID 0x7E0
#define OBD_FUNCTIONAL_REQUEST_ID 0x7DF
#define ENGINE_ECU_RESPONSE_ID 0x7E8
#define ENGINE_ECU_RESPONSE_LAST_ID 0x7EF

#define MODE22_ENGINE_SPEED_DID 0xF40C
#define MODE22_GEAR_DID 0x210F
#define MODE22_LAMBDA_DID 0x10C0
#define MODE22_LAMBDA_TARGET_DID 0xF444

// All timeouts and query intervals below are measured in microseconds.
#define OBD_QUERY_INTERVAL_US 100000
// Allow for gateway latency and UDS NRC 0x78 response-pending extensions.
#define OBD_RESPONSE_TIMEOUT_US 1000000
#define OBD_RESPONSE_PENDING_TIMEOUT_US 5000000
#define OBD_MAX_RESPONSE_PENDING_COUNT 10
#define OBD_DATA_TIMEOUT_US 6000000
#define CAN_SIGNAL_DATA_TIMEOUT_US 1000000
#define CAN_DIAGNOSTICS_INTERVAL_US 5000000
#define CAN_PASSIVE_DIAGNOSTIC 0
#define CAN_DIAGNOSTIC_SAMPLE_COUNT 8
#define CAN_TX_ERROR_PAUSE_THRESHOLD 64
#define OBD_DTC_BUFFER_SIZE 512
#define OBD_DTC_CATEGORY_COUNT 3
// The fourth displayed category is the separate UDS fault-code request.
#define UDS_DTC_CATEGORY_INDEX OBD_DTC_CATEGORY_COUNT

// The boost CAN signal is absolute pressure; convert gauge pressure to PSI.
#define BAR_TO_PSI 14.5037738f
#define ATMOSPHERIC_PRESSURE_BAR 1.0f

// CAN values are marked invalid when their source stops updating.
// Live ECU data is polled between DTC scan requests.
static const uint8_t obd_dtc_modes[OBD_DTC_CATEGORY_COUNT] = {
    0x03, 0x07, 0x0A
};

volatile can_dash_data_t can_data = {0};

static uint32_t read_little_endian_signal(const uint8_t *data,
                                          uint8_t start_bit,
                                          uint8_t bit_length)
{
    uint32_t value = 0;

    // Read a contiguous signal from the CAN payload. Bit 0 is the least
    // significant bit of byte 0, matching the VW signal database convention.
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
        case CAN_ID_SPEED: // ESP_01: bits 32-47, 0.01 km/h per bit
            can_data.speed_kph = read_little_endian_signal(data, 32, 16) * 0.01f;
            speed_last_update_us = esp_timer_get_time();
            can_data.speed_valid = true;
            break;

        case CAN_ID_GEAR: {
            uint32_t gear = read_little_endian_signal(data, 49, 4);
            if (gear <= 6U) {
                can_data.can_gear = (uint8_t)gear;
                can_gear_last_update_us = esp_timer_get_time();
                can_data.can_gear_valid = true;
            } else {
                can_data.can_gear_valid = false;
            }
            break;
        }

        case CAN_ID_ENGINE_SPEED: {
            bool rpm_valid = read_little_endian_signal(data, 15, 1) == 0;
            uint32_t raw_rpm = read_little_endian_signal(data, 16, 16);
            float rpm = raw_rpm * 0.25f;
            if (rpm_valid && rpm <= 10000.0f) {
                can_data.can_engine_rpm = (uint16_t)(rpm + 0.5f);
                can_engine_rpm_last_update_us = esp_timer_get_time();
                can_data.can_engine_rpm_valid = true;
            } else {
                can_data.can_engine_rpm_valid = false;
            }
            break;
        }

        case CAN_ID_BOOST: // Motor_04: bits 39-47, hundredths of a bar
            // The CAN value is hundredths of a bar before PSI conversion.
            can_data.boost_psi = (
                read_little_endian_signal(data, 39, 9) * 0.01f -
                ATMOSPHERIC_PRESSURE_BAR
            ) * BAR_TO_PSI;
            can_data.boost_valid = true;
            break;

        case CAN_ID_TEMPERATURES: { // Motor_07: oil and coolant temperatures
            // Oil is byte 2 minus 60 C; coolant is byte 3 times 0.75 minus 48 C.
            uint32_t oil_temp_raw = read_little_endian_signal(data, 16, 8);
            uint32_t coolant_temp_raw =
                read_little_endian_signal(data, 24, 8);
            bool oil_temp_valid =
                read_little_endian_signal(data, 1, 1) == 0 && oil_temp_raw < 253;
            bool coolant_temp_valid =
                read_little_endian_signal(data, 2, 1) == 0 && coolant_temp_raw < 254;

            if (!oil_temp_valid || !coolant_temp_valid) {
                can_data.temperatures_valid = false;
                break;
            }

            int32_t oil_temp_c = (int32_t)oil_temp_raw - 60;
            can_data.oil_temp_f = oil_temp_c * 1.8f + 32.0f;
            can_data.coolant_temp_f = (coolant_temp_raw * 0.75f - 48.0f) * 1.8f + 32.0f;
            temperatures_last_update_us = esp_timer_get_time();
            can_data.temperatures_valid = true;
            break;
        }
    }
}

static bool is_engine_ecu_response_id(uint32_t identifier)
{
    return identifier >= ENGINE_ECU_RESPONSE_ID &&
           identifier <= ENGINE_ECU_RESPONSE_LAST_ID;
}

static bool process_mode22_response(const twai_message_t *message,
                                    uint16_t expected_did)
{
    if (!is_engine_ecu_response_id(message->identifier) || message->extd ||
        message->rtr || message->data_length_code < 7 ||
        (message->data[0] & 0xF0U) != 0 || (message->data[0] & 0x0FU) < 5 ||
        message->data[1] != 0x62 ||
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
            can_data.mode22_engine_rpm = (uint16_t)rpm;
            can_data.mode22_engine_rpm_valid = true;
            break;
        }

        case MODE22_GEAR_DID:
            if (raw > 6U) {
                ESP_LOGW(TAG, "Ignoring out-of-range gear value: %u", (unsigned)raw);
                return false;
            }
            can_data.mode22_gear = (uint8_t)raw;
            can_data.mode22_gear_valid = true;
            break;

        case MODE22_LAMBDA_DID: {
            float lambda = (float)raw / 1024.0f;
            if (lambda <= 0.0f || lambda > 2.0f) {
                ESP_LOGW(TAG, "Ignoring out-of-range Mode 22 value for DID 0x%04X: %.3f",
                         (unsigned)expected_did, lambda);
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
                         (unsigned)expected_did, lambda_target);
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

static bool is_obd_negative_response(const twai_message_t *message, uint8_t service)
{
    if (!is_engine_ecu_response_id(message->identifier) || message->extd ||
        message->rtr || message->data_length_code < 4 ||
        (message->data[0] & 0xF0U) != 0 ||
        (message->data[0] & 0x0FU) < 3 || message->data[1] != 0x7F ||
        message->data[2] != service) {
            return false;
    }

    return true;
}

bool canbus_request_dtc_scan(void)
{
#if CAN_PASSIVE_DIAGNOSTIC
    portENTER_CRITICAL(&dtc_mux);
    if (!dtc_snapshot.scanning) {
        memset(&dtc_snapshot, 0, sizeof(dtc_snapshot));
        dtc_snapshot.unavailable = true;
        dtc_snapshot.generation++;
    }
    portEXIT_CRITICAL(&dtc_mux);
    return false;
#else
    bool queued = false;
    portENTER_CRITICAL(&dtc_mux);
    // Ignore repeat requests while a scan is already running.
    if (!dtc_snapshot.scanning && !dtc_scan_request_pending) {
        memset(&dtc_snapshot, 0, sizeof(dtc_snapshot));
        dtc_snapshot.scanning = true;
        dtc_snapshot.categories[0].status = CAN_DTC_SCANNING;
        dtc_snapshot.generation++;
        dtc_scan_request_pending = true;
        queued = true;
    }
    portEXIT_CRITICAL(&dtc_mux);
    if (queued) {
        ESP_LOGI(TAG, "DTC scan request queued");
    } else {
        ESP_LOGI(TAG, "DTC scan request ignored; scan already running");
    }
    return queued;
#endif
}

void canbus_get_dtc_snapshot(can_dtc_snapshot_t *snapshot)
{
    if (snapshot == NULL) {
        ESP_LOGE(TAG, "Cannot copy DTC snapshot to a null pointer");
        return;
    }

    // The CAN task writes this structure while the UI task reads it.
    portENTER_CRITICAL(&dtc_mux);
    *snapshot = dtc_snapshot;
    portEXIT_CRITICAL(&dtc_mux);
}

typedef struct {
    // ISO-TP payload reassembly state for a multi-frame diagnostic response.
    bool multi_frame;
    uint16_t expected_length; // Total response size announced by the first frame.
    uint16_t received_length; // Bytes received, including any bytes beyond our buffer.
    uint16_t stored_length;   // Bytes that fit in payload[].
    uint8_t next_sequence;    // Sequence number expected in the next frame.
    uint8_t payload[OBD_DTC_BUFFER_SIZE];
} obd_dtc_rx_t;

// Result tells the CAN task whether to keep waiting, save the response, or skip it.
typedef enum {
    OBD_DTC_FRAME_IGNORED,
    OBD_DTC_FRAME_MORE,
    OBD_DTC_FRAME_COMPLETE,
    OBD_DTC_FRAME_PENDING,
    OBD_DTC_FRAME_UNSUPPORTED
} obd_dtc_frame_result_t;

static void set_dtc_category_status(size_t index, can_dtc_status_t status)
{
    portENTER_CRITICAL(&dtc_mux);
    dtc_snapshot.categories[index].status = status;
    // The UI refreshes its text whenever this counter changes.
    dtc_snapshot.generation++;
    portEXIT_CRITICAL(&dtc_mux);
}

static bool take_dtc_scan_request(void)
{
    bool requested = false;
    portENTER_CRITICAL(&dtc_mux);
    if (dtc_scan_request_pending) {
        dtc_scan_request_pending = false;
        requested = true;
    }
    portEXIT_CRITICAL(&dtc_mux);
    if (requested) {
        ESP_LOGI(TAG, "Starting DTC scan");
    }
    return requested;
}

static void record_dtc_response(size_t index, const uint8_t *payload,
                                size_t payload_length, uint16_t mode,
                                bool response_truncated)
{
    can_dtc_category_t category = {
        .status = CAN_DTC_INVALID_RESPONSE,
        .truncated = response_truncated,
        .code_width = 2
    };

    // OBD-II positive responses add 0x40 to the requested service number.
    if (payload_length == 0 || payload[0] != (uint8_t)(mode + 0x40U)) {
        if (payload_length >= 3 && payload[0] == 0x7F && payload[1] == mode) {
            // 0x7F means the ECU sent a negative response for this service.
            category.status = CAN_DTC_UNSUPPORTED;
        }
    } else {
        category.status = CAN_DTC_COMPLETE;
        // OBD-II fault codes are returned as two-byte values; 0x0000 is padding.
        for (size_t offset = 1; offset + 1 < payload_length; offset += 2) {
            uint32_t code = ((uint16_t)payload[offset] << 8) | payload[offset + 1];
            if (code == 0) {
                continue;
            }
            if (category.count == CAN_DTC_MAX_CODES) {
                category.truncated = true;
                break;
            }
            category.codes[category.count++] = code;
        }
    }

    portENTER_CRITICAL(&dtc_mux);
    dtc_snapshot.categories[index] = category;
    dtc_snapshot.generation++;
    portEXIT_CRITICAL(&dtc_mux);
}

static void record_uds_dtc_response(const uint8_t *payload, size_t payload_length,
                                    bool response_truncated)
{
    can_dtc_category_t category = {
        .status = CAN_DTC_INVALID_RESPONSE,
        .truncated = response_truncated,
        .code_width = 3
    };

    // 0x59 is the positive reply to UDS service 0x19, subfunction 0x02.
    if (payload_length >= 3 && payload[0] == 0x59 && payload[1] == 0x02) {
        // Each UDS record is a 3-byte code followed by its 1-byte status.
        size_t record_bytes = payload_length - 3;
        if (record_bytes % 4 == 0 || response_truncated) {
            category.status = CAN_DTC_COMPLETE;
            size_t end = payload_length - (record_bytes % 4);
            for (size_t offset = 3; offset + 3 < end; offset += 4) {
                uint32_t code = ((uint32_t)payload[offset] << 16) |
                                ((uint32_t)payload[offset + 1] << 8) |
                                payload[offset + 2];
                if (code == 0) {
                    continue;
                }
                if (category.count == CAN_DTC_MAX_CODES) {
                    category.truncated = true;
                    break;
                }
                category.codes[category.count] = code;
                category.status_bytes[category.count] = payload[offset + 3];
                category.count++;
            }
        }
    } else if (payload_length >= 3 && payload[0] == 0x7F &&
               payload[1] == 0x19) {
        // The ECU rejected the requested UDS fault-code service.
        category.status = CAN_DTC_UNSUPPORTED;
    }

    portENTER_CRITICAL(&dtc_mux);
    dtc_snapshot.categories[UDS_DTC_CATEGORY_INDEX] = category;
    dtc_snapshot.generation++;
    portEXIT_CRITICAL(&dtc_mux);
}

static void finish_dtc_scan(bool *scan_active, size_t *category_index)
{
    *category_index += 1;
    portENTER_CRITICAL(&dtc_mux);
    if (*category_index >= CAN_DTC_CATEGORY_COUNT) {
        // All three OBD-II services and the UDS request have finished.
        dtc_snapshot.scanning = false;
        *scan_active = false;
    } else {
        dtc_snapshot.categories[*category_index].status = CAN_DTC_SCANNING;
    }
    dtc_snapshot.generation++;
    portEXIT_CRITICAL(&dtc_mux);
}

static void stop_dtc_scan_without_tx(size_t first_category)
{
    portENTER_CRITICAL(&dtc_mux);
    for (size_t index = first_category; index < CAN_DTC_CATEGORY_COUNT; index++) {
        dtc_snapshot.categories[index].status = CAN_DTC_NO_RESPONSE;
    }
    dtc_snapshot.scanning = false;
    dtc_snapshot.generation++;
    portEXIT_CRITICAL(&dtc_mux);
}

static bool can_diagnostic_tx_allowed(twai_status_info_t *status)
{
    esp_err_t result = twai_get_status_info(status);
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "Cannot check CAN transmit status: %s", esp_err_to_name(result));
        return false;
    }

    return status->state == TWAI_STATE_RUNNING &&
           status->tx_error_counter < CAN_TX_ERROR_PAUSE_THRESHOLD;
}

static obd_dtc_frame_result_t receive_obd_dtc_frame(
    const twai_message_t *message, uint16_t expected_mode, bool uds_request,
    obd_dtc_rx_t *rx)
{
    if (!is_engine_ecu_response_id(message->identifier) || message->extd ||
        message->rtr || message->data_length_code == 0) {
        return OBD_DTC_FRAME_IGNORED;
    }

    uint8_t frame_type = message->data[0] >> 4;
    uint8_t request_service = uds_request ? 0x19 : (uint8_t)expected_mode;
    uint8_t response_service = uds_request ? 0x59 : (uint8_t)(expected_mode + 0x40U);
    if (frame_type == 0) {
        // A single-frame response contains its payload length in the low nibble.
        uint8_t payload_length = message->data[0] & 0x0FU;
        if (payload_length == 0 || payload_length > message->data_length_code - 1) {
            return OBD_DTC_FRAME_IGNORED;
        }
        memcpy(rx->payload, &message->data[1], payload_length);
        if (rx->payload[0] != response_service &&
            !(payload_length >= 3 && rx->payload[0] == 0x7F &&
              rx->payload[1] == request_service)) {
            return OBD_DTC_FRAME_IGNORED;
        }
        if (uds_request && rx->payload[0] == response_service &&
            (payload_length < 2 || rx->payload[1] != 0x02)) {
            return OBD_DTC_FRAME_IGNORED;
        }
        rx->received_length = payload_length;
        rx->stored_length = payload_length;
        rx->expected_length = payload_length;
        rx->multi_frame = false;
        if (rx->payload[0] == 0x7F) {
            // NRC 0x78 means "response pending"; keep waiting for the ECU.
            return rx->payload[2] == 0x78 ? OBD_DTC_FRAME_PENDING
                                          : OBD_DTC_FRAME_UNSUPPORTED;
        }
        return OBD_DTC_FRAME_COMPLETE;
    }

    if (frame_type == 1) {
        // A first frame announces the full length; request the remaining frames.
        if (message->data_length_code < 8) {
            return OBD_DTC_FRAME_IGNORED;
        }
        if (message->data[2] != response_service ||
            (uds_request && message->data[3] != 0x02)) {
            return OBD_DTC_FRAME_IGNORED;
        }
        rx->expected_length =
            ((uint16_t)(message->data[0] & 0x0FU) << 8) | message->data[1];
        if (rx->expected_length <= 6) {
            return OBD_DTC_FRAME_IGNORED;
        }
        rx->received_length = rx->expected_length < 6 ? rx->expected_length : 6;
        memcpy(rx->payload, &message->data[2], rx->received_length);
        rx->stored_length = rx->received_length;
        rx->next_sequence = 1;
        rx->multi_frame = true;

        // ISO-TP flow control tells the ECU it may continue sending the response.
        twai_message_t flow_control = {0};
        flow_control.identifier = message->identifier - 8U;
        flow_control.ss = 1;
        flow_control.data_length_code = 8;
        flow_control.data[0] = 0x30;
        twai_status_info_t tx_status = {0};
        if (!can_diagnostic_tx_allowed(&tx_status)) {
            rx->multi_frame = false;
            return OBD_DTC_FRAME_IGNORED;
        }
        if (twai_transmit(&flow_control, 0) != ESP_OK) {
            rx->multi_frame = false;
            return OBD_DTC_FRAME_IGNORED;
        }
        return OBD_DTC_FRAME_MORE;
    }

    if (frame_type == 2 && rx->multi_frame) {
        // Consecutive frames must arrive in sequence before they are appended.
        uint8_t sequence = message->data[0] & 0x0FU;
        if (sequence != rx->next_sequence || message->data_length_code < 2) {
            rx->multi_frame = false;
            return OBD_DTC_FRAME_IGNORED;
        }
        rx->next_sequence = (rx->next_sequence + 1U) & 0x0FU;
        uint16_t remaining = rx->expected_length - rx->received_length;
        uint8_t bytes_available = message->data_length_code - 1;
        uint16_t bytes_to_copy = remaining < bytes_available ? remaining : bytes_available;
        uint16_t available_capacity = OBD_DTC_BUFFER_SIZE - rx->stored_length;
        uint16_t bytes_to_store = bytes_to_copy;
        // Keep counting received bytes even if the display buffer fills, so
        // the scanner can finish the ECU response and mark the list truncated.
        if (bytes_to_store > available_capacity) {
            bytes_to_store = available_capacity;
        }
        if (bytes_to_store > 0) {
            memcpy(&rx->payload[rx->stored_length], &message->data[1], bytes_to_store);
        }
        rx->stored_length += bytes_to_store;
        rx->received_length += bytes_to_copy;

        if (rx->received_length >= rx->expected_length) {
            rx->multi_frame = false;
            return OBD_DTC_FRAME_COMPLETE;
        }
        return OBD_DTC_FRAME_MORE;
    }

    return OBD_DTC_FRAME_IGNORED;
}


static twai_timing_config_t get_can_timing_config(int bitrate)
{
    twai_timing_config_t t;

    // ESP-IDF provides one timing macro for each bitrate we probe.
    switch (bitrate) {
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


static int detect_can_bitrate(void)
{
    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_LISTEN_ONLY);

    twai_filter_config_t f_config =
        TWAI_FILTER_CONFIG_ACCEPT_ALL();

    twai_message_t msg;

    const size_t bitrate_count = sizeof(can_bitrates) / sizeof(can_bitrates[0]);
    for (size_t i = 0; i < bitrate_count; i++) {
        int rate = can_bitrates[i];

        twai_timing_config_t t_config = get_can_timing_config(rate);

        ESP_LOGI(TAG, "Trying CAN bitrate %d", rate);

        ESP_ERROR_CHECK(twai_driver_install(&g_config, &t_config, &f_config));
        ESP_ERROR_CHECK(twai_start());

        // Three valid frames are enough to accept a candidate bus speed.
        int frames = 0;
        // Wait up to about 200 ms for traffic at this candidate bitrate.
        int timeout = 20;

        while (timeout--) {
            if (twai_receive(&msg, pdMS_TO_TICKS(10)) == ESP_OK) {
                if (msg.extd || msg.rtr) {
                    continue;
                }

                if (msg.identifier != CAN_ID_SPEED &&
                    msg.identifier != CAN_ID_BOOST &&
                    msg.identifier != CAN_ID_TEMPERATURES) {
                    continue;
                }

                frames++;

                if (frames >= 3) {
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
    // Detect the bitrate without transmitting, then use the selected runtime mode.
    int bitrate = detect_can_bitrate();

#if CAN_PASSIVE_DIAGNOSTIC
    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_LISTEN_ONLY);
#else
    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);
#endif

    twai_timing_config_t t_config = get_can_timing_config(bitrate);

    twai_filter_config_t f_config =
        TWAI_FILTER_CONFIG_ACCEPT_ALL();

    ESP_ERROR_CHECK(twai_driver_install(&g_config, &t_config, &f_config));
    ESP_ERROR_CHECK(twai_start());

#if CAN_PASSIVE_DIAGNOSTIC
    ESP_LOGW(TAG, "Passive CAN diagnostics enabled; ECU polling is disabled");
#else
    ESP_LOGI(TAG, "Active CAN mode enabled; ECU polling is enabled");
#endif
    ESP_LOGI(TAG, "CAN initialized at %d", bitrate);
}


// =======================================================
// CAN RECEIVE TASK
// =======================================================

void canbus_task(void *arg)
{
    (void)arg;
    // This task serializes ECU requests so sensor polling and DTC scans never
    // wait for responses to different requests at the same time.
    twai_message_t message;
    // Poll one identifier at a time; each response echoes its Mode 22 DID.
    const uint16_t dids[] = {
        MODE22_ENGINE_SPEED_DID,
        MODE22_GEAR_DID,
        MODE22_LAMBDA_DID,
        MODE22_LAMBDA_TARGET_DID
    };
    size_t next_did = 0;
    size_t pending_did_index = 0;
    uint16_t pending_did = 0;
    uint8_t pending_response_count = 0;
    bool waiting_for_response = false;
    // Avoid repeating the same missing-response warning every polling cycle.
    bool timeout_logged[4] = {false, false, false, false};
    bool negative_response_logged[4] = {false, false, false, false};
    // These times schedule ECU requests and expire an unanswered request.
    int64_t next_query_us = 0;
    int64_t response_deadline_us = 0;
    // Fault-code reads temporarily take priority over regular sensor polling.
    bool dtc_scan_active = false;
    bool diagnostic_tx_paused = false;
    // pending_dtc selects the DTC parser for the current response.
    bool pending_dtc = false;
    bool pending_dtc_uds = false;
    size_t dtc_category_index = 0;
    uint16_t pending_dtc_mode = 0;
    obd_dtc_rx_t dtc_rx = {0};
    // ECU values are only valid for a short time after their last good reply.
    int64_t lambda_last_update_us = 0;
    int64_t lambda_target_last_update_us = 0;
    int64_t last_can_diagnostics_us = esp_timer_get_time();
    uint32_t rx_frames = 0;
    uint32_t standard_frames = 0;
    uint32_t extended_frames = 0;
    uint32_t remote_frames = 0;
    uint32_t speed_frames = 0;
    uint32_t gear_frames = 0;
    uint32_t engine_speed_frames = 0;
    uint32_t boost_frames = 0;
    uint32_t temperature_frames = 0;
    uint32_t ecu_response_frames = 0;
    struct {
        uint32_t identifier;
        uint8_t data_length_code;
        uint8_t data[8];
        bool extended;
        bool remote;
    } samples[CAN_DIAGNOSTIC_SAMPLE_COUNT] = {0};
    size_t sample_count = 0;
    size_t next_sample = 0;

    while (true) {
        int64_t now_us = esp_timer_get_time();
        // Consume an arriving CAN frame before scheduling another ECU request.
        if (twai_receive(&message, pdMS_TO_TICKS(10)) == ESP_OK) {
            samples[next_sample].identifier = message.identifier;
            samples[next_sample].data_length_code = message.data_length_code;
            samples[next_sample].extended = message.extd;
            samples[next_sample].remote = message.rtr;
            memset(samples[next_sample].data, 0, sizeof(samples[next_sample].data));
            size_t bytes_to_copy = message.data_length_code;
            if (bytes_to_copy > sizeof(samples[next_sample].data)) {
                bytes_to_copy = sizeof(samples[next_sample].data);
            }
            memcpy(samples[next_sample].data, message.data, bytes_to_copy);
            next_sample = (next_sample + 1U) % CAN_DIAGNOSTIC_SAMPLE_COUNT;
            if (sample_count < CAN_DIAGNOSTIC_SAMPLE_COUNT) {
                sample_count++;
            }

            rx_frames++;
            if (message.extd) {
                extended_frames++;
            } else if (message.rtr) {
                remote_frames++;
            } else {
                standard_frames++;
                if (message.identifier == CAN_ID_SPEED) {
                    speed_frames++;
                } else if (message.identifier == CAN_ID_GEAR) {
                    gear_frames++;
                } else if (message.identifier == CAN_ID_ENGINE_SPEED) {
                    engine_speed_frames++;
                } else if (message.identifier == CAN_ID_BOOST) {
                    boost_frames++;
                } else if (message.identifier == CAN_ID_TEMPERATURES) {
                    temperature_frames++;
                } else if (is_engine_ecu_response_id(message.identifier)) {
                    ecu_response_frames++;
                }
            }

            // DTC responses can span multiple CAN frames, so collect them until
            // the ISO-TP receiver reports completion.
            if (pending_dtc && is_engine_ecu_response_id(message.identifier)) {
                obd_dtc_frame_result_t result = receive_obd_dtc_frame(
                    &message, pending_dtc_mode, pending_dtc_uds, &dtc_rx);
                if (result == OBD_DTC_FRAME_MORE) {
                    // A frame arrived; give the ECU another response interval.
                    response_deadline_us = now_us + OBD_RESPONSE_TIMEOUT_US;
                } else if (result == OBD_DTC_FRAME_PENDING) {
                    response_deadline_us = now_us + OBD_RESPONSE_TIMEOUT_US;
                } else if (result == OBD_DTC_FRAME_COMPLETE ||
                           result == OBD_DTC_FRAME_UNSUPPORTED) {
                    if (result == OBD_DTC_FRAME_COMPLETE) {
                        bool response_truncated =
                            dtc_rx.expected_length > dtc_rx.stored_length;
                        // Store every complete DTC record we received; show the
                        // user if the response exceeded the fixed-size buffer.
                        if (pending_dtc_uds) {
                            record_uds_dtc_response(dtc_rx.payload, dtc_rx.stored_length,
                                                    response_truncated);
                        } else {
                            record_dtc_response(
                                dtc_category_index, dtc_rx.payload, dtc_rx.stored_length,
                                pending_dtc_mode, response_truncated);
                        }
                    } else {
                        set_dtc_category_status(dtc_category_index, CAN_DTC_UNSUPPORTED);
                    }
                    pending_dtc = false;
                    waiting_for_response = false;
                    finish_dtc_scan(&dtc_scan_active, &dtc_category_index);
                    next_query_us = now_us + OBD_QUERY_INTERVAL_US;
                }
            } else if (is_engine_ecu_response_id(message.identifier) &&
                       process_mode22_response(&message, pending_did)) {
                switch (pending_did) {
                    case MODE22_ENGINE_SPEED_DID:
                        mode22_engine_rpm_last_update_us = now_us;
                        break;
                    case MODE22_GEAR_DID:
                        mode22_gear_last_update_us = now_us;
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
                next_query_us = now_us + OBD_QUERY_INTERVAL_US;
            } else if (waiting_for_response &&
                       is_obd_negative_response(&message, 0x22)) {
                uint8_t response_code = message.data[3];
                if (response_code == 0x78 &&
                    pending_response_count < OBD_MAX_RESPONSE_PENDING_COUNT) {
                    pending_response_count++;
                    response_deadline_us =
                        now_us + OBD_RESPONSE_PENDING_TIMEOUT_US;
                    ESP_LOGI(TAG,
                             "ECU response pending for Mode 22 DID 0x%04X "
                             "(%u/%u)",
                             (unsigned)pending_did,
                             (unsigned)pending_response_count,
                             (unsigned)OBD_MAX_RESPONSE_PENDING_COUNT);
                } else {
                    if (response_code == 0x78) {
                        ESP_LOGW(TAG,
                                 "Too many pending replies for Mode 22 DID 0x%04X",
                                 (unsigned)pending_did);
                    } else if (!negative_response_logged[pending_did_index]) {
                        ESP_LOGW(TAG,
                                 "ECU rejected Mode 22 DID 0x%04X (NRC 0x%02X)",
                                 (unsigned)pending_did, response_code);
                        negative_response_logged[pending_did_index] = true;
                    }
                    waiting_for_response = false;
                    next_query_us = now_us + OBD_QUERY_INTERVAL_US;
                }
            } else if (!message.extd && !message.rtr) {
                process_can_frame(message.identifier, message.data, message.data_length_code);
            }
        }

        now_us = esp_timer_get_time();
        if (now_us - last_can_diagnostics_us >= CAN_DIAGNOSTICS_INTERVAL_US) {
            twai_status_info_t status = {0};
            esp_err_t status_result = twai_get_status_info(&status);
            if (status_result == ESP_OK) {
                ESP_LOGI(TAG,
                         "CAN RX/5s total=%lu std=%lu ext=%lu rtr=%lu "
                         "IDs[100/104/105/107/640/7E8]=%lu/%lu/%lu/%lu/%lu/%lu "
                         "state=%u tx_err=%u rx_err=%u tx_failed=%lu "
                         "rx_missed=%lu rx_overrun=%lu",
                         (unsigned long)rx_frames,
                         (unsigned long)standard_frames,
                         (unsigned long)extended_frames,
                         (unsigned long)remote_frames,
                         (unsigned long)speed_frames,
                         (unsigned long)gear_frames,
                         (unsigned long)engine_speed_frames,
                         (unsigned long)boost_frames,
                         (unsigned long)temperature_frames,
                         (unsigned long)ecu_response_frames,
                         (unsigned)status.state,
                         (unsigned)status.tx_error_counter,
                         (unsigned)status.rx_error_counter,
                         (unsigned long)status.tx_failed_count,
                         (unsigned long)status.rx_missed_count,
                         (unsigned long)status.rx_overrun_count);
                for (size_t sample_index = 0; sample_index < sample_count;
                     sample_index++) {
                    size_t sample_slot =
                        (next_sample + CAN_DIAGNOSTIC_SAMPLE_COUNT - sample_count +
                         sample_index) %
                        CAN_DIAGNOSTIC_SAMPLE_COUNT;
                    const uint8_t *data = samples[sample_slot].data;
                    ESP_LOGI(TAG,
                             "CAN sample id=0x%08lX ext=%u rtr=%u dlc=%u "
                             "data=%02X %02X %02X %02X %02X %02X %02X %02X",
                             (unsigned long)samples[sample_slot].identifier,
                             samples[sample_slot].extended,
                             samples[sample_slot].remote,
                             samples[sample_slot].data_length_code,
                             data[0], data[1], data[2], data[3],
                             data[4], data[5], data[6], data[7]);
                }
            } else {
                ESP_LOGE(TAG, "Failed to get CAN status: %s",
                         esp_err_to_name(status_result));
            }
            last_can_diagnostics_us = now_us;
            rx_frames = 0;
            standard_frames = 0;
            extended_frames = 0;
            remote_frames = 0;
            speed_frames = 0;
            gear_frames = 0;
            engine_speed_frames = 0;
            boost_frames = 0;
            temperature_frames = 0;
            ecu_response_frames = 0;
            sample_count = 0;
            next_sample = 0;
        }

        // Do not display stale values as if they were still live.
        if (speed_last_update_us == 0 ||
            now_us - speed_last_update_us > CAN_SIGNAL_DATA_TIMEOUT_US) {
            can_data.speed_valid = false;
        }
        if (temperatures_last_update_us == 0 ||
            now_us - temperatures_last_update_us > CAN_SIGNAL_DATA_TIMEOUT_US) {
            can_data.temperatures_valid = false;
        }
        if (mode22_engine_rpm_last_update_us == 0 ||
            now_us - mode22_engine_rpm_last_update_us > OBD_DATA_TIMEOUT_US) {
            can_data.mode22_engine_rpm_valid = false;
        }
        if (mode22_gear_last_update_us == 0 ||
            now_us - mode22_gear_last_update_us > OBD_DATA_TIMEOUT_US) {
            can_data.mode22_gear_valid = false;
        }
        if (can_engine_rpm_last_update_us == 0 ||
            now_us - can_engine_rpm_last_update_us > CAN_SIGNAL_DATA_TIMEOUT_US) {
            can_data.can_engine_rpm_valid = false;
        }
        if (can_gear_last_update_us == 0 ||
            now_us - can_gear_last_update_us > CAN_SIGNAL_DATA_TIMEOUT_US) {
            can_data.can_gear_valid = false;
        }

        // Advance the scanner if the ECU did not finish its current response.
        if (waiting_for_response && now_us >= response_deadline_us) {
            if (pending_dtc) {
                ESP_LOGW(TAG, "No DTC response for service 0x%02X",
                         (unsigned)pending_dtc_mode);
                set_dtc_category_status(dtc_category_index, CAN_DTC_NO_RESPONSE);
                pending_dtc = false;
                waiting_for_response = false;
                finish_dtc_scan(&dtc_scan_active, &dtc_category_index);
                next_query_us = now_us + OBD_QUERY_INTERVAL_US;
            } else {
                if (!timeout_logged[pending_did_index]) {
                    ESP_LOGW(TAG, "No Mode 22 response for DID 0x%04X",
                             (unsigned)pending_did);
                    timeout_logged[pending_did_index] = true;
                }
                waiting_for_response = false;
                // Move on to the next DID instead of blocking live polling.
                next_query_us = now_us;
            }
        }

        if (!CAN_PASSIVE_DIAGNOSTIC) {
            // Convert a button/page request into an active scan when the bus is free.
            if (!waiting_for_response && !dtc_scan_active && take_dtc_scan_request()) {
                dtc_scan_active = true;
                dtc_category_index = 0;
                memset(&dtc_rx, 0, sizeof(dtc_rx));
                next_query_us = now_us;
                if (diagnostic_tx_paused) {
                    stop_dtc_scan_without_tx(dtc_category_index);
                    dtc_scan_active = false;
                }
            }

            // Send either the next fault-code request or the next live-data query.
            if (!diagnostic_tx_paused && !waiting_for_response &&
                now_us >= next_query_us) {
                twai_status_info_t tx_status = {0};
                if (!can_diagnostic_tx_allowed(&tx_status)) {
                    diagnostic_tx_paused = true;
                    ESP_LOGE(TAG,
                             "Pausing ECU requests to protect CAN receive: "
                             "state=%u tx_err=%u",
                             (unsigned)tx_status.state,
                             (unsigned)tx_status.tx_error_counter);
                    if (dtc_scan_active) {
                        stop_dtc_scan_without_tx(dtc_category_index);
                        dtc_scan_active = false;
                    }
                    continue;
                }

                twai_message_t request = {0};
                request.identifier = OBD_FUNCTIONAL_REQUEST_ID;
                request.ss = 1;
                // DLC is always eight; ISO-TP's first byte says how many bytes matter.
                request.data_length_code = 8;

                if (dtc_scan_active) {
                    pending_dtc_uds = dtc_category_index == UDS_DTC_CATEGORY_INDEX;
                    if (pending_dtc_uds) {
                        request.identifier = ENGINE_ECU_REQUEST_ID;
                        // UDS ReadDTCInformation: subfunction 0x02, all status bits.
                        pending_dtc_mode = 0x19;
                        request.data[0] = 0x03;
                        request.data[1] = 0x19;
                        request.data[2] = 0x02;
                        request.data[3] = 0xFF;
                    } else {
                        pending_dtc_mode = obd_dtc_modes[dtc_category_index];
                        // OBD-II service requests contain one service byte.
                        request.data[0] = 0x01;
                        request.data[1] = (uint8_t)pending_dtc_mode;
                    }
                    memset(&dtc_rx, 0, sizeof(dtc_rx));

                    if (twai_transmit(&request, 0) == ESP_OK) {
                        pending_dtc = true;
                        waiting_for_response = true;
                        response_deadline_us = now_us + OBD_RESPONSE_TIMEOUT_US;
                    } else {
                        ESP_LOGW(TAG, "Failed to queue DTC request for service 0x%02X",
                                 (unsigned)pending_dtc_mode);
                        set_dtc_category_status(dtc_category_index, CAN_DTC_NO_RESPONSE);
                        finish_dtc_scan(&dtc_scan_active, &dtc_category_index);
                        next_query_us = now_us + OBD_QUERY_INTERVAL_US;
                    }
                } else {
                    pending_did_index = next_did;
                    pending_did = dids[pending_did_index];
                    next_did = (pending_did_index + 1) %
                               (sizeof(dids) / sizeof(dids[0]));
                    pending_response_count = 0;
                    request.identifier = ENGINE_ECU_REQUEST_ID;
                    request.data[0] = 0x03;
                    request.data[1] = 0x22;
                    request.data[2] = (uint8_t)(pending_did >> 8);
                    request.data[3] = (uint8_t)pending_did;

                    if (twai_transmit(&request, 0) == ESP_OK) {
                        waiting_for_response = true;
                        response_deadline_us = now_us + OBD_RESPONSE_TIMEOUT_US;
                        next_query_us = now_us + OBD_QUERY_INTERVAL_US;
                    } else {
                        ESP_LOGW(TAG, "Failed to queue Mode 22 request for DID 0x%04X",
                                 (unsigned)pending_did);
                        next_query_us = now_us + OBD_QUERY_INTERVAL_US;
                    }
                }
            }
        }

        if (lambda_last_update_us == 0 || now_us - lambda_last_update_us > OBD_DATA_TIMEOUT_US) {
            can_data.lambda_valid = false;
        }
        if (lambda_target_last_update_us == 0 ||
            now_us - lambda_target_last_update_us > OBD_DATA_TIMEOUT_US) {
            can_data.lambda_target_valid = false;
        }
    }
}