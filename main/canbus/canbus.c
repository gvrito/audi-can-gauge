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
#define CAN_ID_BOOST 0x107
#define CAN_ID_TEMPERATURES 0x640

// Standard diagnostic request and response IDs for the engine ECU.
#define ENGINE_ECU_REQUEST_ID 0x7E0
#define ENGINE_ECU_RESPONSE_ID 0x7E8

// Mode 22 (ReadDataByIdentifier) parameters supported by this cluster.
#define MODE22_ENGINE_SPEED_DID 0xF40C
#define MODE22_GEAR_DID 0x210F
#define MODE22_LAMBDA_DID 0x10C0
#define MODE22_LAMBDA_TARGET_DID 0xF444

// All timeouts and query intervals below are measured in microseconds.
#define MODE22_QUERY_INTERVAL_US 100000
#define MODE22_RESPONSE_TIMEOUT_US 300000
#define MODE22_DATA_TIMEOUT_US 1000000
#define CAN_SIGNAL_DATA_TIMEOUT_US 1000000
#define OBD_DTC_BUFFER_SIZE 512
#define OBD_DTC_CATEGORY_COUNT 3
// The fourth displayed category is the separate UDS fault-code request.
#define UDS_DTC_CATEGORY_INDEX OBD_DTC_CATEGORY_COUNT

// The boost CAN signal is absolute pressure; convert gauge pressure to PSI.
#define BAR_TO_PSI 14.5037738f
#define ATMOSPHERIC_PRESSURE_BAR 1.0f

// CAN values are marked invalid when their source stops updating.
// OBD-II services are queried before the UDS fault-code request.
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
            int32_t oil_temp_c =
                (int32_t)read_little_endian_signal(data, 16, 8) - 60;
            uint32_t coolant_temp_raw =
                read_little_endian_signal(data, 24, 8);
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
    // A positive Mode 22 reply is 0x62, then the echoed DID and two data bytes.
    // Reject unrelated or malformed frames before interpreting their payload.
    if (message->identifier != ENGINE_ECU_RESPONSE_ID || message->extd || message->rtr ||
        message->data_length_code < 7 || (message->data[0] & 0xF0U) != 0 ||
        (message->data[0] & 0x0FU) < 5 || message->data[1] != 0x62 ||
        (((uint16_t)message->data[2] << 8) | message->data[3]) != expected_did) {
        return false;
    }

    uint16_t raw = ((uint16_t)message->data[4] << 8) | message->data[5];
    switch (expected_did) {
        case MODE22_ENGINE_SPEED_DID: {
            // The ECU reports RPM in quarter-RPM units.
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
            // Valid gear values are neutral/reverse through sixth gear (0-6).
            if (raw > 6U) {
                ESP_LOGW(TAG, "Ignoring out-of-range gear value: %u", (unsigned)raw);
                return false;
            }
            can_data.gear = (uint8_t)raw;
            can_data.gear_valid = true;
            break;

        case MODE22_LAMBDA_DID: {
            // Measured lambda uses 1/1024 units.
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
            // Target lambda uses 1/32768 units.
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

void canbus_request_dtc_scan(void)
{
    portENTER_CRITICAL(&dtc_mux);
    // Ignore repeat requests while a scan is already running.
    if (!dtc_snapshot.scanning) {
        dtc_scan_request_pending = true;
    }
    portEXIT_CRITICAL(&dtc_mux);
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
    if (dtc_scan_request_pending && !dtc_snapshot.scanning) {
        dtc_scan_request_pending = false;
        // Start a clean result set so old codes are not shown as new results.
        memset(&dtc_snapshot, 0, sizeof(dtc_snapshot));
        dtc_snapshot.scanning = true;
        dtc_snapshot.categories[0].status = CAN_DTC_SCANNING;
        dtc_snapshot.generation++;
        requested = true;
    }
    portEXIT_CRITICAL(&dtc_mux);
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

static obd_dtc_frame_result_t receive_obd_dtc_frame(
    const twai_message_t *message, uint16_t expected_mode, bool uds_request,
    obd_dtc_rx_t *rx)
{
    if (message->identifier != ENGINE_ECU_RESPONSE_ID || message->extd ||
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
        flow_control.identifier = ENGINE_ECU_REQUEST_ID;
        flow_control.data_length_code = 8;
        flow_control.data[0] = 0x30;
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
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);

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
    // The scan briefly installs each candidate speed, then the driver is
    // installed again below using the selected speed for normal operation.
    int bitrate = detect_can_bitrate();

    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);

    twai_timing_config_t t_config = get_can_timing_config(bitrate);

    twai_filter_config_t f_config =
        TWAI_FILTER_CONFIG_ACCEPT_ALL();

    ESP_ERROR_CHECK(twai_driver_install(&g_config, &t_config, &f_config));
    ESP_ERROR_CHECK(twai_start());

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
    // Poll one identifier at a time; the matching response echoes its DID.
    const uint16_t dids[] = {
        MODE22_ENGINE_SPEED_DID,
        MODE22_GEAR_DID,
        MODE22_LAMBDA_DID,
        MODE22_LAMBDA_TARGET_DID
    };
    // next_did points to the next query; pending_did identifies the one
    // currently waiting for an ECU reply.
    size_t next_did = 0;
    size_t pending_did_index = 0;
    uint16_t pending_did = 0;
    bool waiting_for_response = false;
    // Avoid repeating the same missing-response warning every polling cycle.
    bool timeout_logged[4] = {false, false, false, false};
    bool negative_response_logged[4] = {false, false, false, false};
    // These times schedule ECU requests and expire an unanswered request.
    int64_t next_query_us = 0;
    int64_t response_deadline_us = 0;
    // Fault-code reads temporarily take priority over regular sensor polling.
    bool dtc_scan_active = false;
    // pending_dtc selects the DTC parser for the current response.
    bool pending_dtc = false;
    bool pending_dtc_uds = false;
    size_t dtc_category_index = 0;
    uint16_t pending_dtc_mode = 0;
    obd_dtc_rx_t dtc_rx = {0};
    // ECU values are only valid for a short time after their last good reply.
    int64_t engine_rpm_last_update_us = 0;
    int64_t gear_last_update_us = 0;
    int64_t lambda_last_update_us = 0;
    int64_t lambda_target_last_update_us = 0;

    while (true) {
        int64_t now_us = esp_timer_get_time();
        // Consume an arriving CAN frame before scheduling another ECU request.
        if (twai_receive(&message, pdMS_TO_TICKS(10)) == ESP_OK) {
            // DTC responses can span multiple CAN frames, so collect them until
            // the ISO-TP receiver reports completion.
            if (pending_dtc && message.identifier == ENGINE_ECU_RESPONSE_ID) {
                obd_dtc_frame_result_t result = receive_obd_dtc_frame(
                    &message, pending_dtc_mode, pending_dtc_uds, &dtc_rx);
                if (result == OBD_DTC_FRAME_MORE) {
                    // A frame arrived; give the ECU another response interval.
                    response_deadline_us = now_us + MODE22_RESPONSE_TIMEOUT_US;
                } else if (result == OBD_DTC_FRAME_PENDING) {
                    response_deadline_us = now_us + MODE22_RESPONSE_TIMEOUT_US;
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
                    next_query_us = now_us + MODE22_QUERY_INTERVAL_US;
                }
            } else if (message.identifier == ENGINE_ECU_RESPONSE_ID &&
                       process_mode22_response(&message, pending_did)) {
                // A positive response updates the polled DID and refreshes its timeout.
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
                // A negative response identifies the service it rejected.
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
        // Do not display stale values as if they were still live.
        if (speed_last_update_us == 0 ||
            now_us - speed_last_update_us > CAN_SIGNAL_DATA_TIMEOUT_US) {
            can_data.speed_valid = false;
        }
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

        // Advance the scanner if the ECU did not finish its current response.
        if (waiting_for_response && now_us >= response_deadline_us) {
            if (pending_dtc) {
                set_dtc_category_status(dtc_category_index, CAN_DTC_NO_RESPONSE);
                pending_dtc = false;
                waiting_for_response = false;
                finish_dtc_scan(&dtc_scan_active, &dtc_category_index);
                next_query_us = now_us + MODE22_QUERY_INTERVAL_US;
            } else if (!timeout_logged[pending_did_index]) {
                ESP_LOGW(TAG, "No Mode 22 response for DID 0x%04X", pending_did);
                timeout_logged[pending_did_index] = true;
                waiting_for_response = false;
                // Move on to the next DID instead of blocking all live polling.
                next_query_us = now_us;
            }
        }

        // Convert a button/page request into an active scan when the bus is free.
        if (!waiting_for_response && !dtc_scan_active && take_dtc_scan_request()) {
            dtc_scan_active = true;
            dtc_category_index = 0;
            memset(&dtc_rx, 0, sizeof(dtc_rx));
            next_query_us = now_us;
        }

        // Send either the next fault-code request or the next live-data query.
        if (!waiting_for_response && now_us >= next_query_us) {
            twai_message_t request = {0};
            request.identifier = ENGINE_ECU_REQUEST_ID;
            // DLC is always eight; ISO-TP's first byte says how many bytes matter.
            request.data_length_code = 8;

            if (dtc_scan_active) {
                pending_dtc_uds = dtc_category_index == UDS_DTC_CATEGORY_INDEX;
                if (pending_dtc_uds) {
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
                    response_deadline_us = now_us + MODE22_RESPONSE_TIMEOUT_US;
                } else {
                    ESP_LOGW(TAG, "Failed to queue DTC request for service 0x%02X",
                             (unsigned)pending_dtc_mode);
                    set_dtc_category_status(dtc_category_index, CAN_DTC_NO_RESPONSE);
                    finish_dtc_scan(&dtc_scan_active, &dtc_category_index);
                    next_query_us = now_us + MODE22_QUERY_INTERVAL_US;
                }
            } else {
                pending_did_index = next_did;
                pending_did = dids[pending_did_index];
                next_did = (pending_did_index + 1) % (sizeof(dids) / sizeof(dids[0]));
                // Cycle through RPM, gear, measured lambda, and target lambda.
                // Mode 22 request: service 0x22 followed by the two-byte DID.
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