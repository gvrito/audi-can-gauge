#ifndef CANBUS_H
#define CANBUS_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/twai.h"

#define CAN_DTC_CATEGORY_COUNT 4
#define CAN_DTC_MAX_CODES 64

/* Result of one read-only fault-code service request. */
typedef enum {
    CAN_DTC_NOT_SCANNED,
    CAN_DTC_SCANNING,
    CAN_DTC_COMPLETE,
    CAN_DTC_NO_RESPONSE,
    CAN_DTC_UNSUPPORTED,
    CAN_DTC_INVALID_RESPONSE
} can_dtc_status_t;

typedef struct {
    can_dtc_status_t status;
    uint8_t count;
    bool truncated;
    uint32_t codes[CAN_DTC_MAX_CODES];
    uint8_t status_bytes[CAN_DTC_MAX_CODES];
    uint8_t code_width;
} can_dtc_category_t;

/* A consistent copy of all DTC categories for the display to render. */
typedef struct {
    bool scanning;
    bool unavailable;
    uint32_t generation;
    can_dtc_category_t categories[CAN_DTC_CATEGORY_COUNT];
} can_dtc_snapshot_t;

/* Latest CAN and ECU values consumed by the gauge application. */
typedef struct {
    float speed_kph;
    bool speed_valid;
    float coolant_temp_f;
    float oil_temp_f;
    float boost_psi;
    uint16_t mode22_engine_rpm;
    uint8_t mode22_gear;
    uint16_t can_engine_rpm;
    uint8_t can_gear;
    float lambda;
    float lambda_target;
    bool temperatures_valid;
    bool boost_valid;
    bool mode22_engine_rpm_valid;
    bool mode22_gear_valid;
    bool can_engine_rpm_valid;
    bool can_gear_valid;
    bool lambda_valid;
    bool lambda_target_valid;
} can_dash_data_t;

extern volatile can_dash_data_t can_data;

/* Installs TWAI at the detected bitrate and starts receiving CAN frames. */
void canbus_init(void);

/* Main CAN task: decodes vehicle signals and polls ECU data and fault codes. */
void canbus_task(void *arg);

void process_can_frame(uint32_t id, const uint8_t *data, uint8_t data_length);

/* Request a read-only scan; repeat requests are ignored while one is active. */
bool canbus_request_dtc_scan(void);
void canbus_get_dtc_snapshot(can_dtc_snapshot_t *snapshot);

#endif