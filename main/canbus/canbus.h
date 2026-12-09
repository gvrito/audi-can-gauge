#ifndef CANBUS_H
#define CANBUS_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/twai.h"

typedef struct {
    float speed_kph;
    float coolant_temp_f;
    float oil_temp_f;
    float boost_psi;
    uint16_t engine_rpm;
    uint8_t gear;
    float lambda;
    float lambda_target;
    bool temperatures_valid;
    bool boost_valid;
    bool engine_rpm_valid;
    bool gear_valid;
    bool lambda_valid;
    bool lambda_target_valid;
} can_dash_data_t;

extern volatile can_dash_data_t can_data;

void canbus_init(void);
void canbus_task(void *arg);
void process_can_frame(uint32_t id, const uint8_t *data, uint8_t data_length);

#endif