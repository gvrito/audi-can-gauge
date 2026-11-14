#ifndef CANBUS_H
#define CANBUS_H

#include <stdint.h>
#include "driver/twai.h"

typedef struct {
    float speed_kph;
    float coolant_temp_f;
    float oil_temp_f;
    float oil_pressure_psi;
    float boost_psi;
    float air_fuel_ratio; // Wideband ADC input; VW MLB profile has no AFR signal
} can_dash_data_t;

extern volatile can_dash_data_t can_data;

void canbus_init(void);
void canbus_task(void *arg);
void process_can_frame(uint32_t id, const uint8_t *data, uint8_t data_length);

#endif