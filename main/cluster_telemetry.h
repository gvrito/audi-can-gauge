#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float oil_temp_f;
    float water_temp_f;
    float fuel_pressure_psi;
    float fuel_level_pct;
    float lambda;
    float lambda_target;
    float speed_kph;
    bool temperatures_valid;
    bool boost_valid;
    bool speed_valid;
    bool lambda_valid;
    bool lambda_target_valid;
    uint16_t mode22_engine_rpm;
    uint8_t mode22_gear;
    bool mode22_engine_rpm_valid;
    bool mode22_gear_valid;
    uint16_t can_engine_rpm;
    uint8_t can_gear;
    bool can_engine_rpm_valid;
    bool can_gear_valid;
    float boost_psi;
} cluster_gauge_data_t;

extern cluster_gauge_data_t g_gauge_data;

void cluster_telemetry_start(void);
