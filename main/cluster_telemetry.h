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
    uint16_t engine_rpm;
    uint8_t gear;
    bool engine_rpm_valid;
    bool gear_valid;
    float boost_psi;
} cluster_gauge_data_t;

extern cluster_gauge_data_t g_gauge_data;

void cluster_telemetry_start(void);
