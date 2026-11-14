#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_memory_utils.h"
#include "lvgl.h"
#include "ui.h"
#include "cluster_app.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "driver/adc.h"
#include "esp_timer.h"
#include "odometer/odometer.h"
#include "canbus.h"


// =======================================================
// SENSOR SOURCE CONFIG
// =======================================================
// for switching between analog or canbus reading
#define SENSOR_SOURCE_ANALOG 0
#define SENSOR_SOURCE_CAN    1

#define SENSOR_SOURCE SENSOR_SOURCE_CAN
// =======================================================
//-----Pin Assignment---------//

// Gauge UART outputs
#define UART_TX_PIN 17
#define UART1_TX_PIN 18

// ESP32-S3 ADC inputs
#define WATER_TEMP_ADC_CHANNEL ADC1_CHANNEL_0  // GPIO 1
#define OIL_TEMP_ADC_CHANNEL ADC1_CHANNEL_1    // GPIO 2
#define BOOST_ADC_CHANNEL ADC2_CHANNEL_4       // GPIO 15
#define OIL_PRESSURE_ADC_CHANNEL ADC1_CHANNEL_5 // GPIO 6
#define FUEL_PRESSURE_ADC_CHANNEL ADC1_CHANNEL_6 // GPIO 7

// AFR - GPIO 8
#define AFR_ADC_CHANNEL ADC1_CHANNEL_7

// Fuel level - GPIO 16
#define FUEL_ADC_CHANNEL ADC2_CHANNEL_5

#define TACH_GPIO GPIO_NUM_5

//--------------------------//


#define UART_PORT UART_NUM_1
#define UART1_PORT UART_NUM_2
#define GAUGE_PKT_SOF   0xA5
#define GAUGE_PKT_LEN   26
#define UART_TX_BUF_SIZE 256
#define UART_BAUD_RATE 2000000

#define ENABLE_LOGS false
#define ADC_UPDATE_PERIOD_MS 10
#define FILTER_SAMPLES_DEFAULT 8

//--------------------------//

//--------UPDATE/REFRESH_DELAYS------//
#define FUEL_UPDATE_PERIOD 1000 // 1 updates a second
#define TEMP_UPDATE_DELAY 250 // 4 updates a second
#define PRESSURE_UPDATE_DELAY 50 // 20 updates a second
#define AFR_UPDATE_DELAY   20 // 50 updates a second
#define TACH_UPDATE_DELAY   7 // ~143 updates a second
//-----------------------------------//

#define PULSES_PER_REV 2
#define RPM_MIN_PERIOD 3000
#define RPM_TIMEOUT_MS 500
#define PERIOD_AVG_SAMPLES 4

static portMUX_TYPE tachMux = portMUX_INITIALIZER_UNLOCKED;
static int64_t lastTachUs;
static volatile uint64_t tachPeriodUs;
static volatile uint64_t lastPulseMs;
static float rpmLastRaw;
static float rpmNow;
static float rpmFiltered;
static uint64_t periodBuffer[PERIOD_AVG_SAMPLES];
static int periodIndex;

//-------------TEMP-------------//
#define R_PULLUP       1000.0f
#define R1 10000.0f
#define R2 20000.0f
#define ADC_SCALE (R2 / (R1 + R2))
#define ADC_MAX        4095.0f
#define ADC_VREF       3.7f
#define SENSOR_SUPPLY  5.0f
#define ADC_WIDTH ADC_WIDTH_BIT_12
#define ADC_ATTEN ADC_ATTEN_DB_11

#define TEMP_SENSOR_TABLE_SIZE 9
const float tempF[] = {
    32, 68, 104, 140, 176, 212, 248, 284, 302
};

const float sensorR[] = {
    12000, 8000, 5830, 3020, 1670, 975, 599, 386, 316
};
//------------------------------//

//-------------BOOST-------------//
#define BOOST_FILTER_ALPHA 0.18F
#define BOOST_DIVIDER_SCALE (20.0f / (10.0f + 20.0f))
//equals voltage that boost sensor reads 0psi
#define BOOST_ZERO_OFFSET 1.0F
//adds psi for gauge calibration as all gauges read a little off...
#define BOOST_OFFSET 3.2F
//--------------------------------//


//-------------PRESSURE-------------//
#define ADC_ATTEN ADC_ATTEN_DB_11           
#define ADC_UNIT ADC_UNIT_1
#define OIL_FUEL_DIVIDER_SCALE ((10.0f + 20.0f) / 20.0f)

#define PRESSURE_SENSOR_TABLE_SIZE 5
const float Vpts[PRESSURE_SENSOR_TABLE_SIZE] = {0.5f, 1.3f, 2.5f, 3.7f, 4.5f};
const float PSIpts[PRESSURE_SENSOR_TABLE_SIZE] = {0.0f, 29.0f, 72.5f, 116.0f, 145.0f};
const float oil_fuel_pressure_alpha = 0.18f;
//------------------------------//


//-------------WIDEBAND AFR-------------//

#define AFR_DIVIDER_GAIN ((68.0f + 33.0f) / 33.0f)   // ≈ 3.06
#define AFR_OFFSET 0.7f 
#define AFR_FILTER_ALPHA 0.3f   // smoothing
//--------------------------------------//

//-------------FUEL-------------//
#define FUEL_PULLUP_VOLTAGE   3.3f
#define ADC_MAX               4095.0f
#define PULLUP_RESISTOR_OHMS  150.0f
#define FILTER_SAMPLES_FUEL   16
#define BOOT_SETTLE_MS        1500

static uint8_t fuel_percent = 0;
static float fuel_ohms = 0.0f;
static int64_t boot_time_ms = 0;
//------------------------------//

//-------------LOGGING------------//
static const char *TAG_TEMP = "TEMP_SENSOR";
static const char *TAG_PRESSURE = "PRESSURE_SENSOR";
static const char *TAG_TACH = "TACH_SENSOR";
static const char *TAG_FUEL = "FUEL_SENSOR";
static const char *TAG_AFR = "AFR_SENSOR";
//--------------------------------//

//------------DATA_SENT_OUT---------//
typedef struct {
    float oil_temp_f;
    float water_temp_f;
    float oil_pressure_psi;
    float fuel_pressure_psi;
    float fuel_level_pct;
    float afr;
    float boost_psi;
    float fuel_comp;
} gauge_data_t;

static gauge_data_t g_gauge_data;


typedef struct __attribute__((packed)) {
    uint16_t oil_temp;       // °F x10
    uint16_t water_temp;     // °F x10
    uint16_t oil_pressure;   // psi x10
    uint16_t fuel_pressure;  // psi x10
    uint16_t fuel_level;     // % x10
    uint16_t afr;            // AFR x10
    int16_t boost;           // psi x10
    uint32_t lap_time_ms;    // current lap in milliseconds
    int32_t  lap_delta_ms;   // predictive delta in ms
} gauge_payload_t;


//---------------------------------------//

//-----------------------FUEL---------------------------//



float fuel_pct_from_voltage(float v){
    const float V_FULL  = 0.06f;
    const float V_HALF  = 0.53f;
    const float V_25    = 0.845f;
    const float V_5     = 0.91f;
    const float V_EMPTY = 0.95f;

    if (v <= V_FULL)  return 100.0f;
    if (v >= V_EMPTY) return 0.0f;

    if (v <= V_HALF)
        return 50.0f +
               50.0f * (V_HALF - v) / (V_HALF - V_FULL);

    if (v <= V_25)
        return 25.0f +
               25.0f * (V_25 - v) / (V_25 - V_HALF);

    if (v <= V_5)
        return 5.0f +
               20.0f * (V_5 - v) / (V_5 - V_25);

    return 5.0f *
           (V_EMPTY - v) / (V_EMPTY - V_5);
}

//-----------------------------------------------------//



//-----------------------TEMP--------------------------//

float read_temp_resistance(int raw){

    float adc_voltage = (raw / ADC_MAX) * ADC_VREF;

    // Undo scaling divider
    float signal_voltage = adc_voltage / ADC_SCALE;

    // Calculate sensor resistance
    float sensor_resistance = R_PULLUP *
        (signal_voltage / (SENSOR_SUPPLY - signal_voltage));

    return sensor_resistance;
}

//-----------------------------------------------------//

//-----------------------_RPM---------------------------//

// Optional adaptive alpha for EMA
static inline float alphaForRPM(float rpmRaw) {
    // Base alpha depending on RPM range (smoother at low RPM, faster at high RPM)
    float base;
    if (rpmRaw < 1200.0f) base = 0.04f;      // idle, very smooth
    else if (rpmRaw < 3000.0f) base = 0.12f; // mid RPM
    else base = 0.20f;                      // high RPM, faster updates
    return base;                       
}

void IRAM_ATTR tachISR(void* arg) {
    uint64_t now = esp_timer_get_time();
    uint64_t dt = now - lastTachUs;
    if (dt < RPM_MIN_PERIOD) return;
    portENTER_CRITICAL_ISR(&tachMux);
    periodBuffer[periodIndex] = dt;
    periodIndex = (periodIndex + 1) % PERIOD_AVG_SAMPLES;
    tachPeriodUs = dt;   // store last good period
    lastTachUs = now;
    lastPulseMs = now / 1000;
    portEXIT_CRITICAL_ISR(&tachMux);
}

void tach_init() {
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_POSEDGE;
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pin_bit_mask = (1ULL << TACH_GPIO);
    io_conf.pull_up_en = 0;
    gpio_config(&io_conf);

    gpio_install_isr_service(0);
    gpio_isr_handler_add(TACH_GPIO, tachISR, NULL);
}

void tach_task(void *arg) {
    const TickType_t delay = pdMS_TO_TICKS(TACH_UPDATE_DELAY);

    static int rejectStreak = 0;

    while (true) {
        float rpmRaw = 0.0f;
        int count = 0;

        float lastValid = (rpmLastRaw > 500.0f) ? rpmLastRaw :
                          (rpmFiltered > 500.0f ? rpmFiltered : 1000.0f);

        portENTER_CRITICAL(&tachMux);

        for (int i = 0; i < PERIOD_AVG_SAMPLES; i++) {

            if (periodBuffer[i] > 0) {

                float rpm =
                    60000000.0f /
                    (periodBuffer[i] * PULSES_PER_REV);

                float tolerance;

                if (lastValid < 1500.0f)
                    tolerance = 0.40f;
                else if (lastValid < 4000.0f)
                    tolerance = 0.25f;
                else
                    tolerance = 0.18f;

                // If we've rejected too long, relax the filter
                if (rejectStreak > 40)
                    tolerance *= 2.0f;

                if (fabsf(rpm - lastValid) < lastValid * tolerance) {
                    rpmRaw += rpm;
                    count++;
                }
            }
        }

        portEXIT_CRITICAL(&tachMux);

        if (count > 0) {
            rpmRaw /= count;
            rejectStreak = 0;
        } else {
            rejectStreak++;
            rpmRaw = rpmFiltered;
        }

        rpmLastRaw = rpmRaw;

        uint64_t nowMs = esp_timer_get_time() / 1000;

        if (nowMs - lastPulseMs > RPM_TIMEOUT_MS) {
            rpmFiltered = 0.0f;
        }
        else {

            float alpha;

            if (rpmRaw < 1200.0f)       alpha = 0.05f;
            else if (rpmRaw < 3000.0f)  alpha = 0.12f;
            else if (rpmRaw < 6000.0f)  alpha = 0.20f;
            else                        alpha = 0.30f;

            if (rpmFiltered == 0.0f)
                rpmFiltered = rpmRaw;
            else
                rpmFiltered += alpha * (rpmRaw - rpmFiltered);
        }

        rpmNow = rpmFiltered;

        vTaskDelay(delay);
    }
}


static void update_value_label(lv_obj_t *label, const char *value)
{
    if (strcmp(lv_label_get_text(label), value) != 0) {
        lv_label_set_text(label, value);
    }
}

static void gauge_timer(lv_timer_t *timer)
{
    (void)timer;

    char value[16];
    snprintf(value, sizeof(value), "%.1f", g_gauge_data.boost_psi);
    update_value_label(ui_label_boost_value, value);
    lv_arc_set_value(ui_boost_arc, (int)lroundf(g_gauge_data.boost_psi));

    snprintf(value, sizeof(value), "%.1f", g_gauge_data.afr);
    update_value_label(ui_label_afr_value, value);

    snprintf(value, sizeof(value), "%.1f", g_gauge_data.oil_pressure_psi);
    update_value_label(ui_label_oil_pressure_value, value);

    snprintf(value, sizeof(value), "%.0f", g_gauge_data.oil_temp_f);
    update_value_label(ui_label_oil_temp_value, value);
}

//------------------------------------------------------------------------//



float resistance_to_F(float R) {
    if (R >= sensorR[0]) return tempF[0];
    if (R <= sensorR[TEMP_SENSOR_TABLE_SIZE - 1]) return tempF[TEMP_SENSOR_TABLE_SIZE - 1];

    for (int i = 0; i < TEMP_SENSOR_TABLE_SIZE - 1; i++) {
        if (R <= sensorR[i] && R >= sensorR[i+1]) {
            float t = tempF[i] + (sensorR[i] - R) * (tempF[i+1] - tempF[i]) / (sensorR[i] - sensorR[i+1]);
            return t; 
        }
    }
    return tempF[0];
}

float voltage_to_psi(float v) {

    // Below first threshold → clamp to 0 PSI
    if (v <= Vpts[0]) return 0.0f;
    // Above last threshold → clamp to max
    if (v >= Vpts[4]) return PSIpts[4];

    // Find segment and linearly interpolate
    for (int i = 0; i < 4; i++) {
        if (v < Vpts[i+1]) {
            float t = (v - Vpts[i]) / (Vpts[i+1] - Vpts[i]);
            return PSIpts[i] + t * (PSIpts[i+1] - PSIpts[i]);
        }
    }
    return 0.0f;
}

static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;

    for (int i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    return crc;
}


void save_miles_task(void *arg){
    while (1){
        odometer_periodic_save();
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}


//------------------------------ADC_UART---------------------------------------//
static void adc_global_init(void) {
    adc1_config_width(ADC_WIDTH);

    // ADC1 channels
    adc1_config_channel_atten(WATER_TEMP_ADC_CHANNEL, ADC_ATTEN_DB_11);
    adc1_config_channel_atten(OIL_TEMP_ADC_CHANNEL, ADC_ATTEN_DB_11);
    adc1_config_channel_atten(OIL_PRESSURE_ADC_CHANNEL, ADC_ATTEN_DB_11);
    adc1_config_channel_atten(FUEL_PRESSURE_ADC_CHANNEL, ADC_ATTEN_DB_11);
    adc1_config_channel_atten(AFR_ADC_CHANNEL, ADC_ATTEN_DB_11);
    

    // ADC2 channels
    adc2_config_channel_atten(BOOST_ADC_CHANNEL, ADC_ATTEN_DB_11);
    adc2_config_channel_atten(FUEL_ADC_CHANNEL, ADC_ATTEN_DB_11);

    ESP_LOGI("ADC", "ADC Global Init Complete");
}

uint32_t sample_sum_adc1(adc1_channel_t adc_channel, int samples){
    uint32_t sum = 0;
    for (int i = 0; i < samples; i++) {
        sum += adc1_get_raw(adc_channel);
    }
    return sum / samples;
}

uint32_t sample_sum_adc2(adc2_channel_t adc_channel, int samples){
    uint32_t sum = 0;
    int raw = 0;

    for (int i = 0; i < samples; i++) {
        adc2_get_raw(adc_channel, ADC_WIDTH, &raw);
        sum += raw;
    }

    return sum / samples;
}

static void adc_task(void *arg) {
    int64_t last_temp_ms     = 0;
    int64_t last_pressure_ms = 0;
    int64_t last_afr_ms      = 0;
    int64_t last_fuel_ms     = 0;
    int64_t last_tx_ms       = 0;
    boot_time_ms = esp_timer_get_time() / 1000;
    static float water_filtered = -1;
    static float oil_filtered = -1;
    static float oil_press_filtered = -1;
    static float fuel_press_filtered = -1;
    static float fuel_filtered = 0.0f;
    static bool fuel_initialized = false;
    static bool fuel_ever_valid = false;


    while (1) {
        int64_t now_ms = esp_timer_get_time() / 1000;

        // ---------- Temperature Update ---------- //
        if (now_ms - last_temp_ms >= TEMP_UPDATE_DELAY) {
            last_temp_ms = now_ms;

            // Water temp (ADC1)
            //int raw_water = adc1_get_raw(WATER_TEMP_ADC_CHANNEL);
            int raw_water = sample_sum_adc1(WATER_TEMP_ADC_CHANNEL, FILTER_SAMPLES_DEFAULT);
            float R_water = read_temp_resistance(raw_water);

            // Oil temp (ADC1)
            int raw_oil = sample_sum_adc1(OIL_TEMP_ADC_CHANNEL, FILTER_SAMPLES_DEFAULT);
            float R_oil = read_temp_resistance(raw_oil);

            float water_new = resistance_to_F(R_water);
            float oil_new   = resistance_to_F(R_oil);

            if (water_filtered < 0) water_filtered = water_new;
            if (oil_filtered   < 0) oil_filtered   = oil_new;

            water_filtered = water_filtered * 0.95f + water_new * 0.05f;
            oil_filtered   = oil_filtered   * 0.95f + oil_new   * 0.05f;

            g_gauge_data.water_temp_f = water_filtered;
            g_gauge_data.oil_temp_f   = oil_filtered;
        }

        // ---------- Pressure Update ---------- //
        if (now_ms - last_pressure_ms >= PRESSURE_UPDATE_DELAY) {
            last_pressure_ms = now_ms;

            // Oil pressure (ADC1)
            //int raw_oil_press = adc1_get_raw(OIL_PRESSURE_ADC_CHANNEL);
            float raw_oil_press = sample_sum_adc1(OIL_PRESSURE_ADC_CHANNEL, FILTER_SAMPLES_DEFAULT);
            float voltage_oil = ((float)raw_oil_press / 4095.0f) * ADC_VREF;

            // Fuel pressure (ADC1)
            //int raw_fuel_press = adc1_get_raw(FUEL_PRESSURE_ADC_CHANNEL);
            int raw_fuel_press = sample_sum_adc1(FUEL_PRESSURE_ADC_CHANNEL, FILTER_SAMPLES_DEFAULT);
            float voltage_fuel = ((float)raw_fuel_press / 4095.0f) * ADC_VREF;
    

            float oil_press_new = voltage_to_psi(voltage_oil * OIL_FUEL_DIVIDER_SCALE);
            float fuel_press_new = voltage_to_psi(voltage_fuel * OIL_FUEL_DIVIDER_SCALE);

            if (oil_press_filtered < 0) oil_press_filtered = oil_press_new;
            if (fuel_press_filtered < 0) fuel_press_filtered = fuel_press_new;

            oil_press_filtered =
                oil_press_filtered + oil_fuel_pressure_alpha * (oil_press_new - oil_press_filtered);

            fuel_press_filtered =
                fuel_press_filtered + oil_fuel_pressure_alpha * (fuel_press_new - fuel_press_filtered);


            g_gauge_data.fuel_pressure_psi = fuel_press_filtered;
            g_gauge_data.oil_pressure_psi = oil_press_filtered;

            // ---------- Boost pressure (ADC2) ----------
            int raw_boost;
            adc2_get_raw(BOOST_ADC_CHANNEL, ADC_WIDTH, &raw_boost);
            float voltage_boost = ((float)raw_boost / 4095.0f) * ADC_VREF;
            // Undo any voltage divider if present
            float sensor_voltage = voltage_boost / BOOST_DIVIDER_SCALE;
            // Prosport sender scales ~1V @ 0 PSI to ~4V @ ~43.5 PSI
            float pressure_psi = (sensor_voltage - BOOST_ZERO_OFFSET) * 14.5f;
            pressure_psi += BOOST_OFFSET;
            // Clamp to realistic limits
            if (pressure_psi < -15.0f) pressure_psi = -15.0f;
            if (pressure_psi > 45.0f)  pressure_psi = 45.0f;
            //Simple EMA filter
            static float boost_filtered = 0.0f;
            boost_filtered = boost_filtered * (1 - BOOST_FILTER_ALPHA)
                            + pressure_psi * BOOST_FILTER_ALPHA;
            g_gauge_data.boost_psi = boost_filtered;

        }

        // ---------- Wideband AFR (ADC2) ---------- //
        if (now_ms - last_afr_ms >= AFR_UPDATE_DELAY) { 
            last_afr_ms = now_ms; 
            int raw_afr = sample_sum_adc1(AFR_ADC_CHANNEL, FILTER_SAMPLES_DEFAULT);
            float adc_voltage = ((float)raw_afr / 4095.0f) * ADC_VREF; 
            // Undo voltage divider to get actual AEM output voltage 
            float wb_voltage = adc_voltage * AFR_DIVIDER_GAIN; 
            // Apply AEM linear scaling (Page 11) 
            float afr = (2.3750f * wb_voltage) + 7.3125f;
            afr += AFR_OFFSET;
            // Optional clamp for sanity 
            if (afr < 7.0f) afr = 7.0f; 
            if (afr > 22.0f) afr = 22.0f; 
            // Simple EMA filter 
            static float afr_filtered = 14.7f; 
            afr_filtered = afr_filtered + AFR_FILTER_ALPHA * (afr - afr_filtered); 
            g_gauge_data.afr = afr_filtered;
        }

        // ---------- Fuel Gauge Update ----------
        if (now_ms - last_fuel_ms >= FUEL_UPDATE_PERIOD) {
            last_fuel_ms = now_ms;

            float avg_raw = sample_sum_adc2(FUEL_ADC_CHANNEL, FILTER_SAMPLES_DEFAULT);
            float vFuel = (avg_raw * ADC_VREF) / ADC_MAX;

            bool fuelSettled =
                (now_ms - boot_time_ms) > BOOT_SETTLE_MS;

            bool fuelValid = fuelSettled && (vFuel <= 3.29f);

            if (fuelValid) {

                float new_pct = fuel_pct_from_voltage(vFuel);

                // Initialize once
                if (!fuel_initialized) {
                    fuel_filtered = new_pct;
                    fuel_initialized = true;
                }

                float alpha;

                if (new_pct < fuel_filtered) {
                    // Tank dropping → respond faster
                    alpha = 0.20f;   // 20% per second
                } else {
                    // Tank rising (slosh / incline) → respond slowly
                    alpha = 0.10f;   // 10% per second
                }

                fuel_filtered += alpha * (new_pct - fuel_filtered);

                fuel_percent = fuel_filtered; 
                g_gauge_data.fuel_level_pct = fuel_percent;

                fuel_ever_valid = true;

            } else {

                if (!fuel_ever_valid) {
                    fuel_percent = 0;
                    g_gauge_data.fuel_level_pct = 0;
                }

                ESP_LOGW(TAG_FUEL, "Fuel invalid V=%.3f", vFuel);
            }
        }
        if (now_ms - last_tx_ms >= 20) {
            last_tx_ms = now_ms;
            static uint8_t seq = 0;
            uint8_t buf[GAUGE_PKT_LEN];

            buf[0] = GAUGE_PKT_SOF;
            buf[1] = seq++;

            gauge_payload_t *p = (gauge_payload_t *)&buf[2];

            p->oil_temp      = (uint16_t)(g_gauge_data.oil_temp_f * 10.0f);
            p->water_temp    = (uint16_t)(g_gauge_data.water_temp_f * 10.0f);
            p->oil_pressure  = (uint16_t)(g_gauge_data.oil_pressure_psi * 10.0f);
            p->fuel_pressure = (uint16_t)(g_gauge_data.fuel_pressure_psi * 10.0f);
            p->fuel_level    = (uint16_t)(g_gauge_data.fuel_level_pct * 10.0f);
            p->afr           = (uint16_t)(g_gauge_data.afr * 10.0f);
            p->boost         = (int16_t)(g_gauge_data.boost_psi * 10.0f);
            
            p->lap_time_ms  = 0;
            p->lap_delta_ms = 0;

            uint16_t crc = crc16_ccitt(&buf[1], GAUGE_PKT_LEN - 3);
            memcpy(&buf[GAUGE_PKT_LEN - 2], &crc, 2);

            uart_write_bytes(UART_PORT, buf, GAUGE_PKT_LEN);
            uart_write_bytes(UART1_PORT, buf, GAUGE_PKT_LEN);
        }

        // Optional logging
        #if ENABLE_LOGS
            ESP_LOGI(TAG_FUEL,
                    "Fuel:  %%=%u",
                    fuel_percent);
            ESP_LOGI(TAG_TEMP,
                    "Water: %.1fF  Oil: %.1fF",
                    g_gauge_data.water_temp_f,
                    g_gauge_data.oil_temp_f);
            ESP_LOGI(TAG_PRESSURE,
                    "Oil PSI: %.2f  Fuel PSI: %.2f Boost PSI: %.2f ",
                    g_gauge_data.oil_pressure_psi,
                    g_gauge_data.fuel_pressure_psi,
                    g_gauge_data.boost_psi);
            ESP_LOGI(TAG_AFR,
                    "AFR: %.2f",
                    g_gauge_data.afr);
        #endif

        vTaskDelay(pdMS_TO_TICKS(ADC_UPDATE_PERIOD_MS));
    }
}


static void uart_init(uart_port_t uart_num, int txPin, int rxPin, int bufSize, int baud) {
    uart_config_t cfg = {
        .baud_rate = baud,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT 
    };

    ESP_ERROR_CHECK(uart_driver_install(
        uart_num,
        bufSize,   // TX buffer
        0,         // RX buffer
        0,
        NULL,
        0
    ));

    ESP_ERROR_CHECK(uart_param_config(uart_num, &cfg));

    ESP_ERROR_CHECK(uart_set_pin(
        uart_num,
        txPin,
        rxPin,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    ));
}

static void can_mapping_task(void *arg){
    int64_t last_tx_ms  = 0;
    int64_t last_odo_ms = 0;

    while (1){
        int64_t now_ms = esp_timer_get_time() / 1000;

        // ---------- Drivetrain ----------
        rpmNow = can_data.rpm;

        // CAN speed usually in KPH
        g_speed_mph = can_data.speed * 0.621371f;

        // ---------- Odometer ----------
        if (now_ms - last_odo_ms >= 1000){
            last_odo_ms = now_ms;

            float speed_kph = can_data.speed;

            // meters per second
            float meters_per_sec = speed_kph / 3.6f;

            uint32_t whole = (uint32_t)meters_per_sec;

            if (whole > 0)
                odometer_add_meters(whole);
        }

        // ---------- Gauge data ----------
        g_gauge_data.water_temp_f     = can_data.coolant_temp;
        g_gauge_data.oil_temp_f       = can_data.oil_temp;
        g_gauge_data.oil_pressure_psi = can_data.oil_pressure;
        g_gauge_data.afr = can_data.air_fuel_ratio;
        g_gauge_data.boost_psi = can_data.boost;
        g_gauge_data.fuel_comp = can_data.fuel_comp;
        

        // ---------- UART TX ----------
        if (now_ms - last_tx_ms >= 20){
            last_tx_ms = now_ms;

            static uint8_t seq = 0;
            uint8_t buf[GAUGE_PKT_LEN];

            buf[0] = GAUGE_PKT_SOF;
            buf[1] = seq++;

            gauge_payload_t *p = (gauge_payload_t *)&buf[2];

            p->oil_temp      = (uint16_t)(g_gauge_data.oil_temp_f * 10.0f);
            p->water_temp    = (uint16_t)(g_gauge_data.water_temp_f * 10.0f);
            p->oil_pressure  = (uint16_t)(g_gauge_data.oil_pressure_psi * 10.0f);
            p->fuel_pressure = (uint16_t)(g_gauge_data.fuel_pressure_psi * 10.0f);
            p->fuel_level    = (uint16_t)(g_gauge_data.fuel_level_pct * 10.0f);
            p->afr           = (uint16_t)(g_gauge_data.afr * 10.0f);
            p->boost         = (int16_t)(g_gauge_data.boost_psi * 10.0f);

            p->lap_time_ms  = 0;
            p->lap_delta_ms = 0;

            uint16_t crc = crc16_ccitt(&buf[1], GAUGE_PKT_LEN - 3);
            memcpy(&buf[GAUGE_PKT_LEN - 2], &crc, 2);

            uart_write_bytes(UART_PORT, buf, GAUGE_PKT_LEN);
            uart_write_bytes(UART1_PORT, buf, GAUGE_PKT_LEN);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}


//------------------------------------------------------------------------//

void cluster_app_start(void) {
    adc_global_init();
    odometer_init();

    ui_init();
    lv_timer_create(gauge_timer, 10, NULL);

    uart_init(UART_PORT, UART_TX_PIN, UART_PIN_NO_CHANGE, UART_TX_BUF_SIZE, UART_BAUD_RATE); 
    uart_init(UART1_PORT, UART1_TX_PIN, UART_PIN_NO_CHANGE, UART_TX_BUF_SIZE, UART_BAUD_RATE); 
    if (SENSOR_SOURCE == SENSOR_SOURCE_CAN){
        canbus_init();
        xTaskCreatePinnedToCore(canbus_task,"can_rx",4096,NULL,10,NULL,0);
        xTaskCreatePinnedToCore(can_mapping_task,"can_mapping_task",4096,NULL,10,NULL,1);
    } else {
        tach_init();
        xTaskCreatePinnedToCore(tach_task, "tach_task", 4096, NULL, 10, NULL, 0);
        xTaskCreatePinnedToCore(adc_task, "adc_uart_task", 4096, NULL, 5, NULL, 0);
    }

    xTaskCreatePinnedToCore(save_miles_task, "save_miles_task", 4096, NULL, 4, NULL, 0);

}
