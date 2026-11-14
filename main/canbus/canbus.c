#include "canbus.h"

#include "driver/twai.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"


static const char *TAG = "CANBUS";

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

        case 0x107: // Motor_04: oil pressure in bar; charge pressure in bar
            can_data.oil_pressure_psi =
                extract_little_endian(data, 16, 8) * (0.04f * BAR_TO_PSI);
            can_data.boost_psi = (
                extract_little_endian(data, 39, 9) * 0.01f - ATMOSPHERIC_PRESSURE_BAR
            ) * BAR_TO_PSI;
            break;

        case 0x640: { // Motor_07: oil and coolant temperatures in Celsius
            int32_t oil_temp_c = (int32_t)extract_little_endian(data, 16, 8) - 60;
            uint32_t coolant_temp_raw = extract_little_endian(data, 24, 8);
            can_data.oil_temp_f = oil_temp_c * 1.8f + 32.0f;
            can_data.coolant_temp_f = (coolant_temp_raw * 0.75f - 48.0f) * 1.8f + 32.0f;
            break;
        }
    }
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
    twai_message_t message;

    while (1){
        if (twai_receive(&message, pdMS_TO_TICKS(10)) == ESP_OK){
            if (!message.extd && !message.rtr) {
                process_can_frame(message.identifier, message.data, message.data_length_code);
            }
        }
    }
}