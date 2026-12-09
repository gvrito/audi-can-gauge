#include "read_lcd_id_bsp.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LCD_CS_PIN GPIO_NUM_9
#define LCD_CLOCK_PIN GPIO_NUM_10
#define LCD_DATA0_PIN GPIO_NUM_11
#define LCD_DATA1_PIN GPIO_NUM_12
#define LCD_DATA2_PIN GPIO_NUM_13
#define LCD_DATA3_PIN GPIO_NUM_14
#define LCD_RESET_PIN GPIO_NUM_21
#define LCD_GPIO_MASK ((1ULL << LCD_CS_PIN) | (1ULL << LCD_CLOCK_PIN) | \
                       (1ULL << LCD_DATA0_PIN) | (1ULL << LCD_DATA1_PIN) | \
                       (1ULL << LCD_DATA2_PIN) | (1ULL << LCD_DATA3_PIN) | \
                       (1ULL << LCD_RESET_PIN))

static const char *TAG = "lcd_model";

static void configure_data_pin(gpio_mode_t mode)
{
    // The same LCD data pin changes direction while the panel sends its ID.
    const gpio_config_t config = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = mode,
        .pin_bit_mask = 1ULL << LCD_DATA0_PIN,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&config));
}

static void initialize_lcd_id_pins(void)
{
    const gpio_config_t config = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = LCD_GPIO_MASK,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&config));
}

static void send_bitbang_byte(uint8_t value)
{
    // Send most-significant bit first while manually toggling the display clock.
    for (uint8_t bit = 0; bit < 8; bit++) {
        gpio_set_level(LCD_DATA0_PIN, (value & 0x80U) != 0);
        value <<= 1;
        gpio_set_level(LCD_CLOCK_PIN, 0);
        gpio_set_level(LCD_CLOCK_PIN, 1);
    }
}

static void send_read_register_command(uint8_t register_address)
{
    // The panel's ID command uses its single data line as a slow SPI bus.
    // 0x03 starts a read; the remaining bytes select the register and dummy cycle.
    send_bitbang_byte(0x03);
    send_bitbang_byte(0x00);
    send_bitbang_byte(register_address);
    send_bitbang_byte(0x00);
}

static uint8_t read_bitbang_byte(void)
{
    uint8_t value = 0;

    // Turn the data pin around to input for each bit, then restore output mode.
    for (uint8_t bit = 0; bit < 8; bit++) {
        gpio_set_level(LCD_CLOCK_PIN, 0);
        configure_data_pin(GPIO_MODE_INPUT);
        esp_rom_delay_us(1);
        value = (uint8_t)((value << 1) | gpio_get_level(LCD_DATA0_PIN));
        configure_data_pin(GPIO_MODE_OUTPUT);
        gpio_set_level(LCD_CLOCK_PIN, 1);
        esp_rom_delay_us(1);
    }

    return value;
}

uint8_t read_lcd_id(void)
{
    initialize_lcd_id_pins();

    // Reset the panel with the required 120 ms settling periods before reading 0xDA.
    gpio_set_level(LCD_RESET_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(120));
    gpio_set_level(LCD_RESET_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(120));
    gpio_set_level(LCD_RESET_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(120));

    send_read_register_command(0xDA);
    uint8_t panel_id = read_bitbang_byte();
    ESP_LOGI(TAG, "Panel ID: 0x%02X", panel_id);
    return panel_id;
}
