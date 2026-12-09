#include "touch_bsp.h"

#include "driver/i2c.h"

#include <stddef.h>

// FT3168 is connected to the dedicated I2C bus on the display board.
#define TOUCH_I2C_PORT I2C_NUM_0
#define TOUCH_SCL_PIN GPIO_NUM_48
#define TOUCH_SDA_PIN GPIO_NUM_47
#define TOUCH_DISPLAY_WIDTH 466
#define TOUCH_DISPLAY_HEIGHT 466
#define TOUCH_I2C_ADDRESS 0x38
#define TOUCH_I2C_TIMEOUT_TICKS 1000

static esp_err_t write_register(uint8_t reg, uint8_t value)
{
    // The controller expects the register address before the value.
    const uint8_t command[] = {reg, value};
    return i2c_master_write_to_device(TOUCH_I2C_PORT, TOUCH_I2C_ADDRESS,
                                      command, sizeof(command),
                                      TOUCH_I2C_TIMEOUT_TICKS);
}

static esp_err_t read_registers(uint8_t reg, uint8_t *data, size_t length)
{
    // Write the register address, then read its bytes in one I2C transaction.
    return i2c_master_write_read_device(TOUCH_I2C_PORT, TOUCH_I2C_ADDRESS,
                                        &reg, 1, data, length,
                                        TOUCH_I2C_TIMEOUT_TICKS);
}

esp_err_t touch_bsp_init(void)
{
    // Configure the ESP32-S3 I2C master and put the touch controller in normal mode.
    const i2c_config_t config = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = TOUCH_SDA_PIN,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_io_num = TOUCH_SCL_PIN,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 600 * 1000,
    };

    esp_err_t err = i2c_param_config(TOUCH_I2C_PORT, &config);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_driver_install(TOUCH_I2C_PORT, config.mode, 0, 0, 0);
    if (err != ESP_OK) {
        return err;
    }

    // Register 0x00 selects the controller's normal operating mode.
    return write_register(0x00, 0x00);
}

esp_err_t touch_bsp_read(uint16_t *x, uint16_t *y, bool *pressed)
{
    if (x == NULL || y == NULL || pressed == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    *pressed = false;
    uint8_t touch_count = 0;
    // Register 0x02 reports how many contacts are currently on the screen.
    esp_err_t err = read_registers(0x02, &touch_count, sizeof(touch_count));
    if (err != ESP_OK) {
        return err;
    }
    if (touch_count == 0) {
        return ESP_OK;
    }

    // Register 0x03 contains two 12-bit coordinates, high nibble first.
    uint8_t coordinates[4];
    err = read_registers(0x03, coordinates, sizeof(coordinates));
    if (err != ESP_OK) {
        return err;
    }

    *x = ((uint16_t)(coordinates[0] & 0x0FU) << 8) | coordinates[1];
    *y = ((uint16_t)(coordinates[2] & 0x0FU) << 8) | coordinates[3];

    if (*x >= TOUCH_DISPLAY_WIDTH) {
        *x = TOUCH_DISPLAY_WIDTH - 1;
    }
    if (*y >= TOUCH_DISPLAY_HEIGHT) {
        *y = TOUCH_DISPLAY_HEIGHT - 1;
    }

    *pressed = true;
    return ESP_OK;
}
