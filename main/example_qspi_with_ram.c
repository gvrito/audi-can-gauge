#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "lvgl.h"
#include "esp_lcd_sh8601.h"
#include "boot/boot_screen.h"
#include "cluster_app.h"
#include "read_lcd_id_bsp.h"
#include "touch_bsp.h"

#define LCD_SPI_HOST SPI2_HOST
#define LCD_ROTATE_90
#define LCD_CONTROLLER_SH8601 0x86
#define LCD_CONTROLLER_CO5300 0xFF

#define LCD_BACKLIGHT_ON_LEVEL 1
#define LCD_BACKLIGHT_OFF_LEVEL (!LCD_BACKLIGHT_ON_LEVEL)
#define LCD_BACKLIGHT_GPIO (-1)

#define LCD_CHIP_SELECT_GPIO GPIO_NUM_9
#define LCD_CLOCK_GPIO GPIO_NUM_10
#define LCD_DATA0_GPIO GPIO_NUM_11
#define LCD_DATA1_GPIO GPIO_NUM_12
#define LCD_DATA2_GPIO GPIO_NUM_13
#define LCD_DATA3_GPIO GPIO_NUM_14
#define LCD_RESET_GPIO GPIO_NUM_21

#define LCD_WIDTH 466
#define LCD_HEIGHT 466
#define LCD_DRAW_BUFFER_HEIGHT LCD_HEIGHT
#define LVGL_TICK_PERIOD_MS 2
#define LVGL_TASK_MAX_DELAY_MS 500
#define LVGL_TASK_MIN_DELAY_MS 1
#define LVGL_TASK_STACK_SIZE (4 * 1024)
#define LVGL_TASK_PRIORITY 2

#if CONFIG_LV_COLOR_DEPTH == 32
#define LCD_BITS_PER_PIXEL 24
#elif CONFIG_LV_COLOR_DEPTH == 16
#define LCD_BITS_PER_PIXEL 16
#endif

static const char *TAG = "display";
static uint8_t lcd_controller_id;
static SemaphoreHandle_t lvgl_mutex;
static lv_disp_draw_buf_t display_draw_buffer;
static lv_disp_drv_t display_driver;

// Each panel controller needs its own power-on and display-on command sequence.
static const sh8601_lcd_init_cmd_t sh8601_init_commands[] = {
    {0x11, (uint8_t[]){0x00}, 0, 120},
    {0x44, (uint8_t[]){0x01, 0xD1}, 2, 0},
    {0x35, (uint8_t[]){0x00}, 1, 0},
    {0x53, (uint8_t[]){0x20}, 1, 10},
    {0x51, (uint8_t[]){0x00}, 1, 10},
    {0x29, (uint8_t[]){0x00}, 0, 10},
    {0x51, (uint8_t[]){0xFF}, 1, 0},
};

static const sh8601_lcd_init_cmd_t co5300_init_commands[] = {
    {0x11, (uint8_t[]){0x00}, 0, 80},
    {0xC4, (uint8_t[]){0x80}, 1, 0},
    {0x53, (uint8_t[]){0x20}, 1, 1},
    {0x63, (uint8_t[]){0xFF}, 1, 1},
    {0x51, (uint8_t[]){0x00}, 1, 1},
    {0x29, (uint8_t[]){0x00}, 0, 10},
    {0x51, (uint8_t[]){0xFF}, 1, 0},
};

static bool notify_flush_complete(esp_lcd_panel_io_handle_t panel_io,
                                  esp_lcd_panel_io_event_data_t *event_data,
                                  void *user_context)
{
    (void)panel_io;
    (void)event_data;

    // Tell LVGL that the asynchronous SPI transfer has finished using this buffer.
    lv_disp_drv_t *driver = user_context;
    lv_disp_flush_ready(driver);
    return false;
}

static void display_flush(lv_disp_drv_t *driver, const lv_area_t *area,
                          lv_color_t *color_map)
{
    esp_lcd_panel_handle_t panel = driver->user_data;
    // The CO5300 glass starts its visible area six columns after the SH8601 origin.
    const int horizontal_offset = lcd_controller_id == LCD_CONTROLLER_SH8601 ? 0 : 0x06;
    const int x_start = area->x1 + horizontal_offset;
    const int x_end = area->x2 + horizontal_offset;

#if LCD_BITS_PER_PIXEL == 24
    // LVGL stores 32-bit colors; the panel accepts packed RGB bytes.
    uint8_t *destination = (uint8_t *)color_map;
    uint8_t first_blue = color_map[0].ch.blue;
    *destination++ = color_map[0].ch.red;
    *destination++ = color_map[0].ch.green;
    *destination++ = first_blue;

    uint16_t pixel_count = (x_end - x_start + 1) * (area->y2 - area->y1 + 1);
    for (uint16_t pixel = 1; pixel < pixel_count; pixel++) {
        *destination++ = color_map[pixel].ch.red;
        *destination++ = color_map[pixel].ch.green;
        *destination++ = color_map[pixel].ch.blue;
    }
#endif

    esp_lcd_panel_draw_bitmap(panel, x_start, area->y1, x_end + 1,
                              area->y2 + 1, color_map);
}

static void round_display_area(lv_disp_drv_t *driver, lv_area_t *area)
{
    (void)driver;

    // QSPI writes are aligned to two-pixel boundaries; expand the area outward.
    uint16_t x_start = area->x1;
    uint16_t x_end = area->x2;
    uint16_t y_start = area->y1;
    uint16_t y_end = area->y2;

    area->x1 = (x_start >> 1) << 1;
    area->y1 = (y_start >> 1) << 1;
    area->x2 = ((x_end >> 1) << 1) + 1;
    area->y2 = ((y_end >> 1) << 1) + 1;
}

static void read_touch_input(lv_indev_drv_t *driver, lv_indev_data_t *data)
{
    (void)driver;
    static bool error_already_logged;
    uint16_t x = 0;
    uint16_t y = 0;
    bool pressed = false;

    // A disconnected controller should not flood the log on every LVGL poll.
    esp_err_t err = touch_bsp_read(&x, &y, &pressed);
    if (err != ESP_OK) {
        if (!error_already_logged) {
            ESP_LOGW(TAG, "Touch read failed: %s", esp_err_to_name(err));
            error_already_logged = true;
        }
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }
    error_already_logged = false;

    if (pressed) {
        data->point.x = x;
        data->point.y = y;
        data->state = LV_INDEV_STATE_PRESSED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

static void increment_lvgl_tick(void *arg)
{
    (void)arg;
    lv_tick_inc(LVGL_TICK_PERIOD_MS);
}

static bool lock_lvgl(int timeout_ms)
{
    assert(lvgl_mutex != NULL);

    // Once the LVGL task is running, this mutex prevents simultaneous LVGL calls.
    TickType_t timeout_ticks = timeout_ms == -1
                                   ? portMAX_DELAY
                                   : pdMS_TO_TICKS(timeout_ms);
    return xSemaphoreTake(lvgl_mutex, timeout_ticks) == pdTRUE;
}

static void unlock_lvgl(void)
{
    assert(lvgl_mutex != NULL);
    xSemaphoreGive(lvgl_mutex);
}

static void lvgl_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Starting LVGL task");

    // Let LVGL choose the next wake-up, then keep the sleep within safe bounds.
    uint32_t delay_ms = LVGL_TASK_MAX_DELAY_MS;
    while (true) {
        if (lock_lvgl(-1)) {
            delay_ms = lv_timer_handler();
            unlock_lvgl();
        }

        if (delay_ms > LVGL_TASK_MAX_DELAY_MS) {
            delay_ms = LVGL_TASK_MAX_DELAY_MS;
        } else if (delay_ms < LVGL_TASK_MIN_DELAY_MS) {
            delay_ms = LVGL_TASK_MIN_DELAY_MS;
        }
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }
}

static esp_lcd_panel_handle_t initialize_lcd_panel(void)
{
#if LCD_BACKLIGHT_GPIO >= 0
    ESP_LOGI(TAG, "Turning off LCD backlight during initialization");
    const gpio_config_t backlight_config = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = 1ULL << LCD_BACKLIGHT_GPIO,
    };
    ESP_ERROR_CHECK(gpio_config(&backlight_config));
    ESP_ERROR_CHECK(gpio_set_level(LCD_BACKLIGHT_GPIO, LCD_BACKLIGHT_OFF_LEVEL));
#endif

    // Bring up the bus first, then attach the panel IO and panel driver.
    ESP_LOGI(TAG, "Initializing QSPI bus");
    const spi_bus_config_t bus_config = SH8601_PANEL_BUS_QSPI_CONFIG(
        LCD_CLOCK_GPIO, LCD_DATA0_GPIO, LCD_DATA1_GPIO, LCD_DATA2_GPIO,
        LCD_DATA3_GPIO, LCD_WIDTH * LCD_HEIGHT * LCD_BITS_PER_PIXEL / 8);
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_SPI_HOST, &bus_config, SPI_DMA_CH_AUTO));

    ESP_LOGI(TAG, "Creating LCD panel connection");
    esp_lcd_panel_io_handle_t panel_io = NULL;
    const esp_lcd_panel_io_spi_config_t io_config_template =
        SH8601_PANEL_IO_QSPI_CONFIG(LCD_CHIP_SELECT_GPIO,
                                    notify_flush_complete, &display_driver);
    esp_lcd_panel_io_spi_config_t io_config = io_config_template;
    // The draw buffers live in PSRAM, so allow the LCD driver to DMA from them.
    io_config.flags.psram_dma_direct = true;

    sh8601_vendor_config_t vendor_config = {
        .flags = {.use_qspi_interface = 1},
    };
    const esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = LCD_RESET_GPIO,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = LCD_BITS_PER_PIXEL,
        .vendor_config = &vendor_config,
    };

    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(
        (esp_lcd_spi_bus_handle_t)LCD_SPI_HOST, &io_config, &panel_io));

    // Unknown IDs use the existing CO5300 initialization as the fallback.
    bool is_sh8601 = lcd_controller_id == LCD_CONTROLLER_SH8601;
    vendor_config.init_cmds = is_sh8601 ? sh8601_init_commands : co5300_init_commands;
    vendor_config.init_cmds_size = is_sh8601
        ? sizeof(sh8601_init_commands) / sizeof(sh8601_init_commands[0])
        : sizeof(co5300_init_commands) / sizeof(co5300_init_commands[0]);

    esp_lcd_panel_handle_t panel = NULL;
    ESP_LOGI(TAG, "Initializing %s panel driver", is_sh8601 ? "SH8601" : "CO5300");
    ESP_ERROR_CHECK(esp_lcd_new_panel_sh8601(panel_io, &panel_config, &panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel, true));

#if LCD_BACKLIGHT_GPIO >= 0
    ESP_ERROR_CHECK(gpio_set_level(LCD_BACKLIGHT_GPIO, LCD_BACKLIGHT_ON_LEVEL));
#endif

    return panel;
}

static lv_disp_t *register_lvgl_display(esp_lcd_panel_handle_t panel)
{
    lv_init();

    // Two full-screen PSRAM buffers let LVGL prepare the next frame while
    // the display transfers the current one.
    // Allocate both complete frames in DMA-capable PSRAM for smooth page changes.
    size_t buffer_pixels = LCD_WIDTH * LCD_DRAW_BUFFER_HEIGHT;
    lv_color_t *buffer_1 = heap_caps_malloc(
        buffer_pixels * sizeof(lv_color_t),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    lv_color_t *buffer_2 = heap_caps_malloc(
        buffer_pixels * sizeof(lv_color_t),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    assert(buffer_1 != NULL && buffer_2 != NULL);
    lv_disp_draw_buf_init(&display_draw_buffer, buffer_1, buffer_2, buffer_pixels);

    lv_disp_drv_init(&display_driver);
    display_driver.hor_res = LCD_WIDTH;
    display_driver.ver_res = LCD_HEIGHT;
    display_driver.flush_cb = display_flush;
    display_driver.rounder_cb = round_display_area;
    display_driver.draw_buf = &display_draw_buffer;
    display_driver.user_data = panel;
#ifdef LCD_ROTATE_90
    display_driver.sw_rotate = 1;
    display_driver.rotated = LV_DISP_ROT_270;
#endif

    return lv_disp_drv_register(&display_driver);
}

static void register_touch_input(lv_disp_t *display)
{
    // LVGL will call this callback to translate FT3168 touches into pointer input.
    static lv_indev_drv_t input_driver;
    lv_indev_drv_init(&input_driver);
    input_driver.type = LV_INDEV_TYPE_POINTER;
    input_driver.disp = display;
    input_driver.read_cb = read_touch_input;
    lv_indev_drv_register(&input_driver);
}

static void start_lvgl_tick_timer(void)
{
    // LVGL uses this periodic tick for animations, timers, and input processing.
    const esp_timer_create_args_t timer_config = {
        .callback = increment_lvgl_tick,
        .name = "lvgl_tick",
    };
    esp_timer_handle_t timer = NULL;
    ESP_ERROR_CHECK(esp_timer_create(&timer_config, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, LVGL_TICK_PERIOD_MS * 1000));
}

void app_main(void)
{
    // Initialize hardware before starting LVGL, then show the boot screen while
    // the LVGL task runs; the gauge application is created after that short pause.
    lcd_controller_id = read_lcd_id();
    esp_lcd_panel_handle_t panel = initialize_lcd_panel();
    ESP_ERROR_CHECK(touch_bsp_init());
    lv_disp_t *display = register_lvgl_display(panel);
    register_touch_input(display);
    start_lvgl_tick_timer();

    lvgl_mutex = xSemaphoreCreateMutex();
    assert(lvgl_mutex != NULL);

    if (lock_lvgl(-1)) {
        boot_screen_create();
        boot_start();
        lv_refr_now(display);
        unlock_lvgl();
    }

    BaseType_t task_created = xTaskCreate(lvgl_task, "LVGL",
                                          LVGL_TASK_STACK_SIZE, NULL,
                                          LVGL_TASK_PRIORITY, NULL);
    configASSERT(task_created == pdPASS);

    vTaskDelay(pdMS_TO_TICKS(1000));

    ESP_LOGI(TAG, "Starting gauge application");
    if (lock_lvgl(-1)) {
        cluster_app_start();
        unlock_lvgl();
    }
}
