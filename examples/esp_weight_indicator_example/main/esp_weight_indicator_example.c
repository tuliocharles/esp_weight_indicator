#include <stdio.h>
#include "esp_weight_indicator.h"
#include "esp_loadcell.h"
#include "freertos/FreeRTOS.h"
#include "esp_log.h"

// This example demonstrates how to use the weight indicator component with a weight sensor driver (HX711) and others components.
// All peripheral components (weight sensor, display, communication, etc.) that are connected to the
// weight indicator component can be easily replaced by other components, as long as they implement the same interface
// (callbacks) defined in the weight indicator component.

static const char *TAG = "main";

// display task and related definitions
/*==============================================================
                        BIBLIOTECAS
==============================================================*/
// Sistema
#include <unistd.h>
#include <sys/lock.h>
#include <sys/param.h>

// ESP-IDF
#include "esp_timer.h"
#include "esp_err.h"

// Driver LCD e I2C
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "driver/i2c_master.h"
#include "esp_lcd_panel_vendor.h"

// LVGL (interface gráfica)
#include "lvgl.h"

#if CONFIG_ESP_LOAD_CELL_HX711
#define PIN_NUM_DOUT ((gpio_num_t)CONFIG_ESP_LOAD_CELL_HX711_DOUT)
#define PIN_NUM_PD_SCK ((gpio_num_t)CONFIG_ESP_LOAD_CELL_HX711_PD_SCK)
#elif CONFIG_ESP_LOAD_CELL_ADS1232
#define PIN_NUM_DOUT ((gpio_num_t)CONFIG_ESP_LOAD_CELL_ADS1232_DOUT)
#define PIN_NUM_PD_SCK ((gpio_num_t)CONFIG_ESP_LOAD_CELL_ADS1232_PD_SCK)
#define PIN_NUM_SPEED ((gpio_num_t)CONFIG_ESP_LOAD_CELL_ADS1232_SPEED)
#define PIN_NUM_GAIN0 ((gpio_num_t)CONFIG_ESP_LOAD_CELL_ADS1232_GAIN0)
#define PIN_NUM_GAIN1 ((gpio_num_t)CONFIG_ESP_LOAD_CELL_ADS1232_GAIN1)
#define PIN_NUM_PDWN ((gpio_num_t)CONFIG_ESP_LOAD_CELL_ADS1232_PDWN)
#define PIN_NUM_A0 ((gpio_num_t)CONFIG_ESP_LOAD_CELL_ADS1232_A0)
#else
#error "No ADC selected"
#endif

/*==============================================================
                        DEFINES - HARDWARE
==============================================================*/

#if CONFIG_IDF_TARGET_ESP32
#define EXAMPLE_PIN_NUM_SDA 19
#define EXAMPLE_PIN_NUM_SCL 18
#elif CONFIG_IDF_TARGET_ESP32C6
#define EXAMPLE_PIN_NUM_SDA 19
#define EXAMPLE_PIN_NUM_SCL 18
#elif CONFIG_IDF_TARGET_ESP32S3
#define EXAMPLE_PIN_NUM_SDA 36
#define EXAMPLE_PIN_NUM_SCL 37
#else
#error "ESP32 target not supported"
#endif

#define I2C_BUS_PORT 0

#define EXAMPLE_LCD_PIXEL_CLOCK_HZ (400 * 1000)
// #define EXAMPLE_PIN_NUM_SDA 19
// #define EXAMPLE_PIN_NUM_SCL 18
#define EXAMPLE_PIN_NUM_RST -1
#define EXAMPLE_I2C_HW_ADDR 0x3C

/*==============================================================
                        DEFINES - DISPLAY
==============================================================*/

// The pixel number in horizontal and vertical
#define EXAMPLE_LCD_H_RES 128
#define EXAMPLE_LCD_V_RES 64
// Bit number used to represent command and parameter
#define EXAMPLE_LCD_CMD_BITS 8
#define EXAMPLE_LCD_PARAM_BITS 8

/*==============================================================
                        DEFINES - LVGL
==============================================================*/

#define EXAMPLE_LVGL_TICK_PERIOD_MS 5
#define EXAMPLE_LVGL_TASK_STACK_SIZE (4 * 1024)
#define EXAMPLE_LVGL_TASK_PRIORITY 2
#define EXAMPLE_LVGL_PALETTE_SIZE 8
#define EXAMPLE_LVGL_TASK_MAX_DELAY_MS 500
#define EXAMPLE_LVGL_TASK_MIN_DELAY_MS 1000 / CONFIG_FREERTOS_HZ

/*==============================================================
                        VARIÁVEIS GLOBAIS
==============================================================*/

// To use LV_COLOR_FORMAT_I1, we need an extra buffer to hold the converted data
static uint8_t oled_buffer[EXAMPLE_LCD_H_RES * EXAMPLE_LCD_V_RES / 8];
// LVGL library is not thread-safe, this example will call LVGL APIs from different tasks, so use a mutex to protect it
static _lock_t lvgl_api_lock;

static const char *OLED_TAG = "OLED";

/*==============================================================
                        FUNÇÕES LVGL
==============================================================*/

void example_lvgl_demo_ui(lv_disp_t *disp)
{
    lv_obj_t *scr = lv_display_get_screen_active(disp);
    lv_obj_t *label = lv_label_create(scr);
    lv_label_set_long_mode(label, LV_LABEL_LONG_SCROLL_CIRCULAR); /* Circular scroll */
    lv_label_set_text(label, "00000");
    /* Size of the screen (if you use rotation 90 or 270, please use lv_display_get_vertical_resolution) */
    lv_obj_set_width(label, lv_display_get_horizontal_resolution(disp));
    lv_obj_align(label, LV_ALIGN_CENTER, 0, 0);
}

static bool example_notify_lvgl_flush_ready(esp_lcd_panel_io_handle_t io_panel, esp_lcd_panel_io_event_data_t *edata, void *user_ctx)
{
    lv_display_t *disp = (lv_display_t *)user_ctx;
    lv_display_flush_ready(disp);
    return false;
}

/*==============================================================
                CALLBACK DE RENDERIZAÇÃO (LVGL → OLED)
==============================================================*/

static void example_lvgl_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    esp_lcd_panel_handle_t panel_handle = lv_display_get_user_data(disp);

    // This is necessary because LVGL reserves 2 x 4 bytes in the buffer, as these are assumed to be used as a palette. Skip the palette here
    // More information about the monochrome, please refer to https://docs.lvgl.io/9.2/porting/display.html#monochrome-displays
    px_map += EXAMPLE_LVGL_PALETTE_SIZE;

    uint16_t hor_res = lv_display_get_physical_horizontal_resolution(disp);
    int x1 = area->x1;
    int x2 = area->x2;
    int y1 = area->y1;
    int y2 = area->y2;

    for (int y = y1; y <= y2; y++)
    {
        for (int x = x1; x <= x2; x++)
        {
            /* The order of bits is MSB first
                        MSB           LSB
               bits      7 6 5 4 3 2 1 0
               pixels    0 1 2 3 4 5 6 7
                        Left         Right
            */
            bool chroma_color = (px_map[(hor_res >> 3) * y + (x >> 3)] & 1 << (7 - x % 8));

            /* Write to the buffer as required for the display.
             * It writes only 1-bit for monochrome displays mapped vertically.*/
            uint8_t *buf = oled_buffer + hor_res * (y >> 3) + (x);
            if (chroma_color)
            {
                (*buf) &= ~(1 << (y % 8));
            }
            else
            {
                (*buf) |= (1 << (y % 8));
            }
        }
    }
    // pass the draw buffer to the driver
    esp_lcd_panel_draw_bitmap(panel_handle, x1, y1, x2 + 1, y2 + 1, oled_buffer);
}

/*==============================================================
                        TIMER LVGL
==============================================================*/

static void example_increase_lvgl_tick(void *arg)
{
    /* Tell LVGL how many milliseconds has elapsed */
    lv_tick_inc(EXAMPLE_LVGL_TICK_PERIOD_MS);
}

/*==============================================================
                        TASK LVGL
==============================================================*/

static void example_lvgl_port_task(void *arg)
{
    ESP_LOGI(OLED_TAG, "Starting LVGL task");
    uint32_t time_till_next_ms = 0;
    while (1)
    {
        _lock_acquire(&lvgl_api_lock);
        time_till_next_ms = lv_timer_handler();
        _lock_release(&lvgl_api_lock);
        // in case of triggering a task watch dog time out
        time_till_next_ms = MAX(time_till_next_ms, EXAMPLE_LVGL_TASK_MIN_DELAY_MS);
        // in case of lvgl display not ready yet
        time_till_next_ms = MIN(time_till_next_ms, EXAMPLE_LVGL_TASK_MAX_DELAY_MS);
        usleep(1000 * time_till_next_ms);
    }
}

/*==============================================================
                        TASK OLED (MAIN)
==============================================================*/

static void oled_task(void *arg)
{

    QueueHandle_t queue = (QueueHandle_t)arg;
    ESP_LOGI(OLED_TAG, "Initialize I2C bus");
    i2c_master_bus_handle_t i2c_bus = NULL;
    i2c_master_bus_config_t bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .i2c_port = I2C_BUS_PORT,
        .sda_io_num = EXAMPLE_PIN_NUM_SDA,
        .scl_io_num = EXAMPLE_PIN_NUM_SCL,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &i2c_bus));

    ESP_LOGI(OLED_TAG, "Install panel IO");
    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_i2c_config_t io_config = {
        .dev_addr = EXAMPLE_I2C_HW_ADDR,
        .scl_speed_hz = EXAMPLE_LCD_PIXEL_CLOCK_HZ,
        .control_phase_bytes = 1,               // According to SSD1306 datasheet
        .lcd_cmd_bits = EXAMPLE_LCD_CMD_BITS,   // According to SSD1306 datasheet
        .lcd_param_bits = EXAMPLE_LCD_CMD_BITS, // According to SSD1306 datasheet
        .dc_bit_offset = 6,                     // According to SSD1306 datasheet
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_bus, &io_config, &io_handle));

    ESP_LOGI(OLED_TAG, "Install SSD1306 panel driver");
    esp_lcd_panel_handle_t panel_handle = NULL;
    esp_lcd_panel_dev_config_t panel_config = {
        .bits_per_pixel = 1,
        .reset_gpio_num = EXAMPLE_PIN_NUM_RST,
    };
    esp_lcd_panel_ssd1306_config_t ssd1306_config = {
        .height = EXAMPLE_LCD_V_RES,
    };
    panel_config.vendor_config = &ssd1306_config;
    ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(io_handle, &panel_config, &panel_handle));

    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

    ESP_LOGI(OLED_TAG, "Initialize LVGL");
    lv_init();
    // create a lvgl display
    lv_display_t *display = lv_display_create(EXAMPLE_LCD_H_RES, EXAMPLE_LCD_V_RES);
    // associate the i2c panel handle to the display
    lv_display_set_user_data(display, panel_handle);
    // create draw buffer
    void *buf = NULL;
    ESP_LOGI(OLED_TAG, "Allocate separate LVGL draw buffers");
    // LVGL reserves 2 x 4 bytes in the buffer, as these are assumed to be used as a palette.
    size_t draw_buffer_sz = EXAMPLE_LCD_H_RES * EXAMPLE_LCD_V_RES / 8 + EXAMPLE_LVGL_PALETTE_SIZE;
    buf = heap_caps_calloc(1, draw_buffer_sz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    assert(buf);

    // LVGL9 suooprt new monochromatic format.
    lv_display_set_color_format(display, LV_COLOR_FORMAT_I1);
    // initialize LVGL draw buffers
    lv_display_set_buffers(display, buf, NULL, draw_buffer_sz, LV_DISPLAY_RENDER_MODE_FULL);
    // set the callback which can copy the rendered image to an area of the display
    lv_display_set_flush_cb(display, example_lvgl_flush_cb);

    ESP_LOGI(OLED_TAG, "Register io panel event callback for LVGL flush ready notification");
    const esp_lcd_panel_io_callbacks_t cbs = {
        .on_color_trans_done = example_notify_lvgl_flush_ready,
    };
    /* Register done callback */
    esp_lcd_panel_io_register_event_callbacks(io_handle, &cbs, display);

    ESP_LOGI(OLED_TAG, "Use esp_timer as LVGL tick timer");
    const esp_timer_create_args_t lvgl_tick_timer_args = {
        .callback = &example_increase_lvgl_tick,
        .name = "lvgl_tick"};
    esp_timer_handle_t lvgl_tick_timer = NULL;
    ESP_ERROR_CHECK(esp_timer_create(&lvgl_tick_timer_args, &lvgl_tick_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(lvgl_tick_timer, EXAMPLE_LVGL_TICK_PERIOD_MS * 1000));

    ESP_LOGI(OLED_TAG, "Create LVGL task");
    xTaskCreate(example_lvgl_port_task, "LVGL", EXAMPLE_LVGL_TASK_STACK_SIZE, NULL, EXAMPLE_LVGL_TASK_PRIORITY, NULL);

    ESP_LOGI(OLED_TAG, "Display LVGL Scroll Text");
    // Lock the mutex due to the LVGL APIs are not thread-safe

    lv_obj_t *scr = lv_display_get_screen_active(display);
    lv_obj_t *label_weight = lv_label_create(scr);
    lv_label_set_text(label_weight, "00000");
    lv_obj_set_style_text_font(label_weight, &lv_font_montserrat_14, 0);
    lv_obj_align(label_weight, LV_ALIGN_TOP_MID, 0, 0); // LV_ALIGN_CENTER

    lv_obj_t *label_S = lv_label_create(scr);
    lv_label_set_text(label_S, " ");
    lv_obj_set_style_text_font(label_S, &lv_font_montserrat_14, 0);
    lv_obj_align(label_S, LV_ALIGN_BOTTOM_RIGHT, 0, 0); // LV_ALIGN_CENTER

    esp_weight_event_t strain_disp;
    char strain_str[20];
    

    while (1)
    {
        xQueueReceive(queue, &strain_disp, portMAX_DELAY);
        _lock_acquire(&lvgl_api_lock);

        if (strain_disp.peak) {
            sprintf(strain_str, "%.*f %s", strain_disp.decimals, strain_disp.peak_weight, esp_weight_indicator_unit_to_str(strain_disp.unit));

        }
        else {
            sprintf(strain_str, "%.*f %s", strain_disp.decimals, strain_disp.weight_stepped, esp_weight_indicator_unit_to_str(strain_disp.unit));
        }
    
        lv_label_set_text(label_weight, strain_str);

        _lock_release(&lvgl_api_lock);

        _lock_acquire(&lvgl_api_lock);

        if (strain_disp.peak)
        {
            lv_label_set_text(label_S, "P");
        }
        else
        {
            if (strain_disp.stable)
            {
                lv_label_set_text(label_S, "S");
            }
            else
            {
                lv_label_set_text(label_S, " ");
            }
            
        }
        _lock_release(&lvgl_api_lock);
    }
}

// call backs de conexão entre driver e middleware

esp_err_t update_weight(void *driver, int32_t *data_raw)
{

    esp_loadcell_handle_t handle = (esp_loadcell_handle_t)driver;
    esp_err_t r;
    r = esp_loadcell_read(handle, data_raw);
    return r;
}

esp_err_t notify_weight_dispay(void *ctx, const esp_weight_event_t *e)
{

    QueueHandle_t queue = (QueueHandle_t)ctx;

    esp_weight_event_t event = {
        .weight = e->weight,
        .raw = e->raw,
        .stable = e->stable,
        .filtered = e->filtered,
        .decimals = e->decimals,
        .unit = e->unit,
        .step_size = e->step_size,
        .weight_stepped = e->weight_stepped,
        .peak_weight = e->peak_weight,
        .peak = e->peak
    };

    xQueueSend(queue, &event, portMAX_DELAY);

    return ESP_OK;
}

void app_main(void)
{

    QueueHandle_t queue_display = xQueueCreate(3, sizeof(esp_weight_event_t));

    esp_loadcell_handle_t esp_loadcell_handle;

    esp_loadcell_config_t esp_loadcell_config = {
        .dout = PIN_NUM_DOUT,
        .pd_sck = PIN_NUM_PD_SCK,
        .type = ESP_LOADCELL_HX711,
        .gain = 2};

    esp_loadcell_init(&esp_loadcell_config, &esp_loadcell_handle);

    esp_weight_indicator_handle_t weight_indicator_handle;

    esp_weight_indicator_config_t weight_indicator_config = {
        .weight = 0,
        .driver = esp_loadcell_handle,
        .filter_config = {
            .type = WEIGHT_FILTER_MOVING_AVG,
            .alpha = 0.1,
            .window_size = 4},
        .stability_config = {.threshold = 0.1}};

    // Initialize the weight indicator component
    esp_err_t ret = esp_weight_indicator_init(&weight_indicator_config, &weight_indicator_handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize weight indicator: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "Weight indicator initialized successfully");

    ret = esp_weight_indicator_update_cb_register(weight_indicator_handle, update_weight);

    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to register read callback: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "Read callback registered successfully");

    ret = esp_weight_indicator_notify_cb_register(weight_indicator_handle, notify_weight_dispay, queue_display);

    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to register notify callback: %s", esp_err_to_name(ret));
        return;
    }

    ESP_LOGI(TAG, "Notify callback registered successfully");

    xTaskCreate(oled_task, "oled_task", 4096, queue_display, 5, NULL);

    // SETA PARA OS VALORES DEFAULTS DE CALIBRAÇÃO
    esp_weight_indicator_set_defaults(weight_indicator_handle);

    // update filter configuration
    weight_filter_config_t new_filter_config = {
        .type = WEIGHT_FILTER_EMA, // WEIGHT_FILTER_MOVING_AVG,
        .window_size = 4,
        .alpha = 0.01};

    esp_weight_indicator_set_filter(weight_indicator_handle, &new_filter_config);

    esp_weight_indicator_set_decimals(weight_indicator_handle, 1);

    esp_weight_indicator_set_unit(weight_indicator_handle, ESP_WEIGHT_INDICATOR_UNIT_G);

    esp_weight_indicator_set_division(weight_indicator_handle, ESP_WEIGHT_DIVISION_1);

    esp_log_level_set("ESP-loadcell", ESP_LOG_WARN);

    while (1)
    {

        ret = esp_weight_indicator_update(weight_indicator_handle);
        if (ret == ESP_OK)
        {
            esp_weight_indicator_notify(weight_indicator_handle);
        }
        else
        {
            ESP_LOGE(TAG, "Failed to read weight: %s", esp_err_to_name(ret));
            vTaskDelay(pdMS_TO_TICKS(1000)); // Delay de 1 segundo
        }
    }
}
