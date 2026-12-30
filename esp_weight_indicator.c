#include <stdio.h>
#include "esp_weight_indicator.h"
#include "esp_check.h"
#include "esp_nvs.h"
#include <math.h>

#define MAX_LISTENERS 5 // Maximum number of listeners that can be registered to receive weight updates
#define MAX_WINDOW 50   // Maximum window size for moving average filter, can be adjusted based on requirements
#define STAB_WINDOW 10
#define UNSTABLE_COUNT_LIMIT 3
#define ZERO_TRACKING_ALPHA 0.3f //

static const char *TAG = "weight";

static const float UNIT_FACTORS[ESP_WEIGHT_INDICATOR_UNIT_MAX] = {
    [ESP_WEIGHT_INDICATOR_UNIT_MG] = 1000000.0f, // 1 kg = 1.000.000 mg
    [ESP_WEIGHT_INDICATOR_UNIT_G] = 1000.0f,     // 1 kg = 1.000 g
    [ESP_WEIGHT_INDICATOR_UNIT_KG] = 1.0f,       // 1 kg = 1 kg (base)
    [ESP_WEIGHT_INDICATOR_UNIT_T] = 0.001f       // 1 kg = 0,001 t
};

static const char *UNIT_STRINGS[ESP_WEIGHT_INDICATOR_UNIT_MAX] = {
    [ESP_WEIGHT_INDICATOR_UNIT_MG] = "mg",
    [ESP_WEIGHT_INDICATOR_UNIT_G] = "g",
    [ESP_WEIGHT_INDICATOR_UNIT_KG] = "kg",
    [ESP_WEIGHT_INDICATOR_UNIT_T] = "t"};

typedef struct esp_weight_indicator_t esp_weight_indicator_t;

typedef struct
{
    float buf[STAB_WINDOW];
    int32_t buf_raw[STAB_WINDOW];
    int32_t index;
    int32_t count;
    uint8_t unstable_count;

} stability_state_t;

typedef struct
{

    float ema_value; // current value of the EMA filter

    float window[MAX_WINDOW]; // buffer to hold the last N values for moving average
    int index;                // current index in the window buffer
    int count;                // number of values currently in the window (up to MAX_WINDOW)

} weight_filter_state_t;

typedef struct
{
    esp_weight_indicator_notify_cb_t cb;
    void *ctx;
} notify_entry_t;

typedef struct
{
    uint8_t version;

    // calibration parameters
    int32_t offset;
    float scale;

    // display parameters
    uint8_t decimals;
    // UNIDADE DO PESO
    esp_weight_unit_t unit;

    // stability parameters
    float stable_threshold;  // variação máxima permitida
    uint16_t stable_time_ms; // tempo mínimo para considerar estável

    // filtering parameters
    weight_filter_config_t filter_config;

    // tare parameters
    float tare;
    bool tare_enabled;

    //
    esp_weight_division_t division;     // step size for weight stepping
    float maximum_weight;               // maximum weight for the indicator
    float zero_tracking_offset_percent; // offset for zero tracking (as a percentage of maximum weight)
} weight_persistent_t;

struct esp_weight_indicator_t
{
    notify_entry_t listeners[MAX_LISTENERS];
    size_t count;

    weight_persistent_t persistent; // persistent data, such as calibration parameters, display settings, stability settings, filter settings, tare settings, etc. This data will be stored in NVS and loaded on initialization.

    esp_weight_event_t last_event; // last weight event, containing the last raw and filtered weight values, stability status, etc.

    weight_filter_state_t filter_state; // state of the filter, such as the current EMA value, the buffer for moving average, etc.

    stability_state_t stability_state; // state for stability detection, such as the buffer for recent weight values, index, count, etc.

    void *driver;                                     // Pointer to the weight sensor driver, can be used to store a reference to the driver instance
    esp_weight_indicator_update_cb_t update_callback; // Callback function for updates
    // esp_weight_indicator_notify_cb_t notify_callback; // Callback function for writes

    // zero tracking offset
    float zero_tracking_offset;
    bool zero_tracking_enabled;

    // persistent storage fields
    esp_nvs_handle_t esp_nvs_handle;
};

static void reset_filter_state(weight_filter_state_t *filter_state)
{
    filter_state->count = 0;
    filter_state->index = 0;
    // filter_state->ema_value = 0.0f;
}

static void zero_tracking_update(esp_weight_indicator_handle_t handle)
{
    // Verifica se o rastreamento está habilitado
    if (handle->persistent.zero_tracking_offset_percent <= 0.0f)
        return;

    // Verifica estabilidade
    if (!handle->last_event.stable)
        return;

    const float max_weight = handle->persistent.maximum_weight;

    ESP_LOGD(TAG, "Max weight: %.2f\n", max_weight);
    if (max_weight <= 0.0f)
        return;

    // Faixa de atuação: 0,5% da capacidade máxima
    const float zero_window =
        max_weight * handle->persistent.zero_tracking_offset_percent / 100.0f; // zero_tracking_window_percent 0.5f

    ESP_LOGD(TAG, "Zero window: %.4f\n", zero_window);
    // Erro residual da medição
    const float error = handle->last_event.weight;

    ESP_LOGD(TAG, "Error: %.4f\n", error);
    // Verifica se está próximo do zero
    if (fabsf(error) > zero_window)
        return;

    // Limite máximo de correção acumulad
    const float max_offset =
        max_weight *
        handle->persistent.zero_tracking_offset_percent / 100.0f;

    ESP_LOGD(TAG, "Max offset: %.4f\n", max_offset);
    // Atualização gradual
    float new_offset =
        handle->zero_tracking_offset + ZERO_TRACKING_ALPHA * error; //

    ESP_LOGD(TAG, "New offset: %.4f\n", new_offset);
    // Limita o offset
    if (new_offset > max_offset)
        new_offset = max_offset;

    if (new_offset < -max_offset)
        new_offset = -max_offset;

    ESP_LOGD(TAG, "Limited offset: %.4f\n", new_offset);

    handle->zero_tracking_offset = new_offset;
}

const char *esp_weight_indicator_unit_to_str(esp_weight_unit_t unit)
{
    if (unit >= ESP_WEIGHT_INDICATOR_UNIT_MAX)
    {
        return "";
    }
    return UNIT_STRINGS[unit];
}

double esp_weight_indicator_unit_to_factor(esp_weight_unit_t unit)
{
    if (unit >= ESP_WEIGHT_INDICATOR_UNIT_MAX)
    {
        return 1.0; // default factor for invalid unit
    }
    return UNIT_FACTORS[unit];
}

// function to set default values
esp_err_t esp_weight_indicator_set_defaults(esp_weight_indicator_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    memset(&handle->persistent, 0, sizeof(weight_persistent_t));

    handle->persistent.version = 1;
    handle->persistent.offset = -13300;
    handle->persistent.scale = 4.9f / 1000000.0f;
    handle->persistent.decimals = 3;
    handle->persistent.unit = ESP_WEIGHT_INDICATOR_UNIT_KG; // default unit is kilograms
    handle->persistent.stable_threshold = 0.005f;           // 5g se a unidade principal for kg
    handle->persistent.stable_time_ms = 1000;
    handle->persistent.filter_config.type = WEIGHT_FILTER_MOVING_AVG;
    handle->persistent.filter_config.alpha = 0.1f;
    handle->persistent.filter_config.window_size = (MAX_WINDOW - 1) % MAX_WINDOW;
    handle->persistent.tare = 0.0f;
    handle->persistent.tare_enabled = false;
    handle->persistent.division = ESP_WEIGHT_DIVISION_1;
    handle->persistent.maximum_weight = 5.0f;               // 5 kg
    handle->persistent.zero_tracking_offset_percent = 0.3f; // 0.1% do peso máximo

    return esp_nvs_save_blob(handle->esp_nvs_handle, &handle->persistent, sizeof(weight_persistent_t));
}

static int32_t raw_mean(esp_weight_indicator_handle_t handle)
{
    int64_t sum = 0;
    for (int i = 0; i < handle->stability_state.count; i++)
        sum += handle->stability_state.buf_raw[i];

    return (int32_t)(sum / handle->stability_state.count);
}

static float moving_avg(esp_weight_indicator_handle_t handle)
{
    uint32_t window_size = handle->persistent.filter_config.window_size;

    handle->filter_state.window[handle->filter_state.index] = handle->last_event.weight;
    handle->filter_state.index = (handle->filter_state.index + 1) % window_size; //%MAX_WINDOW

    if (handle->filter_state.count < window_size) //%MAX_WINDOW)
        handle->filter_state.count++;

    float sum = 0;
    for (int i = 0; i < handle->filter_state.count; i++)
        sum += handle->filter_state.window[i];

    return sum / handle->filter_state.count;
}

static float ema(esp_weight_indicator_handle_t handle)
{

    if (handle->filter_state.count == 0)
    {
        handle->filter_state.ema_value = handle->last_event.weight;
        handle->filter_state.count = 1;
    }
    else
    {
        handle->filter_state.ema_value = handle->persistent.filter_config.alpha * handle->last_event.weight + (1 - handle->persistent.filter_config.alpha) * handle->filter_state.ema_value;
    }

    return handle->filter_state.ema_value;
}

static void stability_push(esp_weight_indicator_handle_t handle)
{
    handle->stability_state.buf[handle->stability_state.index] = handle->last_event.weight;
    handle->stability_state.buf_raw[handle->stability_state.index] = handle->last_event.raw;

    handle->stability_state.index = (handle->stability_state.index + 1) % STAB_WINDOW;

    if (handle->stability_state.count < STAB_WINDOW)
        handle->stability_state.count++;
}

static bool stability_check(esp_weight_indicator_handle_t handle)
{
    if (handle->stability_state.count < STAB_WINDOW)
        return false; // ainda enchendo

    float min = handle->stability_state.buf[0];
    float max = handle->stability_state.buf[0];

    for (int i = 1; i < handle->stability_state.count; i++)
    {
        if (handle->stability_state.buf[i] < min)
            min = handle->stability_state.buf[i];

        if (handle->stability_state.buf[i] > max)
            max = handle->stability_state.buf[i];
    }

    return (max - min) < handle->persistent.stable_threshold;
}

static float filter_update(esp_weight_indicator_handle_t handle)
{
    // Controle da estabilidade
    if (handle->last_event.stable)
    {
        handle->stability_state.unstable_count = 0;
    }
    else if (handle->stability_state.unstable_count < UNSTABLE_COUNT_LIMIT)
    {
        handle->stability_state.unstable_count++;
    }
    else
    {
        reset_filter_state(&handle->filter_state);
        return handle->last_event.weight;
    }

    // Seleção do filtro
    switch (handle->persistent.filter_config.type)
    {
    case WEIGHT_FILTER_MOVING_AVG:
        return moving_avg(handle);

    case WEIGHT_FILTER_EMA:
        return ema(handle);

    default:
        return handle->last_event.weight;
    }
}

esp_err_t esp_weight_indicator_init(esp_weight_indicator_config_t *config, esp_weight_indicator_handle_t *handle)
{

    esp_err_t ret = ESP_OK;
    esp_weight_indicator_t *esp_weight_indicator = NULL;
    ESP_GOTO_ON_FALSE(config && handle, ESP_ERR_INVALID_ARG, err, TAG, "Invalid arguments");
    esp_weight_indicator = calloc(1, sizeof(esp_weight_indicator_t));
    ESP_GOTO_ON_FALSE(esp_weight_indicator, ESP_ERR_NO_MEM, err, TAG, "Failed to allocate memory for weight indicator");

    // esp_weight_indicator->weight = config->weight;
    esp_weight_indicator->driver = config->driver;

    // initialize zero track event
    esp_weight_indicator->zero_tracking_offset = 0.0f;
    esp_weight_indicator->zero_tracking_enabled = false;

    // initialize peak detect false
    esp_weight_indicator->last_event.peak = false;

    // Initialize NVS for persistent storage
    esp_nvs_config_t nvs_config = {
        .name_space = "weight",
        .key = "persistent",
        .value_size = sizeof(weight_persistent_t), // enough to store the persistent data
    };

    ret = init_esp_nvs(&nvs_config, &esp_weight_indicator->esp_nvs_handle);

    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize NVS: %s", esp_err_to_name(ret));
        goto err;
    }

    // esp_nvs_change_key("weight", esp_weight_indicator->esp_nvs_handle);

    ret = esp_nvs_load_blob(esp_weight_indicator->esp_nvs_handle, &esp_weight_indicator->persistent, sizeof(weight_persistent_t));

    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "No existing calibration data found, using defaults");
        // Set default calibration values

        esp_weight_indicator_set_defaults(esp_weight_indicator);

        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to save default calibration data: %s", esp_err_to_name(ret));
            goto err;
        }
    }

    *handle = esp_weight_indicator;
    ESP_LOGI(TAG, "Weight indicator initialized successfully");
    ret = ESP_OK;
    return ret;

err:

    if (esp_weight_indicator)
    {
        free(esp_weight_indicator);
        esp_weight_indicator = NULL;
    }

    ESP_LOGE(TAG, "Failed to initialize weight indicator: %s", esp_err_to_name(ret));
    return ret;
}

esp_err_t esp_weight_indicator_update_cb_register(esp_weight_indicator_handle_t handle, esp_weight_indicator_update_cb_t cb)
{
    // testar se os handles são válidos
    ESP_RETURN_ON_FALSE(handle && cb, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");
    handle->update_callback = cb;
    ESP_LOGI(TAG, "Callback registered at %p", cb);
    return ESP_OK;
}

esp_err_t esp_weight_indicator_notify_cb_register(esp_weight_indicator_handle_t handle, esp_weight_indicator_notify_cb_t cb, void *ctx)
{
    // testar se os handles são válidos
    ESP_RETURN_ON_FALSE(handle && cb, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    handle->listeners[handle->count++] = (notify_entry_t){
        .cb = cb,
        .ctx = ctx};
    ESP_LOGI(TAG, "Callback registered at %p", cb);
    return ESP_OK;
}

esp_err_t esp_weight_indicator_update(esp_weight_indicator_handle_t handle)
{
    // testar se os handles são válidos
    esp_err_t ret = ESP_OK;
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");
    if (handle->update_callback)
    {
        ret = handle->update_callback(handle->driver, &handle->last_event.raw);

        // compute calibrated weight adjusting zero tracking offset if enabled
        if (handle->zero_tracking_enabled)
            handle->last_event.weight = (float)(handle->last_event.raw - handle->persistent.offset) * handle->persistent.scale - handle->zero_tracking_offset;
        else
            handle->last_event.weight = (float)(handle->last_event.raw - handle->persistent.offset) * handle->persistent.scale;

        // compute peak weight
        if (handle->last_event.weight > handle->last_event.peak_weight)
        {
            handle->last_event.peak_weight = handle->last_event.weight;
        }

        // check stability
        stability_push(handle);
        handle->last_event.stable = stability_check(handle);

        // apply filter
        handle->last_event.filtered = filter_update(handle);

        // Atualização do zero_tracking_offset
        if (handle->zero_tracking_enabled) zero_tracking_update(handle);

        return ret;
    }

    ESP_LOGW(TAG, "Update callback not registered");
    return ESP_ERR_INVALID_STATE;
}

esp_err_t esp_weight_indicator_notify(esp_weight_indicator_handle_t handle)
{
    // testar se os handles são válidos
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    double factor = esp_weight_indicator_unit_to_factor(handle->persistent.unit);

    // falta pegar ESP_WEIGHT_DIVISION_1, ESP_WEIGHT_DIVISION_2, ESP_WEIGHT_DIVISION_5 e COLCOAR NO MEIO DO PERSISNTS. TESTANDO
    const float step_size = (float)handle->persistent.division * powf(10.0f, -(float)handle->persistent.decimals); 
    const float weight = (float)((double)handle->last_event.weight * factor);                                      
    const float filtered = (float)((double)handle->last_event.filtered * factor);                                  
    const float peak_weight = (float)((double)handle->last_event.peak_weight * factor);                            

    esp_weight_event_t event = {
        .weight = weight,                                           
        .filtered = filtered,                                       
        .step_size = step_size,                                     
        .weight_stepped = roundf(filtered / step_size) * step_size, 
        .peak_weight = peak_weight,
        .peak = handle->last_event.peak,
        .raw = handle->last_event.raw,
        .stable = handle->last_event.stable,
        .decimals = handle->persistent.decimals,
        .unit = handle->persistent.unit};

    for (int i = 0; i < handle->count; i++)
    {
        if (handle->listeners[i].cb)
        {
            handle->listeners[i].cb(handle->listeners[i].ctx, &event);
        }
        else
        {
            ESP_LOGW(TAG, "Notify callback at index %d is NULL", i);
        }
    }

    return ESP_OK;
}

esp_err_t esp_weight_calibration_set_zero(esp_weight_indicator_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    if (!handle->last_event.stable)
        return ESP_ERR_INVALID_STATE;

    handle->persistent.offset = raw_mean(handle);

    return esp_nvs_save_blob(handle->esp_nvs_handle, &handle->persistent, sizeof(weight_persistent_t));
}

esp_err_t esp_weight_calibration_set_scale(esp_weight_indicator_handle_t handle, float known_mass)
{

    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    if (!handle->last_event.stable)
        return ESP_ERR_INVALID_STATE;

    int32_t delta = raw_mean(handle) - handle->persistent.offset;

    if (delta == 0)
        return ESP_ERR_INVALID_STATE;

    handle->persistent.scale = known_mass / (float)delta;

    return esp_nvs_save_blob(handle->esp_nvs_handle, &handle->persistent, sizeof(weight_persistent_t));
}

esp_err_t esp_weight_indicator_set_filter(esp_weight_indicator_handle_t handle, weight_filter_config_t *filter_config)
{
    ESP_RETURN_ON_FALSE(handle && filter_config, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    if (filter_config->window_size < 1)
        filter_config->window_size = 1;

    if (filter_config->window_size > MAX_WINDOW)
        filter_config->window_size = MAX_WINDOW;

    if (filter_config->alpha < 0.0f)
        filter_config->alpha = 0.0f;

    if (filter_config->alpha > 1.0f)
        filter_config->alpha = 1.0f;

    handle->persistent.filter_config = *filter_config;

    // Reset filter state
    reset_filter_state(&handle->filter_state);
    // handle->filter_state.ema_value = 0;

    return esp_nvs_save_blob(handle->esp_nvs_handle, &handle->persistent, sizeof(weight_persistent_t));
}

esp_err_t esp_weight_indicator_set_decimals(esp_weight_indicator_handle_t handle, uint8_t decimals)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    handle->persistent.decimals = decimals;

    return esp_nvs_save_blob(handle->esp_nvs_handle, &handle->persistent, sizeof(weight_persistent_t));
}

esp_err_t esp_weight_indicator_get_decimals(esp_weight_indicator_handle_t handle, uint8_t *decimals)
{
    ESP_RETURN_ON_FALSE(handle && decimals, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    *decimals = handle->persistent.decimals;

    return ESP_OK;
}

esp_err_t esp_weight_indicator_set_unit(esp_weight_indicator_handle_t handle, esp_weight_unit_t unit)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    if (unit >= ESP_WEIGHT_INDICATOR_UNIT_MAX)
        return ESP_ERR_INVALID_ARG;

    handle->persistent.unit = unit;

    return esp_nvs_save_blob(handle->esp_nvs_handle, &handle->persistent, sizeof(weight_persistent_t));
}

esp_err_t esp_weight_indicator_set_division(esp_weight_indicator_handle_t handle, esp_weight_division_t division)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    handle->persistent.division = division;

    return esp_nvs_save_blob(handle->esp_nvs_handle, &handle->persistent, sizeof(weight_persistent_t));
}

// function to set the maximum weight for the indicator
esp_err_t esp_weight_indicator_set_max_weight(esp_weight_indicator_handle_t handle, float max_weight)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    handle->persistent.maximum_weight = max_weight;

    return esp_nvs_save_blob(handle->esp_nvs_handle, &handle->persistent, sizeof(weight_persistent_t));
}

// function to enable or disable zero tracking
esp_err_t esp_weight_indicator_zero_tracking_enable(esp_weight_indicator_handle_t handle, bool enable)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    handle->zero_tracking_enabled = enable;
    handle->zero_tracking_offset = 0.0f; // reset zero tracking offset when enabling/disabling

    return ESP_OK;
}

// function to enable or disable peak detection
esp_err_t esp_weight_indicator_peak_detection_enable(esp_weight_indicator_handle_t handle, bool enable)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Invalid arguments");

    handle->last_event.peak = enable;
    handle->last_event.peak_weight = 0.0f; // reset peak weight when enabling peak detection

    return ESP_OK;
}