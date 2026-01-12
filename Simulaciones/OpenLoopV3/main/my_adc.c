#include "my_adc.h"
#include "esp_log.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"

// variables privadas (static) para mantener los handles activos
static adc_oneshot_unit_handle_t adc1_handle;
static adc_oneshot_unit_handle_t adc2_handle;
static adc_cali_handle_t adc1_cali_handle = NULL;
static adc_cali_handle_t adc2_cali_handle = NULL;

// función privada auxiliar para calibrar (copiada del ejemplo anterior)
static bool adc_calibration_init(adc_unit_t unit, adc_atten_t atten, adc_cali_handle_t *out_handle) {
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;
    bool calibrated = false;

    // intenta Curve Fitting, creo que este bloque no se usará
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (!calibrated) {
        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = unit,
            .atten = atten,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_cali_create_scheme_curve_fitting(&cali_config, &handle);
        if (ret == ESP_OK) calibrated = true;
    }
#endif

    // Intenta Line fitting
#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (!calibrated) {
        adc_cali_line_fitting_config_t cali_config = {
            .unit_id = unit,
            .atten = atten,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_cali_create_scheme_line_fitting(&cali_config, &handle);
        if (ret == ESP_OK) calibrated = true;
    }
#endif

    *out_handle = handle;
    return calibrated;
}

void iniciar_adc_calibrado(void) {
    // configurar Unidad ADC1 y ADC2 (Igual que antes)
    adc_oneshot_unit_init_cfg_t init_config1 = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));

    adc_oneshot_unit_init_cfg_t init_config2 = { .unit_id = ADC_UNIT_2, .ulp_mode = ADC_ULP_MODE_DISABLE };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config2, &adc2_handle));

    // configuración de canales (Igual que antes)
    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };

    // SENSORES LM35 
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_5, &config)); // GPIO 33 (LM35 2)
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc2_handle, ADC_CHANNEL_4, &config)); // GPIO 13 (LM35 1)

    // NUEVO: JOYSTICKS (ADC2)
    // GPIO 26 corresponde a ADC2 Canal 9
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc2_handle, ADC_CHANNEL_9, &config)); // Joy X
    
    // GPIO 27 corresponde a ADC2 Canal 7
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc2_handle, ADC_CHANNEL_7, &config)); // Joy Y

    // inicializar calibración (Igual que antes)
    adc_calibration_init(ADC_UNIT_1, ADC_ATTEN_DB_12, &adc1_cali_handle);
    adc_calibration_init(ADC_UNIT_2, ADC_ATTEN_DB_12, &adc2_cali_handle);
}

int leer_mv_adc1(adc_channel_t canal) {
    int raw, voltage;
    ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, canal, &raw));
    ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc1_cali_handle, raw, &voltage));
    return voltage;
}

int leer_mv_adc2(adc_channel_t canal) {
    int raw, voltage;
    ESP_ERROR_CHECK(adc_oneshot_read(adc2_handle, canal, &raw));
    ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc2_cali_handle, raw, &voltage));
    return voltage;
}


int leer_raw_adc2(adc_channel_t canal) {
    int raw = 0;
    // usamos el handle 'adc2_handle' que ya es static en este archivo
    ESP_ERROR_CHECK(adc_oneshot_read(adc2_handle, canal, &raw));
    return raw;
}