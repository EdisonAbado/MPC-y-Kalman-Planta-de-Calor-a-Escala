/* Lectura ADC con control por interrupción en D14

   Comportamiento:
   - GPIO14 (D14) actúa como disparador por flanco de subida.
     El primer flanco habilita el muestreo; el siguiente flanco lo deshabilita (toggle).
   - Se muestrean dos entradas analógicas controladas por joystick en GPIO26 y GPIO27
     (D26 y D27).
   - Mientras el muestreo está habilitado, se leen ambas señales periódicamente
     y se muestran por puerto serie usando `ESP_LOGI`.

   Nota: en la ESP32, GPIO26 y GPIO27 suelen mapear a canales del ADC2. Si las lecturas
   no son las esperadas, verifica el mapeo de canales ADC en tu variante de placa y
   ajusta las constantes `ADC2_CHAN_ANALOG1/2`.
*/

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/adc.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "analog_interrupt";

/* Pines y configuración */
#define BUTTON_GPIO         14          // D14: interrupción por flanco de subida
#define ANALOG1_GPIO        GPIO_NUM_26 // D26 -> analog_1
#define ANALOG2_GPIO        GPIO_NUM_27 // D27 -> analog_2

/* Asumimos los canales ADC2 que corresponden a GPIO26/GPIO27 en muchas placas ESP32.
   Si tu placa tiene otro mapeo, cámbialos aquí. */
#define ADC2_CHAN_ANALOG1   ADC2_CHANNEL_9  // GPIO26 (comúnmente ADC2_CH9)
#define ADC2_CHAN_ANALOG2   ADC2_CHANNEL_7  // GPIO27 (comúnmente ADC2_CH7)

static volatile bool sampling_enabled = false;

static IRAM_ATTR void button_isr_handler(void *arg)
{
    /* Alterna el estado de muestreo (evita operaciones pesadas aquí) */
    sampling_enabled = !sampling_enabled;
}

static void adc_sampling_task(void *arg)
{
    bool prev_state = false;
    esp_err_t ret;
    int raw1 = 0, raw2 = 0;

    while (1) {
        if (sampling_enabled != prev_state) {
            prev_state = sampling_enabled;
            if (sampling_enabled) {
                ESP_LOGI(TAG, "Muestreo HABILITADO");
            } else {
                ESP_LOGI(TAG, "Muestreo DESHABILITADO");
            }
        }

        if (sampling_enabled) {
            /* Lectura ADC2: adc2_get_raw devuelve esp_err_t y coloca el valor en el puntero */
            ret = adc2_get_raw(ADC2_CHAN_ANALOG1, ADC_WIDTH_BIT_12, &raw1);
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "Error lectura ADC1: %d", ret);
            }
            ret = adc2_get_raw(ADC2_CHAN_ANALOG2, ADC_WIDTH_BIT_12, &raw2);
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "Error lectura ADC2: %d", ret);
            }

            ESP_LOGI(TAG, "analog_1(GPIO26)=%d    analog_2(GPIO27)=%d", raw1, raw2);
            vTaskDelay(pdMS_TO_TICKS(200));
        } else {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

void app_main(void)
{
    esp_err_t ret;

    ESP_LOGI(TAG, "Inicializando GPIO e ADC para muestreo por interrupción");

    /* Configurar las entradas ADC (canales ADC2) con atenuación para rango amplio */
    adc2_config_channel_atten(ADC2_CHAN_ANALOG1, ADC_ATTEN_DB_11);
    adc2_config_channel_atten(ADC2_CHAN_ANALOG2, ADC_ATTEN_DB_11);

    /* Configurar GPIO14 como entrada con interrupción por flanco de subida */
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_POSEDGE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << BUTTON_GPIO),
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    gpio_config(&io_conf);

    /* Instalar servicio de ISR y agregar la rutina */
    gpio_install_isr_service(0);
    gpio_isr_handler_add(BUTTON_GPIO, button_isr_handler, NULL);

    /* Crear la tarea que realizará las lecturas ADC y las imprimirá por serial */
    xTaskCreate(adc_sampling_task, "adc_task", 4096, NULL, 5, NULL);

    ESP_LOGI(TAG, "Listo. Pulse flanco de subida en D14 para alternar muestreo");

    /* app_main no necesita hacer más; la tarea y la ISR se encargan */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
