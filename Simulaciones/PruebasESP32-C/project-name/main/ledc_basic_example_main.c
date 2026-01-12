/* LEDC (LED Controller) basic example

    This example code is in the Public Domain (or CC0 licensed, at your option.)

    Unless required by applicable law or agreed to in writing, this
    software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
    CONDITIONS OF ANY KIND, either express or implied.
*/
/* Comentarios en español línea a línea añadidos por solicitud del usuario.
    Explican el funcionamiento sin cambiar la lógica del programa. */
#include <stdio.h>
#include "driver/ledc.h"
#include "esp_err.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdbool.h>

#define LEDC_TIMER              LEDC_TIMER_0
// Timer que usará el módulo LEDC (LEDC_TIMER_0)
#define LEDC_MODE               LEDC_LOW_SPEED_MODE
// Modo de velocidad: low speed (puedes cambiar a HIGH si lo necesitas)
#define LEDC_OUTPUT_IO          (2) // Define the output GPIO (D2)
// GPIO físico donde se conectará la LED (D2 en tu placa)
#define LEDC_CHANNEL            LEDC_CHANNEL_0
// Canal LEDC a usar
#define LEDC_DUTY_RES           LEDC_TIMER_13_BIT // Set duty resolution to 13 bits
// Resolución del duty en bits (13 bits → rango 0..8191)
#define LEDC_DUTY               (4096) // Set duty to 50%. (2 ** 13) * 50% = 4096
// Valor de ejemplo para 50% (se mantiene por compatibilidad)
#define LEDC_FREQUENCY          (4000) // Frequency in Hertz. Set frequency at 4 kHz
// Frecuencia PWM deseada (4 kHz)
// Button (normally HIGH, pressed -> LOW)
#define BUTTON_GPIO             14
// GPIO del pulsador: D14. Se asume pull-up interno y activo bajo (0 cuando se pulsa)
// Derived max duty for 13-bit resolution
#define LEDC_MAX_DUTY           ((1 << 13) - 1)
// Máxima cuenta de duty para 13 bits: 2^13 - 1 = 8191

/* Warning:
 * For ESP32, ESP32S2, ESP32S3, ESP32C3, ESP32C2, ESP32C6, ESP32H2 (rev < 1.2), ESP32P4 targets,
 * when LEDC_DUTY_RES selects the maximum duty resolution (i.e. value equal to SOC_LEDC_TIMER_BIT_WIDTH),
 * 100% duty cycle is not reachable (duty cannot be set to (2 ** SOC_LEDC_TIMER_BIT_WIDTH)).
 */

static void example_ledc_init(void)
{
    // Preparar y aplicar la configuración del timer PWM de LEDC
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_MODE,
        .duty_resolution  = LEDC_DUTY_RES,
        .timer_num        = LEDC_TIMER,
        .freq_hz          = LEDC_FREQUENCY,  // Set output frequency at 4 kHz
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    // Prepare and then apply the LEDC PWM channel configuration
    ledc_channel_config_t ledc_channel = {
        .speed_mode     = LEDC_MODE,
        .channel        = LEDC_CHANNEL,
        .timer_sel      = LEDC_TIMER,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = LEDC_OUTPUT_IO,
        .duty           = 0, // Empezar con duty 0% hasta que se configure en app_main
        .hpoint         = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
}

void app_main(void)
{
    // Configura el periférico LEDC (timer + canal)
    example_ledc_init();

    // Configurar GPIO del pulsador: entrada con pull-up interno (activo bajo)
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << BUTTON_GPIO),
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_ENABLE
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    // Precompute duty bounds (10% and 90%) based on 13-bit resolution
    const int max_duty = LEDC_MAX_DUTY; // 8191
    // Calcula los valores numéricos para 10% y 90% del rango de duty
    const int duty_min = (max_duty * 10) / 100; // 10% → valor inferior
    const int duty_max = (max_duty * 90) / 100; // 90% → valor superior

    // Estado del bucle: false = esperando pulsación, true = ejecutando el ciclo de fades
    bool running = false; // fade-loop state
    // Inicializa la LED en 10% para arrancar en un brillo bajo
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, duty_min));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_MODE, LEDC_CHANNEL));

    // Bucle principal: espera pulsación para iniciar el ciclo de fades
    for (;;) {
        // Si no está en modo 'running', esperar a que el usuario pulse el botón
        if (!running) {
            // gpio_get_level devuelve 0 cuando el botón está pulsado (activo bajo)
            if (gpio_get_level(BUTTON_GPIO) == 0) {
                // Debounce sencillo: esperar 20 ms y comprobar de nuevo
                vTaskDelay(pdMS_TO_TICKS(20));
                if (gpio_get_level(BUTTON_GPIO) == 0) {
                    // Detectada pulsación estable: cambiar estado a running
                    running = true;
                    // Esperar a que el usuario suelte el botón para evitar múltiples toggles
                    while (gpio_get_level(BUTTON_GPIO) == 0) {
                        vTaskDelay(pdMS_TO_TICKS(10));
                    }
                    // Pequeña espera extra tras la liberación
                    vTaskDelay(pdMS_TO_TICKS(50));
                }
            }
            // Evitar busy-loop: dormir 20 ms antes de la siguiente comprobación
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        // Modo 'running': realizar fade ascendente de 10% a 90% en ~1s
        // Dividimos el fade en 'steps' pasos, con 'step_delay_ms' ms entre cada paso
        const int steps = 100; // número de pasos del fade
        const int step_delay_ms = 10; // ms por paso → 100 * 10ms = 1000ms
        int delta = (duty_max - duty_min) / steps; // incremento por paso
        if (delta <= 0) delta = 1; // asegurar mínimo incremento
        for (int i = 0; i <= steps; i++) {
            // Calcular el duty para este paso
            int set_duty = duty_min + i * delta;
            if (set_duty > duty_max) set_duty = duty_max;
            // Aplicar el duty al canal LEDC (set + update)
            ESP_ERROR_CHECK(ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, set_duty));
            ESP_ERROR_CHECK(ledc_update_duty(LEDC_MODE, LEDC_CHANNEL));

            // Durante el fade comprobamos si se pulsa el botón para detener el bucle
            if (gpio_get_level(BUTTON_GPIO) == 0) {
                // debounce corto y verificación
                vTaskDelay(pdMS_TO_TICKS(20));
                if (gpio_get_level(BUTTON_GPIO) == 0) {
                    // Si sigue pulsado, salir del modo running y esperar liberación
                    running = false;
                    while (gpio_get_level(BUTTON_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(10));
                    break; // salir del for
                }
            }
            // Pequeña espera entre pasos para dar el efecto de fade
            vTaskDelay(pdMS_TO_TICKS(step_delay_ms));
        }
        // Si se desactivó running durante el fade, volvemos a la espera
        if (!running) continue;

        // Mantener al 90% durante ~1 segundo. Se comprueba el botón cada 10ms
        for (int t = 0; t < 100; t++) { // 100 * 10ms = 1000 ms
            if (gpio_get_level(BUTTON_GPIO) == 0) {
                vTaskDelay(pdMS_TO_TICKS(20));
                if (gpio_get_level(BUTTON_GPIO) == 0) {
                    running = false;
                    while (gpio_get_level(BUTTON_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(10));
                    break;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (!running) continue;

        // Fade descendente: 90% → 10% en ~1s, con mismas comprobaciones de botón
        for (int i = 0; i <= steps; i++) {
            int set_duty = duty_max - i * delta;
            if (set_duty < duty_min) set_duty = duty_min;
            ESP_ERROR_CHECK(ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, set_duty));
            ESP_ERROR_CHECK(ledc_update_duty(LEDC_MODE, LEDC_CHANNEL));

            // Si el botón se pulsa durante el fade, salir del modo running
            if (gpio_get_level(BUTTON_GPIO) == 0) {
                vTaskDelay(pdMS_TO_TICKS(20));
                if (gpio_get_level(BUTTON_GPIO) == 0) {
                    running = false;
                    while (gpio_get_level(BUTTON_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(10));
                    break;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(step_delay_ms));
        }
        if (!running) continue;

        // Mantener 10% por ~1s, verificando el botón periódicamente
        for (int t = 0; t < 100; t++) {
            if (gpio_get_level(BUTTON_GPIO) == 0) {
                vTaskDelay(pdMS_TO_TICKS(20));
                if (gpio_get_level(BUTTON_GPIO) == 0) {
                    running = false;
                    while (gpio_get_level(BUTTON_GPIO) == 0) vTaskDelay(pdMS_TO_TICKS(10));
                    break;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}
