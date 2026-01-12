/*
 * Control de Potencia por Contadores + Ventiladores de Refrigeración
 * ESP32 WROOM 32D - CORREGIDO
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"
#include "driver/ledc.h"

// --- 1. DEFINICIÓN DE PINES ---
#define BOTON_PIN       (14) 

// Joystick
#define JOY_X_PIN       (26) 
#define JOY_Y_PIN       (27) 

// Salidas Principales (TIP31C)
#define H1_PIN          (19) // PWM Contador X
#define H2_PIN          (18) // PWM Contador Y

// Ventilador A (Asociado a X bajo)
#define FAN_A_PWM       (5)  // Enable A PWM
#define FAN_A_IN1       (16) // Digital Alto, con el que se controla si se enciende o no el ventilador. En 0 se apaga, en 1 se enciente

// Ventilador B (Asociado a Y bajo)
#define FAN_B_PWM       (17) // Enable B PWM
#define FAN_B_IN1       (2)  // Digital Alto con el que se controla si se enciende o no el ventilador. En 0 se apaga, en 1 se enciente


// Sensores Temperatura
#define LM35_1_PIN      (13) 
#define LM35_2_PIN      (33) 

// --- 2. VARIABLES GLOBALES Y CONSTANTES ---
static volatile bool lectura_activa = false;
static volatile int64_t ultimo_tiempo_interrupcion = 0;

// Límites de los contadores principales
#define CONTADOR_MAX    2047
#define CONTADOR_MIN    100
#define PASO_CONTADOR   5    

// Límites para activación de Joystick
#define JOY_UMBRAL_ALTO 3000
#define JOY_UMBRAL_BAJO 1000

// Configuración Ventiladores
#define UMBRAL_FAN      300  
#define FAN_DUTY_MIN    410  
#define FAN_DUTY_MAX    3685 

// --- 3. INTERRUPCIÓN (ISR) ---
static void IRAM_ATTR gpio_isr_handler(void* arg)
{
    int64_t tiempo_actual = esp_timer_get_time();
    if (tiempo_actual - ultimo_tiempo_interrupcion > 200000) {
        lectura_activa = !lectura_activa; 
        ultimo_tiempo_interrupcion = tiempo_actual;
    }
}

// --- 4. CONFIGURACIÓN DE SALIDAS DIGITALES (DIRECCIÓN) ---
void iniciar_gpio_direccion() {
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = (1ULL << FAN_A_IN1) | (1ULL << FAN_A_IN2) |
                           (1ULL << FAN_B_IN1) | (1ULL << FAN_B_IN2);
    io_conf.pull_down_en = 0;
    io_conf.pull_up_en = 0;
    gpio_config(&io_conf);

    // Establecer los estados fijos solicitados
    gpio_set_level(FAN_A_IN1, 1);
    gpio_set_level(FAN_A_IN2, 0);
    
    gpio_set_level(FAN_B_IN1, 1);
    gpio_set_level(FAN_B_IN2, 0);
}

// --- 5. CONFIGURACIÓN DE 4 CANALES PWM ---
void iniciar_pwm_quad() {
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .timer_num        = LEDC_TIMER_0,
        .duty_resolution  = LEDC_TIMER_12_BIT, // 0-4095
        .freq_hz          = 1000,              // 1 KHz
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    // Canal 0: H1
    ledc_channel_config_t ch0 = {
        .gpio_num = H1_PIN, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch0));

    // Canal 1: H2
    ledc_channel_config_t ch1 = {
        .gpio_num = H2_PIN, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_1,
        .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch1));

    // Canal 2: Fan A
    ledc_channel_config_t ch2 = {
        .gpio_num = FAN_A_PWM, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_2,
        .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch2));

    // Canal 3: Fan B
    ledc_channel_config_t ch3 = {
        .gpio_num = FAN_B_PWM, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_3,
        .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch3));
}

// --- 6. ADC CONFIG ---
adc_oneshot_unit_handle_t adc2_handle;
void iniciar_adc() {
    adc_oneshot_unit_init_cfg_t init_config2 = {
        .unit_id = ADC_UNIT_2,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config2, &adc2_handle));
    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT, // 12 bits
        .atten = ADC_ATTEN_DB_12,
    };
    // CORRECCIÓN: Se agregaron nuevamente los canales de los LM35
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc2_handle, ADC_CHANNEL_9, &config)); // X
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc2_handle, ADC_CHANNEL_7, &config)); // Y
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc2_handle, ADC_CHANNEL_4, &config)); // LM35_1
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc2_handle, ADC_CHANNEL_8, &config)); // LM35_2
}

// --- MAIN ---
void app_main(void)
{
    // Configuración del Botón
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_NEGEDGE;
    io_conf.pin_bit_mask = (1ULL << BOTON_PIN);
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pull_up_en = 1;
    gpio_config(&io_conf);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(BOTON_PIN, gpio_isr_handler, (void*) BOTON_PIN);

    // Inicializar periféricos
    iniciar_gpio_direccion(); 
    iniciar_adc();
    iniciar_pwm_quad();      

    printf("Sistema Listo. Contadores en espera.\n");

    // Variables de estado ADC RAW
    int raw_x = 0, raw_y = 0;
    int raw_lm35_1 = 0, raw_lm35_2 = 0; // Variables nuevas para lectura real
    
    // Contadores principales
    int contador_x = CONTADOR_MIN;
    int contador_y = CONTADOR_MIN;

    // Duty Cycle para ventiladores
    int duty_fan_a = 0;
    int duty_fan_b = 0;

    float lm35_1_temp = 0;
    float lm35_2_temp = 0;

    // CORRECCIÓN: Punto y coma agregado
    int fraction_duty = 0; 

    while (1) {
        if (lectura_activa) {
            // 1. Leer ADC
            ESP_ERROR_CHECK(adc_oneshot_read(adc2_handle, ADC_CHANNEL_9, &raw_x));
            ESP_ERROR_CHECK(adc_oneshot_read(adc2_handle, ADC_CHANNEL_7, &raw_y));
            // CORRECCIÓN: Leer canales reales de temperatura
            ESP_ERROR_CHECK(adc_oneshot_read(adc2_handle, ADC_CHANNEL_4, &raw_lm35_1));
            ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHANNEL_5, &raw_lm35_2));
            
            // Cálculo Temperatura CORREGIDO (usando raw_lm35_X)
            lm35_1_temp = (raw_lm35_1 * 3.3 / 4095.0) * 100.0; // Asumiendo 10mV/°C
            lm35_2_temp = (raw_lm35_2 * 3.3 / 4095.0) * 100.0;

            // --- LÓGICA CONTADOR X ---
            if (raw_x > JOY_UMBRAL_ALTO) {
                contador_x += PASO_CONTADOR;
                if (contador_x > CONTADOR_MAX) contador_x = CONTADOR_MAX;
            } 
            else if (raw_x < JOY_UMBRAL_BAJO) {
                contador_x -= PASO_CONTADOR;
                if (contador_x < CONTADOR_MIN) contador_x = CONTADOR_MIN;
            }

            // --- LÓGICA CONTADOR Y ---
            if (raw_y > JOY_UMBRAL_ALTO) {
                contador_y += PASO_CONTADOR;
                if (contador_y > CONTADOR_MAX) contador_y = CONTADOR_MAX;
            } 
            else if (raw_y < JOY_UMBRAL_BAJO) {
                contador_y -= PASO_CONTADOR;
                if (contador_y < CONTADOR_MIN) contador_y = CONTADOR_MIN;
            }

            // --- LÓGICA VENTILADOR A ---
            if (contador_x < UMBRAL_FAN) {
                int rango_delta = UMBRAL_FAN - contador_x; 
                duty_fan_a = FAN_DUTY_MIN + (rango_delta * (FAN_DUTY_MAX - FAN_DUTY_MIN) / 200);
            } else {
                duty_fan_a = 0;
            }

            // --- LÓGICA VENTILADOR B ---
            if (contador_y < UMBRAL_FAN) {
                int rango_delta = UMBRAL_FAN - contador_y;
                duty_fan_b = FAN_DUTY_MIN + (rango_delta * (FAN_DUTY_MAX - FAN_DUTY_MIN) / 200);
            } else {
                duty_fan_b = 0;
            }

            // --- APLICAR PWM ---
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, contador_x);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, contador_y);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);

            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, duty_fan_a);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2);

            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, duty_fan_b);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3);

            // --- MONITOR SERIAL CORREGIDO (%d para enteros) ---
            printf(">AnalogX:%d\n", contador_x);
            printf(">AnalogY:%d\n", contador_y);
            printf(">DutyFanX:%d\n", duty_fan_a);
            printf(">DutyFanY:%d\n", duty_fan_b);
            printf(">LM35_Acond_1:%.2f\n", lm35_1_temp);
            printf(">LM35_Acond_2:%.2f\n", lm35_2_temp);
            printf(">Nivel 0:%.2f\n", 0.0);

        } else {
            // --- MODO PAUSA ---
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, 0);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2);
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, 0);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3);
        }

        vTaskDelay(pdMS_TO_TICKS(50)); 
    }
}