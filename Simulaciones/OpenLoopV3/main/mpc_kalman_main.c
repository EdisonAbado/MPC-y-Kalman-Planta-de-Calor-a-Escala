#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "esp_log.h"

// --- librerías propias ---
#include "my_adc.h"        // maneja todo el adc (sensores y joysticks)
#include "control_logic.h" // algoritmo mpc + kalman

// ============================================================================
// 1. definición de pines
// ============================================================================
// actuadores
#define PIN_TIP1            (19)
#define PIN_TIP2            (18)
#define PIN_FAN1            (5)
#define PIN_FAN2            (17)
#define PIN_BUTTON          (14)

// canales adc (deben coincidir con lo configurado en my_adc.c)
#define CH_LM35_1           ADC_CHANNEL_4 // gpio 13 (adc2)
#define CH_LM35_2           ADC_CHANNEL_5 // gpio 33 (adc1)
#define CH_JOY_X            ADC_CHANNEL_9 // gpio 26 (adc2)
#define CH_JOY_Y            ADC_CHANNEL_7 // gpio 27 (adc2)

// ============================================================================
// 2. constantes
// ============================================================================


// ---> AQUÍ SE DEFINEN LOS LÍMITES <---
#define MAX_DELTA_T         70.0f  // Máximo calentamiento sobre el ambiente (ej. +70°C)
#define MIN_DELTA_T         0.0f   // Mínimo calentamiento (0 = Temp Ambiente)

static const float NORM_TEMP = 160.0f;
static const float NORM_PWM  = 1023.0f;

// calibración de sensores lm35
static const float CALIB_M  = -0.1478f;
static const float CALIB_B1 = 236.19f;
static const float CALIB_B2 = 270.99f;

// configuración de joystick
#define JOY_HIGH_THR        2500
#define JOY_LOW_THR         1500
#define SP_STEP             1.0f  // paso de incremento del setpoint por segundo
#define SP_MAX              95.0f
#define SP_MIN              20.0f

// estados del sistema
typedef enum {
    ESTADO_IDLE = 0,        // sistema en espera
    ESTADO_CALIBRACION = 1, // calculando el offset inicial
    ESTADO_RUN = 2          // control mpc activo
} system_state_t;

// ============================================================================
// 3. variables globales
// ============================================================================
volatile bool btn_pressed_flag = false;
volatile uint64_t last_btn_time = 0;

system_state_t current_state = ESTADO_IDLE;

// --- variables de control ---
// delta setpoint: cuántos grados subir respecto al offset
float sp_delta_1 = 0.0f;
float sp_delta_2 = 0.0f;

// offsets: temperatura ambiente base capturada
float offset_t1 = 0.0f;
float offset_t2 = 0.0f;

// variables para la lógica de calibración
int calib_counter = 0;
float calib_sum1 = 0;
float calib_sum2 = 0;
bool calib_done = false;

// ============================================================================
// 4. interrupción y hardware
// ============================================================================

// manejador de interrupción del botón con debounce
void IRAM_ATTR button_isr_handler(void* arg) {
    uint64_t now = esp_timer_get_time() / 1000;
    if (now - last_btn_time > 500) { 
        btn_pressed_flag = true;
        last_btn_time = now;
    }
}

void setup_hardware() {
    // a. adc: solo llamamos a tu librería. ella hace todo el trabajo sucio.
    iniciar_adc_calibrado();

    // b. botón
    gpio_config_t btn_conf = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << PIN_BUTTON),
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .intr_type = GPIO_INTR_POSEDGE
    };
    gpio_config(&btn_conf);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(PIN_BUTTON, button_isr_handler, NULL);

    // c. pwm
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_10_BIT, .freq_hz = 5000, .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&timer);

    int pins[4] = {PIN_TIP1, PIN_TIP2, PIN_FAN1, PIN_FAN2};
    for(int i=0; i<4; i++) {
        ledc_channel_config_t ch = {
            .gpio_num = pins[i], .channel = i, .speed_mode = LEDC_LOW_SPEED_MODE,
            .timer_sel = LEDC_TIMER_0, .duty = 0
        };
        ledc_channel_config(&ch);
    }
}

// función auxiliar para aplicar pwm con límites de seguridad
void aplicar_pwm(int t1, int t2, int f1, int f2) {
    if(t1>1023) t1=1023; 
    if(t1<0) t1=0;
    if(t2>1023) t2=1023; 
    if(t2<0) t2=0;
    if(f1>1023) f1=1023; 
    if(f1<0) f1=0;
    if(f2>1023) f2=1023; 
    if(f2<0) f2=0;

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, t1); ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, t2); ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, f1); ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, f2); ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3);
}

// ============================================================================
// 5. main
// ============================================================================
void app_main(void) {
    setup_hardware();
    
    // inversión de matriz h y limpieza de variables de control
    control_init(); 
    printf("--- sistema iniciado ---\n");

    int raw_joy_x = 0, raw_joy_y = 0;
    float y_norm[2], r_norm[2], u_ctrl[4];
    int pwm_out[4] = {0,0,0,0};

    // variables para visualización y telemetría
    float target_abs_1 = 0.0f;
    float target_abs_2 = 0.0f;

    while (1) {
        // --- a. transición de estados (pulsador) ---
        if (btn_pressed_flag) {
            btn_pressed_flag = false;
            
            // lógica de cambio cíclico: idle -> calibración -> run -> idle
            if (current_state == ESTADO_IDLE) {
                current_state = ESTADO_CALIBRACION;
                // reiniciamos variables de calibración
                calib_counter = 0; calib_sum1 = 0; calib_sum2 = 0;
                calib_done = false;
                printf(">>> estado: calibrando offset... <<<\n");
            } 
            else if (current_state == ESTADO_CALIBRACION) {
                if (calib_done) {
                    current_state = ESTADO_RUN;
                    control_init(); // reinicia integradores del mpc para empezar limpio
                    printf(">>> estado: running (control mpc activo) <<<\n");
                } else {
                    printf(">>> aviso: espere a que termine la calibracion <<<\n");
                }
            } 
            else if (current_state == ESTADO_RUN) {
                current_state = ESTADO_IDLE;
                printf(">>> estado: idle (sistema detenido) <<<\n");
            }
        }

        // --- b. lectura de sensores (absoluta en grados celsius) ---
        int mv_s1 = leer_mv_adc2(CH_LM35_1);
        int mv_s2 = leer_mv_adc1(CH_LM35_2);
        float t_abs_1 = (CALIB_M * (float)mv_s1) + CALIB_B1;
        float t_abs_2 = (CALIB_M * (float)mv_s2) + CALIB_B2;

        // --- c. máquina de estados ---
        switch (current_state) {
            case ESTADO_IDLE:
                // apagar todo
                pwm_out[0]=0; pwm_out[1]=0; pwm_out[2]=0; pwm_out[3]=0;
                // en idle, el target visual es la temperatura actual
                target_abs_1 = t_abs_1;
                target_abs_2 = t_abs_2;
                break;

            case ESTADO_CALIBRACION:
                pwm_out[0]=0; pwm_out[1]=0; pwm_out[2]=0; pwm_out[3]=0;
                
                if (!calib_done) {
                    // tomar 30 muestras (aprox 30 segundos)
                    if (calib_counter < 30) { 
                        calib_sum1 += t_abs_1;
                        calib_sum2 += t_abs_2;
                        calib_counter++;
                    } else {
                        // calcular promedio final
                        offset_t1 = calib_sum1 / 30.0f;
                        offset_t2 = calib_sum2 / 30.0f;
                        // iniciar delta en 0 para arranque suave
                        sp_delta_1 = 0.0f;
                        sp_delta_2 = 0.0f;
                        calib_done = true;
                        printf("\n--- calibrado: t1_off=%.2f, t2_off=%.2f ---\n", offset_t1, offset_t2);
                    }
                }
                // visualizar el offset calculado (o 0 si aun no acaba)
                target_abs_1 = offset_t1; 
                target_abs_2 = offset_t2;
                break;

            case ESTADO_RUN:
                // 1. leer joystick y modificar el delta (incremento)
                raw_joy_x = leer_raw_adc2(CH_JOY_X);
                raw_joy_y = leer_raw_adc2(CH_JOY_Y);

                if (raw_joy_x > JOY_HIGH_THR) sp_delta_1 += SP_STEP;
                else if (raw_joy_x < JOY_LOW_THR) sp_delta_1 -= SP_STEP;

                if (raw_joy_y > JOY_HIGH_THR) sp_delta_2 += SP_STEP;
                else if (raw_joy_y < JOY_LOW_THR) sp_delta_2 -= SP_STEP;

                // saturar los límites del delta
                if (sp_delta_1 > MAX_DELTA_T) sp_delta_1 = MAX_DELTA_T;
                if (sp_delta_1 < MIN_DELTA_T) sp_delta_1 = MIN_DELTA_T;
                if (sp_delta_2 > MAX_DELTA_T) sp_delta_2 = MAX_DELTA_T;
                if (sp_delta_2 < MIN_DELTA_T) sp_delta_2 = MIN_DELTA_T;

                // 2. cálculo de variables de desviación para el mpc
                // entrada mpc = (temp_real - offset) / 160
                y_norm[0] = (t_abs_1 - offset_t1) / NORM_TEMP;
                y_norm[1] = (t_abs_2 - offset_t2) / NORM_TEMP;
                
                // referencia mpc = delta / 160
                r_norm[0] = sp_delta_1 / NORM_TEMP;
                r_norm[1] = sp_delta_2 / NORM_TEMP;

                // 3. ejecutar paso de control
                control_step(y_norm, r_norm, u_ctrl);

                // 4. desnormalizar salida
                pwm_out[0] = (int)(u_ctrl[0] * NORM_PWM);
                pwm_out[1] = (int)(u_ctrl[1] * NORM_PWM);
                pwm_out[2] = (int)(u_ctrl[2] * NORM_PWM);
                pwm_out[3] = (int)(u_ctrl[3] * NORM_PWM);

                // 5. calcular target absoluto para visualizar
                target_abs_1 = offset_t1 + sp_delta_1;
                target_abs_2 = offset_t2 + sp_delta_2;
                break;
        }

        aplicar_pwm(pwm_out[0], pwm_out[1], pwm_out[2], pwm_out[3]);

        // --- d. telemetría completa para teleplot ---
        // estado del sistema
        printf(">State:%d\n", current_state);
        
        // cuanto quiero subir (delta)
        printf(">Delta1:%.2f\n", sp_delta_1);
        printf(">Delta2:%.2f\n", sp_delta_2);

        // lo que ve el controlador (desviacion = real - offset)
        printf(">T_Ctrl_Dev1:%.2f\n", t_abs_1 - offset_t1);
        printf(">T_Ctrl_Dev2:%.2f\n", t_abs_2 - offset_t2);

        // temperatura real absoluta
        printf(">T_Real1:%.2f\n", t_abs_1);
        printf(">T_Real2:%.2f\n", t_abs_2);

        // objetivo absoluto (offset + delta)
        printf(">Target_Abs1:%.2f\n", target_abs_1);
        printf(">Target_Abs2:%.2f\n", target_abs_2);

        // offsets calculados
        printf(">Offset1:%.2f\n", offset_t1);
        printf(">Offset2:%.2f\n", offset_t2);

        // salidas pwm
        printf(">PWM_T1:%d\n", pwm_out[0]);
        printf(">PWM_T2:%d\n", pwm_out[1]);
        printf(">PWM_F1:%d\n", pwm_out[2]);
        printf(">PWM_F2:%d\n", pwm_out[3]);

        // referencia zero
        printf(">Zero:0\n");

        // retardo de 1 segundo (tiempo de muestreo)
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}