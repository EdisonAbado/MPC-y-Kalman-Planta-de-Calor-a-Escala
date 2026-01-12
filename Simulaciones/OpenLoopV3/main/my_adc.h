#ifndef MY_ADC_H
#define MY_ADC_H

#include "driver/adc.h" // O los headers de esp_adc que se usó
#include "hal/adc_types.h"

// inicializa ADC1 y ADC2, configura canales y esquemas de calibración
void iniciar_adc_calibrado(void);

// lee voltaje en mV (Calibrado)
int leer_mv_adc1(adc_channel_t canal);
int leer_mv_adc2(adc_channel_t canal);

// lee valor crudo (0-4095) sin conversión a voltaje
// para los Joysticks
int leer_raw_adc2(adc_channel_t canal);

#endif