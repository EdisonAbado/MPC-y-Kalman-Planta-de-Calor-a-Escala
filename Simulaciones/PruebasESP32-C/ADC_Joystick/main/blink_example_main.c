/* Blink + ADC example

   Este ejemplo configura una interrupción en D14 (flanco de subida) que alterna
   la lectura de dos entradas analógicas (GPIO26 y GPIO27). Cuando la lectura
   está habilitada, un task lee periódicamente los canales ADC2 correspondientes
   y los muestra por el monitor serial.
*/
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "led_strip.h"
#include "sdkconfig.h"
#include "driver/adc.h"
#include "freertos/queue.h"
#include "esp_timer.h"

static const char *TAG = "example";

/* Use project configuration menu (idf.py menuconfig) to choose the GPIO to blink,
   or you can edit the following line and set a number here.
*/
#define BLINK_GPIO CONFIG_BLINK_GPIO

static uint8_t s_led_state = 0;

/* --- Pin and ADC configuration --- */
#define PIN_INT GPIO_NUM_14 // D14 as interrupt input (rising edge toggles reading)

/* ADC2 channels for GPIO26 and GPIO27 on ESP32 */
#define ADC_PIN1_CHANNEL ADC2_CHANNEL_9 // GPIO26
#define ADC_PIN2_CHANNEL ADC2_CHANNEL_7 // GPIO27

static xQueueHandle gpio_evt_queue = NULL;
static volatile bool reading_enabled = false;

static const char *ADC_TAG = "adc_reader";

/* Simple debounce: ignore interrupts that happen within this many microseconds */
#define DEBOUNCE_US 200000 // 200 ms
static int64_t last_isr_time = 0;

#ifdef CONFIG_BLINK_LED_STRIP

static led_strip_handle_t led_strip;

static void blink_led(void)
{
    if (s_led_state) {
        led_strip_set_pixel(led_strip, 0, 16, 16, 16);
        led_strip_refresh(led_strip);
    } else {
        led_strip_clear(led_strip);
    }
}

static void configure_led(void)
{
    ESP_LOGI(TAG, "Example configured to blink addressable LED!");
    led_strip_config_t strip_config = {
        .strip_gpio_num = BLINK_GPIO,
        .max_leds = 1,
    };
#if CONFIG_BLINK_LED_STRIP_BACKEND_RMT
    led_strip_rmt_config_t rmt_config = {
        .resolution_hz = 10 * 1000 * 1000,
        .flags.with_dma = false,
    };
    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &led_strip));
#elif CONFIG_BLINK_LED_STRIP_BACKEND_SPI
    led_strip_spi_config_t spi_config = {
        .spi_bus = SPI2_HOST,
        .flags.with_dma = true,
    };
    ESP_ERROR_CHECK(led_strip_new_spi_device(&strip_config, &spi_config, &led_strip));
#else
#error "unsupported LED strip backend"
#endif
    led_strip_clear(led_strip);
}

#elif CONFIG_BLINK_LED_GPIO

static void blink_led(void)
{
    gpio_set_level(BLINK_GPIO, s_led_state);
}

static void configure_led(void)
{
    ESP_LOGI(TAG, "Example configured to blink GPIO LED!");
    gpio_reset_pin(BLINK_GPIO);
    gpio_set_direction(BLINK_GPIO, GPIO_MODE_OUTPUT);
}

#else
#error "unsupported LED type"
#endif

/* ISR for GPIO interrupt (D14) - posts an event to the queue */
static void IRAM_ATTR gpio_isr_handler(void* arg)
{
    int64_t now = esp_timer_get_time();
    if (now - last_isr_time < DEBOUNCE_US) return;
    last_isr_time = now;
    uint32_t evt = 1;
    xQueueSendFromISR(gpio_evt_queue, &evt, NULL);
}

/* Task: handle gpio events and toggle reading_enabled */
static void gpio_event_task(void* arg)
{
    uint32_t evt;
    for (;;) {
        if (xQueueReceive(gpio_evt_queue, &evt, portMAX_DELAY)) {
            reading_enabled = !reading_enabled;
            ESP_LOGI(ADC_TAG, "Reading %s", reading_enabled ? "ENABLED" : "DISABLED");
        }
    }
}

/* Task: read ADC values while reading_enabled is true and print them */
static void adc_read_task(void* arg)
{
    int raw1 = 0, raw2 = 0;
    for (;;) {
        if (reading_enabled) {
            esp_err_t r1 = adc2_get_raw(ADC_PIN1_CHANNEL, ADC_WIDTH_BIT_12, &raw1);
            esp_err_t r2 = adc2_get_raw(ADC_PIN2_CHANNEL, ADC_WIDTH_BIT_12, &raw2);
            if (r1 == ESP_OK && r2 == ESP_OK) {
                ESP_LOGI(ADC_TAG, "ADC26(raw)=%d  ADC27(raw)=%d", raw1, raw2);
            } else {
                ESP_LOGW(ADC_TAG, "ADC read error: ch26=%d ch27=%d", r1, r2);
            }
            vTaskDelay(pdMS_TO_TICKS(200));
        } else {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

void app_main(void)
{
    /* Configure the peripheral according to the LED type */
    configure_led();

    /* Configure ADC2 channels (GPIO26 and GPIO27) attenuation */
    adc2_config_channel_atten(ADC_PIN1_CHANNEL, ADC_ATTEN_DB_11);
    adc2_config_channel_atten(ADC_PIN2_CHANNEL, ADC_ATTEN_DB_11);

    /* Create a queue to handle GPIO events from ISR */
    gpio_evt_queue = xQueueCreate(10, sizeof(uint32_t));

    /* Install ISR service and add handler for PIN_INT */
    gpio_install_isr_service(0);
    gpio_set_direction(PIN_INT, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_INT, GPIO_PULLDOWN_ONLY);
    gpio_set_intr_type(PIN_INT, GPIO_INTR_POSEDGE);
    gpio_isr_handler_add(PIN_INT, gpio_isr_handler, (void*)PIN_INT);

    /* Start tasks */
    xTaskCreate(gpio_event_task, "gpio_event_task", 2048, NULL, 10, NULL);
    xTaskCreate(adc_read_task, "adc_read_task", 4096, NULL, 10, NULL);

    /* Main loop: blink LED as original example */
    while (1) {
        ESP_LOGI(TAG, "Turning the LED %s!", s_led_state == true ? "ON" : "OFF");
        blink_led();
        s_led_state = !s_led_state;
        vTaskDelay(CONFIG_BLINK_PERIOD / portTICK_PERIOD_MS);
    }
}
