/**
 * ============================================================================
 * Práctica: Digitalización de señales análogas periódicas
 * Reconstrucción de la señal: DAC + PWM con filtro pasa-bajos
 * ============================================================================
 *
 * Requisitos que cubre este código:
 *  - Interrupción periódica por timer cada 2 ms (500 Hz), sincronizada con:
 *      a) la captura del ADC (12 bits, GPIO34)
 *      b) la reconstrucción por DAC (GPIO25), de forma concurrente
 *      c) la reconstrucción por PWM (GPIO18) a 5 kHz (>=10x Fs), con el
 *         ciclo útil ajustado entre 1% y 99% según el valor del ADC.
 *         Requiere un filtro pasa-bajos activo externo en GPIO18 para
 *         recuperar la señal análoga a partir del PWM.
 *
 * Librerías modernas usadas (ESP-IDF v5.x):
 *  - driver/gptimer.h       -> Timer de propósito general (hardware)
 *  - esp_adc/adc_oneshot.h  -> ADC moderno (reemplaza a adc1_get_raw)
 *  - esp_adc/adc_cali.h     -> Calibración de fábrica (line fitting, la única
 *                              soportada en el ESP32 original)
 *  - driver/dac_oneshot.h   -> DAC moderno (reemplaza a dac_output_voltage)
 *  - driver/ledc.h          -> Módulo PWM (LEDC) del ESP32
 *
 * Notas de hardware:
 *  - GPIO34 (ADC1_CH6) -> entrada análoga (generador de ondas / potenciómetro)
 *  - GPIO25 (DAC_CHAN_0) -> salida DAC de 8 bits, reconstrucción método 1
 *  - GPIO18 (LEDC PWM) -> salida PWM a 5 kHz, reconstrucción método 2.
 *    Requiere un filtro pasa-bajos activo externo antes del osciloscopio.
 * ============================================================================
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gptimer.h"
#include "driver/dac_oneshot.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include "esp_err.h"

static const char *TAG = "reconstruccion";

#define ADC_UNIT_USED           ADC_UNIT_1
#define ADC_CHANNEL_USED        ADC_CHANNEL_6   // GPIO34 en ADC1
#define ADC_ATTEN_USED          ADC_ATTEN_DB_12 // ~0 - 3.3V
#define ADC_BITWIDTH_USED       ADC_BITWIDTH_12 // 12 bits

#define SAMPLE_PERIOD_US        2000            // 2 ms  -> 500 muestras/seg
#define TIMER_RESOLUTION_HZ     1000000         // 1 MHz -> 1 tick = 1 us
#define DAC_CHANNEL_USED         DAC_CHAN_1 // GPIO26

#define PWM_OUTPUT_GPIO         GPIO_NUM_18     // Salida PWM 
#define PWM_FREQ_HZ             5000           
#define PWM_DUTY_RESOLUTION     LEDC_TIMER_10_BIT // 1024 
#define PWM_DUTY_MIN_PERCENT    1.0f          
#define PWM_DUTY_MAX_PERCENT    99.0f           

/* ---------------------- Variables globales -------------------------------- */
static adc_oneshot_unit_handle_t adc_handle = NULL;
static adc_cali_handle_t adc_cali_handle = NULL;
static bool adc_calibrated = false;
static dac_oneshot_handle_t dac_handle = NULL;


static SemaphoreHandle_t sample_ready_sem = NULL;

static bool IRAM_ATTR timer_alarm_isr_callback(gptimer_handle_t timer,
                                                const gptimer_alarm_event_data_t *edata,
                                                void *user_ctx)
{
    BaseType_t high_task_wakeup = pdFALSE;
    xSemaphoreGiveFromISR(sample_ready_sem, &high_task_wakeup);
    return high_task_wakeup == pdTRUE;
}

/* ---------------------- Inicialización del ADC (oneshot + calibración) ----*/
static void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_USED,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle));

    adc_oneshot_chan_cfg_t chan_config = {
        .bitwidth = ADC_BITWIDTH_USED,
        .atten = ADC_ATTEN_USED,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_USED, &chan_config));

    adc_cali_line_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_USED,
        .atten = ADC_ATTEN_USED,
        .bitwidth = ADC_BITWIDTH_USED,
    };
    esp_err_t ret = adc_cali_create_scheme_line_fitting(&cali_config, &adc_cali_handle);
    if (ret == ESP_OK) {
        adc_calibrated = true;
        ESP_LOGI(TAG, "Calibracion del ADC creada correctamente");
    } else {
        ESP_LOGW(TAG, "No se pudo calibrar el ADC (err=0x%x)", ret);
    }
}

/* ---------------------- Inicialización del DAC (reconstrucción método 1) --*/
static void dac_output_init(void)
{
    dac_oneshot_config_t dac_config = {
        .chan_id = DAC_CHANNEL_USED,
    };
    ESP_ERROR_CHECK(dac_oneshot_new_channel(&dac_config, &dac_handle));
    ESP_LOGI(TAG, "DAC inicializado en GPIO25 (8 bits)");
}

/* ---------------------- Inicialización del PWM (reconstrucción método 2) --*/
static void pwm_output_init(void)
{
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_DUTY_RESOLUTION,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    ledc_channel_config_t ledc_channel = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = PWM_OUTPUT_GPIO,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));

    ESP_LOGI(TAG, "PWM inicializado en GPIO%d a %d Hz", PWM_OUTPUT_GPIO, PWM_FREQ_HZ);
}


static uint32_t adc_raw_to_pwm_duty(int raw_value)
{
    const uint32_t max_duty_ticks = (1 << 10) - 1; // 10 bits -> 1023

    float duty_percent = PWM_DUTY_MIN_PERCENT +
        ((float)raw_value / 4095.0f) * (PWM_DUTY_MAX_PERCENT - PWM_DUTY_MIN_PERCENT);

    return (uint32_t)((duty_percent / 100.0f) * max_duty_ticks);
}

/* ---------------------- Inicialización del gptimer (500 Hz / 2 ms) --------*/
static void sampling_timer_init(void)
{
    gptimer_handle_t gptimer = NULL;

    gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = TIMER_RESOLUTION_HZ,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config, &gptimer));

    gptimer_event_callbacks_t callbacks = {
        .on_alarm = timer_alarm_isr_callback,
    };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(gptimer, &callbacks, NULL));
    ESP_ERROR_CHECK(gptimer_enable(gptimer));

    gptimer_alarm_config_t alarm_config = {
        .alarm_count = SAMPLE_PERIOD_US,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(gptimer, &alarm_config));
    ESP_ERROR_CHECK(gptimer_start(gptimer));

    ESP_LOGI(TAG, "Timer iniciado: %d us (%.1f Hz)", SAMPLE_PERIOD_US, 1000000.0 / SAMPLE_PERIOD_US);
}

static void reconstruction_task(void *arg)
{
    int raw_value = 0;

    while (1) {
        if (xSemaphoreTake(sample_ready_sem, portMAX_DELAY) == pdTRUE) {

            esp_err_t ret = adc_oneshot_read(adc_handle, ADC_CHANNEL_USED, &raw_value);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "Error leyendo ADC: 0x%x", ret);
                continue;
            }

            // --- Reconstrucción método 1: DAC ---
            // 12 bits (0-4095) -> 8 bits (0-255) del DAC
            uint8_t dac_value = (uint8_t)(raw_value >> 4);
            dac_oneshot_output_voltage(dac_handle, dac_value);

            // --- Reconstrucción método 2: PWM + filtro pasa-bajos ---
            uint32_t pwm_duty = adc_raw_to_pwm_duty(raw_value);
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, pwm_duty);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Inicializando sistema de reconstruccion...");

    sample_ready_sem = xSemaphoreCreateBinary();
    configASSERT(sample_ready_sem != NULL);

    adc_init();
    dac_output_init();
    pwm_output_init();

    ESP_LOGI(TAG, "Sistema listo. Entrada: GPIO34 (ADC). Salidas: GPIO25 (DAC), "
                  "GPIO%d (PWM, requiere filtro pasa-bajos externo).", PWM_OUTPUT_GPIO);

    xTaskCreate(reconstruction_task, "reconstruction_task", 4096, NULL, configMAX_PRIORITIES - 2, NULL);

    sampling_timer_init();
}