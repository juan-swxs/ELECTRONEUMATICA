#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "FESTO_SEQ";

#define RELAY_ON 1
#define RELAY_OFF 0

/* ============================================================
 *  DEFINICIÓN DE PINES — 4 salidas, 5 sensores, 2 botones
 * ============================================================ */

// Salidas
#define PIN_A_PLUS GPIO_NUM_18  // 3/2 monoestable — cilindro A
#define PIN_AB GPIO_NUM_19      // biestable B+ (exclusivo de B)
#define PIN_B_MINUS GPIO_NUM_23 // biestable B-
#define PIN_V_PLUS GPIO_NUM_21  // 3/2 monoestable — ventosa

// Entradas — Sensores
#define PIN_A0 GPIO_NUM_4
#define PIN_A1 GPIO_NUM_5
#define PIN_B0 GPIO_NUM_13
#define PIN_B1 GPIO_NUM_14
#define PIN_V1 GPIO_NUM_26 // único sensor ventosa (HIGH=activa, LOW=desactiva)

// Entradas — Botonera
#define PIN_START GPIO_NUM_2
#define PIN_STOP GPIO_NUM_15

/* ============================================================
 *  PARÁMETROS
 * ============================================================ */
#define TIEMPO_T1_MS 3000
#define TIMEOUT_SENSOR_MS 5000
#define DEBOUNCE_MS 10
#define PULSO_VALVULA_MS 900
#define PAUSA_ENTRE_BOBINAS 20

/* ============================================================
 *  ESTADOS
 * ============================================================ */
typedef enum
{
    ESTADO_ESPERA_START = 0,
    ESTADO_A_PLUS,
    ESTADO_ESPERA_A1,
    ESTADO_AB,
    ESTADO_ESPERA_AB,
    ESTADO_V_PLUS,
    ESTADO_ESPERA_V1,
    ESTADO_TIMER_T1,
    ESTADO_B_MINUS,
    ESTADO_ESPERA_B0,
    ESTADO_V_MINUS,
    ESTADO_ESPERA_V0,
    ESTADO_FIN_CICLO,
    ESTADO_ERROR
} estado_t;

static volatile bool stop_solicitado = false;

/* ============================================================
 *  INICIALIZACIÓN GPIO
 * ============================================================ */
static void gpio_init_pines(void)
{
    // Salidas — 4 relés
    gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << PIN_A_PLUS) |
                        (1ULL << PIN_AB) |
                        (1ULL << PIN_B_MINUS) |
                        (1ULL << PIN_V_PLUS),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&out_conf);

    // Entradas — Sensores (activo HIGH, pull-down)
    gpio_config_t in_sens = {
        .pin_bit_mask = (1ULL << PIN_A0) |
                        (1ULL << PIN_A1) |
                        (1ULL << PIN_B0) |
                        (1ULL << PIN_B1) |
                        (1ULL << PIN_V1),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&in_sens);

    // Entradas — Botonera (activo HIGH, pull-down)
    gpio_config_t in_btn = {
        .pin_bit_mask = (1ULL << PIN_START) |
                        (1ULL << PIN_STOP),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&in_btn);

    // Estado seguro al arrancar
    gpio_set_level(PIN_A_PLUS, RELAY_OFF);
    gpio_set_level(PIN_AB, RELAY_OFF);
    gpio_set_level(PIN_B_MINUS, RELAY_OFF);
    gpio_set_level(PIN_V_PLUS, RELAY_OFF);
}

/* ============================================================
 *  FUNCIONES AUXILIARES
 * ============================================================ */
static void apagar_salidas(void)
{
    gpio_set_level(PIN_A_PLUS, RELAY_OFF);
    gpio_set_level(PIN_AB, RELAY_OFF);
    gpio_set_level(PIN_B_MINUS, RELAY_OFF);
    gpio_set_level(PIN_V_PLUS, RELAY_OFF);
}

// Solo para B biestable: apaga bobina contraria, pausa, pulso
static void pulso_seguro(gpio_num_t pin_off, gpio_num_t pin_on)
{
    gpio_set_level(pin_off, RELAY_OFF);
    vTaskDelay(pdMS_TO_TICKS(PAUSA_ENTRE_BOBINAS));
    gpio_set_level(pin_on, RELAY_ON);
    vTaskDelay(pdMS_TO_TICKS(PULSO_VALVULA_MS));
    gpio_set_level(pin_on, RELAY_OFF);
}

static bool leer_boton(gpio_num_t pin)
{
    if (gpio_get_level(pin) == 1)
    {
        vTaskDelay(pdMS_TO_TICKS(DEBOUNCE_MS));
        return gpio_get_level(pin) == 1;
    }
    return false;
}

static bool leer_sensor(gpio_num_t pin)
{
    if (gpio_get_level(pin) == 1)
    {
        vTaskDelay(pdMS_TO_TICKS(DEBOUNCE_MS));
        return gpio_get_level(pin) == 1;
    }
    return false;
}

// Espera que un sensor suba a HIGH
static bool esperar_sensor(gpio_num_t pin, uint32_t timeout_ms)
{
    uint32_t t_inicio = xTaskGetTickCount();
    while (!leer_sensor(pin))
    {
        if (leer_boton(PIN_STOP))
        {
            stop_solicitado = true;
            return false;
        }
        if ((xTaskGetTickCount() - t_inicio) > pdMS_TO_TICKS(timeout_ms))
        {
            ESP_LOGE(TAG, "TIMEOUT esperando HIGH en sensor GPIO %d", pin);
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return true;
}

// Espera que un sensor baje a LOW
static bool esperar_sensor_bajo(gpio_num_t pin, uint32_t timeout_ms)
{
    uint32_t t_inicio = xTaskGetTickCount();
    while (gpio_get_level(pin) != 0)
    {
        if (leer_boton(PIN_STOP))
        {
            stop_solicitado = true;
            return false;
        }
        if ((xTaskGetTickCount() - t_inicio) > pdMS_TO_TICKS(timeout_ms))
        {
            ESP_LOGE(TAG, "TIMEOUT esperando LOW en sensor GPIO %d", pin);
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return true;
}

// Espera que DOS sensores estén activos simultáneamente
static bool esperar_dos_sensores(uint32_t timeout_ms)
{
    uint32_t t_inicio = xTaskGetTickCount();

    while (1)
    {
        bool a0 = gpio_get_level(PIN_A0);
        bool b1 = gpio_get_level(PIN_B1);

        if (a0 && b1)
        {
            ESP_LOGI(TAG, "A0 y B1 activos");
            return true;
        }

        if (leer_boton(PIN_STOP))
        {
            stop_solicitado = true;
            return false;
        }

        if ((xTaskGetTickCount() - t_inicio) > pdMS_TO_TICKS(timeout_ms))
        {
            ESP_LOGE(TAG, "TIMEOUT esperando A0 y B1");
            return false;
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

/* ============================================================
 *  TAREA PRINCIPAL — MÁQUINA DE ESTADOS
 * ============================================================ */
static void tarea_secuencia(void *pvParameters)
{
    estado_t estado = ESTADO_ESPERA_START;
    stop_solicitado = false;

    ESP_LOGI(TAG, "Sistema listo. Esperando START...");

    while (1)
    {

        if (leer_boton(PIN_STOP) && estado != ESTADO_ESPERA_START)
            stop_solicitado = true;

        if (stop_solicitado && estado != ESTADO_ESPERA_START)
        {
            ESP_LOGW(TAG, "STOP activado. Deteniendo secuencia.");
            apagar_salidas();
            estado = ESTADO_ESPERA_START;
            stop_solicitado = false;
            ESP_LOGI(TAG, "Sistema detenido. Presione START para reiniciar.");
        }

        switch (estado)
        {

        case ESTADO_ESPERA_START:
            apagar_salidas();
            if (leer_boton(PIN_START))
            {
                ESP_LOGI(TAG, "START presionado. Iniciando secuencia...");
                vTaskDelay(pdMS_TO_TICKS(200));
                estado = ESTADO_A_PLUS;
            }
            break;

        // ── PASO 1: A+ ───────────────────────────────────────────────
        // 3/2 monoestable: energizar relé → vástago avanza
        case ESTADO_A_PLUS:
            ESP_LOGI(TAG, "[1] A+ — Energizando PIN_A_PLUS");
            gpio_set_level(PIN_A_PLUS, RELAY_ON);
            estado = ESTADO_ESPERA_A1;
            break;

        case ESTADO_ESPERA_A1:
            if (!esperar_sensor(PIN_A1, TIMEOUT_SENSOR_MS))
            {
                estado = stop_solicitado ? ESTADO_ESPERA_START : ESTADO_ERROR;
            }
            else
            {
                ESP_LOGI(TAG, "[1] A extendido");
                estado = ESTADO_AB;
            }
            break;

        // ── PASO 2: A− // B+ ─────────────────────────────────────────
        // A−: cortar relé → muelle retrae (3/2 monoestable)
        // B+: pulso biestable
        case ESTADO_AB:
            ESP_LOGI(TAG, "[2] A- (cortar relé) + B+ (pulso biestable)");
            gpio_set_level(PIN_A_PLUS, RELAY_OFF);
            pulso_seguro(PIN_B_MINUS, PIN_AB);
            estado = ESTADO_ESPERA_AB;
            break;

        case ESTADO_ESPERA_AB:
            ESP_LOGI(TAG, "[2] Esperando A0 y B1 activos...");

            if (!esperar_dos_sensores(TIMEOUT_SENSOR_MS))
            {
                estado = stop_solicitado ? ESTADO_ESPERA_START : ESTADO_ERROR;
            }
            else
            {
                ESP_LOGI(TAG, "[2] A retraido y B extendido — pasando a V+");
                estado = ESTADO_V_PLUS;
            }
            break;

        // ── PASO 3: V+ ───────────────────────────────────────────────
        // 3/2 monoestable: energizar relé → ventosa activa
        case ESTADO_V_PLUS:
            ESP_LOGI(TAG, "[3] V+ — Energizando PIN_V_PLUS");
            gpio_set_level(PIN_V_PLUS, RELAY_ON);
            estado = ESTADO_ESPERA_V1;
            break;

        case ESTADO_ESPERA_V1:
            if (!esperar_sensor(PIN_V1, TIMEOUT_SENSOR_MS))
            {
                estado = stop_solicitado ? ESTADO_ESPERA_START : ESTADO_ERROR;
            }
            else
            {
                ESP_LOGI(TAG, "[3] Ventosa activa");
                estado = ESTADO_TIMER_T1;
            }
            break;

        // ── PASO 4: Temporizador T1 ───────────────────────────────────
        case ESTADO_TIMER_T1:
            ESP_LOGI(TAG, "[4] T1 = %d ms", TIEMPO_T1_MS);
            vTaskDelay(pdMS_TO_TICKS(TIEMPO_T1_MS));
            if (leer_boton(PIN_STOP))
            {
                stop_solicitado = true;
                estado = ESTADO_ESPERA_START;
            }
            else
            {
                ESP_LOGI(TAG, "[4] T1 completado");
                estado = ESTADO_B_MINUS;
            }
            break;

        // ── PASO 5: B− ───────────────────────────────────────────────
        // Pulso biestable
        case ESTADO_B_MINUS:
            ESP_LOGI(TAG, "[5] B- — Pulso biestable");
            pulso_seguro(PIN_AB, PIN_B_MINUS);
            estado = ESTADO_ESPERA_B0;
            break;

        case ESTADO_ESPERA_B0:
            if (!esperar_sensor(PIN_B0, TIMEOUT_SENSOR_MS))
            {
                estado = stop_solicitado ? ESTADO_ESPERA_START : ESTADO_ERROR;
            }
            else
            {
                ESP_LOGI(TAG, "[5] B retraido");
                estado = ESTADO_V_MINUS;
            }
            break;

        // ── PASO 6: V− ───────────────────────────────────────────────
        // 3/2 monoestable: cortar relé → muelle desactiva ventosa
        // Confirmación: esperar que PIN_V1 baje a LOW
        case ESTADO_V_MINUS:
            ESP_LOGI(TAG, "[6] V- — Cortando PIN_V_PLUS");
            gpio_set_level(PIN_V_PLUS, RELAY_OFF);
            estado = ESTADO_ESPERA_V0;
            break;

        case ESTADO_ESPERA_V0:
            if (!esperar_sensor_bajo(PIN_V1, TIMEOUT_SENSOR_MS))
            {
                estado = stop_solicitado ? ESTADO_ESPERA_START : ESTADO_ERROR;
            }
            else
            {
                ESP_LOGI(TAG, "[6] Ventosa desactivada");
                estado = ESTADO_FIN_CICLO;
            }
            break;

        case ESTADO_FIN_CICLO:
            ESP_LOGI(TAG, "======================================");
            ESP_LOGI(TAG, "  CICLO COMPLETADO");
            ESP_LOGI(TAG, "======================================");
            estado = ESTADO_ESPERA_START;
            break;

        case ESTADO_ERROR:
            apagar_salidas();
            ESP_LOGE(TAG, "ERROR en secuencia. Revisa sensores FESTO.");
            ESP_LOGE(TAG, "Presiona START para reintentar.");
            estado = ESTADO_ESPERA_START;
            break;

        default:
            estado = ESTADO_ESPERA_START;
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ============================================================
 *  APP MAIN
 * ============================================================ */
void app_main(void)
{
    ESP_LOGI(TAG, "Secuencia Neumatica FESTO v4");
    ESP_LOGI(TAG, "A(3/2 mono) | B(5/2 biest) | V(3/2 mono, 1 sensor)");
    ESP_LOGI(TAG, "Seq: A+ | (A- // B+) | V+ | T1 | B- | V-");

    gpio_init_pines();

    xTaskCreate(tarea_secuencia, "secuencia", 4096, NULL, 5, NULL);
}