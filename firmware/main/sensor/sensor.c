#include <stdint.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/i2c_master.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "vl53l0x.h"
#include "sensor.h"

// ============================================================
// CONFIGURACOES
// ============================================================

static const char *TAG = "VL53L0X";

#define GPIO_VL53L0X_SDA           GPIO_NUM_11
#define GPIO_VL53L0X_SCL           GPIO_NUM_12

#define I2C_PORT                   I2C_NUM_0
#define VL53L0X_ADDRESS            0x29

#define TELEMETRY_INTERVAL_MS      50
#define SENSOR_INIT_RETRY_DELAY_MS 500

#define MAX_VALID_DISTANCE_MM      8190

#define MAX_MEASURE_ERRORS         5

// ============================================================
// CODIGOS DE DIAGNOSTICO
// ============================================================
    
#define SENSOR_DIAG_MEASURE_ERROR  (-1) // Erro durante a execucao da medicao.
#define SENSOR_DIAG_INVALID_DATA   (-2) // Dados retornados pelo sensor sao invalidos.
#define SENSOR_DIAG_OUT_OF_RANGE   (-3) // Distancia fora do alcance valido (>= 8190 mm).
#define SENSOR_DIAG_NOT_READY      (-4) // Sensor ainda nao inicializado ou indisponivel.
#define SENSOR_DIAG_OK              (0) // Medicao realizada com sucesso.

// ============================================================
// SENSOR
// ============================================================

static i2c_master_bus_handle_t g_i2c_bus = NULL;

static vl53l0x_handle_t g_tof_sensor = NULL;

static bool g_tof_ready = false;

static int g_distance_mm = SENSOR_DIAG_NOT_READY;

static int64_t g_distance_timestamp_us = 0;

static sensor_status_t g_sensor_status =
    SENSOR_STATUS_NOT_INITIALIZED;

static portMUX_TYPE g_sensor_mux =
    portMUX_INITIALIZER_UNLOCKED;

// ============================================================
// PROTOTIPOS
// ============================================================

static esp_err_t i2c_master_init(void);

static esp_err_t vl53l0x_check_i2c(void);

static esp_err_t vl53l0x_init_sensor(void);

static void tof_telemetry_task(void *pvParameters);

// ============================================================
// I2C
// ============================================================

static esp_err_t i2c_master_init(void)
{
    if (g_i2c_bus != NULL) {
        return ESP_OK;
    }

    i2c_master_bus_config_t config = {
        .i2c_port = I2C_PORT,
        .sda_io_num = GPIO_VL53L0X_SDA,
        .scl_io_num = GPIO_VL53L0X_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true
    };

    esp_err_t ret = i2c_new_master_bus(
        &config,
        &g_i2c_bus
    );

    if (ret != ESP_OK) {
        g_i2c_bus = NULL;

        ESP_LOGE(
            TAG,
            "Falha ao inicializar I2C: %s",
            esp_err_to_name(ret)
        );

        return ret;
    }

    ESP_LOGI(
        TAG,
        "I2C inicializado. SDA=%d SCL=%d",
        GPIO_VL53L0X_SDA,
        GPIO_VL53L0X_SCL
    );

    return ESP_OK;
}

// ============================================================
// TESTE I2C
// ============================================================

static esp_err_t vl53l0x_check_i2c(void)
{
    if (g_i2c_bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    return i2c_master_probe(
        g_i2c_bus,
        VL53L0X_ADDRESS,
        1000
    );
}

// ============================================================
// INICIALIZACAO VL53L0X
// ============================================================

static esp_err_t vl53l0x_init_sensor(void)
{
    esp_err_t ret;

    if (g_i2c_bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    ret = vl53l0x_check_i2c();

    if (ret != ESP_OK) {
        return ret;
    }

    if (g_tof_sensor == NULL) {
        ret = vl53l0x_create(
            &g_tof_sensor,
            g_i2c_bus
        );

        if (ret != ESP_OK) {
            g_tof_sensor = NULL;

            ESP_LOGE(
                TAG,
                "Erro ao criar sensor: %s",
                esp_err_to_name(ret)
            );

            return ret;
        }
    }

    ret = vl53l0x_init(g_tof_sensor);

    if (ret != ESP_OK) {
        ESP_LOGE(
            TAG,
            "Erro na inicializacao: %s",
            esp_err_to_name(ret)
        );

        return ret;
    }

    ret = vl53l0x_set_profile(
        g_tof_sensor,
        VL53L0X_PROFILE_HIGH_SPEED
    );

    if (ret != ESP_OK) {
        ESP_LOGE(
            TAG,
            "Erro ao configurar perfil: %s",
            esp_err_to_name(ret)
        );

        return ret;
    }

    ret = vl53l0x_set_mode(
        g_tof_sensor,
        VL53L0X_MODE_SINGLE
    );

    if (ret != ESP_OK) {
        ESP_LOGE(
            TAG,
            "Erro ao configurar modo SINGLE: %s",
            esp_err_to_name(ret)
        );

        return ret;
    }

    ESP_LOGI(
        TAG,
        "VL53L0X inicializado com sucesso."
    );

    return ESP_OK;
}

// ============================================================
// INICIALIZACAO GERAL DO SENSOR
// ============================================================

void sensor_init(void)
{
    portENTER_CRITICAL(&g_sensor_mux);

    g_tof_ready = false;

    g_distance_mm = SENSOR_DIAG_NOT_READY;

    g_distance_timestamp_us = 0;

    g_sensor_status = SENSOR_STATUS_NOT_INITIALIZED;

    portEXIT_CRITICAL(&g_sensor_mux);

    ESP_LOGI(
        TAG,
        "Modulo do sensor inicializado. Aguardando tarefa de leitura."
    );
}

// ============================================================
// CONSULTA DISTANCIA
// ============================================================

int sensor_get_distance_mm(void)
{
    int distance;

    portENTER_CRITICAL(&g_sensor_mux);

    distance = g_distance_mm;

    portEXIT_CRITICAL(&g_sensor_mux);

    return distance;
}

// ============================================================
// CONSULTA TIMESTAMP
// ============================================================

int64_t sensor_get_timestamp_us(void)
{
    int64_t timestamp;

    portENTER_CRITICAL(&g_sensor_mux);

    timestamp = g_distance_timestamp_us;

    portEXIT_CRITICAL(&g_sensor_mux);

    return timestamp;
}

// ============================================================
// CONSULTA ESTADO DO SENSOR
// ============================================================

sensor_status_t sensor_get_status(void)
{
    sensor_status_t status;

    portENTER_CRITICAL(&g_sensor_mux);

    status = g_sensor_status;

    portEXIT_CRITICAL(&g_sensor_mux);

    return status;
}

// ============================================================
// ATUALIZACAO DO ESTADO DO SENSOR
// ============================================================

static void sensor_set_error(void)
{
    portENTER_CRITICAL(&g_sensor_mux);

    g_distance_mm = SENSOR_DIAG_NOT_READY;

    g_distance_timestamp_us = 0;

    g_sensor_status = SENSOR_STATUS_ERROR;

    portEXIT_CRITICAL(&g_sensor_mux);
}

// ============================================================
// TAREFA DE LEITURA E TELEMETRIA
// ============================================================

static void tof_telemetry_task(void *pvParameters)
{
    (void)pvParameters;

    vl53l0x_data_t data = {0};

    uint32_t init_attempts = 0;

    uint32_t measure_errors = 0;

    while (1) {

        // ----------------------------------------------------
        // INICIALIZACAO E RECUPERACAO DO SENSOR
        // ----------------------------------------------------

        if (!g_tof_ready) {

            init_attempts++;

            esp_err_t ret = i2c_master_init();

            if (ret == ESP_OK) {
                ret = vl53l0x_init_sensor();
            }

            if (ret == ESP_OK) {

                portENTER_CRITICAL(&g_sensor_mux);

                g_tof_ready = true;

                g_distance_mm = SENSOR_DIAG_NOT_READY;

                g_distance_timestamp_us = 0;

                g_sensor_status = SENSOR_STATUS_NO_TARGET;

                portEXIT_CRITICAL(&g_sensor_mux);

                measure_errors = 0;

                ESP_LOGI(
                    TAG,
                    "Sensor pronto apos %lu tentativa(s).",
                    (unsigned long)init_attempts
                );

                init_attempts = 0;
            }

            else {

                sensor_set_error();

                if (init_attempts == 1 || init_attempts % 10 == 0) {

                    ESP_LOGW(
                        TAG,
                        "Sensor indisponivel. Tentativa %lu: %s",
                        (unsigned long)init_attempts,
                        esp_err_to_name(ret)
                    );
                }

                if (g_i2c_bus != NULL) {

                    esp_err_t reset_ret =
                        i2c_master_bus_reset(g_i2c_bus);

                    if (reset_ret != ESP_OK) {

                        ESP_LOGW(
                            TAG,
                            "Falha ao recuperar I2C: %s",
                            esp_err_to_name(reset_ret)
                        );
                    }
                }

                vTaskDelay(
                    pdMS_TO_TICKS(SENSOR_INIT_RETRY_DELAY_MS)
                );

                continue;
            }
        }

        // ----------------------------------------------------
        // MEDICAO
        // ----------------------------------------------------

        data = (vl53l0x_data_t){0};

        esp_err_t ret = vl53l0x_single_measure(
            g_tof_sensor,
            &data
        );

        int distance = (int)data.distance_mm;

        int diagnostic_code;

        if (ret != ESP_OK) {

            diagnostic_code = SENSOR_DIAG_MEASURE_ERROR;

            measure_errors++;
        }

        else if (!data.valid) {

            diagnostic_code = SENSOR_DIAG_INVALID_DATA;

            measure_errors = 0;
        }

        else if (data.distance_mm >= MAX_VALID_DISTANCE_MM) {

            diagnostic_code = SENSOR_DIAG_OUT_OF_RANGE;

            measure_errors = 0;
        }

        else {

            diagnostic_code = SENSOR_DIAG_OK;

            measure_errors = 0;
        }

        // ----------------------------------------------------
        // ATUALIZACAO DOS DADOS COMPARTILHADOS
        // ----------------------------------------------------

        portENTER_CRITICAL(&g_sensor_mux);

        g_distance_mm = distance;

        if (diagnostic_code == SENSOR_DIAG_OK) {

            g_distance_timestamp_us = esp_timer_get_time();

            g_sensor_status = SENSOR_STATUS_OK;
        }

        else if (
            diagnostic_code == SENSOR_DIAG_INVALID_DATA ||
            diagnostic_code == SENSOR_DIAG_OUT_OF_RANGE
        ) {

            g_distance_timestamp_us = 0;

            g_sensor_status = SENSOR_STATUS_NO_TARGET;
        }

        else {

            g_distance_timestamp_us = 0;

            g_sensor_status = SENSOR_STATUS_ERROR;
        }

        portEXIT_CRITICAL(&g_sensor_mux);

        // ----------------------------------------------------
        // RECUPERACAO APOS FALHAS CONSECUTIVAS
        // ----------------------------------------------------

        if (measure_errors >= MAX_MEASURE_ERRORS) {

            ESP_LOGW(
                TAG,
                "Muitas falhas consecutivas. Tentando reinicializar sensor."
            );

            g_tof_ready = false;

            sensor_set_error();

            continue;
        }

        // ----------------------------------------------------
        // INTERVALO DE AMOSTRAGEM
        // ----------------------------------------------------

        vTaskDelay(
            pdMS_TO_TICKS(TELEMETRY_INTERVAL_MS)
        );
    }
}

// ============================================================
// INICIAR TAREFA
// ============================================================

void sensor_start(void)
{
    BaseType_t result = xTaskCreate(
        tof_telemetry_task,
        "tof_telemetry",
        4096,
        NULL,
        5,
        NULL
    );

    if (result != pdPASS) {

        ESP_LOGE(
            TAG,
            "Falha ao criar tarefa do sensor."
        );

        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    ESP_LOGI(
        TAG,
        "Tarefa do sensor iniciada."
    );
}