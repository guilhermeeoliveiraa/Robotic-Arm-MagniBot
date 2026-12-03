#include <stdio.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"

#include "telemetry.h"
#include "servo.h"
#include "robot_internal.h"
#include "sensor.h"

static TaskHandle_t telemetry_task_handle = NULL;

esp_err_t telemetry_init(void)
{
    return ESP_OK;
}

esp_err_t telemetry_send(const telemetry_data_t *data)
{
    if (data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    //int distance_mm = sensor_get_distance_mm();

    printf("%d,%d,%d,%d,%d,%d\n",
        data->base,
        data->ombro,
        data->cotovelo,
        data->punho_rotacao,
        data->punho_flexao,
        data->garra
    );

    fflush(stdout);

    return ESP_OK;
}

static void telemetry_task(void *pvParameters)
{
    uint32_t interval_ms = (uint32_t)(uintptr_t)pvParameters;

    while (1) {
        telemetry_data_t data;

        data.base = (int)g_robot.base_position_deg;
        data.ombro = servo_get_angle(SERVO_OMBRO);
        data.cotovelo = servo_get_angle(SERVO_COTOVELO);
        data.punho_rotacao = servo_get_angle(SERVO_PUNHO_ROTACAO);
        data.punho_flexao = servo_get_angle(SERVO_PUNHO_FLEXAO);
        data.garra = servo_get_angle(SERVO_GARRA);

        telemetry_send(&data);

        vTaskDelay(pdMS_TO_TICKS(interval_ms));
    }
}

esp_err_t telemetry_start(uint32_t interval_ms)
{
    if (interval_ms == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    if (telemetry_task_handle != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    BaseType_t result = xTaskCreate(
        telemetry_task,
        "telemetry_task",
        2048,
        (void *)(uintptr_t)interval_ms,
        5,
        &telemetry_task_handle
    );

    return (result == pdPASS) ? ESP_OK : ESP_FAIL;
}

esp_err_t telemetry_stop(void)
{
    if (telemetry_task_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    vTaskDelete(telemetry_task_handle);
    telemetry_task_handle = NULL;

    return ESP_OK;
}