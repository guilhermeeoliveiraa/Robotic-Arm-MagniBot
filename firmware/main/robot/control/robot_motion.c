
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"

#include "servo.h"
#include "sensor.h"
#include "robot_internal.h"

static const char *TAG = "ROBOT_MOTION";

// ============================================================
// ATUALIZAR POSICAO ESTIMADA DA BASE
// ============================================================

static void robot_base_update(
    int64_t elapsed_us,
    int direction
)
{
    float elapsed_seconds =
        (float)elapsed_us / 1000000.0f;

    float angle_change =
        BASE_SPEED_DEG_PER_SEC * elapsed_seconds;

    g_robot.base_position_deg +=
        direction * angle_change;
}

// ============================================================
// MOVIMENTAR BASE POR TEMPO
// ============================================================

void robot_base_rotate_for_ms(
    int pulse_us,
    uint32_t duration_ms
)
{
    int direction = 0;

    if (pulse_us > BASE_STOP_PULSE_US) {
        direction = 1;
    } else if (pulse_us < BASE_STOP_PULSE_US) {
        direction = -1;
    }

    if (direction == 0 || duration_ms == 0) {
        servo_base_move(BASE_STOP_PULSE_US);
        return;
    }

    servo_base_move(pulse_us);

    int64_t start_us = esp_timer_get_time();
    int64_t previous_us = start_us;

    while ((esp_timer_get_time() - start_us) <
           ((int64_t)duration_ms * 1000)) {

        vTaskDelay(
            pdMS_TO_TICKS(BASE_UPDATE_INTERVAL_MS)
        );

        int64_t now_us = esp_timer_get_time();

        robot_base_update(
            now_us - previous_us,
            direction
        );

        previous_us = now_us;
    }

    servo_base_move(BASE_STOP_PULSE_US);
}

// ============================================================
// MOVIMENTAR BASE PARA UMA COORDENADA
// ============================================================

void robot_base_move_to_angle(float target_angle)
{
    float difference =
        target_angle - g_robot.base_position_deg;

    float absolute_difference =
        difference >= 0.0f ? difference : -difference;

    if (absolute_difference < 0.5f) {
        servo_base_move(BASE_STOP_PULSE_US);
        return;
    }

    uint32_t duration_ms =
        (uint32_t)(
            (absolute_difference /
             BASE_SPEED_DEG_PER_SEC) * 1000.0f + 0.5f
        );

    if (difference > 0.0f) {

        ESP_LOGI(
            TAG,
            "Base para direita. Destino: %.1f graus",
            target_angle
        );

        robot_base_rotate_for_ms(
            BASE_RIGHT_PULSE_US,
            duration_ms
        );

    } else {

        ESP_LOGI(
            TAG,
            "Base para esquerda. Destino: %.1f graus",
            target_angle
        );

        robot_base_rotate_for_ms(
            BASE_LEFT_PULSE_US,
            duration_ms
        );
    }

    ESP_LOGI(
        TAG,
        "Posicao estimada da base: %.1f graus",
        g_robot.base_position_deg
    );
}

// ============================================================
// VERIFICAR DETECCAO DO OBJETO
// ============================================================

static bool robot_object_detected(void)
{
    int distance = sensor_get_distance_mm();

    int64_t sample_time =
        sensor_get_timestamp_us();

    int64_t now =
        esp_timer_get_time();

    if (distance <= 0 ||
        distance >= SCAN_DISTANCE_THRESHOLD_MM) {
        return false;
    }

    if (sample_time <= 0 || sample_time > now) {
        return false;
    }

    if ((now - sample_time) >
        ((int64_t)TOF_MAX_AGE_MS * 1000)) {
        return false;
    }

    return true;
}

// ============================================================
// ESPERA E DETECTA DURANTE A VARREDURA
// ============================================================

bool robot_scan_wait_or_detect(
    uint32_t duration_ms,
    int base_pulse_us
)
{
    int direction = 0;

    if (base_pulse_us > BASE_STOP_PULSE_US) {
        direction = 1;
    } else if (base_pulse_us < BASE_STOP_PULSE_US) {
        direction = -1;
    }

    int64_t start_us = esp_timer_get_time();
    int64_t previous_us = start_us;

    while ((esp_timer_get_time() - start_us) <
           ((int64_t)duration_ms * 1000)) {

        vTaskDelay(
            pdMS_TO_TICKS(SCAN_CHECK_INTERVAL_MS)
        );

        int64_t now_us = esp_timer_get_time();

        robot_base_update(
            now_us - previous_us,
            direction
        );

        previous_us = now_us;

        if (robot_object_detected()) {

            int distance = sensor_get_distance_mm();

            int64_t sample_time =
                sensor_get_timestamp_us();

            // Obtem o instante depois de ler os dados.
            int64_t sample_now_us = esp_timer_get_time();

            int64_t sample_age =
                sample_now_us - sample_time;

            if (sample_age < 0) {
                sample_age = 0;
            }

            if (sample_age >
                ((int64_t)TOF_MAX_AGE_MS * 1000)) {
                sample_age =
                    (int64_t)TOF_MAX_AGE_MS * 1000;
            }

            float angle_correction =
                BASE_SPEED_DEG_PER_SEC *
                ((float)sample_age / 1000000.0f);

            g_robot.object_angle_deg =
                g_robot.base_position_deg -
                (direction * angle_correction);

            g_robot.object_distance_mm = distance;

            g_robot.object_found = true;

            printf(
                "OBJETO DETECTADO: distancia=%d mm, angulo estimado=%.1f graus\n",
                g_robot.object_distance_mm,
                g_robot.object_angle_deg
            );

            fflush(stdout);

            servo_base_move(BASE_STOP_PULSE_US);

            return true;
        }
    }

    return false;
}
