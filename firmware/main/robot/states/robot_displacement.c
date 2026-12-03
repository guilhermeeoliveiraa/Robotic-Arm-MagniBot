#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"

#include "servo.h"
#include "sensor.h"
#include "robot.h"
#include "robot_internal.h"

static const char *TAG = "ROBOT_DISPLACEMENT";

// ============================================================
// CONFIGURACAO DA APROXIMACAO
// ============================================================

#define OBJECT_TARGET_DISTANCE_MM       50
#define SENSOR_MAX_AGE_US               500000
#define SENSOR_WAIT_MS                  100
#define ARM_SETTLE_TIME_MS              200

#define SCAN_SHOULDER_ANGLE              118
#define SCAN_ELBOW_ANGLE                 64

#define SHOULDER_STEP                    2
#define ELBOW_STEP                       3

#define SHOULDER_MIN_APPROACH             90
#define ELBOW_MIN_APPROACH                0

#define MAX_APPROACH_STEPS                25

// ============================================================
// LEITURA DO SENSOR
// ============================================================

static bool robot_read_object_distance(int *distance_mm)
{
    int distance;
    int64_t timestamp;
    int64_t now;

    ESP_LOGI(TAG, "[SENSOR] Solicitando leitura de distancia.");

    for (int attempt = 0; attempt < 5; attempt++) {

        distance = sensor_get_distance_mm();
        timestamp = sensor_get_timestamp_us();
        now = esp_timer_get_time();

        if (distance > 0 &&
            timestamp > 0 &&
            (now - timestamp) <= SENSOR_MAX_AGE_US) {

            *distance_mm = distance;

            ESP_LOGI(TAG, "[SENSOR] Distancia: %d mm.", distance);

            return true;
        }

        ESP_LOGW(
            TAG,
            "[SENSOR] Leitura indisponivel. Tentativa %d/5.",
            attempt + 1
        );

        vTaskDelay(pdMS_TO_TICKS(SENSOR_WAIT_MS));
    }

    ESP_LOGE(TAG, "[SENSOR] Falha ao obter leitura valida.");

    return false;
}

// ============================================================
// APROXIMACAO DO OBJETO
// ============================================================

static bool robot_approach_object(void)
{
    int shoulder_angle = SCAN_SHOULDER_ANGLE;
    int elbow_angle = SCAN_ELBOW_ANGLE;

    int distance_mm = -1;

    ESP_LOGI(TAG, "========== APROXIMACAO ==========");

    // Posicao inicial do braco.
    servo_move(SERVO_PUNHO_FLEXAO, 140, 90);
    servo_move(SERVO_COTOVELO, 64, 90);
    servo_move(SERVO_OMBRO, 118, 90);
    servo_move(SERVO_GARRA, 150, 90);

    if (!robot_read_object_distance(&distance_mm)) {
        return false;
    }

    for (int step = 0; step < MAX_APPROACH_STEPS; step++) {

        if (distance_mm <= OBJECT_TARGET_DISTANCE_MM) {

            ESP_LOGI(
                TAG,
                "[APROXIMACAO] Distancia desejada alcancada: %d mm.",
                distance_mm
            );

            return true;
        }

        if (shoulder_angle <= SHOULDER_MIN_APPROACH &&
            elbow_angle <= ELBOW_MIN_APPROACH) {

            ESP_LOGW(TAG, "[APROXIMACAO] Limite mecanico atingido.");

            return false;
        }

        ESP_LOGI(
            TAG,
            "[APROXIMACAO] Movimento %d/%d | Distancia: %d mm.",
            step + 1,
            MAX_APPROACH_STEPS,
            distance_mm
        );

        // Ajustar ombro.
        if (shoulder_angle > SHOULDER_MIN_APPROACH) {

            shoulder_angle -= SHOULDER_STEP;

            if (shoulder_angle < SHOULDER_MIN_APPROACH) {
                shoulder_angle = SHOULDER_MIN_APPROACH;
            }

            servo_move(SERVO_OMBRO, shoulder_angle, 40);
        }

        // Ajustar cotovelo.
        if (elbow_angle > ELBOW_MIN_APPROACH) {

            elbow_angle -= ELBOW_STEP;

            if (elbow_angle < ELBOW_MIN_APPROACH) {
                elbow_angle = ELBOW_MIN_APPROACH;
            }

            servo_move(SERVO_COTOVELO, elbow_angle, 40);
        }

        vTaskDelay(pdMS_TO_TICKS(ARM_SETTLE_TIME_MS));

        if (!robot_read_object_distance(&distance_mm)) {
            return false;
        }

        ESP_LOGI(
            TAG,
            "[APROXIMACAO] Ombro=%d | Cotovelo=%d | Distancia=%d mm.",
            shoulder_angle,
            elbow_angle,
            distance_mm
        );
    }

    ESP_LOGW(TAG, "[APROXIMACAO] Numero maximo de movimentos atingido.");

    return false;
}

// ============================================================
// CAPTURA DO OBJETO
// ============================================================

static void robot_grab_object(void)
{
    ESP_LOGI(TAG, "========== CAPTURA ==========");

    // Posicionamento final para pegar o objeto.
    servo_move(SERVO_COTOVELO, 60, 90);
    servo_move(SERVO_COTOVELO, 55, 90);
    servo_move(SERVO_COTOVELO, 40, 90);
    servo_move(SERVO_COTOVELO, 30, 90);

    servo_move(SERVO_OMBRO, 100, 90);

    servo_move(SERVO_GARRA, 135, 90);

    // Baixa o punho.
    servo_move(SERVO_PUNHO_FLEXAO, 81, 90);

    // Fecha a garra.
    servo_move(SERVO_GARRA, 0, 35);

    vTaskDelay(pdMS_TO_TICKS(300));

    servo_move(SERVO_GARRA, 0, 35);

    vTaskDelay(pdMS_TO_TICKS(300));

    ESP_LOGI(TAG, "[CAPTURA] Objeto apreendido.");
}

// ============================================================
// TRANSPORTE DO OBJETO
// ============================================================

static void robot_transport_object(void)
{
    ESP_LOGI(TAG, "========== TRANSPORTE ==========");

    servo_move(SERVO_OMBRO, 145, 90);
    servo_move(SERVO_COTOVELO, 55, 90);
    servo_move(SERVO_PUNHO_ROTACAO, 63, 90);

    ESP_LOGI(TAG, "[TRANSPORTE] Retornando base para posicao inicial.");

    robot_base_move_to_angle(BASE_REFERENCE_ANGLE);

    servo_base_move(BASE_STOP_PULSE_US);

    vTaskDelay(pdMS_TO_TICKS(300));
}

// ============================================================
// SOLTURA DO OBJETO
// ============================================================

static void robot_release_object(void)
{
    ESP_LOGI(TAG, "========== SOLTURA ==========");

    // Posicao para soltar.
    servo_move(SERVO_PUNHO_FLEXAO, 140, 90);
    servo_move(SERVO_OMBRO, 118, 90);
    servo_move(SERVO_COTOVELO, 64, 90);

    // Baixa o punho.
    servo_move(SERVO_PUNHO_FLEXAO, 81, 90);

    // Abre a garra.
    servo_move(SERVO_GARRA, 70, 60);

    vTaskDelay(pdMS_TO_TICKS(300));

    servo_move(SERVO_GARRA, 70, 60);

    vTaskDelay(pdMS_TO_TICKS(300));

    ESP_LOGI(TAG, "[SOLTURA] Objeto depositado.");
}

// ============================================================
// RETORNO A POSICAO DE REPOUSO
// ============================================================

static void robot_return_to_idle_position(void)
{
    ESP_LOGI(TAG, "========== RETORNO AO REPOUSO ==========");

    servo_move(SERVO_PUNHO_FLEXAO, 81, 90);
    servo_move(SERVO_COTOVELO, 55, 90);
    servo_move(SERVO_OMBRO, 145, 90);
    servo_move(SERVO_PUNHO_ROTACAO, 63, 90);

    robot_base_move_to_angle(BASE_REFERENCE_ANGLE);

    servo_base_move(BASE_STOP_PULSE_US);

    ESP_LOGI(TAG, "[REPOUSO] Posicao inicial alcancada.");
}

// ============================================================
// ESTADO RUN_DISPLACEMENT
// ============================================================

void robot_displacement_execute(void)
{
    ESP_LOGI(TAG, "============================================");
    ESP_LOGI(TAG, "INICIO DA OPERACAO DE DESLOCAMENTO");
    ESP_LOGI(TAG, "============================================");

    if (!g_robot.object_found) {

        ESP_LOGW(TAG, "[INICIO] Nenhum objeto encontrado.");

        robot_post_event(EVENT_OPERATION_FINISHED);

        return;
    }

    ESP_LOGI(
        TAG,
        "[INICIO] Objeto: angulo=%.1f graus | distancia=%d mm.",
        g_robot.object_angle_deg,
        g_robot.object_distance_mm
    );

    // ETAPA 1: POSICIONAMENTO DA BASE.

    ESP_LOGI(TAG, "========== POSICIONAMENTO DA BASE ==========");

    robot_base_move_to_angle(g_robot.object_angle_deg);

    servo_base_move(BASE_STOP_PULSE_US);

    vTaskDelay(pdMS_TO_TICKS(300));

    // ETAPA 2: APROXIMACAO.

    if (!robot_approach_object()) {

        ESP_LOGE(TAG, "[FALHA] Aproximacao nao concluida.");

        robot_return_to_idle_position();

        g_robot.object_found = false;
        g_robot.object_distance_mm = -1;
        g_robot.object_angle_deg = 0.0f;

        robot_post_event(EVENT_OPERATION_FINISHED);

        return;
    }

    // ETAPA 3: CAPTURA.

    robot_grab_object();

    // ETAPA 4: TRANSPORTE.

    robot_transport_object();

    // ETAPA 5: SOLTURA.

    robot_release_object();

    // ETAPA 6: RETORNO.

    robot_return_to_idle_position();

    // ETAPA 7: FINALIZACAO.

    g_robot.object_found = false;
    g_robot.object_distance_mm = -1;
    g_robot.object_angle_deg = 0.0f;

    ESP_LOGI(TAG, "============================================");
    ESP_LOGI(TAG, "OPERACAO CONCLUIDA COM SUCESSO");
    ESP_LOGI(TAG, "RETORNANDO PARA IDLE");
    ESP_LOGI(TAG, "============================================");

    robot_post_event(EVENT_OPERATION_FINISHED);
}