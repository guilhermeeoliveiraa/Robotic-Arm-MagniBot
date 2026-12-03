
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"

#include "servo.h"
#include "robot.h"
#include "robot_internal.h"
#include "rgb_led.h"

static const char *TAG = "ROBOT_SCAN";

void robot_scan_execute(void)
{
    g_robot.scan_count++;

    // Limpa os dados da varredura anterior.
    g_robot.object_found = false;
    g_robot.object_distance_mm = -1;
    g_robot.object_angle_deg = 0.0f;

    ESP_LOGI(TAG, "Iniciando varredura numero %lu",
             (unsigned long)g_robot.scan_count);

    // --------------------------------------------------------
    // PREPARAR A BASE
    // --------------------------------------------------------

    servo_base_move(BASE_STOP_PULSE_US);

    robot_base_move_to_angle(BASE_REFERENCE_ANGLE);

    vTaskDelay(pdMS_TO_TICKS(300));

    // --------------------------------------------------------
    // PREPARAR O BRACO
    // --------------------------------------------------------

    ESP_LOGI(TAG, "Preparando braco para varredura.");
    
    servo_move(SERVO_PUNHO_FLEXAO, 140, 90);
    servo_move(SERVO_OMBRO, 118, 90);
    servo_move(SERVO_COTOVELO, 64, 90);
    servo_move(SERVO_GARRA, 150, 90);

    vTaskDelay(pdMS_TO_TICKS(1000));

    // --------------------------------------------------------
    // GIRAR PARA DIREITA
    // --------------------------------------------------------

    ESP_LOGI(TAG, "Varredura: direita.");

    servo_base_move(BASE_RIGHT_PULSE_US);

    robot_scan_wait_or_detect(1000, BASE_RIGHT_PULSE_US);

    servo_base_move(BASE_STOP_PULSE_US);

    vTaskDelay(pdMS_TO_TICKS(300));

    // --------------------------------------------------------
    // GIRAR PARA ESQUERDA
    // --------------------------------------------------------

    ESP_LOGI(TAG, "Varredura: esquerda.");

    servo_base_move(BASE_LEFT_PULSE_US);

    robot_scan_wait_or_detect(2000, BASE_LEFT_PULSE_US);

    servo_base_move(BASE_STOP_PULSE_US);

    vTaskDelay(pdMS_TO_TICKS(300));

    // --------------------------------------------------------
    // RETORNAR PARA DIREITA
    // --------------------------------------------------------

    ESP_LOGI(TAG, "Varredura: retorno ao centro.");

    servo_base_move(BASE_RIGHT_PULSE_US);

    robot_scan_wait_or_detect(1000, BASE_RIGHT_PULSE_US);

    // --------------------------------------------------------
    // FINALIZAR VARREDURA E RETORNAR A 0 GRAUS
    // --------------------------------------------------------

    servo_base_move(BASE_STOP_PULSE_US);

    vTaskDelay(pdMS_TO_TICKS(300));

    ESP_LOGI(TAG, "Varredura finalizada.");

    robot_base_move_to_angle(BASE_REFERENCE_ANGLE);

    servo_base_move(BASE_STOP_PULSE_US);

    // --------------------------------------------------------
    // RESULTADO
    // --------------------------------------------------------

    // // TESTE TEMPORARIO: FORCAR DETECCAO DE OBJETO
    // g_robot.object_found = true;
    // g_robot.object_angle_deg = g_robot.base_position_deg;
    // g_robot.object_distance_mm = 100;
    // ESP_LOGW(TAG, "[TESTE] Deteccao forcada para testar captura.");

    if (g_robot.object_found) {

        ESP_LOGI(TAG, "Objeto registrado!");
        ESP_LOGI(TAG, "Angulo salvo: %.1f graus",
                g_robot.object_angle_deg);
        ESP_LOGI(TAG, "Distancia salva: %d mm",
                g_robot.object_distance_mm);

    } else {

        ESP_LOGW(TAG,
                "Nenhum objeto encontrado. Valor medido no sensor: %d mm.", g_robot.object_distance_mm);
        rgb_led_set_red();

        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    ESP_LOGI(TAG, "Base retornou para referencia: %.1f graus.",
            g_robot.base_position_deg);
    

    // Posicao de repouso do braco.
    servo_move(SERVO_PUNHO_FLEXAO, 81, 90);
    servo_move(SERVO_OMBRO, 145, 90);
    servo_move(SERVO_COTOVELO, 55, 90);
    servo_move(SERVO_GARRA, 45, 90);

    // Solicita o retorno ao estado IDLE.
    robot_post_event(EVENT_SCAN_FINISHED);
}
