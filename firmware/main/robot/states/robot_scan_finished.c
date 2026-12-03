
#include "esp_log.h"

#include "servo.h"
#include "robot_internal.h"

static const char *TAG = "ROBOT_SCAN_FINISHED";

void robot_scan_finished_execute(void)
{
    ESP_LOGI(TAG, "Estado VARREDURA_CONCLUIDA.");

    servo_base_move(BASE_STOP_PULSE_US);

    if (g_robot.object_found) {

        ESP_LOGI(TAG, "Objeto disponivel para transporte.");

        ESP_LOGI(
            TAG,
            "Angulo: %.1f graus | Distancia: %d mm",
            g_robot.object_angle_deg,
            g_robot.object_distance_mm
        );

        ESP_LOGI(
            TAG,
            "Toque simples: iniciar transporte."
        );

    } else {

        ESP_LOGW(
            TAG,
            "Nenhum objeto encontrado. Long press para repetir a busca."
        );
    }
    
}
