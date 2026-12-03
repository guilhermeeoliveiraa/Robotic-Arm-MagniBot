
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"

#include "servo.h"
#include "robot_internal.h"

static const char *TAG = "ROBOT_IDLE";

void robot_idle_execute(void)
{
    ESP_LOGI(TAG, "Estado IDLE.");

    // Para a base.
    servo_base_move(BASE_STOP_PULSE_US);

    // Retorna a base para a referencia estimada.
    robot_base_move_to_angle(BASE_REFERENCE_ANGLE);

    // Posicao de repouso do braco.
    servo_move(SERVO_OMBRO, 145, 90);
    servo_move(SERVO_COTOVELO, 55, 90);
    servo_move(SERVO_PUNHO_ROTACAO, 63, 90);
    servo_move(SERVO_PUNHO_FLEXAO, 81, 90);
    servo_move(SERVO_GARRA, 45, 90);

    ESP_LOGI(TAG, "Braco em repouso. Aguardando comando.");
}
