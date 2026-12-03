
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_err.h"
#include "esp_log.h"

#include "robot.h"
#include "rgb_led.h"
#include "robot_internal.h"

// ============================================================
// CONFIGURACOES
// ============================================================

static const char *TAG = "ROBOT";

// ============================================================
// VARIAVEIS
// ============================================================

static robot_state_t g_robot_state = IDLE;

static QueueHandle_t g_event_queue = NULL;

robot_context_t g_robot;

// ============================================================
// ENVIO DE EVENTOS
// ============================================================

void robot_post_event(robot_event_t event)
{
    if (g_event_queue == NULL) {
        return;
    }

    if (xQueueSend(g_event_queue, &event, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Fila de eventos cheia.");
    }
}

// ============================================================
// INICIALIZACAO
// ============================================================

void robot_init(void)
{
    g_robot_state = IDLE;

    g_robot.scan_count = 0;

    g_robot.base_position_deg = BASE_REFERENCE_ANGLE;

    g_robot.object_angle_deg = 0.0f;

    g_robot.object_distance_mm = -1;

    g_robot.object_found = false;

    g_event_queue = xQueueCreate(
        10,
        sizeof(robot_event_t)
    );

    if (g_event_queue == NULL) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    rgb_led_set_state(IDLE);
}

// ============================================================
// MAQUINA DE ESTADOS
// ============================================================

static void state_machine_handle_event(robot_event_t event)
{
    robot_state_t previous_state = g_robot_state;

    switch (g_robot_state) {

        // ----------------------------------------------------
        // IDLE
        // ----------------------------------------------------

        case IDLE:

            if (event == EVENT_SINGLE_TAP) {
                g_robot_state = RUN_VARREDURA;
            }

            break;

        // ----------------------------------------------------
        // RUN_VARREDURA
        // ----------------------------------------------------

        case RUN_VARREDURA:

            if (event == EVENT_SCAN_FINISHED) {
                g_robot_state = VARREDURA_CONCLUIDA;
            }

            break;

        // ----------------------------------------------------
        // VARREDURA_CONCLUIDA
        // ----------------------------------------------------

        case VARREDURA_CONCLUIDA:

            if (event == EVENT_DOUBLE_TAP) {

                if (g_robot.object_found) {
                    g_robot_state = RUN_DESLOCAMENTO;
                } else {
                    ESP_LOGW(
                        TAG,
                        "Nao existe objeto para transportar."
                    );
                }
            }

            else if (event == EVENT_LONG_PRESS) {

                ESP_LOGI(TAG, "Reiniciando varredura.");

                g_robot_state = RUN_VARREDURA;
            }

            break;

        // ----------------------------------------------------
        // RUN_DESLOCAMENTO
        // ----------------------------------------------------

        case RUN_DESLOCAMENTO:

            if (event == EVENT_OPERATION_FINISHED) {
                g_robot_state = IDLE;
            }

            break;

        default:

            g_robot_state = IDLE;

            break;
    }

    if (previous_state != g_robot_state) {

        ESP_LOGI(
            TAG,
            "Transicao de estado: %d -> %d",
            previous_state,
            g_robot_state
        );

        rgb_led_set_state(g_robot_state);
    }
}

// ============================================================
// TAREFA DA MAQUINA DE ESTADOS
// ============================================================

static void robot_state_task(void *pvParameters)
{
    (void)pvParameters;

    robot_state_t executed_state = (robot_state_t)-1;

    robot_event_t event;

    while (1) {

        // Executa a rotina quando o estado muda.
        if (executed_state != g_robot_state) {

            executed_state = g_robot_state;

            switch (g_robot_state) {

                case IDLE:
                    robot_idle_execute();
                    break;

                case RUN_VARREDURA:
                    robot_scan_execute();
                    break;

                case VARREDURA_CONCLUIDA:
                    robot_scan_finished_execute();
                    break;

                case RUN_DESLOCAMENTO:
                    robot_displacement_execute();
                    break;

                default:
                    break;
            }
        }

        // Aguarda eventos.
        if (xQueueReceive(
                g_event_queue,
                &event,
                pdMS_TO_TICKS(20)
            ) == pdTRUE) {

            ESP_LOGI(TAG, "Evento recebido: %d", event);

            state_machine_handle_event(event);
        }
    }
}

// ============================================================
// INICIAR TAREFA
// ============================================================

void robot_start(void)
{
    BaseType_t result = xTaskCreate(
        robot_state_task,
        "robot_state_task",
        4096,
        NULL,
        6,
        NULL
    );

    if (result != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }
}
