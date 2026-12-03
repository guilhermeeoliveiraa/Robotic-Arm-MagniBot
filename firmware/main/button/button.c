#include <stdint.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"

#include "esp_err.h"
#include "esp_timer.h"

#include "robot.h"
#include "button.h"
#include "servo.h"
#include "rgb_led.h"
#include "telemetry.h"

// ============================================================
// CONFIGURACOES
// ============================================================

#define GPIO_BUTTON             GPIO_NUM_7
#define GPIO_BUTTON_PANIC       GPIO_NUM_6

#define BUTTON_POLL_MS          10
#define BUTTON_DEBOUNCE_MS      30

#define SINGLE_TAP_MAX_MS       1000
#define DOUBLE_TAP_INTERVAL_MS  1000
#define LONG_PRESS_MIN_MS       2000

// ============================================================
// TAREFA DE EMERGENCIA
// ============================================================

static TaskHandle_t panic_task_handle = NULL;

static void panic_task(void *pvParameters)
{
    (void)pvParameters;

    while (1) {

        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        telemetry_stop();

        servo_disable_all();

        rgb_led_set_panic();
    }
}

// ============================================================
// INTERRUPCAO DO BOTAO DE PANICO
// ============================================================

static void IRAM_ATTR panic_isr_handler(void *arg)
{
    TaskHandle_t task_handle = (TaskHandle_t)arg;

    BaseType_t higher_priority_task_woken = pdFALSE;

    vTaskNotifyGiveFromISR(
        task_handle,
        &higher_priority_task_woken
    );

    if (higher_priority_task_woken) {
        portYIELD_FROM_ISR();
    }
}

// ============================================================
// INICIALIZACAO
// ============================================================

void button_init(void)
{
    gpio_config_t button_config = {
        .pin_bit_mask = (1ULL << GPIO_BUTTON),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&button_config));

    gpio_config_t panic_config = {
        .pin_bit_mask = (1ULL << GPIO_BUTTON_PANIC),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&panic_config));

    BaseType_t result = xTaskCreate(
        panic_task,
        "panic_task",
        3072,
        NULL,
        configMAX_PRIORITIES - 1,
        &panic_task_handle
    );

    if (result != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    esp_err_t err = gpio_install_isr_service(0);

    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(err);
    }

    ESP_ERROR_CHECK(
        gpio_isr_handler_add(
            GPIO_BUTTON_PANIC,
            panic_isr_handler,
            (void *)panic_task_handle
        )
    );

    ESP_ERROR_CHECK(
        gpio_set_intr_type(
            GPIO_BUTTON_PANIC,
            GPIO_INTR_NEGEDGE
        )
    );
}

// ============================================================
// TAREFA DO BOTAO NORMAL
// ============================================================

static void button_task(void *pvParameters)
{
    (void)pvParameters;

    int raw_level;

    int stable_level = 1;
    int previous_level = 1;

    int64_t press_start = 0;
    int64_t first_release = 0;
    int64_t debounce_start = 0;

    bool press_active = false;
    bool long_press_sent = false;

    bool tap_pending = false;
    bool second_tap = false;

    while (1) {

        raw_level = gpio_get_level(GPIO_BUTTON);

        int64_t now = esp_timer_get_time() / 1000;

        // ----------------------------------------------------
        // DEBOUNCE
        // ----------------------------------------------------

        if (raw_level != stable_level) {

            if (debounce_start == 0) {
                debounce_start = now;
            }

            if (
                (now - debounce_start) >=
                BUTTON_DEBOUNCE_MS
            ) {

                stable_level = raw_level;
                debounce_start = 0;
            }

        } else {

            debounce_start = 0;
        }

        // ----------------------------------------------------
        // INICIO DO PRESSIONAMENTO
        // ----------------------------------------------------

        if (
            previous_level == 1 &&
            stable_level == 0
        ) {

            press_start = now;
            press_active = true;
            long_press_sent = false;

            if (tap_pending) {

                if (
                    (now - first_release) <
                    DOUBLE_TAP_INTERVAL_MS
                ) {

                    second_tap = true;

                } else {

                    robot_post_event(EVENT_SINGLE_TAP);

                    tap_pending = false;
                    second_tap = false;
                }
            }
        }

        // ----------------------------------------------------
        // TOQUE LONGO
        // ----------------------------------------------------

        if (
            stable_level == 0 &&
            press_active &&
            !long_press_sent
        ) {

            if (
                (now - press_start) >=
                LONG_PRESS_MIN_MS
            ) {

                robot_post_event(EVENT_LONG_PRESS);

                long_press_sent = true;
                tap_pending = false;
                second_tap = false;
            }
        }

        // ----------------------------------------------------
        // LIBERACAO DO BOTAO
        // ----------------------------------------------------

        if (
            previous_level == 0 &&
            stable_level == 1 &&
            press_active
        ) {

            int64_t press_duration = now - press_start;

            press_active = false;

            if (
                !long_press_sent &&
                press_duration < SINGLE_TAP_MAX_MS
            ) {

                if (
                    second_tap &&
                    (now - first_release) <
                    DOUBLE_TAP_INTERVAL_MS
                ) {

                    robot_post_event(EVENT_DOUBLE_TAP);

                    tap_pending = false;
                    second_tap = false;

                } else {

                    if (second_tap) {
                        robot_post_event(EVENT_SINGLE_TAP);
                    }

                    tap_pending = true;
                    second_tap = false;

                    first_release = now;
                }

            } else if (!long_press_sent) {

                tap_pending = false;
                second_tap = false;
            }
        }

        // ----------------------------------------------------
        // EXPIRACAO DO TOQUE SIMPLES
        // ----------------------------------------------------

        if (
            tap_pending &&
            !press_active &&
            (now - first_release) >=
            DOUBLE_TAP_INTERVAL_MS
        ) {

            robot_post_event(EVENT_SINGLE_TAP);

            tap_pending = false;
            second_tap = false;
        }

        previous_level = stable_level;

        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
    }
}

// ============================================================
// INICIAR TAREFA DO BOTAO
// ============================================================

void button_start(void)
{
    BaseType_t result = xTaskCreate(
        button_task,
        "button_task",
        4096,
        NULL,
        5,
        NULL
    );

    if (result != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }
}