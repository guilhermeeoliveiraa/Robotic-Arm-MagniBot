#include <stdint.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "driver/ledc.h"
#include "driver/gpio.h"

#include "esp_err.h"

#include "servo.h"

// ============================================================
// CONFIGURACOES PWM
// ============================================================

#define LEDC_TIMER          LEDC_TIMER_0
#define LEDC_MODE           LEDC_LOW_SPEED_MODE
#define LEDC_DUTY_RES       LEDC_TIMER_13_BIT
#define LEDC_FREQUENCY      50

#define PWM_PERIOD_US       20000
#define PWM_MAX_DUTY        8192

#define BASE_STOP_PULSE_US  1500

// ============================================================
// GPIO
// ============================================================

#define GPIO_BASE           GPIO_NUM_15
#define GPIO_OMBRO          GPIO_NUM_16
#define GPIO_COTOVELO       GPIO_NUM_17
#define GPIO_PUNHO_ROTACAO  GPIO_NUM_18
#define GPIO_PUNHO_FLEXAO   GPIO_NUM_8
#define GPIO_GARRA          GPIO_NUM_9

// ============================================================
// LIMITES
// ============================================================

#define OMBRO_MIN           80
#define OMBRO_MAX           150

#define COTOVELO_MIN        0
#define COTOVELO_MAX        79

#define PUNHO_ROTACAO_MIN   15
#define PUNHO_ROTACAO_MAX   112

#define PUNHO_FLEXAO_MIN    18
#define PUNHO_FLEXAO_MAX    144

#define GARRA_MIN           0
#define GARRA_MAX           75

// ============================================================
// ESTRUTURAS
// ============================================================

typedef struct {
    int gpio_num;
    ledc_channel_t channel;
    int current_angle;
    int min_angle;
    int max_angle;
} servo_180_t;

typedef struct {
    int gpio_num;
    ledc_channel_t channel;
    int current_pulse_us;
} servo_360_t;

// ============================================================
// SERVOS
// ============================================================

static servo_360_t g_base;

static servo_180_t g_servos[5];

static portMUX_TYPE g_servo_mux =
    portMUX_INITIALIZER_UNLOCKED;

static SemaphoreHandle_t g_servo_mutex = NULL;

static volatile bool g_servos_disabled = false;

// ============================================================
// CONVERSAO PWM
// ============================================================

static uint32_t us_to_duty(int pulse_us)
{
    return ((uint32_t)pulse_us * PWM_MAX_DUTY) /
           PWM_PERIOD_US;
}

// ============================================================
// TIMER
// ============================================================

static void ledc_timer_init(void)
{
    ledc_timer_config_t config = {
        .speed_mode = LEDC_MODE,
        .timer_num = LEDC_TIMER,
        .duty_resolution = LEDC_DUTY_RES,
        .freq_hz = LEDC_FREQUENCY,
        .clk_cfg = LEDC_AUTO_CLK
    };

    ESP_ERROR_CHECK(ledc_timer_config(&config));
}

// ============================================================
// INICIALIZACAO SERVO 180
// ============================================================

static void servo_180_init(
    servo_180_t *servo,
    gpio_num_t gpio,
    ledc_channel_t channel,
    int min_angle,
    int max_angle
)
{
    servo->gpio_num = gpio;
    servo->channel = channel;
    servo->min_angle = min_angle;
    servo->max_angle = max_angle;

    servo->current_angle = (min_angle + max_angle) / 2;

    int pulse_us =
        500 + (2000 * servo->current_angle) / 180;

    ledc_channel_config_t config = {
        .speed_mode = LEDC_MODE,
        .channel = channel,
        .timer_sel = LEDC_TIMER,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = gpio,
        .duty = us_to_duty(pulse_us),
        .hpoint = 0
    };

    ESP_ERROR_CHECK(ledc_channel_config(&config));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_MODE, channel));
}

// ============================================================
// INICIALIZACAO SERVO CONTINUO
// ============================================================

static void servo_360_init(
    servo_360_t *servo,
    gpio_num_t gpio,
    ledc_channel_t channel
)
{
    servo->gpio_num = gpio;
    servo->channel = channel;
    servo->current_pulse_us = BASE_STOP_PULSE_US;

    ledc_channel_config_t config = {
        .speed_mode = LEDC_MODE,
        .channel = channel,
        .timer_sel = LEDC_TIMER,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = gpio,
        .duty = us_to_duty(BASE_STOP_PULSE_US),
        .hpoint = 0
    };

    ESP_ERROR_CHECK(ledc_channel_config(&config));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_MODE, channel));
}

// ============================================================
// INICIALIZACAO GERAL
// ============================================================

void servo_init(void)
{
    g_servo_mutex = xSemaphoreCreateMutex();

    if (g_servo_mutex == NULL) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    g_servos_disabled = false;

    ledc_timer_init();

    servo_360_init(
        &g_base,
        GPIO_BASE,
        LEDC_CHANNEL_0
    );

    servo_180_init(
        &g_servos[SERVO_OMBRO],
        GPIO_OMBRO,
        LEDC_CHANNEL_1,
        OMBRO_MIN,
        OMBRO_MAX
    );

    servo_180_init(
        &g_servos[SERVO_COTOVELO],
        GPIO_COTOVELO,
        LEDC_CHANNEL_2,
        COTOVELO_MIN,
        COTOVELO_MAX
    );

    servo_180_init(
        &g_servos[SERVO_PUNHO_ROTACAO],
        GPIO_PUNHO_ROTACAO,
        LEDC_CHANNEL_3,
        PUNHO_ROTACAO_MIN,
        PUNHO_ROTACAO_MAX
    );

    servo_180_init(
        &g_servos[SERVO_PUNHO_FLEXAO],
        GPIO_PUNHO_FLEXAO,
        LEDC_CHANNEL_4,
        PUNHO_FLEXAO_MIN,
        PUNHO_FLEXAO_MAX
    );

    servo_180_init(
        &g_servos[SERVO_GARRA],
        GPIO_GARRA,
        LEDC_CHANNEL_5,
        GARRA_MIN,
        GARRA_MAX
    );
}

// ============================================================
// MOVIMENTACAO SERVO 180
// ============================================================

void servo_move(
    servo_id_t id,
    int target_angle,
    int speed_delay_ms
)
{
    if (id < SERVO_OMBRO || id > SERVO_GARRA) {
        return;
    }

    servo_180_t *servo = &g_servos[id];

    if (target_angle < servo->min_angle) {
        target_angle = servo->min_angle;
    }

    if (target_angle > servo->max_angle) {
        target_angle = servo->max_angle;
    }

    int current_angle;

    portENTER_CRITICAL(&g_servo_mux);
    current_angle = servo->current_angle;
    portEXIT_CRITICAL(&g_servo_mux);

    int step = (current_angle < target_angle) ? 1 : -1;

    while (current_angle != target_angle) {

        if (xSemaphoreTake(g_servo_mutex, portMAX_DELAY) != pdTRUE) {
            return;
        }

        if (g_servos_disabled) {
            xSemaphoreGive(g_servo_mutex);
            return;
        }

        int next_angle = current_angle + step;

        int pulse_us = 500 + (2000 * next_angle) / 180;

        ESP_ERROR_CHECK(
            ledc_set_duty(
                LEDC_MODE,
                servo->channel,
                us_to_duty(pulse_us)
            )
        );

        ESP_ERROR_CHECK(
            ledc_update_duty(
                LEDC_MODE,
                servo->channel
            )
        );

        portENTER_CRITICAL(&g_servo_mux);
        servo->current_angle = next_angle;
        portEXIT_CRITICAL(&g_servo_mux);

        current_angle = next_angle;

        xSemaphoreGive(g_servo_mutex);

        if (speed_delay_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(speed_delay_ms));
        }
    }
}

// ============================================================
// MOVIMENTACAO BASE
// ============================================================

void servo_base_move(int pulse_us)
{
    if (pulse_us < 1000) {
        pulse_us = 1000;
    }

    if (pulse_us > 2000) {
        pulse_us = 2000;
    }

    if (xSemaphoreTake(g_servo_mutex, portMAX_DELAY) != pdTRUE) {
        return;
    }

    if (g_servos_disabled) {
        xSemaphoreGive(g_servo_mutex);
        return;
    }

    g_base.current_pulse_us = pulse_us;

    ESP_ERROR_CHECK(
        ledc_set_duty(
            LEDC_MODE,
            g_base.channel,
            us_to_duty(pulse_us)
        )
    );

    ESP_ERROR_CHECK(
        ledc_update_duty(
            LEDC_MODE,
            g_base.channel
        )
    );

    xSemaphoreGive(g_servo_mutex);
}

// ============================================================
// DESABILITAR TODOS OS SERVOS
// ============================================================

void servo_disable_all(void)
{
    if (g_servo_mutex == NULL) {
        return;
    }

    if (xSemaphoreTake(g_servo_mutex, portMAX_DELAY) != pdTRUE) {
        return;
    }

    g_servos_disabled = true;

    ledc_stop(
        LEDC_MODE,
        g_base.channel,
        0
    );

    for (int i = 0; i < 5; i++) {

        ledc_stop(
            LEDC_MODE,
            g_servos[i].channel,
            0
        );
    }

    xSemaphoreGive(g_servo_mutex);
}

// ============================================================
// CONSULTA POSICAO
// ============================================================

int servo_get_angle(servo_id_t id)
{
    if (id < SERVO_OMBRO || id > SERVO_GARRA) {
        return -1;
    }

    int angle;

    portENTER_CRITICAL(&g_servo_mux);
    angle = g_servos[id].current_angle;
    portEXIT_CRITICAL(&g_servo_mux);

    return angle;
}