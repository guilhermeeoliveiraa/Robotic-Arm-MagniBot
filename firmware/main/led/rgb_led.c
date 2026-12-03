
#include <stdint.h>

#include "esp_err.h"

#include "led_strip.h"
#include "led_strip_rmt.h"

#include "rgb_led.h"

// ============================================================
// CONFIGURACOES
// ============================================================

#define GPIO_RGB_LED        GPIO_NUM_48
#define RGB_LED_COUNT       1
#define RGB_LED_BRIGHTNESS  40

static led_strip_handle_t g_rgb_led = NULL;

// ============================================================
// INICIALIZACAO
// ============================================================

void rgb_led_init(void)
{
    led_strip_config_t strip_config = {
        .strip_gpio_num = GPIO_RGB_LED,
        .max_leds = RGB_LED_COUNT,
        .led_model = LED_MODEL_WS2812,
        .color_component_format =
            LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        .flags = {
            .invert_out = false
        }
    };

    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .mem_block_symbols = 64,
        .flags = {
            .with_dma = false
        }
    };

    ESP_ERROR_CHECK(
        led_strip_new_rmt_device(
            &strip_config,
            &rmt_config,
            &g_rgb_led
        )
    );

    ESP_ERROR_CHECK(led_strip_clear(g_rgb_led));
}

// ============================================================
// COR POR ESTADO
// ============================================================

void rgb_led_set_state(robot_state_t state)
{
    if (g_rgb_led == NULL) {
        return;
    }

    uint8_t red = 0;
    uint8_t green = 0;
    uint8_t blue = 0;

    switch (state) {

        case IDLE:
            // Aguardando comando
            green = RGB_LED_BRIGHTNESS;
            break;

        case RUN_VARREDURA:
            // Realizando varredura
            blue = RGB_LED_BRIGHTNESS;
            break;

        case VARREDURA_CONCLUIDA:
            // Aguardando confirmacao do operador
            red = RGB_LED_BRIGHTNESS;
            green = RGB_LED_BRIGHTNESS;
            break;

        case RUN_DESLOCAMENTO:
            // Capturando e transportando objeto
            red = RGB_LED_BRIGHTNESS * 0.4;
            blue = RGB_LED_BRIGHTNESS;
            break;

        default:
            break;
    }

    ESP_ERROR_CHECK(
        led_strip_set_pixel(
            g_rgb_led,
            0,
            red,
            green,
            blue
        )
    );

    ESP_ERROR_CHECK(led_strip_refresh(g_rgb_led));
}


void rgb_led_set_panic(void)
{
    if (g_rgb_led == NULL) {
        return;
    }

    ESP_ERROR_CHECK(
        led_strip_set_pixel(
            g_rgb_led,
            0,
            RGB_LED_BRIGHTNESS,
            0,
            0
        )
    );

    ESP_ERROR_CHECK(led_strip_refresh(g_rgb_led));
}

void rgb_led_set_red(void)
{
    if (g_rgb_led == NULL) {
        return;
    }

    ESP_ERROR_CHECK(
        led_strip_set_pixel(
            g_rgb_led,
            0,
            RGB_LED_BRIGHTNESS,
            0,
            0
        )
    );

    ESP_ERROR_CHECK(led_strip_refresh(g_rgb_led));
}