#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_log.h"

#include "servo.h"
#include "rgb_led.h"
#include "sensor.h"
#include "button.h"
#include "robot.h"
#include "telemetry.h"

void app_main(void)
{
    rgb_led_init();

    servo_init();

    sensor_init();
    sensor_start();

    button_init();

    robot_init();

    telemetry_init();
    telemetry_start(100);

    button_start();

    robot_start();

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}