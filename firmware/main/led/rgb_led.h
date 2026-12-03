#ifndef RGB_LED_H
#define RGB_LED_H

#include "robot.h"

void rgb_led_init(void);

void rgb_led_set_state(robot_state_t state);

void rgb_led_set_panic(void);

void rgb_led_set_red(void);

#endif