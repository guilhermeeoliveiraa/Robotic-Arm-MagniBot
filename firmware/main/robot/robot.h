
#ifndef ROBOT_H
#define ROBOT_H

#include <stdint.h>

typedef enum {
    IDLE,
    RUN_VARREDURA,
    VARREDURA_CONCLUIDA,
    RUN_DESLOCAMENTO
} robot_state_t;

typedef enum {
    EVENT_SINGLE_TAP,
    EVENT_DOUBLE_TAP,
    EVENT_LONG_PRESS,
    EVENT_SCAN_FINISHED,
    EVENT_OBJECT_FOUND,
    EVENT_OPERATION_FINISHED
} robot_event_t;

void robot_init(void);
void robot_start(void);
void robot_post_event(robot_event_t event);

#endif
