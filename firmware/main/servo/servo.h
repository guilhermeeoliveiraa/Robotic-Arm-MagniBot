#ifndef SERVO_H
#define SERVO_H

typedef enum {
    SERVO_OMBRO,
    SERVO_COTOVELO,
    SERVO_PUNHO_ROTACAO,
    SERVO_PUNHO_FLEXAO,
    SERVO_GARRA
} servo_id_t;

void servo_init(void);

void servo_move(
    servo_id_t id,
    int target_angle,
    int speed_delay_ms
);

void servo_base_move(int pulse_us);

void servo_disable_all(void);

int servo_get_angle(servo_id_t id);

#endif