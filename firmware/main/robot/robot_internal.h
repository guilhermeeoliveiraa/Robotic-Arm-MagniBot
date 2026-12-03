
#ifndef ROBOT_INTERNAL_H
#define ROBOT_INTERNAL_H

#include <stdint.h>
#include <stdbool.h>

#include "robot.h"

// ============================================================
// CONFIGURACOES DA BASE
// ============================================================

#define BASE_STOP_PULSE_US          1500
#define BASE_RIGHT_PULSE_US         1600
#define BASE_LEFT_PULSE_US          1400

#define BASE_REFERENCE_ANGLE        0.0f
#define BASE_DESTINATION_ANGLE      45.0f

#define BASE_SPEED_DEG_PER_SEC      90.0f

// ============================================================
// CONFIGURACOES DO SENSOR
// ============================================================

#define SCAN_DISTANCE_THRESHOLD_MM  155
#define TOF_MAX_AGE_MS              500

// ============================================================
// TEMPORIZACAO
// ============================================================

#define SCAN_CHECK_INTERVAL_MS      20
#define BASE_UPDATE_INTERVAL_MS     10

// ============================================================
// CONTEXTO COMPARTILHADO DO ROBO
// ============================================================

typedef struct {

    uint32_t scan_count;

    float base_position_deg;

    float object_angle_deg;

    int object_distance_mm;

    bool object_found;

} robot_context_t;

extern robot_context_t g_robot;

// ============================================================
// FUNCOES DOS ESTADOS
// ============================================================

void robot_idle_execute(void);

void robot_scan_execute(void);

void robot_scan_finished_execute(void);

void robot_displacement_execute(void);

// ============================================================
// FUNCOES DE MOVIMENTACAO
// ============================================================

void robot_base_move_to_angle(float target_angle);

void robot_base_rotate_for_ms(
    int pulse_us,
    uint32_t duration_ms
);

bool robot_scan_wait_or_detect(
    uint32_t duration_ms,
    int base_pulse_us
);

#endif
