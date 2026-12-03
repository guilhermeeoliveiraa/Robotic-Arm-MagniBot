#ifndef SENSOR_H
#define SENSOR_H

#include <stdint.h>

// ============================================================
// CODIGOS DE DISTANCIA
// ============================================================

#define SENSOR_ERROR_MEASUREMENT    -1
#define SENSOR_ERROR_NO_TARGET      -2
#define SENSOR_ERROR_OUT_OF_RANGE   -3
#define SENSOR_ERROR_NOT_READY      -4

// ============================================================
// ESTADOS DO SENSOR
// ============================================================

typedef enum {

    SENSOR_STATUS_NOT_INITIALIZED = 0,

    SENSOR_STATUS_OK,

    SENSOR_STATUS_NO_TARGET,

    SENSOR_STATUS_ERROR

} sensor_status_t;

// ============================================================
// INTERFACE PUBLICA
// ============================================================

void sensor_init(void);

void sensor_start(void);

int sensor_get_distance_mm(void);

int64_t sensor_get_timestamp_us(void);

sensor_status_t sensor_get_status(void);

#endif