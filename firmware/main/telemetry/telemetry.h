#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>
#include "esp_err.h"

typedef struct {
    int base;
    int ombro;
    int cotovelo;
    int punho_rotacao;
    int punho_flexao;
    int garra;
} telemetry_data_t;

esp_err_t telemetry_init(void);

esp_err_t telemetry_send(const telemetry_data_t *data);

esp_err_t telemetry_start(uint32_t interval_ms);

esp_err_t telemetry_stop(void);

#endif