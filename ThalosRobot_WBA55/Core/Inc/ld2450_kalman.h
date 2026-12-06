#ifndef LD2450_KALMAN_H
#define LD2450_KALMAN_H

#include <stdint.h>

typedef struct {
    float dt_nom;
    float nis_alto;
    float q_min;
    float q_max;
    float sx0, sx1, sx_min;
    float sy0, sy1, sy_min;
    float gate;
    float huber;
    float alpha;
    uint8_t n_reinit;
} LD2450_KF_Params_t;

typedef struct {
    // guarda posicion en mm y velocidad en mm por segundo
    float s[4];
    // matriz de covarianza
    float P[4][4];
    float nis;
    uint32_t last_tick;
    uint8_t rej;
    uint8_t initialized;
} LD2450_Kalman_t;

void LD2450_KF_DefaultParams(LD2450_KF_Params_t *p);
void LD2450_KF_Reset(LD2450_Kalman_t *kf);

// retorna: 0 = ok | 1 = muestra rechazada | 2 = filtro reiniciado
uint8_t LD2450_KF_Update(LD2450_Kalman_t *kf, const LD2450_KF_Params_t *p,
                         uint32_t tick_ms, float z_x, float z_y);

#endif