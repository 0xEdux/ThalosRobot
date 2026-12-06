#include "ld2450_kalman.h"
#include <string.h>

static inline float max_f(float a, float b) {
    return (a > b) ? a : b;
}

void LD2450_KF_DefaultParams(LD2450_KF_Params_t *p) {
    // usa 40 ms si dos mediciones llegan con la misma marca de tiempo
    p->dt_nom   = 0.04f;
    p->nis_alto = 3.0f;
    // usa menos ruido de movimiento mientras la trayectoria es estable
    p->q_min    = 150.0f;
    // permite mas cambio cuando aumenta el error de la prediccion
    p->q_max    = 1500.0f;
    p->sx0      = 40.0f;
    p->sx1      = 0.03f;
    p->sx_min   = 40.0f;
    p->sy0      = 40.0f;
    p->sy1      = 0.03f;
    p->sy_min   = 40.0f;
    // fija el umbral para rechazar mediciones alejadas de la prediccion
    p->gate     = 9.21f;
    p->huber    = 4.0f;
    p->alpha    = 0.85f;
    p->n_reinit = 5;
}

void LD2450_KF_Reset(LD2450_Kalman_t *kf) {
    memset(kf, 0, sizeof(LD2450_Kalman_t));
    kf->nis = 1.0f;
}

uint8_t LD2450_KF_Update(LD2450_Kalman_t *kf, const LD2450_KF_Params_t *p,
                         uint32_t tick_ms, float z_x, float z_y) {
    float dt;

    // inicializa el seguimiento con la primera posicion recibida
    if (!kf->initialized) {
        kf->s[0] = z_x;
        kf->s[1] = z_y;
        kf->s[2] = 0.0f;
        kf->s[3] = 0.0f;

        memset(kf->P, 0, sizeof(kf->P));
        kf->P[0][0] = 200.0f * 200.0f;
        kf->P[1][1] = 200.0f * 200.0f;
        kf->P[2][2] = 1000.0f * 1000.0f;
        kf->P[3][3] = 1000.0f * 1000.0f;

        kf->nis = 1.0f;
        kf->rej = 0;
        kf->last_tick = tick_ms;
        kf->initialized = 1;
        return 0;
    } else {
        float raw_dt = (float)(tick_ms - kf->last_tick) * 0.001f;
        if (raw_dt <= 0.0f) raw_dt = p->dt_nom;
        dt = (raw_dt > 0.5f) ? 0.5f : raw_dt;
        kf->last_tick = tick_ms;
    }

    // predice la posicion usando la velocidad estimada
    kf->s[0] += dt * kf->s[2];
    kf->s[1] += dt * kf->s[3];

    // aumenta la incertidumbre segun el tiempo y los cambios del movimiento
    float q   = (kf->nis > p->nis_alto) ? p->q_max : p->q_min;
    float q2  = q * q;
    float dt2 = dt * dt;
    float dt3 = dt2 * dt;
    float dt4 = dt2 * dt2;

    float q_pos = 0.25f * dt4 * q2;
    float q_cov = 0.50f * dt3 * q2;
    float q_vel = dt2 * q2;

    float FP[4][4];
    for (int j = 0; j < 4; j++) {
        FP[0][j] = kf->P[0][j] + dt * kf->P[2][j];
        FP[1][j] = kf->P[1][j] + dt * kf->P[3][j];
        FP[2][j] = kf->P[2][j];
        FP[3][j] = kf->P[3][j];
    }

    for (int i = 0; i < 4; i++) {
        kf->P[i][0] = FP[i][0] + dt * FP[i][2];
        kf->P[i][1] = FP[i][1] + dt * FP[i][3];
        kf->P[i][2] = FP[i][2];
        kf->P[i][3] = FP[i][3];
    }

    kf->P[0][0] += q_pos;  kf->P[0][2] += q_cov;
    kf->P[1][1] += q_pos;  kf->P[1][3] += q_cov;
    kf->P[2][0] += q_cov;  kf->P[2][2] += q_vel;
    kf->P[3][1] += q_cov;  kf->P[3][3] += q_vel;

    // aumenta el ruido esperado de la medicion con la distancia
    float sx = max_f(p->sx0 + p->sx1 * kf->s[1], p->sx_min);
    float sy = max_f(p->sy0 + p->sy1 * kf->s[1], p->sy_min);
    float rx = sx * sx;
    float ry = sy * sy;

    // compara la medicion nueva con la posicion que esperaba el filtro
    float nu0 = z_x - kf->s[0];
    float nu1 = z_y - kf->s[1];

    float S00 = kf->P[0][0] + rx;
    float S01 = kf->P[0][1];
    float S10 = kf->P[1][0];
    float S11 = kf->P[1][1] + ry;

    float detS = S00 * S11 - S01 * S10;
    if (detS < 1e-6f) detS = 1e-6f;
    float invDet = 1.0f / detS;

    float d2 = invDet * (nu0 * (S11 * nu0 - S01 * nu1) +
                         nu1 * (-S10 * nu0 + S00 * nu1));

    // rechaza saltos aislados y reinicia el seguimiento si se repiten
    if (d2 > p->gate) {
        kf->rej++;
        if (kf->rej >= p->n_reinit) {
            kf->s[0] = z_x;
            kf->s[1] = z_y;
            kf->s[2] = 0.0f;
            kf->s[3] = 0.0f;

            memset(kf->P, 0, sizeof(kf->P));
            kf->P[0][0] = rx;
            kf->P[1][1] = ry;
            kf->P[2][2] = 500.0f * 500.0f;
            kf->P[3][3] = 500.0f * 500.0f;

            kf->rej = 0;
            return 2;
        }
        return 1;
    }

    // reduce el peso de mediciones con mas error sin descartarlas todas
    kf->rej = 0;
    kf->nis = p->alpha * kf->nis + (1.0f - p->alpha) * d2;

    if (d2 > p->huber) {
        float scale = d2 / p->huber;
        S00 = kf->P[0][0] + rx * scale;
        S11 = kf->P[1][1] + ry * scale;
        detS = S00 * S11 - S01 * S10;
        if (detS < 1e-6f) detS = 1e-6f;
        invDet = 1.0f / detS;
    }

    float invS00 =  S11 * invDet;
    float invS01 = -S01 * invDet;
    float invS10 = -S10 * invDet;
    float invS11 =  S00 * invDet;

    float K[4][2];
    for (int i = 0; i < 4; i++) {
        K[i][0] = kf->P[i][0] * invS00 + kf->P[i][1] * invS10;
        K[i][1] = kf->P[i][0] * invS01 + kf->P[i][1] * invS11;
    }

    // corrige la posicion y la velocidad con la medicion aceptada
    for (int i = 0; i < 4; i++) {
        kf->s[i] += K[i][0] * nu0 + K[i][1] * nu1;
    }

    float P_old[4][4];
    memcpy(P_old, kf->P, sizeof(P_old));

    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            kf->P[i][j] = P_old[i][j] - (K[i][0] * P_old[0][j] + K[i][1] * P_old[1][j]);
        }
    }

    return 0;
}