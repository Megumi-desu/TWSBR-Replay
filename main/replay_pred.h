/*
 * replay_pred.h - one-step predictor of model (a), shift (eq. 3.27) and delta (eq. 3.28) forms
 *
 * State x = [x, xdot, phi, phidot], input u = armature voltage, y = [x, phi, omega].
 */
#pragma once

#include <stdint.h>

typedef struct {
    float f[4][4];      /* F = Ad - K C          (shift) */
    float b[4];         /* Bd                            */
    float k[4][3];      /* K                             */
    float fd[4][4];     /* (F - I) / Ts          (delta) */
    float bd[4];        /* Bd / Ts                       */
    float kd[4][3];     /* K / Ts                        */
    float ts;           /* [s]                           */
} pred_coeff_t;

typedef struct {
    const char *name;   /* recording without extension */
    uint32_t ts_ms;
    uint32_t k0;        /* first sample of the PRBS window */
    uint32_t k1;        /* first sample after the window */
    float u0;           /* offsets, eq. 3.23 */
    float y0[3];
} replay_file_t;

/* x(k+1) = F x + Bd u + K y */
void pred_step_shift(const pred_coeff_t *c, float x[4], float u, const float y[3]);

/* x(k+1) = x + Ts (F_delta x + B_delta u + K_delta y) */
void pred_step_delta(const pred_coeff_t *c, float x[4], float u, const float y[3]);
