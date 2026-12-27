/*
 * replay_pred.c - the two realisations. Kept in IRAM and not inlined so that the cycle
 * counts are those of the step itself (no flash cache misses).
 */
#include "replay_pred.h"

#include "esp_attr.h"

IRAM_ATTR __attribute__((noinline))
void pred_step_shift(const pred_coeff_t *c, float x[4], float u, const float y[3])
{
    float xn[4];
    for (int i = 0; i < 4; i++) {
        float s = c->f[i][0] * x[0];
        for (int j = 1; j < 4; j++) {
            s += c->f[i][j] * x[j];
        }
        s += c->b[i] * u;
        for (int j = 0; j < 3; j++) {
            s += c->k[i][j] * y[j];
        }
        xn[i] = s;
    }
    for (int i = 0; i < 4; i++) {
        x[i] = xn[i];
    }
}

IRAM_ATTR __attribute__((noinline))
void pred_step_delta(const pred_coeff_t *c, float x[4], float u, const float y[3])
{
    float xn[4];
    for (int i = 0; i < 4; i++) {
        float d = c->fd[i][0] * x[0];
        for (int j = 1; j < 4; j++) {
            d += c->fd[i][j] * x[j];
        }
        d += c->bd[i] * u;
        for (int j = 0; j < 3; j++) {
            d += c->kd[i][j] * y[j];
        }
        xn[i] = x[i] + c->ts * d;
    }
    for (int i = 0; i < 4; i++) {
        x[i] = xn[i];
    }
}
