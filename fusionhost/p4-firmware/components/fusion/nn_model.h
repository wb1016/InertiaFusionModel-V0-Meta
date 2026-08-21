/*
 * nn_model.h — neural-network fusion model interface (TFLite Micro slot).
 *
 * The stub returns the identity quaternion; the real TFLM model (milestone 4)
 * implements the same interface. Input is the current window of raw samples;
 * output is a quaternion, w x y z.
 */
#ifndef NN_MODEL_H
#define NN_MODEL_H

#include <stdint.h>

#include "esp_err.h"
#include "fusion_engine.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* One-time model setup (arena allocation, op resolver). */
    esp_err_t (*init)(void);
    /* Run inference over a window of `n` raw samples.
     * Output quaternion w x y z; *inf_us receives the elapsed µs. */
    void (*run)(const fusion_sample_t *win, int n,
                float quat[4], uint16_t *inf_us);
} nn_model_t;

/* Default (stub) implementation: identity quaternion, zero cost. */
extern const nn_model_t nn_model_stub;

/* Active model — swapped for the real TFLM model later. */
extern const nn_model_t *g_nn_model;

#ifdef __cplusplus
}
#endif

#endif /* NN_MODEL_H */
