/*
 * nn_model_stub.c — identity NN model (bring-up placeholder).
 */
#include "nn_model.h"

static esp_err_t stub_init(void)
{
    return ESP_OK;
}

static void stub_run(const fusion_sample_t *win, int n,
                     float quat[4], uint16_t *inf_us)
{
    (void)win;
    (void)n;
    quat[0] = 1.0f;
    quat[1] = 0.0f;
    quat[2] = 0.0f;
    quat[3] = 0.0f;
    *inf_us = 0;
}

const nn_model_t nn_model_stub = {
    .init = stub_init,
    .run = stub_run,
};

const nn_model_t *g_nn_model = &nn_model_stub;
