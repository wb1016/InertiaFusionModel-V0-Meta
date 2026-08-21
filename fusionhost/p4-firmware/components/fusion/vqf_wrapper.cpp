/*
 * vqf_wrapper.cpp — VQF instance for the fusion engine.
 *
 * Parameters mirror SlimeVR's DefaultVQFParams
 * (SlimeVR-Tracker-ESP/src/sensors/SensorFusion.h):
 *   tauAcc = 2.0, restMinT = 2.0, restThGyr = 0.6, restThAcc = 0.06
 */
#include "vqf_wrapper.h"

#include <new>

#include "esp_log.h"
#include "vqf.h"

#define TAG "vqf"

static VQF *s_vqf = nullptr;
static float s_gyr_ts = 0.0f;

esp_err_t vqf_wrapper_init(float gyr_ts_s)
{
    if (s_vqf) {
        delete s_vqf;
        s_vqf = nullptr;
    }
    s_gyr_ts = gyr_ts_s;

    VQFParams params;  /* library defaults */
    params.tauAcc = 2.0f;
    params.restMinT = 2.0f;
    params.restThGyr = 0.6f;   /* °/s */
    params.restThAcc = 0.06f;  /* m/s² */

    s_vqf = new (std::nothrow) VQF(params, gyr_ts_s, gyr_ts_s, -1.0f);
    if (!s_vqf) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "VQF initialized (tauAcc=%.1f s, gyrTs=%.5f s)",
             (double)params.tauAcc, (double)gyr_ts_s);
    return ESP_OK;
}

void vqf_wrapper_update(const float gyro[3], const float acc[3], float dt_s)
{
    if (!s_vqf) {
        return;
    }
    /* The SlimeVR fork accepts a per-sample timestamp; use the nominal dt. */
    s_vqf->updateGyr(gyro, dt_s > 0.0f ? dt_s : s_gyr_ts);
    s_vqf->updateAcc(acc);
}

void vqf_wrapper_get_quat(float out[4])
{
    if (!s_vqf) {
        out[0] = 1.0f;
        out[1] = out[2] = out[3] = 0.0f;
        return;
    }
    s_vqf->getQuat6D(out);
}

int vqf_wrapper_rest_detected(void)
{
    return s_vqf ? (int)s_vqf->getRestDetected() : 0;
}
