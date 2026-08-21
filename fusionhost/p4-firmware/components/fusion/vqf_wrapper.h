/*
 * vqf_wrapper.h — C ABI around the VQF fusion library (MIT, D. Laidig).
 */
#ifndef VQF_WRAPPER_H
#define VQF_WRAPPER_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* SlimeVR DefaultVQFParams: tauAcc=2.0, restMinT=2.0, restThGyr=0.6 °/s,
 * restThAcc=0.06 m/s² (rest of params = library defaults). */
esp_err_t vqf_wrapper_init(float gyr_ts_s);

/* Feed one IMU sample. gyro in rad/s, accel in m/s². */
void vqf_wrapper_update(const float gyro[3], const float acc[3], float dt_s);

/* Latest 6D orientation quaternion, w x y z. */
void vqf_wrapper_get_quat(float out[4]);

int vqf_wrapper_rest_detected(void);

#ifdef __cplusplus
}
#endif

#endif /* VQF_WRAPPER_H */
