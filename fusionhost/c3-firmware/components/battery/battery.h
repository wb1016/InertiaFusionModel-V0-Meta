/*
 * battery.h — LiPo voltage monitoring via ADC1_CH3 (GPIO3).
 *
 * Divider: R1=100k (battery side) + R2=200k (GND side) → ×1.5.
 * ADC range at 11 dB attenuation ≈ 3.1 V.
 */
#ifndef C3_BATTERY_H
#define C3_BATTERY_H

#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Start the 1 Hz sampling task. */
esp_err_t battery_init(void);

/* Latest battery voltage in mV (safe to call from any task). */
uint16_t battery_get_mv(void);

#ifdef __cplusplus
}
#endif

#endif /* C3_BATTERY_H */
