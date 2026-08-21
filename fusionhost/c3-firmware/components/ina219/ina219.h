/*
 * ina219.h — INA219 driver (MIT libdriver bus glue) bound to IDF I2C.
 *
 * Configuration bit values and register layout are local definitions in
 * `ina219_defs.h` (taken from the INA219 datasheet).  The actual I2C bus
 * I/O is the libdriver implementation (MIT-licensed) vendored under
 * `./include/`.  Only one device on the bus: measures P4 + IMU power
 * (per FUSIONHOST_ARCHITECTURE.md).
 */
#ifndef C3_INA219_H
#define C3_INA219_H

#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t bus_mv;       /* bus voltage, mV */
    int32_t  current_ua;   /* shunt current, µA */
    uint16_t power_mw;     /* computed power, mW */
} ina219_reading_t;

/* Initialize the I2C master and the INA219 driver. */
esp_err_t ina219_driver_init(void);

/* Read bus voltage / current / power. Returns ESP_OK on success. */
esp_err_t ina219_read(ina219_reading_t *out);

#ifdef __cplusplus
}
#endif

#endif /* C3_INA219_H */
