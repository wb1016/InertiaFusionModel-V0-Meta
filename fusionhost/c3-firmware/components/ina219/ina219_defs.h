/*
 * ina219_defs.h — INA219 register layout and configuration bit values.
 *
 * All values here are taken from the publicly documented INA219 datasheet
 * (TDK DS-000347, §7–§8): register addresses, the CONFIG bit-field layout
 * (BVOLTAGERANGE, GAIN, BADCRES, SADCRES, MODE), and the LSB conversion
 * factors (4 mV per bus-LSB, 20 × current_LSB mW per power-LSB).  No
 * third-party source code is included in this project.
 *
 * The default CONFIG word is the standard configuration for a 0.1 Ω
 * breakout at I2C address 0x40 (A0 = A1 = GND): ±32 V bus, /8 gain
 * (320 mV full-scale shunt), 12-bit bus ADC, 12-bit shunt ADC with
 * 1-sample averaging, shunt+bus continuous mode.
 *
 * The actual I2C bus glue is provided by the MIT-licensed libdriver
 * implementation vendored under ./include/driver_ina219.{c,h}.
 */
#ifndef C3_INA219_DEFS_H
#define C3_INA219_DEFS_H

#ifdef __cplusplus
extern "C" {
#endif

/* Default I2C address: 0x40 (A0 = A1 = GND — matches the standard
 * 0.1 Ω breakout shipped as 0x40 by default). */
#define INA219_I2C_ADDR_DEFAULT  0x40

/* Register addresses (datasheet §7.1). */
#define INA219_REG_CONFIG        0x00
#define INA219_REG_SHUNT_VOLTAGE 0x01
#define INA219_REG_BUS_VOLTAGE   0x02
#define INA219_REG_POWER         0x03
#define INA219_REG_CURRENT       0x04
#define INA219_REG_CALIBRATION   0x05

/* Config register bit values (datasheet §8.6.1). */
#define INA219_CFG_RESET             0x8000
#define INA219_CFG_BVOLTAGERANGE_16V 0x0000
#define INA219_CFG_BVOLTAGERANGE_32V 0x2000
#define INA219_CFG_GAIN_1_40MV      0x0000
#define INA219_CFG_GAIN_2_80MV      0x0800
#define INA219_CFG_GAIN_4_160MV     0x1000
#define INA219_CFG_GAIN_8_320MV     0x1800
#define INA219_CFG_BADCRES_9BIT     0x0000
#define INA219_CFG_BADCRES_10BIT    0x0080
#define INA219_CFG_BADCRES_11BIT    0x0100
#define INA219_CFG_BADCRES_12BIT    0x0180
#define INA219_CFG_SADCRES_9BIT     0x0000
#define INA219_CFG_SADCRES_10BIT    0x0008
#define INA219_CFG_SADCRES_11BIT    0x0010
#define INA219_CFG_SADCRES_12BIT    0x0018
#define INA219_CFG_SADCRES_12BIT_1S_532US   (INA219_CFG_SADCRES_12BIT | 0x0040)
#define INA219_CFG_MODE_POWERDOWN           0x0000
#define INA219_CFG_MODE_SVOLT_TRIGGERED     0x0001
#define INA219_CFG_MODE_BVOLT_TRIGGERED     0x0002
#define INA219_CFG_MODE_SANDBVOLT_TRIGGERED  0x0003
#define INA219_CFG_MODE_ADCOFF              0x0004
#define INA219_CFG_MODE_SVOLT_CONTINUOUS     0x0005
#define INA219_CFG_MODE_BVOLT_CONTINUOUS     0x0006
#define INA219_CFG_MODE_SANDBVOLT_CONTINUOUS 0x0007

/* Standard 0.1 Ω breakout CONFIG: ±32 V bus, /8 gain, 12-bit ADCs,
 * shunt+bus continuous.  Used to construct the full CONFIG word below. */
#define INA219_CFG_DEFAULT \
    ((uint16_t)(INA219_CFG_BVOLTAGERANGE_32V | \
                INA219_CFG_GAIN_8_320MV      | \
                INA219_CFG_BADCRES_12BIT     | \
                INA219_CFG_SADCRES_12BIT_1S_532US | \
                INA219_CFG_MODE_SANDBVOLT_CONTINUOUS))

/* Bus voltage register: lower 13 bits are voltage in 4-mV steps; top 3
 * bits are status (CNVR/OVF flags).  Power/current are 16-bit two's-
 * complement. */
#define INA219_BUS_VOLTAGE_LSB_MV   4U

/* 32V/2A calibration: current_LSB = 1 mA → 1000 µA/LSB. */
#define INA219_CURRENT_LSB_UA   1000U
#define INA219_POWER_LSB_MW     20U    /* 20 × current_LSB_mA per datasheet */

#ifdef __cplusplus
}
#endif

#endif /* C3_INA219_DEFS_H */
