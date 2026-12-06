#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "driver/spi_master.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ACCEL_MODE 1 // Use 7 for normal mode, 1 for high accuracy mode
#define ACCEL_SENS_MG_PER_LSB 0.061f
#define G_TO_MS2 9.80665f
#define GYRO_SENS_MDPS_PER_LSB 17.5f

typedef enum: uint8_t {
    IF_CFG = 0x03,
    INT1_CTRL = 0x0D, // IMU interrupt control registers
    INT2_CTRL = 0x0E,
    WHO_AM_I = 0x0F,
    CTRL1,
    CTRL2,
    CTRL6 = 0x15,
    OUTX_L_G = 0x22,
    OUTX_H_G,
    OUTY_L_G,
    OUTY_H_G,
    OUTZ_L_G,
    OUTZ_H_G,
    OUTX_L_A,
    OUTX_H_A,
    OUTY_L_A,
    OUTY_H_A,
    OUTZ_L_A,
    OUTZ_H_A,
} imu_register_t;

// IMU interrupt pins
typedef enum: uint8_t {
    INT1 = INT1_CTRL,
    INT2 = INT2_CTRL
} imu_int_pin_t;

// IMU 
typedef enum: uint8_t {
    ACCEL_READY = 1,
    GYRO_READY
} imu_int_mode_t;

esp_err_t reg_write(spi_device_handle_t dev, imu_register_t reg_addr, uint8_t data);
esp_err_t reg_read(spi_device_handle_t dev, imu_register_t reg_addr, uint8_t *data);
esp_err_t low_g_accel_gyro_init(spi_device_handle_t dev);
esp_err_t imu_config_int(spi_device_handle_t dev, imu_int_pin_t int_pin, imu_int_mode_t int_int_mode);

int16_t read_imu(spi_device_handle_t dev, imu_register_t low_reg);

float low_g_accel_read_x(spi_device_handle_t dev);
float low_g_accel_read_y(spi_device_handle_t dev);
float low_g_accel_read_z(spi_device_handle_t dev);

float gyro_read_pitch(spi_device_handle_t dev);
float gyro_read_roll(spi_device_handle_t dev);
float gyro_read_yaw(spi_device_handle_t dev);

#ifdef __cplusplus
}
#endif
