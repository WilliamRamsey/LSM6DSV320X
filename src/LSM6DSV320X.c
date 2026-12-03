#include "include/LSM6DSV320X.h"
#include <stdio.h>
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_log.h"

typedef enum{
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

// hello my name is william
#define ACCEL_SENS_MG_PER_LSB 0.061f
#define G_TO_MS2 9.80665f
#define GYRO_SENS_MDPS_PER_LSB 17.5f

esp_err_t reg_write(spi_device_handle_t dev, imu_register_t reg_addr, uint8_t data) {
    spi_transaction_t transmit = {
        .cmd = 0, // 0 = write
        .addr = reg_addr,
        .length = 8, // data phase length: 8
        .flags = SPI_TRANS_USE_TXDATA,
        .tx_data = {data}
    };
    return spi_device_polling_transmit(dev, &transmit);
}


esp_err_t reg_read(spi_device_handle_t dev, imu_register_t reg_addr, uint8_t *data) {
    spi_transaction_t transmit = {
        .cmd = 1, // 1 = read
        .addr = reg_addr,
        .length = 8, // listens for 8 bits of data following command and address phases
        .flags = SPI_TRANS_USE_RXDATA,
    };
    esp_err_t err = spi_device_polling_transmit(dev, &transmit);
    *data = transmit.rx_data[0];
    return err;
}


esp_err_t low_g_accel_gyro_init(spi_device_handle_t dev) {
    //Low g accel config
    uint8_t accel_control = (ACCEL_MODE << 4) | 6; // 0x76
    ESP_ERROR_CHECK(reg_write(dev, CTRL1, accel_control));

    //gyro config
    uint8_t gyro_dsp_control = (1 << 4) | 10; // 0x1A
    uint8_t gyro_control = (1 << 4) | 6; // 0x76
    ESP_ERROR_CHECK(reg_write(dev, CTRL6, gyro_dsp_control));
    ESP_ERROR_CHECK(reg_write(dev, CTRL2, gyro_control));

    return ESP_OK;
}


int16_t read_imu(spi_device_handle_t dev, imu_register_t low_reg) {
    
    uint8_t low;
    uint8_t high;

    reg_read(dev, low_reg, &low);
    reg_read(dev, low_reg + 1, &high);

    int16_t data = (int16_t)((high << 8) | low);

    return data;
}


float low_g_accel_read_x(spi_device_handle_t dev) {
    
    uint16_t data;
    data = read_imu(dev, OUTX_L_A);
    float x_ms2 = data * ACCEL_SENS_MG_PER_LSB / 1000.0f * G_TO_MS2;
    return x_ms2;
}

float low_g_accel_read_y(spi_device_handle_t dev) {

    uint16_t data;
    data = read_imu(dev, OUTY_L_A);
    float y_ms2 = data * ACCEL_SENS_MG_PER_LSB / 1000.0f * G_TO_MS2;
    return y_ms2;
}

float low_g_accel_read_z(spi_device_handle_t dev) {

    uint16_t data;
    data = read_imu(dev, OUTZ_L_A);
    float z_ms2 = data * ACCEL_SENS_MG_PER_LSB / 1000.0f * G_TO_MS2;
    return z_ms2;
}


float gyro_read_pitch(spi_device_handle_t dev) {
    
    uint16_t data;
    data = read_imu(dev, OUTX_L_G);
    float pitch = data * GYRO_SENS_MDPS_PER_LSB / 1000.0f;
    return pitch;
}

float gyro_read_roll(spi_device_handle_t dev) {

    uint16_t data;
    data = read_imu(dev, OUTY_L_G);
    float roll = data * GYRO_SENS_MDPS_PER_LSB / 1000.0f;
    return roll;
}

float gyro_read_yaw(spi_device_handle_t dev) {

    uint16_t data;
    data = read_imu(dev, OUTZ_L_G);
    float yaw = data * GYRO_SENS_MDPS_PER_LSB / 1000.0f;
    return yaw;
}
