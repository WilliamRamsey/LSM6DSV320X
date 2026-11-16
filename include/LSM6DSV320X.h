#include "esp_err.h"
#include "driver/spi_master.h"

#define ACCEL_MODE 1 // Use 7 for normal mode, 1 for high accuracy mode

#define MOSI 10 
#define MISO 9
#define LSM_CS 2
#define CLK 8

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
} IMURegisters;

#define ACCEL_SENS_MG_PER_LSB 0.061f
#define G_TO_MS2 9.80665f
#define GYRO_SENS_MDPS_PER_LSB 17.5f

void low_g_accel_gyro_init(spi_device_handle_t dev);
esp_err_t reg_read(spi_device_handle_t dev, uint8_t reg_addr, uint8_t *data);
int16_t read_imu(spi_device_handle_t dev, uint8_t low_reg);