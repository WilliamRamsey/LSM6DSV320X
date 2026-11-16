#include <stdio.h>
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_log.h"


// hello my name is william

esp_err_t reg_write(spi_device_handle_t dev, uint8_t reg_addr, uint8_t data) {
    spi_transaction_t transmit = {
        .cmd = 0, // 0 = write
        .addr = reg_addr,
        .length = 8, // data phase length: 8
        .flags = SPI_TRANS_USE_TXDATA,
        .tx_data = {data}
    };
    return spi_device_polling_transmit(dev, &transmit);
}


esp_err_t reg_read(spi_device_handle_t dev, uint8_t reg_addr, uint8_t *data) {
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


void low_g_accel_gyro_init(spi_device_handle_t dev) {
    //Low g accel config
    uint8_t accel_control = (ACCEL_MODE << 4) | 6; // 0x76
    ESP_ERROR_CHECK(reg_write(dev, CTRL1, accel_control));
    //gyro config
    uint8_t gyro_dsp_control = (1 << 4) | 10; // 0x1A
    uint8_t gyro_control = (1 << 4) | 6; // 0x76
    ESP_ERROR_CHECK(reg_write(dev, CTRL6, gyro_dsp_control));
    ESP_ERROR_CHECK(reg_write(dev, CTRL2, gyro_control));

    return;
}

esp_err_t low_g_accel_read(spi_device_handle_t dev, uint8_t *data) {
    reg_read(dev, OUTX_L_A, &data[0]);
    reg_read(dev, OUTX_H_A, &data[1]);
    return ESP_OK;
}


int16_t read_imu(spi_device_handle_t dev, uint8_t low_reg)
{
    uint8_t low;
    uint8_t high;

    reg_read(dev, low_reg, &low);
    reg_read(dev, low_reg + 1, &high);

    int16_t data = (int16_t)((high << 8) | low);

    return data;
}


