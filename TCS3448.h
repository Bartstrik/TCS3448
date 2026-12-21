#ifndef TCS3448_H
#define TCS3448_H

#include "driver/i2c_master.h"
#include "driver/i2c_types.h"
#include "portmacro.h"
#include "main.h"
#include "esp_log.h"
#include "esp_err.h"
#include <math.h>
#include <stdint.h>

// NOTE: useful functions can be found at the end of this file: 
// such as init, start_measurement, kill_measurement, read_data, read_mult_ADATA 



#define TCS3448_ADDR              (0x59)

#define TCS3448_REG_AUXID         (0x58)
#define TCS3448_REG_REVID         (0x59)
#define TCS3448_REG_ID            (0x5A)
#define TCS3448_REG_CFG10         (0x65)
#define TCS3448_REG_CFG12         (0x66)
#define TCS3448_REG_GPIO          (0x6B)

#define TCS3448_REG_ENABLE        (0x80)
#define TCS3448_REG_ATIME         (0x81)
#define TCS3448_REG_WTIME         (0x83)
#define TCS3448_REG_ALS_TH_L_LSB  (0x84)
#define TCS3448_REG_ALS_TH_L_MSB  (0x85)
#define TCS3448_REG_ALS_TH_H_LSB  (0x86)
#define TCS3448_REG_ALS_TH_H_MSB  (0x87)

#define TCS3448_REG_STATUS2       (0x90)
#define TCS3448_REG_STATUS3       (0x91)
#define TCS3448_REG_STATUS        (0x93)
#define TCS3448_REG_ASTATUS       (0x94)

#define TCS3448_REG_ADATA0_LSB    (0x95)
#define TCS3448_REG_ADATA0_MSB    (0x96)
#define TCS3448_REG_ADATA1_LSB    (0x97)
#define TCS3448_REG_ADATA1_MSB    (0x98)
#define TCS3448_REG_ADATA2_LSB    (0x99)
#define TCS3448_REG_ADATA2_MSB    (0x9A)
#define TCS3448_REG_ADATA3_LSB    (0x9B)
#define TCS3448_REG_ADATA3_MSB    (0x9C)
#define TCS3448_REG_ADATA4_LSB    (0x9D)
#define TCS3448_REG_ADATA4_MSB    (0x9E)
#define TCS3448_REG_ADATA5_LSB    (0x9F)
#define TCS3448_REG_ADATA5_MSB    (0xA0)
#define TCS3448_REG_ADATA6_LSB    (0xA1)
#define TCS3448_REG_ADATA6_MSB    (0xA2)
#define TCS3448_REG_ADATA7_LSB    (0xA3)
#define TCS3448_REG_ADATA7_MSB    (0xA4)
#define TCS3448_REG_ADATA8_LSB    (0xA5)
#define TCS3448_REG_ADATA8_MSB    (0xA6)
#define TCS3448_REG_ADATA9_LSB    (0xA7)
#define TCS3448_REG_ADATA9_MSB    (0xA8)
#define TCS3448_REG_ADATA10_LSB   (0xA9)
#define TCS3448_REG_ADATA10_MSB   (0xAA)
#define TCS3448_REG_ADATA11_LSB   (0xAB)
#define TCS3448_REG_ADATA11_MSB   (0xAC)
#define TCS3448_REG_ADATA12_LSB   (0xAD)
#define TCS3448_REG_ADATA12_MSB   (0xAE)
#define TCS3448_REG_ADATA13_LSB   (0xAF)
#define TCS3448_REG_ADATA13_MSB   (0xB0)
#define TCS3448_REG_ADATA14_LSB   (0xB1)
#define TCS3448_REG_ADATA14_MSB   (0xB2)
#define TCS3448_REG_ADATA15_LSB   (0xB3)
#define TCS3448_REG_ADATA15_MSB   (0xB4)
#define TCS3448_REG_ADATA16_LSB   (0xB5)
#define TCS3448_REG_ADATA16_MSB   (0xB6)
#define TCS3448_REG_ADATA17_LSB   (0xB7)
#define TCS3448_REG_ADATA17_MSB   (0xB8)

#define TCS3448_REG_STATUS5       (0xBB)
#define TCS3448_REG_STATUS4       (0xBC)
#define TCS3448_REG_CFG0          (0xBF)
#define TCS3448_REG_CFG1          (0xC6)
#define TCS3448_REG_CFG3          (0xC7)
#define TCS3448_REG_CFG8          (0xC9)
#define TCS3448_REG_CFG9          (0xCA)
#define TCS3448_REG_LED           (0xCD)
#define TCS3448_REG_PERS          (0xCF)

#define TCS3448_REG_ASTEP_LSB     (0xD4)
#define TCS3448_REG_ASTEP_MSB     (0xD5)
#define TCS3448_REG_CFG20         (0xD6)
#define TCS3448_REG_AGC_GAIN_MAX  (0xD7)
#define TCS3448_REG_AZ_CONFIG     (0xDE)
#define TCS3448_REG_FD_CFG0       (0xDF)
#define TCS3448_REG_FD_TIME_1     (0xE0)
#define TCS3448_REG_FD_TIME_2     (0xE2)
#define TCS3448_REG_FD_STATUS     (0xE3)

#define TCS3448_REG_CFG6          (0xF5)
#define TCS3448_REG_INTENAB       (0xF9)
#define TCS3448_REG_CONTROL       (0xFA)
#define TCS3448_REG_FIFO_MAP      (0xFC)
#define TCS3448_REG_FIFO_LVL      (0xFD)
#define TCS3448_REG_FDATA_LSB     (0xFE)
#define TCS3448_REG_FDATA_MSB     (0xFF)




// I2C base functions
static inline esp_err_t TCS3448_register_read(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(dev_handle, &reg_addr, 1, data, len, I2C_TIMEOUT_MS);
}

static inline esp_err_t TCS3448_register_write_byte(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t data)
{
    uint8_t write_buf[2] = {reg_addr, data};
    return i2c_master_transmit(dev_handle, write_buf, sizeof(write_buf), I2C_TIMEOUT_MS);
}

// helper functions
static inline esp_err_t TCS3448_read_bit(i2c_master_dev_handle_t dev_handle, uint8_t reg, uint8_t *data, uint8_t bit) {
    if (bit >= 8) return ESP_ERR_INVALID_ARG;

    esp_err_t ret = TCS3448_register_read(dev_handle, reg, data, 1);
    if (ret != ESP_OK) return ret;

    *data = (*data & (1<<bit)) ? 1 : 0;
    return ESP_OK;
}

static inline esp_err_t TCS3448_set_bit(i2c_master_dev_handle_t dev_handle, uint8_t reg, uint8_t bit) {
    if (bit >= 8) return ESP_ERR_INVALID_ARG;

    uint8_t data = 0;
    esp_err_t ret = TCS3448_register_read(dev_handle, reg, &data, 1);
    if (ret != ESP_OK) return ret;

    data |= (1<<bit);
    return TCS3448_register_write_byte(dev_handle, reg, data);
}

static inline esp_err_t TCS3448_unset_bit(i2c_master_dev_handle_t dev_handle, uint8_t reg, uint8_t bit) {
    if (bit >= 8) return ESP_ERR_INVALID_ARG;

    uint8_t data = 0;
    esp_err_t ret = TCS3448_register_read(dev_handle, reg, &data, 1);
    if (ret != ESP_OK) return ret;

    data &= ~(1<<bit);
    return TCS3448_register_write_byte(dev_handle, reg, data);
}

// read_mask and write_mask are implemented so that the uint8_t data is shifted to fit the mask. 
// write_mask is implemented in the same way so the user doesn't need to manually create the shifted data and/or masks

// for example if it we call read_mask with mask               = 0x80 (0b01110000)
// and the value stored in the the register                    = 0xDC (0b11011100)
// then the resulting value of the mask                        = 0x50 (0b01010000)
// this value is then shifted down so the value stored in data = 5

static inline esp_err_t TCS3448_read_mask(i2c_master_dev_handle_t dev_handle, uint8_t reg, uint8_t *data, uint8_t mask) {
    if (mask == 0) return ESP_ERR_INVALID_ARG;

    esp_err_t ret = TCS3448_register_read(dev_handle, reg, data, 1);
    if (ret != ESP_OK) return ret;

    *data &= mask;

    while (!(mask & 0x01)) {
        mask >>= 1;
        *data >>= 1;
    }

    return ESP_OK;
}

// makes sure the non-masked bits stay the same by first reading the register, and only changing the masked bits
static inline esp_err_t TCS3448_write_mask(i2c_master_dev_handle_t dev_handle, uint8_t reg, uint8_t data, uint8_t mask) {
    if (mask == 0) return ESP_ERR_INVALID_ARG;

    uint8_t mask_copy = mask;
    while (!(mask_copy & 0x01)) {
        mask_copy >>= 1;
        data      <<= 1;
    }

    uint8_t temp = 0;
    esp_err_t ret = TCS3448_register_read(dev_handle, reg, &temp, 1);
    if (ret != ESP_OK) return ret;
    
    data &= mask;
    temp &= ~mask;
    data |= temp;

    return TCS3448_register_write_byte(dev_handle, reg, data);
}


// NOTE: the functions TCS3448_read_16 and TCS3448_write_16 are implemented using Little endianness

// TODO: make size agnositc read/write functions 
static inline esp_err_t TCS3448_read_16(i2c_master_dev_handle_t dev_handle, uint8_t reg, uint16_t *data) {
    return TCS3448_register_read(dev_handle, reg, (uint8_t *) data, 2);
}

static inline esp_err_t TCS3448_write_16(i2c_master_dev_handle_t dev_handle, uint8_t reg, uint16_t data) {
    uint8_t write_buf[3] = {reg, (uint8_t) data, (uint8_t) (data >> 8)};
    return i2c_master_transmit(dev_handle, write_buf, sizeof(write_buf), I2C_TIMEOUT_MS);
}

// ENABLE register
esp_err_t TCS3448_read_FDEN(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_ENABLE, data, 6);
}

esp_err_t TCS3448_set_FDEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_ENABLE, 6);
}

esp_err_t TCS3448_unset_FDEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_ENABLE, 6);
}

esp_err_t TCS3448_read_SMUXEN(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_ENABLE, data, 4);
}

esp_err_t TCS3448_set_SMUXEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_ENABLE, 4);
}

esp_err_t TCS3448_unset_SMUXEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_ENABLE, 4);
}

esp_err_t TCS3448_read_WEN(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_ENABLE, data, 3);
}

esp_err_t TCS3448_set_WEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_ENABLE, 3);
}

esp_err_t TCS3448_unset_WEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_ENABLE, 3);
}

esp_err_t TCS3448_read_ALS_EN(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_ENABLE, data, 1);
}

esp_err_t TCS3448_set_ALS_EN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_ENABLE, 1);
}

esp_err_t TCS3448_unset_ALS_EN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_ENABLE, 1);
}

esp_err_t TCS3448_read_PON(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_ENABLE, data, 0);
}

esp_err_t TCS3448_set_PON(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_ENABLE, 0);
}

esp_err_t TCS3448_unset_PON(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_ENABLE, 0);
}

// GPIO register 
esp_err_t TCS3448_read_GPIO_INV(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_GPIO, data, 3);
}

esp_err_t TCS3448_set_GPIO_INV(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_GPIO, 3);
}

esp_err_t TCS3448_unset_GPIO_INV(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_GPIO, 3);
}

esp_err_t TCS3448_read_GPIO_IN_EN(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_GPIO, data, 2);
}

esp_err_t TCS3448_set_GPIO_IN_EN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_GPIO, 2);
}

esp_err_t TCS3448_unset_GPIO_IN_EN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_GPIO, 2);
}

esp_err_t TCS3448_read_GPIO_OUT(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_GPIO, data, 1);
}

esp_err_t TCS3448_set_GPIO_OUT(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_GPIO, 1);
}

esp_err_t TCS3448_unset_GPIO_OUT(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_GPIO, 1);
}

esp_err_t TCS3448_read_IN(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_GPIO, data, 0);
}

esp_err_t TCS3448_set_IN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_GPIO, 0);
}

esp_err_t TCS3448_unset_IN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_GPIO, 0);
}

// LED register
esp_err_t TCS3448_read_LED_ACT(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_LED, data, 0);
}

esp_err_t TCS3448_set_LED_ACT(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_LED, 0);
}

esp_err_t TCS3448_unset_LED_ACT(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_LED, 0);
}

esp_err_t TCS3448_read_LED_DRIVE(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_LED, data, 0x7F);
}

esp_err_t TCS3448_write_LED_DRIVE(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_write_mask(dev_handle, TCS3448_REG_LED, data, 0x7F);
}

// INTENAB register
esp_err_t TCS3448_read_ASIEN(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_INTENAB, data, 7);
}

esp_err_t TCS3448_set_ASIEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_INTENAB, 7);
}

esp_err_t TCS3448_unset_ASIEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_INTENAB, 7);
}

esp_err_t TCS3448_read_ALS_IEN(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_INTENAB, data, 3);
}

esp_err_t TCS3448_set_ALS_IEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_INTENAB, 3);
}

esp_err_t TCS3448_unset_ALS_IEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_INTENAB, 3);
}

esp_err_t TCS3448_read_F_IEN(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_INTENAB, data, 2);
}

esp_err_t TCS3448_set_F_IEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_INTENAB, 2);
}

esp_err_t TCS3448_unset_F_IEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_INTENAB, 2);
}

esp_err_t TCS3448_read_SIEN(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_INTENAB, data, 0);
}

esp_err_t TCS3448_set_SIEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_INTENAB, 0);
}

esp_err_t TCS3448_unset_SIEN(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_INTENAB, 0);
}

// CONTROL register
esp_err_t TCS3448_read_SW_RESET(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_CONTROL, data, 3);
}

esp_err_t TCS3448_set_SW_RESET(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_CONTROL, 3);
}

esp_err_t TCS3448_unset_SW_RESET(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_CONTROL, 3);
}

esp_err_t TCS3448_read_ALS_MAN_AZ(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_CONTROL, data, 2);
}

esp_err_t TCS3448_set_ALS_MAN_AZ(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_CONTROL, 2);
}

esp_err_t TCS3448_unset_ALS_MAN_AZ(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_CONTROL, 2);
}

esp_err_t TCS3448_read_FIFO_CLR(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_CONTROL, data, 1);
}

esp_err_t TCS3448_set_FIFO_CLR(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_CONTROL, 1);
}

esp_err_t TCS3448_unset_FIFO_CLR(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_CONTROL, 1);
}

esp_err_t TCS3448_read_CLEAR_SAI_ACT(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_CONTROL, data, 0);
}

esp_err_t TCS3448_set_CLEAR_SAI_ACT(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_CONTROL, 0);
}

esp_err_t TCS3448_unset_CLEAR_SAI_ACT(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_CONTROL, 0);
}

// ATIME register
esp_err_t TCS3448_read_ATIME(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_register_read(dev_handle, TCS3448_REG_ATIME, data, 1);
}

esp_err_t TCS3448_write_ATIME(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_register_write_byte(dev_handle, TCS3448_REG_ATIME, data);
}

// ASTEP register (consists of registers ASTEP_LSB (0xD4) and ASTEP_MSB (0xD5))
esp_err_t TCS3448_read_ASTEP(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ASTEP_LSB, data);
}

esp_err_t TCS3448_write_ASTEP(i2c_master_dev_handle_t dev_handle, uint16_t data) {
    return TCS3448_write_16(dev_handle, TCS3448_REG_ASTEP_LSB, data);
}


// WTIME register
esp_err_t TCS3448_read_WTIME(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_register_read(dev_handle, TCS3448_REG_WTIME, data, 1);
}

esp_err_t TCS3448_write_WTIME(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_register_write_byte(dev_handle, TCS3448_REG_WTIME, data);
}

// FD_TIME_1 register
esp_err_t TCS3448_read_FD_TIME(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    // MSB in FD_TIME_2 [2:0]
    esp_err_t ret = TCS3448_read_mask(dev_handle, TCS3448_REG_FD_TIME_2, ((uint8_t*) data) + sizeof(uint8_t), 0x07);
    if (ret != ESP_OK) return ret;
    // LSB in FD_TIME_1 
    return TCS3448_register_read(dev_handle, TCS3448_REG_FD_TIME_1, ((uint8_t*) data), 1);
}

esp_err_t TCS3448_write_FD_TIME(i2c_master_dev_handle_t dev_handle, uint16_t data) {
    // MSB in FD_TIME_2 [2:0]
    esp_err_t ret = TCS3448_write_mask(dev_handle, TCS3448_REG_FD_TIME_2, (uint8_t) (data >> 8), 0x07);
    if (ret != ESP_OK) return ret;
    // LSB in FD_TIME_1 
    return TCS3448_register_write_byte(dev_handle, TCS3448_REG_FD_TIME_1, (uint8_t) data);
}

// FD_TIME_2 register
esp_err_t TCS3448_read_FD_GAIN(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_FD_TIME_2, data, 0xF8);
}

esp_err_t TCS3448_write_FD_GAIN(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_write_mask(dev_handle, TCS3448_REG_FD_TIME_2, data, 0xF8);
}

// CFG1 register
esp_err_t TCS3448_read_AGAIN(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_CFG1, data, 0x1F);
}

esp_err_t TCS3448_write_AGAIN(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_write_mask(dev_handle, TCS3448_REG_CFG1, data, 0x1F);
}

// CFG10 register
esp_err_t TCS3448_read_FD_PERS(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_CFG10, data, 0x07);
}

esp_err_t TCS3448_write_FD_PERS(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_write_mask(dev_handle, TCS3448_REG_CFG10, data, 0x07);
}

// AZ_CONFIG register
esp_err_t TCS3448_read_AZ_NTH_ITERATION(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_register_read(dev_handle, TCS3448_REG_AZ_CONFIG, data, 1);
}

esp_err_t TCS3448_write_AZ_NTH_ITERATION(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_register_write_byte(dev_handle, TCS3448_REG_AZ_CONFIG, data);
}

// AGC_GAIN_MAX register
esp_err_t TCS3448_read_AGC_FD_GAIN_MAX(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_AGC_GAIN_MAX, data, 0xF0);
}

esp_err_t TCS3448_write_AGC_FD_GAIN_MAX(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_write_mask(dev_handle, TCS3448_REG_AGC_GAIN_MAX, data, 0xF0);
}

// CFG8 register
esp_err_t TCS3448_read_FIFO_TH(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_CFG8, data, 0xC0);
}

esp_err_t TCS3448_write_FIFO_TH(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_write_mask(dev_handle, TCS3448_REG_CFG8, data, 0xC0);
}

// AUXID register
esp_err_t TCS3448_read_AUXID(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_AUXID, data, 0x0F);
}

// REVID register
esp_err_t TCS3448_read_REVID(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_REVID, data, 0x08);
}

// ID register
esp_err_t TCS3448_read_ID(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_register_read(dev_handle, TCS3448_REG_ID, data, 1);
}

// ALS_TH_L register (consists of registers ALS_TH_L_LSB (0x84) and ALS_TH_L_MSB (0x85))
esp_err_t TCS3448_read_ALS_TH_L(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ALS_TH_L_LSB, data);
}

esp_err_t TCS3448_write_ALS_TH_L(i2c_master_dev_handle_t dev_handle, uint16_t data) {
    return TCS3448_write_16(dev_handle, TCS3448_REG_ALS_TH_L_LSB, data);
}

// ALS_TH_H register (consists of registers ALS_TH_H_LSB (0x86) and ALS_TH_H_MSB (0x87))
esp_err_t TCS3448_read_ALS_TH_H(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ALS_TH_H_LSB, data);
}

esp_err_t TCS3448_write_ALS_TH_H(i2c_master_dev_handle_t dev_handle, uint16_t data) {
    return TCS3448_write_16(dev_handle, TCS3448_REG_ALS_TH_H_LSB, data);
}

// CFG12 register
esp_err_t TCS3448_read_ALS_TH_CH(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_CFG12, data, 0x07);
}

esp_err_t TCS3448_write_ALS_TH_CH(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_write_mask(dev_handle, TCS3448_REG_CFG12, data, 0x07);
}

// STATUS register
esp_err_t TCS3448_read_ASAT(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS, data, 7);
}

esp_err_t TCS3448_read_AINT(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS, data, 3);
}

esp_err_t TCS3448_read_FINT(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS, data, 2);
}

esp_err_t TCS3448_read_SINT(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS, data, 0);
}

// STATUS2 register
esp_err_t TCS3448_read_AVALID(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS2, data, 6);
}

esp_err_t TCS3448_read_ASAT_DIGITAL(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS2, data, 4);
}

esp_err_t TCS3448_read_ASAT_ANALOG(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS2, data, 3);
}

esp_err_t TCS3448_read_FDSAT_ANALOG(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS2, data, 1);
}

esp_err_t TCS3448_read_FDSAT_DIGITAL(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS2, data, 0);
}

// STATUS3 register
esp_err_t TCS3448_read_INT_ALS_H(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS3, data, 5);
}

esp_err_t TCS3448_read_INT_ALS_L(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS3, data, 4);
}

// STATUS4 register (NOTE: STATUS5 comes first in the datasheet for whatever reason)
esp_err_t TCS3448_read_FIFO_OV(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS4, data, 7);
}

esp_err_t TCS3448_read_OVTEMP(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS4, data, 5);
}

esp_err_t TCS3448_read_FD_TRIG(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS4, data, 4);
}

esp_err_t TCS3448_read_ALS_TRIG(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS4, data, 2);
}

esp_err_t TCS3448_read_SAI_ACTIVE(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS4, data, 1);
}

esp_err_t TCS3448_read_INT_BUSY(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS4, data, 0);
}

// STATUS5 register
esp_err_t TCS3448_read_SINT_FD(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS5, data, 3);
}

esp_err_t TCS3448_read_SINT_SMUX(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_STATUS5, data, 2);
}

// FD_STATUS register
esp_err_t TCS3448_read_FD_MEASUREMENT_VALID(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FD_STATUS, data, 5);
}

esp_err_t TCS3448_read_FD_SATURATION_DETECTED(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FD_STATUS, data, 4);
}

esp_err_t TCS3448_read_FD_120Hz_FLICKER_VALID(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FD_STATUS, data, 3);
}

esp_err_t TCS3448_read_FD_100Hz_FLICKER_VALID(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FD_STATUS, data, 2);
}

esp_err_t TCS3448_read_FD_120Hz_FLICKER(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FD_STATUS, data, 1);
}

esp_err_t TCS3448_read_FD_100Hz_FLICKER(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FD_STATUS, data, 0);
}

// ASTATUS register
esp_err_t TCS3448_read_ASAT_STATUS(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_ASTATUS, data, 7);
}

esp_err_t TCS3448_read_AGAIN_STATUS(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_ASTATUS, data, 0x0F);
}

// ADATA0 register (ADATA0_LSB (0x95) and ADATA0_MSB (0x96))
esp_err_t TCS3448_read_ADATA0(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA0_LSB, data);
}

// ADATA1 register (ADATA1_LSB (0x97) and ADATA1_MSB (0x98))
esp_err_t TCS3448_read_ADATA1(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA1_LSB, data);
}

// ADATA2 register (ADATA2_LSB (0x99) and ADATA2_MSB (0x9A))
esp_err_t TCS3448_read_ADATA2(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA2_LSB, data);
}

// ADATA3 register (ADATA3_LSB (0x9B) and ADATA3_MSB (0x9C))
esp_err_t TCS3448_read_ADATA3(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA3_LSB, data);
}

// ADATA4 register (ADATA4_LSB (0x9D) and ADATA4_MSB (0x9E))
esp_err_t TCS3448_read_ADATA4(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA4_LSB, data);
}

// ADATA5 register (ADATA5_LSB (0x9F) and ADATA5_MSB (0xA0))
esp_err_t TCS3448_read_ADATA5(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA5_LSB, data);
}

// ADATA6 register (ADATA6_LSB (0xA1) and ADATA6_MSB (0xA2))
esp_err_t TCS3448_read_ADATA6(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA6_LSB, data);
}

// ADATA7 register (ADATA7_LSB (0xA3) and ADATA7_MSB (0xA4))
esp_err_t TCS3448_read_ADATA7(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA7_LSB, data);
}

// ADATA8 register (ADATA8_LSB (0xA5) and ADATA8_MSB (0xA6))
esp_err_t TCS3448_read_ADATA8(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA8_LSB, data);
}

// ADATA9 register (ADATA9_LSB (0xA7) and ADATA9_MSB (0xA8))
esp_err_t TCS3448_read_ADATA9(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA9_LSB, data);
}

// ADATA10 register (ADATA10_LSB (0xA9) and ADATA10_MSB (0xAA))
esp_err_t TCS3448_read_ADATA10(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA10_LSB, data);
}

// ADATA11 register (ADATA11_LSB (0xAB) and ADATA11_MSB (0xAC))
esp_err_t TCS3448_read_ADATA11(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA11_LSB, data);
}

// ADATA12 register (ADATA12_LSB (0xAD) and ADATA12_MSB (0xAE))
esp_err_t TCS3448_read_ADATA12(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA12_LSB, data);
}

// ADATA13 register (ADATA13_LSB (0xAF) and ADATA13_MSB (0xB0))
esp_err_t TCS3448_read_ADATA13(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA13_LSB, data);
}

// ADATA14 register (ADATA14_LSB (0xB1) and ADATA14_MSB (0xB2))
esp_err_t TCS3448_read_ADATA14(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA14_LSB, data);
}

// ADATA15 register (ADATA15_LSB (0xB3) and ADATA15_MSB (0xB4))
esp_err_t TCS3448_read_ADATA15(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA15_LSB, data);
}

// ADATA16 register (ADATA16_LSB (0xB5) and ADATA16_MSB (0xB6))
esp_err_t TCS3448_read_ADATA16(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA16_LSB, data);
}

// ADATA17 register (ADATA17_LSB (0xB7) and ADATA17_MSB (0xB8))
esp_err_t TCS3448_read_ADATA17(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_ADATA17_LSB, data);
}
// CFG0 register
esp_err_t TCS3448_read_LOW_POWER(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_CFG0, data, 5);
}

esp_err_t TCS3448_set_LOW_POWER(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_CFG0, 5);
}

esp_err_t TCS3448_unset_LOW_POWER(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_CFG0, 5);
}

esp_err_t TCS3448_read_REG_BANK(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_CFG0, data, 4);
}

esp_err_t TCS3448_set_REG_BANK(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_CFG0, 4);
}

esp_err_t TCS3448_unset_REG_BANK(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_CFG0, 4);
}

esp_err_t TCS3448_read_WLONG(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_CFG0, data, 2);
}

esp_err_t TCS3448_set_WLONG(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_CFG0, 2);
}

esp_err_t TCS3448_unset_WLONG(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_CFG0, 2);
}

// CFG3 register
esp_err_t TCS3448_read_SAI(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_CFG3, data, 4);
}

esp_err_t TCS3448_set_SAI(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_CFG3, 4);
}

esp_err_t TCS3448_unset_SAI(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_CFG3, 4);
}

// CFG6 register
esp_err_t TCS3448_read_SMUX_CMD(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_CFG6, data, 0x18);
}

esp_err_t TCS3448_write_SMUX_CMD(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_write_mask(dev_handle, TCS3448_REG_CFG6, data, 0x18);
}

// CFG9 register
esp_err_t TCS3448_read_SIEN_FD(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_CFG6, data, 6);
}

esp_err_t TCS3448_set_SIEN_FD(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_CFG6, 6);
}

esp_err_t TCS3448_unset_SIEN_FD(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_CFG6, 6);
}

esp_err_t TCS3448_read_SIEN_SMUX(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_CFG6, data, 4);
}

esp_err_t TCS3448_set_SIEN_SMUX(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_CFG6, 4);
}

esp_err_t TCS3448_unset_SIEN_SMUX(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_CFG6, 4);
}

// CF20 register
esp_err_t TCS3448_read_FD_FIFO_8b(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_CFG20, data, 7);
}

esp_err_t TCS3448_set_FD_FIFO_8b(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_CFG20, 7);
}

esp_err_t TCS3448_unset_FD_FIFO_8b(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_CFG20, 7);
}

esp_err_t TCS3448_read_AUTO_SMUX(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_CFG20, data, 0x60);
}

esp_err_t TCS3448_write_AUTO_SMUX(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_write_mask(dev_handle, TCS3448_REG_CFG20, data, 0x60);
}

// PERS register
esp_err_t TCS3448_read_APERS(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_mask(dev_handle, TCS3448_REG_PERS, data, 0x0F);
}

esp_err_t TCS3448_write_APERS(i2c_master_dev_handle_t dev_handle, uint8_t data) {
    return TCS3448_write_mask(dev_handle, TCS3448_REG_PERS, data, 0x0F);
}

// FIFO_MAP register
esp_err_t TCS3448_read_FIFO_WRITE_CH5_DATA(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FIFO_MAP, data, 6);
}

esp_err_t TCS3448_set_FIFO_WRITE_CH5_DATA(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_FIFO_MAP, 6);
}

esp_err_t TCS3448_unset_FIFO_WRITE_CH5_DATA(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_FIFO_MAP, 6);
}

esp_err_t TCS3448_read_FIFO_WRITE_CH4_DATA(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FIFO_MAP, data, 5);
}

esp_err_t TCS3448_set_FIFO_WRITE_CH4_DATA(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_FIFO_MAP, 5);
}

esp_err_t TCS3448_unset_FIFO_WRITE_CH4_DATA(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_FIFO_MAP, 5);
}

esp_err_t TCS3448_read_FIFO_WRITE_CH3_DATA(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FIFO_MAP, data, 4);
}

esp_err_t TCS3448_set_FIFO_WRITE_CH3_DATA(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_FIFO_MAP, 4);
}

esp_err_t TCS3448_unset_FIFO_WRITE_CH3_DATA(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_FIFO_MAP, 4);
}

esp_err_t TCS3448_read_FIFO_WRITE_CH2_DATA(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FIFO_MAP, data, 3);
}

esp_err_t TCS3448_set_FIFO_WRITE_CH2_DATA(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_FIFO_MAP, 3);
}

esp_err_t TCS3448_unset_FIFO_WRITE_CH2_DATA(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_FIFO_MAP, 3);
}

esp_err_t TCS3448_read_FIFO_WRITE_CH1_DATA(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FIFO_MAP, data, 2);
}

esp_err_t TCS3448_set_FIFO_WRITE_CH1_DATA(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_FIFO_MAP, 2);
}

esp_err_t TCS3448_unset_FIFO_WRITE_CH1_DATA(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_FIFO_MAP, 2);
}

esp_err_t TCS3448_read_FIFO_WRITE_CH0_DATA(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FIFO_MAP, data, 1);
}

esp_err_t TCS3448_set_FIFO_WRITE_CH0_DATA(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_FIFO_MAP, 1);
}

esp_err_t TCS3448_unset_FIFO_WRITE_CH0_DATA(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_FIFO_MAP, 1);
}

esp_err_t TCS3448_read_FIFO_WRITE_ASTATUS(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FIFO_MAP, data, 0);
}

esp_err_t TCS3448_set_FIFO_WRITE_ASTATUS(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_FIFO_MAP, 0);
}

esp_err_t TCS3448_unset_FIFO_WRITE_ASTATUS(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_FIFO_MAP, 0);
}

//FD_CFG0 register (NOTE: labeled as FD_CFG0 in register overview table and as FIFO_CFG0 in detailed register description)
esp_err_t TCS3448_read_FIFO_WRITE_FD(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_read_bit(dev_handle, TCS3448_REG_FD_CFG0, data, 7);
}

esp_err_t TCS3448_set_FIFO_WRITE_FD(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_set_bit(dev_handle, TCS3448_REG_FD_CFG0, 7);
}

esp_err_t TCS3448_unset_FIFO_WRITE_FD(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_bit(dev_handle, TCS3448_REG_FD_CFG0, 7);
}

// FIFO_LVL register
esp_err_t TCS3448_read_FIFO_LVL(i2c_master_dev_handle_t dev_handle, uint8_t *data) {
    return TCS3448_register_read(dev_handle, TCS3448_REG_FIFO_LVL, data, 1);
}

// FDATA register (FDATA_LSB (0xFE) and FDATA_MSB (0xFF)
esp_err_t TCS3448_read_FDATA(i2c_master_dev_handle_t dev_handle, uint16_t *data) {
    return TCS3448_read_16(dev_handle, TCS3448_REG_FDATA_LSB, data);
}

// when calling this function buf_size should be 6, 12 or 18 depending on the value of AUTO_SMUX
esp_err_t TCS3448_read_mult_ADATA(i2c_master_dev_handle_t dev_handle, uint16_t *buf, uint8_t buf_size) {
    return TCS3448_register_read(dev_handle, TCS3448_REG_ADATA0_LSB, (uint8_t *) buf, buf_size * sizeof(uint16_t));
}

esp_err_t TCS3448_init(i2c_master_dev_handle_t dev_handle, const float gain, const uint8_t atime, const uint16_t astep, 
                       const bool wen, const uint8_t wtime, const bool led_act, const uint16_t led_drive) {

    ESP_LOGI(tag, "Initializing TCS3448\n");

    esp_err_t ret;

    // waiting for TCS3448 to finish startup
    while (true) {
        uint8_t data = 0;
        ret = TCS3448_read_INT_BUSY(dev_handle, &data);
        if (ret != ESP_OK) return ret;

        if (!(data)) break; 
        vTaskDelay(1 / portTICK_PERIOD_MS);
    }

    uint8_t data = 0;

    // REG_BANK needs to be set when we want to access registers below 0x80
    ret = TCS3448_set_REG_BANK(dev_handle);
    if (ret != ESP_OK) return ret;

    ret = TCS3448_read_ID(dev_handle, &data);
    if (ret != ESP_OK) return ret;

    ret = TCS3448_unset_REG_BANK(dev_handle);
    if (ret != ESP_OK) return ret;

    // printing device ID (should be 0b10000001)
    ESP_LOGI(tag, "Device ID = %hhu\n", data);
    if (data != 0b10000001) return ESP_FAIL;

    // setting power on
    ret = TCS3448_set_PON(dev_handle);
    if (ret != ESP_OK) return ret;

    // setting gain 
    uint8_t gain_val;
    if (gain == 0.5f) {
        gain_val = 0;
    } else if (gain >= 1.0f && gain <= 2048.0f) {
        gain_val = log2(gain) + 1;
    } else {
        return ESP_FAIL;
    }
    ret = TCS3448_write_AGAIN(dev_handle, gain_val);
    if (ret != ESP_OK) return ret;

    ret = TCS3448_write_ATIME(dev_handle, atime);
    if (ret != ESP_OK) return ret;

    ret = TCS3448_write_ASTEP(dev_handle, astep);
    if (ret != ESP_OK) return ret;

    // setting wait time
    if (wen) {
        ret = TCS3448_set_WEN(dev_handle);
        if (ret != ESP_OK) return ret;

        ret = TCS3448_write_WTIME(dev_handle, wtime);
        if (ret != ESP_OK) return ret;
    }

    // setting LEDs
    if (led_act) {
        ret = TCS3448_set_LED_ACT(dev_handle);
        if (ret != ESP_OK) return ret;

        if (led_drive < 4 || led_drive > 258) return ESP_ERR_INVALID_ARG;
        ret = TCS3448_write_LED_DRIVE(dev_handle, (led_drive - 4) / 2);
        if (ret != ESP_OK) return ret;
    }

    return ESP_OK;
}
    
esp_err_t TCS3448_start_measurement(i2c_master_dev_handle_t dev_handle) {
    // setting SMUX
    esp_err_t ret;
    ret = TCS3448_write_AUTO_SMUX(dev_handle, 3);
    if (ret != ESP_OK) return ret;

    ret = TCS3448_write_SMUX_CMD(dev_handle, 0);
    if (ret != ESP_OK) return ret;

    ret = TCS3448_set_SMUXEN(dev_handle);
    if (ret != ESP_OK) return ret;

    // waiting for the smux config to finish
    while(true) {
        uint8_t data = 0;
        ret = TCS3448_read_SMUXEN(dev_handle, &data);
        if (ret != ESP_OK) return ret;

        if (!(data)) break;
        vTaskDelay(1 / portTICK_PERIOD_MS);
    }

    // starting measurement
    ret = TCS3448_set_ALS_EN(dev_handle);
    if (ret != ESP_OK) return ret;

    return ESP_OK;
}

esp_err_t TCS3448_kill_measurement(i2c_master_dev_handle_t dev_handle) {
    return TCS3448_unset_ALS_EN(dev_handle);
}

esp_err_t TCS3448_read_data(i2c_master_dev_handle_t dev_handle, uint16_t *buf, size_t buf_size) {
    esp_err_t ret;

    // making sure measurement finished
    while (true) {
        uint8_t data = 0;
        ret = TCS3448_read_AVALID(dev_handle, &data);
        if (ret != ESP_OK) return ret;

        if (data) break;
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }

    // currently not using FIFO but just doing simple i2c read
    return TCS3448_read_mult_ADATA(dev_handle, buf, buf_size);
}

#endif