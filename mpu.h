#ifndef MPU_H
#define MPU_H

#include "baremetal_wire.h"
#include "baremetal_spi.h"

#define MPU6050_RA_XG_OFFS_TC       0x00
#define MPU6050_RA_YG_OFFS_TC       0x01
#define MPU6050_RA_ZG_OFFS_TC       0x02
#define MPU6050_RA_X_FINE_GAIN      0x03
#define MPU6050_RA_Y_FINE_GAIN      0x04
#define MPU6050_RA_Z_FINE_GAIN      0x05
#define MPU6050_RA_XA_OFFS_H        0x06
#define MPU6050_RA_XA_OFFS_L_TC     0x07
#define MPU6050_RA_YA_OFFS_H        0x08
#define MPU6050_RA_YA_OFFS_L_TC     0x09
#define MPU6050_RA_ZA_OFFS_H        0x0A
#define MPU6050_RA_ZA_OFFS_L_TC     0x0B
#define MPU6050_RA_XG_OFFS_USRH     0x13
#define MPU6050_RA_XG_OFFS_USRL     0x14
#define MPU6050_RA_YG_OFFS_USRH     0x15
#define MPU6050_RA_YG_OFFS_USRL     0x16
#define MPU6050_RA_ZG_OFFS_USRH     0x17
#define MPU6050_RA_ZG_OFFS_USRL     0x18
#define MPU6050_RA_SMPLRT_DIV       0x19
#define MPU6050_RA_CONFIG           0x1A
#define MPU6050_RA_GYRO_CONFIG      0x1B
#define MPU6050_RA_ACCEL_CONFIG     0x1C
#define MPU6050_RA_FF_THR           0x1D
#define MPU6050_RA_FF_DUR           0x1E
#define MPU6050_RA_MOT_THR          0x1F
#define MPU6050_RA_MOT_DUR          0x20
#define MPU6050_RA_ZRMOT_THR        0x21
#define MPU6050_RA_ZRMOT_DUR        0x22
#define MPU6050_RA_FIFO_EN          0x23
#define MPU6050_RA_I2C_MST_CTRL     0x24
#define MPU6050_RA_PWR_MGMT_1       0x6B
#define MPU6050_RA_WHO_AM_I         0x75
#define MPU6050_RA_ACCEL_XOUT_H     0x3B

enum MpuError {
    MPU_ERROR_NONE = 0,
    MPU_ERROR_I2C_NACK = 1,
    MPU_ERROR_WRONG_DEVICE = 2,
    MPU_ERROR_READ_TIMEOUT = 3,
    MPU_ERROR_SPI_ERR = 4
};

enum MpuInterface {
    MPU_IF_I2C,
    MPU_IF_SPI
};

class CustomMPU {
  public:
    float accelX, accelY, accelZ;
    float gyroX, gyroY, gyroZ;
    float temperature;
    
    MpuError lastError;

    CustomMPU();

    bool beginI2C(uint8_t i2c_addr = 0x68, TwoWire *wire = &Wire);
    bool beginSPI(GPIO_TypeDef* cs_port, uint16_t cs_pin, SPIClass *spi = &SPI);
    bool readData();
    void setGyroRange(uint8_t range);
    void setAccelRange(uint8_t range);

  private:
    MpuInterface iface;
    uint8_t address;
    GPIO_TypeDef* csPort;
    uint16_t csPin;
    TwoWire *wireObj;
    SPIClass *spiObj;

    float accelScale;
    float gyroScale;
    
    bool begin_common();
    bool writeRegister(uint8_t reg, uint8_t data);
    uint8_t readRegister(uint8_t reg);
};

#endif