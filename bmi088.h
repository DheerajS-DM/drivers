#ifndef BMI088_H
#define BMI088_H

#include "baremetal_wire.h"
#include "baremetal_spi.h"

#define BMI088_ACC_CHIP_ID 0x1E
#define BMI088_GYRO_CHIP_ID 0x0F

#define BMI088_ACC_CHIP_ID_REG 0x00
#define BMI088_ACC_DATA_X_LSB  0x12
#define BMI088_ACC_CONF        0x40
#define BMI088_ACC_RANGE       0x41
#define BMI088_ACC_PWR_CTRL    0x7D
#define BMI088_ACC_PWR_CONF    0x7C

#define BMI088_GYRO_CHIP_ID_REG 0x00
#define BMI088_GYRO_RATE_X_LSB  0x02
#define BMI088_GYRO_RANGE_REG   0x0F
#define BMI088_GYRO_BANDWIDTH   0x10
#define BMI088_GYRO_LPM1        0x11

enum Bmi088Error {
    BMI088_ERROR_NONE = 0,
    BMI088_ERROR_I2C_NACK = 1,
    BMI088_ERROR_WRONG_DEVICE = 2,
    BMI088_ERROR_TIMEOUT = 3
};

enum Bmi088Interface {
    BMI088_IF_I2C,
    BMI088_IF_SPI
};

class CustomBMI088 {
public:
    float accelX, accelY, accelZ;
    float gyroX, gyroY, gyroZ;
    Bmi088Error lastError;

    CustomBMI088();

    bool beginI2C(uint8_t acc_addr = 0x18, uint8_t gyro_addr = 0x68, TwoWire *wire = &Wire);
    bool beginSPI(GPIO_TypeDef* acc_cs_port, uint16_t acc_cs_pin, GPIO_TypeDef* gyro_cs_port, uint16_t gyro_cs_pin, SPIClass *spi = &SPI);
    bool readData();

private:
    Bmi088Interface iface;
    uint8_t accAddr;
    uint8_t gyroAddr;
    GPIO_TypeDef* accCsPort;
    uint16_t accCsPin;
    GPIO_TypeDef* gyroCsPort;
    uint16_t gyroCsPin;
    TwoWire *wireObj;
    SPIClass *spiObj;

    float accScale;
    float gyroScale;

    bool begin_common();
    bool writeRegister(uint8_t addr, GPIO_TypeDef* csPort, uint16_t csPin, uint8_t reg, uint8_t data);
    uint8_t readRegister(uint8_t addr, GPIO_TypeDef* csPort, uint16_t csPin, uint8_t reg, bool isAccelSPI = false);
};

#endif
