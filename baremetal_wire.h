#ifndef BAREMETAL_WIRE_H
#define BAREMETAL_WIRE_H

#ifndef SIMULATION
#include "stm32f4xx_hal.h" 
#else
#include "simulation/stmsim.h"
#endif
#include <stdint.h>
#include <stddef.h>

class TwoWire {
private:
    I2C_HandleTypeDef *hi2c;
    uint8_t txAddress;
    uint8_t txBuffer[256];
    uint16_t txLength;
    uint8_t rxBuffer[256];
    uint16_t rxIndex;
    uint16_t rxLength;
    
    bool repeatedStart;
    bool hasPendingReg;
    uint8_t pendingReg;

public:
#ifdef SIMULATION
    I2CMapProxy memMap;
#endif
    TwoWire(I2C_HandleTypeDef *hi2c_ptr = NULL) : 
        hi2c(hi2c_ptr), txLength(0), rxIndex(0), rxLength(0), 
        repeatedStart(false), hasPendingReg(false), pendingReg(0) {}

    void setHandle(I2C_HandleTypeDef *hi2c_ptr) {
        hi2c = hi2c_ptr;
    }

    void begin() {
        // Default begin initialization
    }

    void beginTransmission(uint8_t address) {
        txAddress = address << 1; // STM32 HAL requires 8-bit shifted address
        txLength = 0;
        repeatedStart = false;
        hasPendingReg = false;
    }

    size_t write(uint8_t data) {
        if (txLength < sizeof(txBuffer)) {
            txBuffer[txLength++] = data;
            return 1;
        }
        return 0;
    }

    uint8_t endTransmission(bool stopBit = true) {
        if (!hi2c) return 4; // Error: Handle not set
        
        if (!stopBit) {
            repeatedStart = true;
            if (txLength > 0) {
                hasPendingReg = true;
                pendingReg = txBuffer[0];
            }
            return 0;
        }
        
        HAL_StatusTypeDef status;
        if (txLength > 1) {
            // It's a register write: txBuffer[0] is register, txBuffer[1...] is data
            status = HAL_I2C_Mem_Write(hi2c, txAddress, txBuffer[0], I2C_MEMADD_SIZE_8BIT, &txBuffer[1], txLength - 1, 100);
        } else if (txLength == 1) {
            // Simple command or single byte write
            status = HAL_I2C_Master_Transmit(hi2c, txAddress, txBuffer, txLength, 100);
        } else {
            status = HAL_OK;
        }
        
        txLength = 0;
        repeatedStart = false;
        hasPendingReg = false;
        return (status == HAL_OK) ? 0 : 4; // 0 = success, 4 = other error
    }

    uint8_t requestFrom(uint8_t address, uint8_t quantity) {
        if (!hi2c) return 0;
        
        HAL_StatusTypeDef status;
        uint16_t devAddr = address << 1;
        
        if (repeatedStart && hasPendingReg) {
            status = HAL_I2C_Mem_Read(hi2c, devAddr, pendingReg, I2C_MEMADD_SIZE_8BIT, rxBuffer, quantity, 100);
        } else {
            status = HAL_I2C_Master_Receive(hi2c, devAddr, rxBuffer, quantity, 100);
        }
        
        repeatedStart = false;
        hasPendingReg = false;
        
        if (status == HAL_OK) {
            rxLength = quantity;
            rxIndex = 0;
            return quantity;
        }
        rxLength = 0;
        return 0;
    }

    int available(void) {
        return rxLength - rxIndex;
    }

    int read(void) {
        if (rxIndex < rxLength) {
            return rxBuffer[rxIndex++];
        }
        return -1;
    }
};

extern TwoWire Wire;

#endif // BAREMETAL_WIRE_H
