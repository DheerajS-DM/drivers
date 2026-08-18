#ifndef BAREMETAL_SPI_H
#define BAREMETAL_SPI_H

#ifndef SIMULATION
#include "stm32f4xx_hal.h"
#else
#include "simulation/stmsim.h"
#endif
#include <stdint.h>
#include <stddef.h>

#define MSBFIRST 1
#define LSBFIRST 0
#define SPI_MODE0 0
#define SPI_MODE1 1
#define SPI_MODE2 2
#define SPI_MODE3 3

inline void enableGPIOClock(GPIO_TypeDef* port) {
#ifdef __HAL_RCC_GPIOA_CLK_ENABLE
    if (port == GPIOA) { __HAL_RCC_GPIOA_CLK_ENABLE(); return; }
#endif
#ifdef __HAL_RCC_GPIOB_CLK_ENABLE
    if (port == GPIOB) { __HAL_RCC_GPIOB_CLK_ENABLE(); return; }
#endif
#ifdef __HAL_RCC_GPIOC_CLK_ENABLE
    if (port == GPIOC) { __HAL_RCC_GPIOC_CLK_ENABLE(); return; }
#endif
#ifdef __HAL_RCC_GPIOD_CLK_ENABLE
    if (port == GPIOD) { __HAL_RCC_GPIOD_CLK_ENABLE(); return; }
#endif
#ifdef __HAL_RCC_GPIOE_CLK_ENABLE
    if (port == GPIOE) { __HAL_RCC_GPIOE_CLK_ENABLE(); return; }
#endif
#ifdef __HAL_RCC_GPIOF_CLK_ENABLE
    if (port == GPIOF) { __HAL_RCC_GPIOF_CLK_ENABLE(); return; }
#endif
#ifdef __HAL_RCC_GPIOG_CLK_ENABLE
    if (port == GPIOG) { __HAL_RCC_GPIOG_CLK_ENABLE(); return; }
#endif
#ifdef __HAL_RCC_GPIOH_CLK_ENABLE
    if (port == GPIOH) { __HAL_RCC_GPIOH_CLK_ENABLE(); return; }
#endif
}

class SPISettings {
public:
    uint32_t clock;
    uint8_t bitOrder;
    uint8_t dataMode;
    SPISettings(uint32_t clk, uint8_t order, uint8_t mode) :
        clock(clk), bitOrder(order), dataMode(mode) {}
};

class SPIClass {
private:
    SPI_HandleTypeDef *hspi;

public:
    HAL_StatusTypeDef lastStatus;

    SPIClass(SPI_HandleTypeDef *hspi_ptr = NULL) : hspi(hspi_ptr), lastStatus(HAL_OK) {}

    void setHandle(SPI_HandleTypeDef *hspi_ptr) {
        hspi = hspi_ptr;
    }

    void begin() {
        lastStatus = HAL_OK;
    }

    void beginTransaction(SPISettings settings) {
        if (!hspi) return;
        
        uint32_t polarity = SPI_POLARITY_LOW;
        uint32_t phase = SPI_PHASE_1EDGE;
        switch (settings.dataMode) {
            case SPI_MODE0:
                polarity = SPI_POLARITY_LOW;
                phase = SPI_PHASE_1EDGE;
                break;
            case SPI_MODE1:
                polarity = SPI_POLARITY_LOW;
                phase = SPI_PHASE_2EDGE;
                break;
            case SPI_MODE2:
                polarity = SPI_POLARITY_HIGH;
                phase = SPI_PHASE_1EDGE;
                break;
            case SPI_MODE3:
                polarity = SPI_POLARITY_HIGH;
                phase = SPI_PHASE_2EDGE;
                break;
        }
        
        uint32_t firstBit = (settings.bitOrder == LSBFIRST) ? SPI_FIRSTBIT_LSB : SPI_FIRSTBIT_MSB;
        
        // Calculate SPI Prescaler dynamically using bus speeds (HW-06)
        uint32_t pclk = 0;
#ifndef SIMULATION
#ifdef SPI1
        if (hspi->Instance == SPI1) pclk = HAL_RCC_GetPCLK2Freq();
#endif
#ifdef SPI4
        else if (hspi->Instance == SPI4) pclk = HAL_RCC_GetPCLK2Freq();
#endif
#ifdef SPI5
        else if (hspi->Instance == SPI5) pclk = HAL_RCC_GetPCLK2Freq();
#endif
#ifdef SPI6
        else if (hspi->Instance == SPI6) pclk = HAL_RCC_GetPCLK2Freq();
#endif
        else pclk = HAL_RCC_GetPCLK1Freq();
#else
        pclk = 84000000; // Assume 84 MHz maximum in simulation
#endif

        uint32_t ratio = pclk / settings.clock;
        uint32_t prescaler = SPI_BAUDRATEPRESCALER_256;
        
        if (ratio <= 2)       prescaler = SPI_BAUDRATEPRESCALER_2;
        else if (ratio <= 4)  prescaler = SPI_BAUDRATEPRESCALER_4;
        else if (ratio <= 8)  prescaler = SPI_BAUDRATEPRESCALER_8;
        else if (ratio <= 16) prescaler = SPI_BAUDRATEPRESCALER_16;
        else if (ratio <= 32) prescaler = SPI_BAUDRATEPRESCALER_32;
        else if (ratio <= 64) prescaler = SPI_BAUDRATEPRESCALER_64;
        else if (ratio <= 128) prescaler = SPI_BAUDRATEPRESCALER_128;
        else                  prescaler = SPI_BAUDRATEPRESCALER_256;

        if (hspi->Init.BaudRatePrescaler != prescaler ||
            hspi->Init.CLKPolarity != polarity ||
            hspi->Init.CLKPhase != phase ||
            hspi->Init.FirstBit != firstBit) {
            
            hspi->Init.BaudRatePrescaler = prescaler;
            hspi->Init.CLKPolarity = polarity;
            hspi->Init.CLKPhase = phase;
            hspi->Init.FirstBit = firstBit;
            
            HAL_SPI_Init(hspi);
        }
    }

    uint8_t transfer(uint8_t data) {
        if (!hspi) {
            lastStatus = HAL_ERROR;
            return 0;
        }
        uint8_t rxData = 0;
        lastStatus = HAL_SPI_TransmitReceive(hspi, &data, &rxData, 1, 100);
        return rxData;
    }

    HAL_StatusTypeDef transfer(uint8_t *txBuffer, uint8_t *rxBuffer, uint16_t size) {
        if (!hspi) {
            lastStatus = HAL_ERROR;
            return HAL_ERROR;
        }
        lastStatus = HAL_SPI_TransmitReceive(hspi, txBuffer, rxBuffer, size, 100);
        return lastStatus;
    }

    void endTransaction(void) {}
};

extern SPIClass SPI;

#endif // BAREMETAL_SPI_H
