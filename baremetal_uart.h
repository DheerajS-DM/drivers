#ifndef BAREMETAL_UART_H
#define BAREMETAL_UART_H

#ifndef SIMULATION
#include "stm32f4xx_hal.h"
#else
#include "simulation/stmsim.h"
#endif
#include <stdint.h>
#include <stddef.h>

#define UART_RING_BUFFER_SIZE 256

class CustomUART {
private:
    UART_HandleTypeDef *huart;
    uint8_t rxRingBuffer[UART_RING_BUFFER_SIZE];
    volatile uint16_t rxHead;
    volatile uint16_t rxTail;
    uint8_t rxTempByte;

public:
    CustomUART(UART_HandleTypeDef *huart_ptr = NULL) : 
        huart(huart_ptr), rxHead(0), rxTail(0), rxTempByte(0) {}
    
    void setHandle(UART_HandleTypeDef *huart_ptr) { 
        huart = huart_ptr; 
    }
    
    void begin() {
        if (!huart) return;
        rxHead = 0;
        rxTail = 0;
        
        // HW-10: Automatically configure NVIC Priority & Enable IRQ (real hardware only)
#ifndef SIMULATION
        IRQn_Type irq;
        if (huart->Instance == USART1) irq = USART1_IRQn;
#ifdef USART2
        else if (huart->Instance == USART2) irq = USART2_IRQn;
#endif
#ifdef USART3
        else if (huart->Instance == USART3) irq = USART3_IRQn;
#endif
#ifdef UART4
        else if (huart->Instance == UART4) irq = UART4_IRQn;
#endif
#ifdef UART5
        else if (huart->Instance == UART5) irq = UART5_IRQn;
#endif
#ifdef USART6
        else if (huart->Instance == USART6) irq = USART6_IRQn;
#endif
        else return;

        HAL_NVIC_SetPriority(irq, 5, 0); // Moderate priority
        HAL_NVIC_EnableIRQ(irq);
#endif

        // Start interrupt-driven receive
        startReceiveIT();
    }

    void startReceiveIT() {
        if (!huart) return;
        HAL_StatusTypeDef status = HAL_UART_Receive_IT(huart, &rxTempByte, 1);
        if (status != HAL_OK) {
            // HW-03: Reset busy state & lock to prevent permanent lockout
            huart->RxState = HAL_UART_STATE_READY;
            __HAL_UNLOCK(huart);
            HAL_UART_Receive_IT(huart, &rxTempByte, 1);
        }
    }

    void handleRxInterrupt() {
        if (!huart) return;
        
        // HW-02: Clear errors (ORE, NE, FE, PE) by reading SR and DR
#ifndef SIMULATION
        uint32_t sr = huart->Instance->SR;
        uint32_t dr = huart->Instance->DR;
        
        if (sr & USART_SR_RXNE) {
            uint16_t nextHead = (rxHead + 1) % UART_RING_BUFFER_SIZE;
            if (nextHead != rxTail) {
                rxRingBuffer[rxHead] = (uint8_t)dr;
                rxHead = nextHead;
            }
        }
#else
        // Simulation mock direct read (registers simulated by stmsim.h)
        uint32_t sr = huart->Instance->SR;
        uint32_t dr = huart->Instance->DR;
        if (sr & USART_SR_RXNE) {
            uint16_t nextHead = (rxHead + 1) % UART_RING_BUFFER_SIZE;
            if (nextHead != rxTail) {
                rxRingBuffer[rxHead] = (uint8_t)dr;
                rxHead = nextHead;
            }
            // Clear RXNE in simulation
            huart->Instance->SR &= ~USART_SR_RXNE;
        }
#endif
        
        // Re-enable receive interrupt (clearing busy lock if needed)
        if (huart->RxState == HAL_UART_STATE_BUSY_RX) {
            huart->Instance->CR1 |= USART_CR1_RXNEIE;
        } else {
            startReceiveIT();
        }
    }

    int available() {
        return (rxHead - rxTail + UART_RING_BUFFER_SIZE) % UART_RING_BUFFER_SIZE;
    }

    int read() {
        if (rxHead == rxTail) return -1;
        uint8_t c = rxRingBuffer[rxTail];
        rxTail = (rxTail + 1) % UART_RING_BUFFER_SIZE;
        return c;
    }

    void write(uint8_t c) {
        if (huart) {
#ifndef SIMULATION
            HAL_UART_Transmit(huart, &c, 1, 10);
#endif
        }
    }

#ifdef SIMULATION
    // Helper to feed simulated bytes for testing UART driver in simulation (SIM-04)
    void simFeedByte(uint8_t c) {
        if (!huart) return;
        huart->Instance->DR = c;
        huart->Instance->SR |= USART_SR_RXNE;
        handleRxInterrupt();
    }
    
    void simTriggerError(uint32_t errorFlag) {
        if (!huart) return;
        huart->Instance->SR |= errorFlag;
        handleRxInterrupt();
    }
#endif
};

#endif // BAREMETAL_UART_H
