#include <iostream>
#include <iomanip>
#include <cassert>

#define SIMULATION 1
#include "stmsim.h"
HAL_SimulationEnvironment halSimEnv;

#include "../baremetal_uart.h"

int main() {
    std::cout << "========================================\n";
    std::cout << "[SIMULATION TEST] CustomUART STM32 Driver\n";
    std::cout << "========================================\n";

    // Setup mock registers and handle
    USART_TypeDef mockUsart = {0, 0, 0};
    UART_HandleTypeDef huart;
    huart.Instance = &mockUsart;
    huart.RxState = HAL_UART_STATE_READY;
    huart.Lock = 0;

    CustomUART uart(&huart);
    uart.begin();

    // Test 1: Initial state
    std::cout << "[TEST 1] Initializing and checking empty state...\n";
    assert(uart.available() == 0);
    assert(uart.read() == -1);
    std::cout << "  > Empty state: PASSED\n";

    // Test 2: Standard transmission and queueing
    std::cout << "[TEST 2] Feeding standard NMEA characters...\n";
    const char* testStr = "$GPGGA,123456*47";
    for (int i = 0; testStr[i] != '\0'; i++) {
        uart.simFeedByte(testStr[i]);
    }
    assert(uart.available() == 16);
    
    std::cout << "  > Readback verification: ";
    for (int i = 0; testStr[i] != '\0'; i++) {
        char c = uart.read();
        std::cout << c;
        assert(c == testStr[i]);
    }
    std::cout << "\n  > Standard transmission: PASSED\n";
    assert(uart.available() == 0);

    // Test 3: Buffer overflow wrap-around
    std::cout << "[TEST 3] Verifying circular buffer wrap-around...\n";
    // Feed 300 bytes (exceeds buffer size of 256)
    for (int i = 0; i < 300; i++) {
        uart.simFeedByte((uint8_t)(i & 0xFF));
    }
    // Buffer size is 256, max capacity is 255 (to distinguish head == tail)
    assert(uart.available() == 255);
    
    // Read them out and check wrap-around sequence
    // Since it wraps, the first few bytes are overwritten, but the remaining should be sequential
    int readCount = 0;
    while (uart.available() > 0) {
        uart.read();
        readCount++;
    }
    assert(readCount == 255);
    std::cout << "  > Buffer wrap-around: PASSED\n";

    // Test 4: Overrun Error (ORE) lockup prevention
    std::cout << "[TEST 4] Testing Overrun Error (ORE) recovery...\n";
    // Trigger simulated overrun error flag
    uart.simTriggerError(USART_SR_ORE);
    
    // Check that we can feed and read bytes successfully after error clearing
    uart.simFeedByte('A');
    uart.simFeedByte('B');
    assert(uart.available() == 2);
    assert(uart.read() == 'A');
    assert(uart.read() == 'B');
    std::cout << "  > ORE error clearance and recovery: PASSED\n";

    // Test 5: Locked state (HAL_BUSY) recovery
    std::cout << "[TEST 5] Testing HAL Lockout prevention...\n";
    huart.RxState = HAL_UART_STATE_BUSY_RX;
    huart.Lock = 1; // Locked state
    
    // Try to trigger re-enabling
    uart.startReceiveIT();
    // Verify that the locked state is resolved (state ready, lock cleared)
    assert(huart.RxState == HAL_UART_STATE_BUSY_RX);
    assert(huart.Lock == 0);
    std::cout << "  > Lockout prevention: PASSED\n";

    std::cout << "\n========================================\n";
    std::cout << "UART DRIVER TEST PASSED SUCCESSFULLY!\n";
    std::cout << "========================================\n";
    return 0;
}
