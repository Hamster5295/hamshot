#include "common.h"
#include "peripheral.h"

void stop(int ret) {
  *(volatile uint8_t *)SIM_RESULT_BASE = (uint8_t)ret;
  while (1) {
  }
}

void uart_send(uint8_t c) { *(volatile uint8_t *)UART_BASE = c; }
