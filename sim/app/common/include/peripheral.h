#ifndef __PERIPHERAL_H
#define __PERIPHERAL_H

#include "common.h"

#define UART_BASE 0x10000000u

void uart_send(uint8_t c);

#endif // __PERIPHERAL_H
