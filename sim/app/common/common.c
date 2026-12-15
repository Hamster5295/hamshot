#include "common.h"

void stop(int ret) {
  *(volatile uint8_t *)SIM_RESULT_BASE = (uint8_t)ret;
  while (1) {
  }
}
