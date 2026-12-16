#include "common.h"

volatile int iterations = 100;
volatile int result_sink;

__attribute__((noinline)) int inc(int x) {
  asm volatile("" : "+r"(x));
  return x + 1;
}

int main(void) {
  int acc = 0;
  for (int i = 0; i < iterations; i++) {
    acc = inc(acc);
    acc = inc(acc);
    acc = inc(acc);
    acc = inc(acc);
  }
  result_sink = acc;
  return acc == 400 ? 0 : 1;
}
