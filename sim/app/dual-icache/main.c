#include <stdint.h>

extern void stop(int ret);
extern void uart_send(uint8_t c);

typedef int (*fn_t)(void);

__attribute__((aligned(64))) static volatile uint32_t code[2];
static volatile uint32_t boot_flag;
static volatile uint32_t cached_flag;
static volatile uint32_t done_flag;
static volatile uint32_t error;

static inline uint32_t hartid(void) {
  uint32_t id;
  __asm__ volatile("csrr %0, mhartid" : "=r"(id));
  return id;
}

static inline void fence_rw(void) {
  __asm__ volatile("fence rw, rw" ::: "memory");
}

static inline void fence_i(void) {
  __asm__ volatile(".word 0x0000100f" ::: "memory");
}

static int call_code(void) {
  fn_t fn = (fn_t)((uintptr_t)&code[0]);
  return fn();
}

int main(void) {
  if (hartid() == 1) {
    while (boot_flag == 0) {
    }
    fence_rw();
    if (call_code() != 1) {
      error = 1;
      fence_rw();
    }
    fence_i();
    fence_rw();
    cached_flag = 1;
    fence_rw();
    while (done_flag == 0) {
    }
    fence_rw();
    // Hart 0 stored a new instruction and L2's snoop must have invalidated
    // this core's L1 I-cache. No local fence.i is issued before this call.
    if (call_code() != 2) {
      error = 2;
      fence_rw();
    }
    while (1) {
    }
  }

  // addi a0, x0, 1 ; ret
  code[0] = 0x00100513u;
  code[1] = 0x00008067u;
  fence_i();
  fence_rw();
  boot_flag = 1;
  fence_rw();
  while (cached_flag == 0) {
  }
  fence_rw();

  // addi a0, x0, 2
  code[0] = 0x00200513u;
  fence_rw();
  done_flag = 1;
  fence_rw();

  // Give hart 1 time to observe the invalidation and finish.
  for (volatile uint32_t i = 0; i < 2000; i++) {
  }
  if (error != 0) {
    uart_send('F');
    uart_send('\n');
    stop((int)error);
    return (int)error;
  }
  stop(0);
  return 0;
}
