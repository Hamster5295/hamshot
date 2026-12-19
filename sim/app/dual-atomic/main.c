#include <stdint.h>

extern void stop(int ret);
extern void uart_send(uint8_t c);

#define ITERS 1000

static volatile uint32_t counter;
static volatile uint32_t flag_boot;
static volatile uint32_t flag_cached;
static volatile uint32_t done0;
static volatile uint32_t done1;
static volatile uint32_t error;

static inline uint32_t hartid(void) {
  uint32_t id;
  __asm__ volatile("csrr %0, mhartid" : "=r"(id));
  return id;
}

static inline void fence_rw(void) {
  __asm__ volatile("fence rw, rw" ::: "memory");
}

static inline void amoadd(volatile uint32_t *p, uint32_t v) {
  __asm__ volatile("amoadd.w zero, %1, (%0)"
                   :
                   : "r"(p), "r"(v)
                   : "memory");
}

static void worker(void) {
  while (flag_boot == 0) {
  }
  fence_rw();
  // Populate hart 1's L1 with the shared counter line.
  volatile uint32_t t = counter;
  (void)t;
  flag_cached = 1;
  fence_rw();

  for (uint32_t i = 0; i < ITERS; i++)
    amoadd(&counter, 1);

  done1 = 1;
  fence_rw();
  while (done0 == 0) {
  }
  fence_rw();
  if (counter != 2 * ITERS)
    error = 1;
  while (1) {
  }
}

int main(void) {
  if (hartid() == 1) {
    worker();
    return 0;
  }

  counter = 0;
  fence_rw();
  flag_boot = 1;
  fence_rw();
  while (flag_cached == 0) {
  }

  for (uint32_t i = 0; i < ITERS; i++)
    amoadd(&counter, 1);

  done0 = 1;
  fence_rw();
  while (done1 == 0) {
  }
  fence_rw();

  if (error != 0)
    stop((int)error);
  else if (counter != 2 * ITERS)
    stop(2);
  else
    stop(0);
  return 0;
}
