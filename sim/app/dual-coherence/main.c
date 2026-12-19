#include <stdint.h>

extern void stop(int ret);
extern void uart_send(uint8_t c);

#define NLINES 2048
#define LWORDS 8

static volatile uint32_t big[NLINES * LWORDS];
static volatile uint32_t flag_boot;
static volatile uint32_t flag_cached;
static volatile uint32_t flag_done_w0;
static volatile uint32_t flag_done_w1;
static volatile uint32_t error;

static inline uint32_t hartid(void) {
  uint32_t id;
  __asm__ volatile("csrr %0, mhartid" : "=r"(id));
  return id;
}

static inline void fence_rw(void) {
  __asm__ volatile("fence rw, rw" ::: "memory");
}

static void fail(uint32_t code) {
  error = code;
  fence_rw();
}

static void worker(void) {
  uint32_t v0;
  while (flag_boot == 0) {
  }
  fence_rw();

  v0 = big[0];
  if (v0 != 0xaaaau)
    fail(1);
  fence_rw();
  flag_cached = 1;
  fence_rw();

  while (flag_done_w0 == 0) {
  }
  fence_rw();

  // Hart 0 evicted the line and wrote a new value through memory. Hart 1's
  // stale L1 copy must have been back-invalidated by the L2 replacement.
  if (big[0] != 0xbbbbu)
    fail(2);
  // Dirty L2 victim must have been written back to memory.
  if (big[1] != 0x2222u)
    fail(3);
  if (error != 0)
    fail(error);

  flag_done_w1 = 1;
  fence_rw();
  while (1) {
  }
}

int main(void) {
  if (hartid() == 1) {
    worker();
    return 0;
  }

  uint32_t line, word;
  big[0] = 0xaaaau;
  big[1] = 0x1111u;
  fence_rw();
  flag_boot = 1;
  fence_rw();
  while (flag_cached == 0) {
  }
  fence_rw();

  // Load line 1 into hart 0's D-cache and L2, then update it with a
  // write-through store that leaves the L2 line dirty.
  volatile uint32_t t = big[1];
  (void)t;
  big[1] = 0x2222u;
  fence_rw();

  // Touch more lines than the L2 has capacity for, forcing replacement of
  // both the line cached by hart 1 and the dirty line.
  for (line = 0; line < NLINES; line++) {
    for (word = 0; word < LWORDS; word++) {
      volatile uint32_t v = big[line * LWORDS + word];
      (void)v;
    }
  }
  fence_rw();

  // This line was evicted from L2; this write traverses the coherent
  // no-allocate path to memory.
  big[0] = 0xbbbbu;
  fence_rw();
  flag_done_w0 = 1;
  fence_rw();

  while (flag_done_w1 == 0) {
  }
  fence_rw();

  if (error != 0) {
    uart_send('F');
    uart_send('\n');
    stop((int)error);
    return (int)error;
  }
  if (big[0] != 0xbbbbu || big[1] != 0x2222u) {
    stop(4);
    return 4;
  }
  stop(0);
  return 0;
}
