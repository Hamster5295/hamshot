#include <stdint.h>

extern void stop(int ret);
extern void uart_send(uint8_t c);

static volatile uint32_t shared[64];
static volatile uint32_t boot_flag;
static volatile uint32_t done_flag;
static volatile uint32_t error_flag;

static inline uint32_t hartid(void) {
  uint32_t id;
  __asm__ volatile("csrr %0, mhartid" : "=r"(id));
  return id;
}

static inline void fence_rw(void) {
  __asm__ volatile("fence rw, rw" ::: "memory");
}

static void fail(uint32_t code) {
  error_flag = code;
  fence_rw();
}

static void worker(void) {
  uint32_t i;
  uint32_t sum = 0;

  while (boot_flag == 0) {
  }
  fence_rw();

  // Read data written and cached by hart 0 after L2 coherence invalidation.
  for (i = 0; i < 64; i++) {
    uint32_t v = shared[i];
    uint32_t expect = 0x1000u + i * 3u;
    if (v != expect)
      fail(10 + i);
  }

  // Repeated read/modify/read checks the directory invalidation path.
  for (i = 0; i < 16; i++) {
    shared[i] = shared[i] + 0x10u;
    fence_rw();
    if (shared[i] != 0x1010u + i * 3u)
      fail(100 + i);
  }

  // Same-word partial stores and reads.
  const volatile uint8_t *p = (const volatile uint8_t *)&shared[16];
  if (p[0] != 0x30 || p[1] != 0x10 || p[2] != 0x00 || p[3] != 0x00)
    fail(200);
  shared[16] = 0x55667788u;
  fence_rw();
  if (p[0] != 0x88 || p[1] != 0x77 || p[2] != 0x66 || p[3] != 0x55)
    fail(201);

  // Byte and halfword stores exercise the partial L2 write-hit path.
  ((volatile uint8_t *)&shared[16])[1] = 0xaau;
  fence_rw();
  if (shared[16] != 0x5566aa88u)
    fail(202);
  shared[17] = 0x11223344u;
  volatile uint8_t *p17 = (volatile uint8_t *)&shared[17];
  p17[0] = 0xefu;
  p17[1] = 0xbeu;
  fence_rw();
  if (shared[17] != 0x1122beefu)
    fail(203);

  sum = shared[0] + shared[15];
  done_flag = sum;
  fence_rw();
  while (1) {
  }
}

int main(void) {
  if (hartid() == 1) {
    worker();
    return 0;
  }

  uint32_t i;
  for (i = 0; i < 64; i++)
    shared[i] = 0x1000u + i * 3u;
  fence_rw();
  boot_flag = 1;
  fence_rw();

  while (done_flag == 0) {
  }
  fence_rw();

  if (error_flag != 0) {
    uart_send('F');
    uart_send('\n');
    stop((int)error_flag);
    return (int)error_flag;
  }
  if (done_flag != (0x1010u + 0x103du)) {
    uart_send('S');
    uart_send('\n');
    stop(2);
    return 2;
  }
  for (i = 1; i < 16; i++) {
    if (shared[i] != 0x1010u + i * 3u) {
      stop(3);
      return 3;
    }
  }
  if (shared[16] != 0x5566aa88u || shared[17] != 0x1122beefu) {
    stop(4);
    return 4;
  }
  stop(0);
  return 0;
}
