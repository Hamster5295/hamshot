#include <stdint.h>

extern void trap_entry(void);

#define CLINT_BASE 0x02000000u
#define PLIC_BASE  0x0c000000u
#define UART_BASE  0x10000000u
#define TEST_BASE  0x00100000u

static volatile uint32_t hart1_ready;
static volatile uint32_t soft_count;
static volatile uint32_t ext_count;
static volatile uint32_t fail_code;

static inline uint32_t hartid(void) {
  uint32_t id;
  __asm__ volatile("csrr %0, mhartid" : "=r"(id));
  return id;
}
static inline uint32_t read_mcause(void) {
  uint32_t v;
  __asm__ volatile("csrr %0, mcause" : "=r"(v));
  return v;
}
static inline void csr_write_mie(uint32_t v) {
  __asm__ volatile("csrw mie, %0" ::"r"(v));
}
static inline void csr_write_mstatus(uint32_t v) {
  __asm__ volatile("csrw mstatus, %0" ::"r"(v));
}
static inline void csr_set_mstatus(uint32_t v) {
  __asm__ volatile("csrs mstatus, %0" ::"r"(v));
}
static inline void csr_write_mtvec(uintptr_t v) {
  __asm__ volatile("csrw mtvec, %0" ::"r"(v));
}
static inline void uart_putc(uint8_t c) {
  while ((*(volatile uint8_t *)(UART_BASE + 5u) & 0x20u) == 0) {
  }
  *(volatile uint8_t *)(UART_BASE + 0u) = c;
}
static void finish(uint32_t code) {
  volatile uint32_t *finisher = (volatile uint32_t *)TEST_BASE;
  if (code == 0)
    *finisher = 0x5555u;
  else
    *finisher = (code << 16) | 0x3333u;
  while (1) {
  }
}

void trap_handler(void) {
  const uint32_t cause = read_mcause();
  if (cause == 0x80000003u) {
    *(volatile uint32_t *)(CLINT_BASE + 4u) = 0; // clear hart 1 MSIP
    soft_count++;
  } else if (cause == 0x8000000bu) {
    // Hart 1 M-mode PLIC context is context 2.
    volatile uint32_t *claim =
        (volatile uint32_t *)(PLIC_BASE + 0x202004u);
    const uint32_t source = *claim;
    (void)*(volatile uint8_t *)(UART_BASE + 2u);
    *claim = source;
    if (source != 10u)
      fail_code = 0x100u + source;
    else
      ext_count++;
  } else {
    fail_code = 0x200u + cause;
  }
}

int main(void) {
  if (hartid() == 1) {
    csr_write_mtvec((uintptr_t)trap_entry);
    csr_write_mie((1u << 3) | (1u << 11));
    hart1_ready = 1;
    __asm__ volatile("fence rw, rw" ::: "memory");
    csr_set_mstatus(1u << 3);
    while (1) {
    }
  }

  csr_write_mtvec((uintptr_t)trap_entry);
  while (hart1_ready == 0) {
  }

  // Hart 0 sends a CLINT software IPI to hart 1.
  *(volatile uint32_t *)(CLINT_BASE + 4u) = 1u;
  for (uint32_t i = 0; i < 100000u && soft_count == 0; ++i) {
  }
  if (soft_count == 0)
    finish(1);

  // Route UART0 PLIC source 10 to hart 1 M-mode context 2.
  *(volatile uint32_t *)(PLIC_BASE + 4u * 10u) = 1u;
  *(volatile uint32_t *)(PLIC_BASE + 0x2000u + 2u * 0x80u) = 1u << 10;
  *(volatile uint32_t *)(PLIC_BASE + 0x200000u + 2u * 0x1000u) = 0u;
  *(volatile uint8_t *)(UART_BASE + 1u) = 0x02u;
  for (uint32_t i = 0; i < 100000u && ext_count == 0; ++i) {
  }
  *(volatile uint8_t *)(UART_BASE + 1u) = 0x00u;
  if (ext_count == 0)
    finish(2);
  if (fail_code != 0)
    finish(fail_code);

  uart_putc('D');
  uart_putc('O');
  uart_putc('K');
  uart_putc('\n');
  finish(0);
  return 0;
}
