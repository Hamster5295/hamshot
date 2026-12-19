#include <stdint.h>

extern void trap_entry(void);

#define CLINT_BASE 0x02000000u
#define PLIC_BASE 0x0c000000u
#define UART_BASE 0x10000000u
#define TEST_BASE 0x00100000u

static volatile uint32_t timer_count;
static volatile uint32_t soft_count;
static volatile uint32_t ext_count;
static volatile uint32_t fail_code;

static inline uint32_t read_csr_mcause(void) {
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
static inline void csr_clear_mstatus(uint32_t v) {
  __asm__ volatile("csrc mstatus, %0" ::"r"(v));
}
static inline void csr_write_mtvec(uintptr_t v) {
  __asm__ volatile("csrw mtvec, %0" ::"r"(v));
}

static void finish(uint32_t code) {
  volatile uint32_t *finisher = (volatile uint32_t *)TEST_BASE;
  if (code == 0) {
    *finisher = 0x5555u;
  } else {
    *finisher = (code << 16) | 0x3333u;
  }
  while (1) {
  }
}

void trap_handler(void) {
  const uint32_t cause = read_csr_mcause();
  if (cause == 0x80000007u) {
    // Machine timer interrupt: deassert by moving compare far away.
    volatile uint32_t *cmp = (volatile uint32_t *)(CLINT_BASE + 0x4000u);
    cmp[1] = 0xffffffffu;
    cmp[0] = 0xffffffffu;
    timer_count++;
  } else if (cause == 0x80000003u) {
    // Machine software interrupt: clear hart 0 MSIP.
    *(volatile uint32_t *)(CLINT_BASE + 0x0000u) = 0;
    soft_count++;
  } else if (cause == 0x8000000bu) {
    // Machine external interrupt from PLIC UART0 source.
    volatile uint32_t *claim =
        (volatile uint32_t *)(PLIC_BASE + 0x200004u);
    const uint32_t source = *claim;
    volatile uint8_t *iir = (volatile uint8_t *)(UART_BASE + 2u);
    (void)*iir;
    *claim = source;
    if (source != 10u)
      fail_code = 0x100u + source;
    else
      ext_count++;
  } else {
    fail_code = 0x200u + cause;
  }
}

static inline uint32_t uart_lsr(void) {
  return *(volatile uint8_t *)(UART_BASE + 5u);
}
static inline void uart_putc(uint8_t ch) {
  while ((uart_lsr() & 0x20u) == 0) {
  }
  *(volatile uint8_t *)(UART_BASE + 0u) = ch;
}

int main(void) {
  csr_write_mtvec((uintptr_t)trap_entry);

  // UART basic 16550 register behavior and FIFO loopback.
  if ((uart_lsr() & 0x60u) != 0x60u)
    finish(1);
  *(volatile uint8_t *)(UART_BASE + 4u) = 0x10u; // MCR loopback
  *(volatile uint8_t *)(UART_BASE + 0u) = 'X';    // THR -> RBR
  __asm__ volatile("nop");
  if ((uart_lsr() & 0x01u) == 0)
    finish(2);
  if (*(volatile uint8_t *)(UART_BASE + 0u) != 'X')
    finish(3);
  *(volatile uint8_t *)(UART_BASE + 4u) = 0x00u; // MCR normal
  uart_putc('V');
  uart_putc('M');
  uart_putc('\n');
  while ((uart_lsr() & 0x20u) == 0) {
  }

  // CLINT mtime must advance.
  volatile uint32_t *mtime =
      (volatile uint32_t *)(CLINT_BASE + 0xBFF8u);
  const uint32_t t0 = mtime[0];
  uint32_t t1 = t0;
  for (uint32_t i = 0; i < 1000 && t1 == t0; ++i)
    t1 = mtime[0];
  if (t1 == t0)
    finish(4);

  // Machine timer interrupt.
  volatile uint32_t *mtimecmp =
      (volatile uint32_t *)(CLINT_BASE + 0x4000u);
  const uint32_t lo = mtime[0];
  const uint32_t hi = mtime[1];
  uint32_t targetLo = lo + 200u;
  uint32_t targetHi = hi;
  if (targetLo < lo)
    targetHi++;
  mtimecmp[1] = targetHi;
  mtimecmp[0] = targetLo;
  csr_write_mie(1u << 7);
  csr_set_mstatus(1u << 3);
  for (uint32_t i = 0; i < 100000u && timer_count == 0; ++i) {
  }
  csr_clear_mstatus(1u << 3);
  if (timer_count == 0)
    finish(5);

  // Machine software interrupt via CLINT MSIP.
  *(volatile uint32_t *)(CLINT_BASE + 0x0000u) = 1u;
  csr_write_mie(1u << 3);
  csr_set_mstatus(1u << 3);
  for (uint32_t i = 0; i < 100000u && soft_count == 0; ++i) {
  }
  csr_clear_mstatus(1u << 3);
  if (soft_count == 0)
    finish(6);

  // PLIC UART0 interrupt (source 10) into context 0 (hart 0 M-mode).
  volatile uint32_t *plicPriority =
      (volatile uint32_t *)(PLIC_BASE + 4u * 10u);
  volatile uint32_t *plicEnable0 = (volatile uint32_t *)(PLIC_BASE + 0x2000u);
  volatile uint32_t *plicThreshold0 =
      (volatile uint32_t *)(PLIC_BASE + 0x200000u);
  *plicPriority = 1u;
  *plicEnable0 = 1u << 10;
  *plicThreshold0 = 0u;
  *(volatile uint8_t *)(UART_BASE + 1u) = 0x02u; // IER THRI
  csr_write_mie(1u << 11);
  csr_set_mstatus(1u << 3);
  for (uint32_t i = 0; i < 100000u && ext_count == 0; ++i) {
  }
  csr_clear_mstatus(1u << 3);
  *(volatile uint8_t *)(UART_BASE + 1u) = 0x00u;
  if (ext_count == 0)
    finish(7);

  if (fail_code != 0)
    finish(fail_code);
  uart_putc('O');
  uart_putc('K');
  uart_putc('\n');
  finish(0);
  return 0;
}
