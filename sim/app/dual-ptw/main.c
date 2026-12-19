#include <stdint.h>

static uint32_t root[1024] __attribute__((aligned(4096)));
static volatile uint32_t page_a[1024] __attribute__((aligned(4096)));
static volatile uint32_t page_b[1024] __attribute__((aligned(4096)));

static inline uint32_t hartid(void) {
  uint32_t id;
  __asm__ volatile("csrr %0, mhartid" : "=r"(id));
  return id;
}

static inline void csr_write_satp(uint32_t v) {
  __asm__ volatile("csrw satp, %0" ::"r"(v) : "memory");
}

static inline void csr_set_mstatus(uint32_t v) {
  __asm__ volatile("csrs mstatus, %0" ::"r"(v) : "memory");
}

static inline void csr_clear_mstatus(uint32_t v) {
  __asm__ volatile("csrc mstatus, %0" ::"r"(v) : "memory");
}

static void finish(uint32_t code) {
  volatile uint32_t *finisher = (volatile uint32_t *)0x00100000u;
  if (code == 0)
    *finisher = 0x5555u;
  else
    *finisher = (code << 16) | 0x3333u;
  while (1) {
  }
}

int main(void) {
  if (hartid() == 1) {
    while (1) {
    }
  }

  // Identity-map the first 4 MiB of RAM with one Sv32 4 MiB leaf PTE.
  root[0x200] = 0x20000000u | 0xcfu;
  const uint32_t rootPpn = ((uint32_t)(uintptr_t)root) >> 12;
  csr_write_satp(0x80000000u | rootPpn);

  // MPRV=1, MPP=S: data accesses now go through Sv32 translation while fetch
  // stays in M-mode. This exercises the coherent PTW path in L2.
  csr_set_mstatus((1u << 17) | (1u << 11));

  page_a[0] = 0x12345678u;
  page_b[0] = 0x9abcdef0u;
  if (page_a[0] != 0x12345678u || page_b[0] != 0x9abcdef0u)
    finish(1);

  // Touch different virtual pages in the same superpage to exercise repeated
  // and cached PTW word reads (L2 hit + miss paths).
  for (uint32_t i = 0; i < 4; i++) {
    page_a[i] = 0x1000u + i;
    page_b[i] = 0x2000u + i;
  }
  for (uint32_t i = 0; i < 4; i++) {
    if (page_a[i] != 0x1000u + i || page_b[i] != 0x2000u + i)
      finish(2);
  }

  csr_clear_mstatus((1u << 17) | (1u << 11));
  csr_write_satp(0);
  finish(0);
  return 0;
}
