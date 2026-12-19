#include "devices/uart16550.h"

#include <cstdio>

uint8_t Uart16550::readByte(uint32_t addr) {
  switch (addr & 7u) {
  case 0:
    if (lcr_ & 0x80u)
      return dll_;
    rxPending_ = false;
    return rbr_;
  case 1:
    return (lcr_ & 0x80u) ? dlm_ : ier_;
  case 2: {
    if (thriPending_) {
      thriPending_ = false;
      return 0x02; // THR empty
    }
    if ((ier_ & 0x01u) && rxPending_)
      return 0x04; // received data available
    return 0x01;   // no interrupt pending
  }
  case 3:
    return lcr_;
  case 4:
    return mcr_;
  case 5:
    return static_cast<uint8_t>((thre_ ? 0x60 : 0x00) |
                                (rxPending_ ? 0x01 : 0x00));
  case 6:
    return msr_;
  case 7:
    return scr_;
  default:
    return 0;
  }
}

void Uart16550::writeByte(uint32_t addr, uint8_t value) {
  switch (addr & 7u) {
  case 0:
    if (lcr_ & 0x80u) {
      dll_ = value;
      return;
    }
    thr_ = value;
    if (mcr_ & 0x10u) {
      // Internal loopback mode.
      rbr_ = value;
      rxPending_ = true;
    } else {
      std::putchar(value);
      std::fflush(stdout);
    }
    thre_ = false;
    txBusy_ = true;
    return;
  case 1:
    if (lcr_ & 0x80u) {
      dlm_ = value;
      return;
    }
    ier_ = value & 0x0fu;
    if ((ier_ & 0x02u) && thre_)
      thriPending_ = true;
    if (!(ier_ & 0x02u))
      thriPending_ = false;
    return;
  case 2:
    // FCR write; FIFO behavior is not modeled.
    return;
  case 3:
    lcr_ = value;
    return;
  case 4:
    mcr_ = value;
    return;
  case 6:
    msr_ = value;
    return;
  case 7:
    scr_ = value;
    return;
  default:
    return;
  }
}

uint32_t Uart16550::readWord(uint32_t offset) {
  uint32_t value = 0;
  for (uint32_t lane = 0; lane < 4; ++lane) {
    const uint32_t addr = (offset & ~3u) + lane;
    value |= static_cast<uint32_t>(readByte(addr)) << (8u * lane);
  }
  return value;
}

void Uart16550::writeWord(uint32_t offset, uint32_t data, uint8_t strb) {
  for (uint32_t lane = 0; lane < 4; ++lane) {
    if (((strb >> lane) & 1u) == 0)
      continue;
    writeByte((offset & ~3u) + lane,
              static_cast<uint8_t>(data >> (8u * lane)));
  }
}

void Uart16550::tick() {
  if (txBusy_ && !thre_) {
    txBusy_ = false;
    thre_ = true;
    if (ier_ & 0x02u)
      thriPending_ = true;
  }
}

bool Uart16550::irqLevel() const {
  return thriPending_ || ((ier_ & 0x01u) && rxPending_);
}
