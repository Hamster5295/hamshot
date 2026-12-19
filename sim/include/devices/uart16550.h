#pragma once

#include <cstdint>

/** Minimal 16550/8250-compatible UART for the virt machine. */
class Uart16550 {
public:
  uint32_t readWord(uint32_t offset);
  void writeWord(uint32_t offset, uint32_t data, uint8_t strb);
  void tick();
  bool irqLevel() const;

private:
  uint8_t readByte(uint32_t addr);
  void writeByte(uint32_t addr, uint8_t value);

  uint8_t rbr_ = 0;
  uint8_t thr_ = 0;
  uint8_t ier_ = 0;
  uint8_t lcr_ = 0;
  uint8_t mcr_ = 0;
  uint8_t msr_ = 0;
  uint8_t scr_ = 0;
  uint8_t dll_ = 0;
  uint8_t dlm_ = 0;
  bool thre_ = true;
  bool txBusy_ = false;
  bool thriPending_ = false;
  bool rxPending_ = false;
};
