#include "devices/plic.h"

namespace {
uint32_t byteMask(uint8_t strb) {
  uint32_t mask = 0;
  for (int i = 0; i < 4; ++i)
    if ((strb >> i) & 1u)
      mask |= 0xffu << (8 * i);
  return mask;
}
uint32_t mergeStrobe(uint32_t oldValue, uint32_t data, uint8_t strb) {
  const uint32_t mask = byteMask(strb);
  return (oldValue & ~mask) | (data & mask);
}
} // namespace

bool Plic::bitGet(const std::array<uint32_t, kWords> &bits, int source) {
  if (source < 0 || source >= kNumSources)
    return false;
  return ((bits[source / 32] >> (source % 32)) & 1u) != 0;
}

void Plic::bitSet(std::array<uint32_t, kWords> &bits, int source) {
  if (source < 0 || source >= kNumSources)
    return;
  bits[source / 32] |= 1u << (source % 32);
}

void Plic::bitClear(std::array<uint32_t, kWords> &bits, int source) {
  if (source < 0 || source >= kNumSources)
    return;
  bits[source / 32] &= ~(1u << (source % 32));
}

void Plic::setSourceLevel(int source, bool level) {
  if (source <= 0 || source >= kNumSources)
    return;
  if (level) {
    if (!level_[source]) {
      level_[source] = true;
      bool active = false;
      for (int c = 0; c < kNumContexts; ++c)
        active = active || bitGet(active_[c], source);
      if (!active)
        bitSet(pending_, source);
    }
  } else {
    level_[source] = false;
    bitClear(pending_, source);
  }
}

bool Plic::eligible(int context) const {
  if (context < 0 || context >= kNumContexts)
    return false;
  for (int source = 1; source < kNumSources; ++source) {
    if (bitGet(pending_, source) && bitGet(enable_[context], source) &&
        priority_[source] > threshold_[context])
      return true;
  }
  return false;
}

int Plic::bestPending(int context) const {
  int best = 0;
  uint32_t bestPriority = 0;
  for (int source = 1; source < kNumSources; ++source) {
    if (!bitGet(pending_, source) || !bitGet(enable_[context], source))
      continue;
    if (priority_[source] <= threshold_[context])
      continue;
    if (priority_[source] > bestPriority) {
      bestPriority = priority_[source];
      best = source;
    }
  }
  return best;
}

uint32_t Plic::claim(int context) {
  const int source = bestPending(context);
  if (source == 0)
    return 0;
  bitClear(pending_, source);
  bitSet(active_[context], source);
  return static_cast<uint32_t>(source);
}

void Plic::complete(int context, int source) {
  if (source <= 0 || source >= kNumSources)
    return;
  bitClear(active_[context], source);
  if (level_[source]) {
    bool activeAny = false;
    for (int c = 0; c < kNumContexts; ++c)
      activeAny = activeAny || bitGet(active_[c], source);
    if (!activeAny)
      bitSet(pending_, source);
  }
}

uint32_t Plic::readWord(uint32_t offset) {
  offset &= ~3u;
  if (offset < 0x1000u) {
    const uint32_t source = offset / 4u;
    return source < kNumSources ? priority_[source] : 0;
  }
  if (offset >= 0x1000u && offset < 0x1000u + 4u * kWords) {
    const uint32_t word = (offset - 0x1000u) / 4u;
    return pending_[word];
  }
  if (offset >= 0x2000u && offset < 0x2000u + 0x80u * kNumContexts) {
    const uint32_t rel = offset - 0x2000u;
    const uint32_t context = rel / 0x80u;
    const uint32_t word = (rel % 0x80u) / 4u;
    return word < kWords ? enable_[context][word] : 0;
  }
  if (offset >= 0x200000u) {
    const uint32_t rel = offset - 0x200000u;
    const uint32_t context = rel / 0x1000u;
    const uint32_t reg = rel % 0x1000u;
    if (context < kNumContexts) {
      if (reg == 0u)
        return threshold_[context];
      if (reg == 4u)
        return claim(context);
    }
  }
  return 0;
}

void Plic::writeWord(uint32_t offset, uint32_t data, uint8_t strb) {
  offset &= ~3u;
  if (offset < 0x1000u) {
    const uint32_t source = offset / 4u;
    if (source < kNumSources)
      priority_[source] = mergeStrobe(priority_[source], data, strb);
    return;
  }
  if (offset >= 0x2000u && offset < 0x2000u + 0x80u * kNumContexts) {
    const uint32_t rel = offset - 0x2000u;
    const uint32_t context = rel / 0x80u;
    const uint32_t word = (rel % 0x80u) / 4u;
    if (word < kWords)
      enable_[context][word] =
          mergeStrobe(enable_[context][word], data, strb) & ~1u;
    return;
  }
  if (offset >= 0x200000u) {
    const uint32_t rel = offset - 0x200000u;
    const uint32_t context = rel / 0x1000u;
    const uint32_t reg = rel % 0x1000u;
    if (context < kNumContexts) {
      if (reg == 0u)
        threshold_[context] =
            mergeStrobe(threshold_[context], data, strb);
      else if (reg == 4u)
        complete(context, static_cast<int>(data & 0x3ffu));
    }
  }
}

bool Plic::irq(int hart, bool supervisor) const {
  return eligible(contextOf(hart, supervisor));
}
