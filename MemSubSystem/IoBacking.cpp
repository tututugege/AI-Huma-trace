#include "IoBacking.h"
#include "mmio_address_map.h"
#include "util.h"

#include <unordered_map>

namespace {
std::unordered_map<uint64_t, uint32_t> g_words;   // word address -> value (absent: 0)
}

uint32_t io_read(uint64_t paddr) {
  const uint64_t a = paddr & ~0x3ULL;
  Assert(!is_ram_addr(a, 4u) && "io_read of a RAM address (the RAM is the function model's)");
  const auto it = g_words.find(a);
  return it == g_words.end() ? 0u : it->second;
}

void io_write(uint64_t paddr, uint32_t data) {
  const uint64_t a = paddr & ~0x3ULL;
  Assert(!is_ram_addr(a, 4u) && "io_write of a RAM address (the RAM is the function model's)");
  if (data == 0u) g_words.erase(a);
  else g_words[a] = data;
}

void io_clear() { g_words.clear(); }
