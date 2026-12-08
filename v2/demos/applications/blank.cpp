// Temporary benchmark: cycles for one throw caught several frames up.
module;

#include <cstdint>

module arm_mcu_demos;

import std;

import hal;

struct bench_result
{
  std::uint32_t magic;
  std::uint32_t count;
  std::uint32_t min;
  std::uint32_t max;
  std::uint64_t total;
};

extern "C" {
// NOLINTNEXTLINE
bench_result volatile g_bench{};
}

namespace {
std::uint32_t volatile& dwt_cycles = *reinterpret_cast<std::uint32_t volatile*>(0xE000'1004);

int volatile sink = 0;

struct guard
{
  ~guard()
  {
    sink = sink + 1;
  }
};

[[gnu::noinline]] void level_3(int p_value)
{
  guard g;
  if (p_value >= 0) {
    throw hal::io_error(nullptr);
  }
  sink = p_value;
}

[[gnu::noinline]] void level_2(int p_value)
{
  std::array<int volatile, 6> locals{};
  locals[static_cast<std::size_t>(p_value) % 6] = p_value;
  level_3(p_value + locals[0]);
  sink = locals[1];
}

[[gnu::noinline]] void level_1(int p_value)
{
  guard g;
  int volatile a = p_value;
  int volatile b = p_value * 2;
  level_2(a + b);
  sink = a;
}

[[gnu::noinline]] void level_0(int p_value)
{
  std::array<int volatile, 20> locals{};
  locals[3] = p_value;
  level_1(locals[3]);
  sink = locals[4];
}
}  // namespace

void application()
{
  // Enable the DWT cycle counter
  *reinterpret_cast<std::uint32_t volatile*>(0xE000'EDFC) |= (1U << 24U);
  *reinterpret_cast<std::uint32_t volatile*>(0xE000'1000) |= 1U;

  g_bench.min = 0xFFFF'FFFF;
  for (int i = 0; i < 1000; i++) {
    auto const start = dwt_cycles;
    try {
      level_0(i);
    } catch (hal::io_error const&) {
      auto const cycles = dwt_cycles - start;
      g_bench.count = g_bench.count + 1;
      g_bench.total = g_bench.total + cycles;
      if (cycles < g_bench.min) {
        g_bench.min = cycles;
      }
      if (cycles > g_bench.max) {
        g_bench.max = cycles;
      }
    }
  }
  g_bench.magic = 0xB0BA'CAFE;
  // Keep throwing, so a profiler can sample where the time goes
  while (true) {
    try {
      level_0(1);
    } catch (hal::io_error const&) {
      g_bench.count = g_bench.count + 1;
    }
  }
}
