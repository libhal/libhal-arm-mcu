/**
 * @file terminate_handler.cpp
 * @brief Implementations of the terminate handler that simply halts
 *
 * This provides replacement symbols for the default terminate handler used in
 * both GCC and LLVM. The default implementation prints a message to stdout for
 * the user. The code that performs the message rendering can result in 40kb to
 * 80kB added to ROM. By replacing that symbol we can eliminate all of the text
 * rendering code.
 *
 */
export module hal.arm_mcu.cortex_m:terminate_handler;

import std;

namespace hal::cortex_m::inline v2 {
std::terminate_handler default_handler = +[]() {  // NOLINT
  // Empty: Clang deletes an infinite loop whose body has statements but
  // no side effects, such as `continue;`.
  while (true) {
  }
};
}  // namespace hal::cortex_m::inline v2

extern "C"
{
#if defined(__clang__)
  // Terminate symbol within LLVM
  // NOTE: Add linker argument: -Wl,--wrap=__cxa_terminate_handler
  // NOLINTNEXTLINE(readability-identifier-naming,bugprone-reserved-identifier)
  std::terminate_handler __wrap___cxa_terminate_handler =
    hal::cortex_m::default_handler;
#elif defined(__GNUC__)
  // Terminate symbol within GCC (within the __cxxabiv1 namespace)
  // NOTE: Add linker argument: -Wl,--wrap=_ZN10__cxxabiv119__terminate_handlerE
  // NOLINTNEXTLINE(readability-identifier-naming,bugprone-reserved-identifier)
  std::terminate_handler __wrap__ZN10__cxxabiv119__terminate_handlerE =
    hal::cortex_m::default_handler;
#endif

  // The GNU attribute form, because the C library may have declared _exit()
  // already, and [[noreturn]] must appear on a function's first declaration.
  // NOLINTNEXTLINE(readability-identifier-naming,bugprone-reserved-identifier)
  void __attribute__((weak, noreturn)) _exit(int)
  {
    // Empty: Clang deletes an infinite loop whose body has statements but
    // no side effects, such as `continue;`.
    while (true) {
    }
  }

#if defined(__ARM_ARCH_PROFILE) && (__ARM_ARCH_PROFILE == 'M')
  // The C library's abort() raises SIGABRT, which links its signal handler
  // table and raise(), about 160 B of flash and 136 B of RAM. Nothing on a
  // microcontroller handles signals, so this ends the program the way the
  // default SIGABRT action does: with _exit(), and the code a shell reports
  // for SIGABRT (128 + 6). The C++ runtime calls abort() when a terminate
  // handler returns.
  void __attribute__((weak, noreturn)) abort()
  {
    constexpr int sigabrt_exit_code = 134;
    _exit(sigabrt_exit_code);
  }
#endif

  // NOLINTNEXTLINE(readability-identifier-naming,bugprone-reserved-identifier)
  std::terminate_handler __wrap__ZSt13set_terminatePFvvE(
    std::terminate_handler p_handler) noexcept
  {
#if defined(__clang__)
    std::terminate_handler previous = __wrap___cxa_terminate_handler;

    if (p_handler == nullptr) {
      __wrap___cxa_terminate_handler = hal::cortex_m::default_handler;
    } else {
      __wrap___cxa_terminate_handler = p_handler;
    }

    return previous;
#elif defined(__GNUC__)
    std::terminate_handler previous =
      __wrap__ZN10__cxxabiv119__terminate_handlerE;

    if (p_handler == nullptr) {
      __wrap__ZN10__cxxabiv119__terminate_handlerE =
        hal::cortex_m::default_handler;
    }

    return previous;
#endif
  }

  // NOLINTNEXTLINE(readability-identifier-naming,bugprone-reserved-identifier)
  std::terminate_handler __wrap__ZSt13get_terminatev() noexcept
  {
#if defined(__clang__)
    return __wrap___cxa_terminate_handler;
#elif defined(__GNUC__)
    return __wrap__ZN10__cxxabiv119__terminate_handlerE;
#endif
  }
}
