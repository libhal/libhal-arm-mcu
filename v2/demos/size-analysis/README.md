# libhal-arm-mcu v2 demo size analysis

Measured 2026-12-07 on libhal-arm-mcu `main` at fc3ae66, which uses libexcept
as the demos' exception runtime. Toolchain: LLVM 23, MinSizeRel, stm32f103c8
profile (`hal/tc/llvm-23`, `hal/mcu/stm32f103c8`), libhal 5.0.0-alpha.31,
libhal-util 6.0.0-alpha.17, libexcept 0.1.14.

Each saving below was measured by relinking an existing demo with only the
link line changed. Nothing in this document has been committed to any repo.

## Demo sizes

| Demo | `.text` | `.data` | `.bss` |
| --- | ---: | ---: | ---: |
| `blank` | 15,545 | 24 | 3,553 |
| `blinker` | 15,705 | 24 | 3,553 |
| `gpio` | 15,945 | 24 | 3,553 |
| `uart` | 18,837 | 24 | 4,065 |
| `stacktrace` | 19,977 | 24 | 4,065 |
| `adc` | 26,085 | 24 | 4,065 |
| `edge_interrupt` | 26,253 | 24 | 4,065 |
| `quadrature_encoder` | 26,401 | 24 | 4,065 |
| `dma` | 26,621 | 24 | 12,257 |
| `timer` | 26,865 | 24 | 4,065 |
| `timer_clock` | 26,945 | 24 | 4,065 |
| `pwm` | 27,169 | 24 | 4,065 |
| `spi` | 28,821 | 24 | 4,065 |
| `i2c` | 29,765 | 24 | 4,065 |
| `can` | 30,805 | 24 | 4,577 |
| `usb` | 34,424 | 24 | 4,065 |

`.text` here is what `llvm-size` reports: code, read-only data and the
exception tables. `.bss` includes the 1 KB stack.

There are two things to explain: the 15.5 KB that a program doing nothing
already costs, and the roughly 10 KB step between `blank` and most demos.

## The baseline: `blank`

Flash, by origin (linker map, plus symbol names for the LTO object that holds
all libhal code):

| Origin | Flash (B) |
| --- | ---: |
| libexcept | 6,126 |
| libc++ / libc++abi | 3,159 |
| arm-mcu Cortex-M code | 1,274 |
| Linker-generated (`.ARM.exidx`, merged strings) | 1,007 |
| Demo code | 955 |
| arm-mcu stm32f1 code | 890 |
| picolibc | 474 |
| compiler-rt (`__udivmoddi4`) | 436 |
| Semihosting startup (`crt0-semihost`) | 380 |
| libhal-util, libhal and the rest | about 790 |

RAM (`.data` plus `.bss`, without the stack), 2,499 B:

| Origin | RAM (B) |
| --- | ---: |
| Semihosting startup: `__start.cmdline` (1,024), `__start.argv` (256) | 1,280 |
| libexcept (control block, plus arm-mcu's 256 B semihost command line buffer counted here) | 425 |
| arm-mcu Cortex-M (RAM vector table 336 B, SysTick timer and waiter) | 352 |
| Demo (exception slots 128 B, drivers) | 248 |
| picolibc (signal table `_sig_func` 128 B) | 144 |

Largest pieces of libexcept: `raise_exception` 1,546 B, `unwind_frame`
1,502 B plus its 1,024 B jump table, `cache_address` 300 B, `flatten_rtti`
280 B.

Largest pieces of libc++abi: the `__dynamic_cast` machinery in
`private_typeinfo.o` (`search_below_dst`, `search_above_dst`, `can_catch`,
`__dynamic_cast` and friends), about 2.5 KB of the 3.2 KB.

## The step to 26 KB: printf

`uart` adds 2,867 B of new symbols over `blank`, nearly all of it the USART
and DMA drivers (the `usart` constructor alone is 916 B).

`adc` adds 12,587 B, and 6,424 B of that is the printf family that
`hal::print` reaches through `snprintf`: `vfprintf` 2,420 B, `__dtoa_engine`
1,062 B, Ryu's double tables and helpers (`mulShiftAll64` 406 B,
`DOUBLE_POW5_*` tables, `__double_computePow5`/`InvPow5`), `__dtox_engine`
268 B and `skip_to_arg` 336 B. About 4 KB of it only formats floating point.
(`__d_vfprintf` shows up in `llvm-nm` too, but it is an alias at the same
address, not a second copy.)

No demo prints a float. The format specifiers used across all demos are
`%d`, `%u`, `%lu`, `%02X` and `%s`.

## What isn't necessary, ranked by saving

| # | What | Why it's linked | Possible fix | Measured saving |
| --- | --- | --- | --- | --- |
| 1 | Floating-point printf | picolibc's default `vfprintf` formats doubles | Use picolibc's integer-only printf (`__i_vfprintf`) | `adc`: −4,992 B `.text` |
| 2 | libc++abi `__dynamic_cast` machinery | arm-mcu's exception types reference `vtable for __cxxabiv1::__si_class_type_info`, which pulls in all of `private_typeinfo.o` | libexcept defines the three `type_info` vtables itself | every demo: −3,032 B `.text` |
| 3 | Semihosting startup | llvm-toolchain's `use_semihosting` option defaults to `True` | Turn it off for release builds | −712 B `.text`, −16 B `.data`, −1,536 B `.bss` |
| 4 | `abort` → `raise` → signal table | mp-units' core library calls `abort` | Route `abort` to `std::terminate`, or build mp-units without contract checks | about −300 B flash, −136 B RAM (estimate) |
| 5 | Thread-safe static guards and their error strings | function-local statics call `__cxa_guard_*` | `-fno-threadsafe-statics` | about −250 B (estimate); FreeRTOS users need the guards |

Items 1 to 3 together would take `adc` from 26,085 B to about 17.3 KB (−34%)
and `blank` to about 11.8 KB.

### 1. Integer-only printf

Measured by linking with `-Wl,--defsym=vfprintf=__i_vfprintf`: `adc` drops
from 26,085 B to 21,093 B. But `--defsym` makes `__i_vfprintf` a root, so a
program that never prints grows: `blank` went from 15,545 B to 16,817 B. A
real fix needs a mechanism that only applies when printf is already linked,
such as picolibc's compile-time `PICOLIBC_INTEGER_PRINTF_SCANF` selection or
having `hal::print` call the integer variant directly. Not designed yet.

### 2. libexcept defines the `type_info` vtables

libexcept never calls the `type_info` vtables. In
`runtime/armv7/exception.cpp` it only compares a type_info's vtable address
with `_ZTVN10__cxxabiv117__class_type_infoE`,
`_ZTVN10__cxxabiv120__si_class_type_infoE` and
`_ZTVN10__cxxabiv121__vmi_class_type_infoE` to tell the three kinds apart. If
libexcept defined those three symbols, the linker would never extract
`private_typeinfo.o`.

Measured with `rtti_stub.cpp` in this folder (three zero arrays, linked as an
extra object): `blank` 15,545 → 12,513 B, `adc` 26,085 → 23,053 B. The stub
put the arrays in `.bss`, which grew; a real version would be `const` and
live in flash. Code built with `-fno-rtti` can't use `dynamic_cast` or
`typeid`, so nothing else should need the real definitions. libexcept's QEMU
tests must confirm that catch matching still works before this ships.

### 3. Semihosting off for release builds

The link line has `-lcrt0-semihost -lsemihost`. Replacing them with
`-lcrt0` removes the semihosting startup: its 1,024 B command line buffer,
256 B argv array and fault-report printing. The QEMU tests need semihosting
to report results, so this is a profile decision: off by default for MCU
profiles, on for test builds, or the reverse.

This also removes arm-mcu's `__wrap_sys_semihost_get_cmdline` and its 256 B
buffer, which has a bug (below).

## Necessary, but could be smaller

- **libexcept `unwind_frame` jump table (1,024 B):** 256 four-byte entries.
  Byte offsets with the table-branch instruction, or decoding the opcode
  ranges instead of a full table, could save about 700 B.
- **`systick_timer::driver_schedule` (410 B):** it divides 64-bit values,
  which pulls in `__udivmoddi4` (416 B). Precomputing ticks per period at
  construction could avoid the division.
- **`usart` constructor (916 B):** the largest arm-mcu function in the serial
  demos. Not yet examined.
- **Demo `terminate_handler` (410 B):** busy-waits on the steady clock to
  blink the LED. Demo code only.

## Bug found: semihost command line wrapper

`libhal-arm-mcu/v2/modules/cortex_m/system_control.cppm`,
`__wrap_sys_semihost_get_cmdline()`, passes its 256 B `cmdline` buffer
directly as the argument of `SYS_GET_CMDLINE` (0x15). That operation expects
a parameter block, `{char* buffer, int length}`. With a debugger that services
semihosting, the host reads the buffer's first word (0) as the destination
pointer and writes the command line to address 0 with a garbage length.
Removing semihosting from release builds (item 3) removes this code.

## How to reproduce

Build the demos:

```sh
conan create v2 --version=latest -pr:a hal/tc/llvm-23 -pr:h hal/mcu/stm32f103c8 \
  --build=missing -c tools.build:skip_test=True
conan build v2/demos -pr:a hal/tc/llvm-23 -pr:h hal/mcu/stm32f103c8 --build=missing
```

Relink one demo with a map, from its build folder
(`v2/demos/build/stm32f103c8-clang-23/MinSizeRel`):

```sh
cmd=$(ninja -t commands blank | tail -1 | sed 's/^: && //' | awk -F' && ' '{print $1}')
eval "$cmd -Wl,-Map=blank.map -Wl,--why-extract=blank.why"
```

`--why-extract` lists, for every archive member, which object pulled it in.
The same `cmd` with substitutions measures each fix: replace
`-lcrt0-semihost -lsemihost` with `-lcrt0`, append
`-Wl,--defsym=vfprintf=__i_vfprintf`, or add `rtti_stub.o` before `-o`.

Scripts in this folder (`v2/demos/size-analysis/`):

- `attribute_map.py <map> [bucket...]`: totals flash and RAM by origin from an
  lld map, and lists a bucket's largest entries.
- `syms.py <elf> [count]`: largest symbols by size, demangled.
- `rtti_stub.cpp`: the experiment for item 2. Compile with
  `clang++ -target armv7m-none-eabi -mcpu=cortex-m3 -mfloat-abi=soft -Os -c`.
