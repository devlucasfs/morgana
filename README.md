<img align="right" src="./assets/icon_nobg.png" alt="Morgana Logo" width="120px" height="120px">
<br><br>

# 🐑 Morgana IR language 

Morgana is a lightweight, high-performance Intermediate Representation designed to cut through the heavy, bloated pipeline of LLVM.
It powers the Carla compiler, but is fully usable as a standalone IR for any custom language or code generation tool.

### 🚀 Why Morgana Exists

LLVM is slow.

Yes, it's insanely powerful and feature-heavy — but that complexity comes with a price: massive pipelines, heavy abstractions, and sluggish code generation.

Morgana strips away the unnecessary layers and gives you a direct, nearly-metal IR, with a tiny translation pipeline that turns instructions into machine code with minimal overhead.

If you want real speed without drowning in LLVM’s complexity,

**Morgana isn’t an upgrade — it’s the alternative.**

##

## ✨ What Is Morgana?

Morgana is a clean and compact IR language originally built to replace LLVM in the Carla compiler project.

But nothing stops you from using it in your own compiler or VM.
It was designed to be simple enough to generate, powerful enough to optimize, and low-level enough to map cleanly to native assembly.

## Atomic operations

Every extensor makes them inline, and they are sequentially consistent if they say no order. The type is an integer or a `ptr`; the result is what was there before.

```
old = atomic add i64 p, 1        # also: sub, and, or, xor, swap
old = atomic cas i32 p, a, b     # stores b if there was a: it did it if old is a
v   = atomic load u8 p
atomic store ptr p, v
atomic fence
atomic pause                     # inside of a loop that waits
```

x86_64 and ARM64 take 8 to 64 bits, `xtensa_lx7` 32, and `avr_atmega328p` (with the interrupts off) up to 64, or 32 in `cas`. With `llvm`, the cores of 32 bits go up to 32. Nothing is moved, joined or removed across one of them.

Each one is a single instruction where the processor has it:

| Extensor | |
|---|---|
| x86_64 | `lock xadd`, `xchg`, `lock cmpxchg`; when the result isn't read, `lock add`, `sub`, `and`, `or`, `xor`. `and`, `or` and `xor` with a result are a loop of `lock cmpxchg` |
| aarch64 | ARMv8.1: `ldaddal`, `ldclral`, `ldsetal`, `ldeoral`, `swpal`, `casal`. The older ones have no such instruction: `ldaxr` / `stlxr` in a loop. macOS always has them; the others ask when the program starts, and a shared library of Linux or Android uses the loop |
| avr_atmega328p | one bit of the registers 0x20 to 0x3F, when the result isn't read: `sbi` or `cbi`. The rest, with the interrupts off, isn't for registers that the hardware changes |
| xtensa_lx7 | a loop of `s32c1i` |
| llvm | what LLVM chooses |

### Orders

The order goes after the operation: `old = atomic add monotonic i64 p, 1`, `atomic store release ptr p, v`, `atomic fence acquire`.

| | |
|---|---|
| `monotonic` | only this value is atomic: nothing is said about the rest of the memory. Not for `fence` |
| `acquire` | what comes after it stays after it. Not for `store` |
| `release` | what comes before it stays before it. Not for `load` |
| `acq_rel` | the two. Not for `load` nor `store` |
| `seq_cst` | the two, and all the threads see all of these in one order. It is the default |

A `cas` that doesn't store has only the part of the load. On x86_64 only `store` and `fence` change (`mov` and nothing, in place of `xchg` and `mfence`); on ARM64 the `a` and the `l` of the instructions; on `xtensa_lx7` the `memw` before and after; on `avr_atmega328p`, with one core, nothing.

`id = thread start f, arg, stack_top, flags, id_address` and `thread end stack, size` are `clone` and `munmap` + `exit` on Linux: the parts of a thread that can't be a syscall, because the stack changes in the middle. In the other systems, declare the function with `extern`.

### Volatile

```
v = volatile deref u8 p          # read every time that it's written, and in this order
volatile storep u8 p, v
```

For registers that the hardware changes and for memory that an interrupt changes. It says nothing about other cores: that is `atomic`. A value bigger than a register of the machine takes more than one access.

### Instructions of the machine

```
t = asm h7264747363, give rax u64, clobber rdx               # rdtsc: the text is in hex, as in `str`
asm h<text>, inout reg i64 x p, in reg i64 y, out rbx u32 q  # what comes out is stored in p and q
```

An operand is `in <register> <type> <value>`, `out <register> <type> <address>`, `inout` with the value and the address, or `give`, the result. The register has a name, or is `reg` or `vreg` for any one that is free. In the text, `{0}` is the first operand, `{0:32}` its register with that size (in `avr_atmega328p`, `{0:1}` is its second byte), and `;` ends a line. x86_64 takes Intel's syntax. `clobber` is for the other registers that the text changes; the flags and the memory are always taken as changed.

An operand has up to 64 bits (32 in `xtensa_lx7`, which has no `vreg`, and neither does `avr_atmega328p`). Nothing is moved, joined or removed across it. The registers of the frame and of the stack can't be used.

## Morgana Extensors

What is extensors?

Extensors are extensions to Morgana codegen, which allow you to add your custom instructions, types, and optimizations to the language.

- `I need implement my own extensors?`: No, you can use the official extensors, third-party extensors or even write your own.
- `How can i write my own extensors?`: You can write your own extensors using [Runa (ルナ)](https://github.com/lucasFelixSilveira/runa) and the pattern who is teach on the [Morgana Extensors](https://github.com/Carla-corp/extensors) repository.
- `I can write without overriding any of the existing extensors?`: Yes, you can write your own extensors without overriding any of the existing ones. Compiling with the flag `-o`

```sh-session
# x86_64 extensor for example
$ morgana build -o x86_64-optimized
```

## What official extensors are already implemented?
<table>
    <tr>
        <td></td>
        <td>Linux</td>
        <td>Windows</td>
        <td>Android</td>
        <td>MacOS / IOS</td>
        <td>Embeded boards</td>
    </tr>
    <tr>
        <td>x86_64</td>
        <td>🟡 (In progress)</td>
        <td>🟡 (Just cross-compiling)</td>
        <td> - </td>
        <td>❌</td>
        <td>❌</td>
    </tr>
    <tr>
        <td>i3286</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
    </tr>
    <tr>
        <td>aarch64</td>
        <td>🟡 (In progress)</td>
        <td>🟡 (Just cross-compiling)</td>
        <td>🟡 (Just cross-compiling)</td>
        <td>🟡 macOS (<code>aarch64-darwin</code>)</td>
        <td>❌</td>
    </tr>
    <tr>
        <td>arm</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
    </tr>
    <tr>
        <td>risc-V</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
    </tr>
    <tr>
        <td>xtensa</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>🟠 (Pendent)</td>
    </tr>
    <tr>
        <td>atmega</td>
        <td> - </td>
        <td> - </td>
        <td> - </td>
        <td> - </td>
        <td>🟠 (Pendent)</td>
    </tr>
    <tr>
        <td>NVIDIA</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
    </tr>
    <tr>
        <td>AMD (GPU)</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
    </tr>
    <tr>
        <td>Intel (GPU)</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
    </tr>
    <tr>
        <td>Adreno</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
        <td>❌</td>
    <tr>
</table>

### macOS (`aarch64-darwin`)

Apple Silicon: Mach-O, assembled by clang. On a Mac, `carla build` (or `-t aarch64-darwin`) links with Xcode's SDK. From Linux it cross compiles with `ld64.lld`: with the SDK of `MACOS_SDK` (or `SDKROOT`) when there is one, and otherwise with a description of libSystem made by Morgana, enough for a program without externs. The binary is signed ad hoc by the linker, as arm64 needs.

```sh
carla build -t aarch64-darwin
```

The system calls are XNU's (BSD numbers, `x16` and `svc #0x80`); an error comes back as `-errno`, as on Linux. Not done yet: Apple passes the variadic arguments of a C function on the stack, so an `extern` such as `printf` doesn't get them (Carla's own functions are not affected).

### The `wasm64-web` extensor

```sh
carla build -t wasm64-web          # target/wasm64-web/native-bin: index.html, program.wasm, carla.js
node target/wasm64-web/native-bin/carla.js
```

It writes the bytes of the WebAssembly module by itself: there is no LLVM, no assembler and no linker, and nothing to install. The memory has addresses of 64 bits (memory64), so `int` and `ptr` have 8 bytes as in the other machines of 64 bits. Browsers have it from Chrome 133 and Firefox 134 on, and Node from 24 on.

- A scalar whose address nobody takes is a local of wasm. The rest is in a stack of 4 MB in the memory.
- wasm has no jumps to a label: blocks and loops are made from the dominators. If somebody jumps to the middle of a loop, that function becomes a loop with a `br_table`.
- wasm ends the program when a function is called by a pointer with other types. The other targets don't, so what a pointer has here is a function that takes any of them.
- An `extern` is an import of `env`. A library (`libs: "shared:name"`) is `libs/name.js`, that gives them with `carla.give({ name(...) { ... } })`. `__wasm_memory_grow`, `__wasm_copy`, `__wasm_sqrt` and others (`builtins`, in `wasm64-web/asmgen.hpp`) are one instruction.
- `index.html` has all of it in one file. `web/index.html` of the project, with the line `<!-- carla -->`, takes its place.

Integers go up to 64 bits. `syscall`, `asm`, `thread` and the registers of the hardware are an error of compilation, and `atomic` is a plain access, as there is one thread. `wasm64-web/gen.sh` makes `runtime.hpp` from `carla.js` and `page.html`; `wasm64-web/test` has a loop that starts in the middle.

### The `llvm` extensor

`llvm` emits LLVM IR, which `opt` and `llc` compile for the machine chosen with Carla's `--larch:<arch>-<os>` trick (this machine when there is none): `x86_64-linux`, `aarch64-linux`, `riscv64-linux`, `x86_64-windows` or `aarch64-windows`.

```sh
carla build -t llvm                          # for this machine
carla build -t llvm --larch:aarch64-linux    # cross compiling
carla build -t llvm --larch:x86_64-linux --nolibc
```

On Linux, glibc is optional: Carla's programs make their own syscalls and start at `__carla_start`. When there is a glibc for the larch (this machine's, or a cross one such as `/usr/aarch64-linux-gnu`), the program is linked with it and Samar says so; `--nolibc` leaves it out. Without it, the binary is static. Builds for another machine are linked with `ld.lld`.

#### Microcontrollers

`--larch` also takes a bare-metal **core** or a **chip**. On both, `int`, `uint` and pointers have 32 bits (Morgana's `index_sz`, which every extensor sets to its own word: 8 on x86_64/aarch64, 4 on Xtensa, 2 on AVR).

A **core** is `<arch>[+<ext>...]`. It is all the code depends on, and it is the same for every vendor: an NXP, a TI or an ST Cortex-M4F are all `armv7em+fp`, with the same code and the same runtime (libgcc/compiler-rt).

| core | for | extensions |
| --- | --- | --- |
| `armv6m` | Cortex-M0, M0+, M1 | |
| `armv7m` | Cortex-M3 | |
| `armv7em` | Cortex-M4, M7 (DSP always) | `+fp`: FPv4-SP, hard float; `+fpdp`: FPv5-D16 (M7 with double precision) |
| `armv8m.base` | Cortex-M23 | |
| `armv8m.main` | Cortex-M33, M35P, M52, M55... | `+dsp`; `+fp`: FPv5-SP; `+fpdp`: FPv5-D16 |
| `riscv32` + letters | RV32 cores: `riscv32imc`, `riscv32imac`, `riscv32imafc`... | the letters after `i` (or `e`): `m`, `a`, `f`, `d`, `c`; with `f`/`d` the ABI is `ilp32f`/`ilp32d` |

A core makes a `static-archive` with Carla's code. The rest is the chip's, and it is yours (your vendor's startup, linker script and HAL): call `int __carla_start()` from the reset, and give `void __carla_board_write(const u8*, u32)` (where `write()` goes), `void* __carla_board_alloc(u64)` (zeroed memory, or null) and `void __carla_board_free(void*)`. `memcpy` & co. and the runtime routines (`__aeabi_*`) come from your toolchain (newlib, libgcc).

```sh
carla build -t llvm --larch:armv7em+fp --output-format static-archive
arm-none-eabi-gcc -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard startup.c \
    target/llvm-armv7em+fp/static-archive/archive.a -T your_chip.ld -nostartfiles -o firmware.elf
```

A **chip** is a core and its board (memories, boot, UART), and makes a whole firmware:

| larch | core | what Samar makes |
| --- | --- | --- |
| `stm32f103` | `armv7m` (64 KiB flash, 20 KiB RAM) | `firmware.elf`, `.bin`, `.hex` |
| `stm32f205` | `armv7m` (128 KiB, 64 KiB) | `firmware.elf`, `.bin`, `.hex` |
| `stm32f405` | `armv7em+fp` (1 MiB, 128 KiB) | `firmware.elf`, `.bin`, `.hex` |
| `esp32c3` | `riscv32imc` | `flash.bin` (bootloader, partitions and app, for 0x0), with ESP-IDF |

```sh
carla build -t llvm --larch:stm32f405
carla upload        # with any of the tools of `flash::` in the Sake that is installed

. ~/esp/esp-idf/export.sh && carla build -t llvm --larch:esp32c3
carla upload        # or flash.bin by hand, in 0x0
```

For any other chip, build the `static-archive` of its core, link it with the startup and the linker script of the chip, and give the result to the same command:

```sh
carla upload -m stm32g431cb --file firmware.elf
```

The board support is C in `llvm/boards`, turned into IR by `llvm/boards/gen.sh` (`llvm/boards.hpp`, `board_ir`) and put in the program:

- **STM32**: the vector table, the reset (copies `.data`, zeroes `.bss`, turns the FPU on) and USART1 (PA9, 115200 baud at the reset clock), where `write()` goes. `alloc()` takes from the RAM after `.bss`, leaving 1 KiB for the stack; `dump()` frees nothing. The exit code of `main` is kept in `__carla_exit_code` and the core sleeps. The linker script is made from the chip's memories (`board.ld`).
- **ESP32-C3**: an ESP-IDF project (`carla-idf`) whose main component is the program (`libcarla.a`, with `app_main`): `write()` goes to the console of the ROM, `alloc()`/`dump()` are the IDF's `malloc`/`free`.

The firmware of a Cortex-M chip needs a runtime for floats and 64-bit division (`__aeabi_dadd`, `__aeabi_uldivmod`...): the libgcc of `arm-none-eabi-gcc`, clang's compiler-rt, or the library named by `MORGANA_RTLIB`.

The original ESP32 (Xtensa) has no LLVM in this toolchain: it is the native `xtensa_lx6` extensor, with ESP-IDF (`artifacts: [ "xtensa_lx6" ]`), and the ESP32-S3 is `xtensa_lx7` with the board `esp32s3`. The code is the same in the two (`src/idf.hpp` writes the project of the IDF). There, Carla's `write()` and `alloc()` go to the IDF too.

- [See documentation here](https://morgana-lang.vercel.app/docs)
