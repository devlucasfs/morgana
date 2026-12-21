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
        <td>❌</td>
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

### The `llvm` extensor

`llvm` emits LLVM IR, which `opt` and `llc` compile for the machine chosen with Carla's `--larch:<arch>-<os>` trick (this machine when there is none): `x86_64-linux`, `aarch64-linux`, `riscv64-linux`, `x86_64-windows` or `aarch64-windows`.

```sh
carla build -t llvm                          # for this machine
carla build -t llvm --larch:aarch64-linux    # cross compiling
carla build -t llvm --larch:x86_64-linux --nolibc
```

On Linux, glibc is optional: Carla's programs make their own syscalls and start at `__carla_start`. When there is a glibc for the larch (this machine's, or a cross one such as `/usr/aarch64-linux-gnu`), the program is linked with it and Samar says so; `--nolibc` leaves it out. Without it, the binary is static. Builds for another machine are linked with `ld.lld`.

#### Microcontrollers

`--larch` also takes a chip. There, `int`, `uint` and pointers have 32 bits, as on the chip (Morgana's `index_sz`, which every extensor sets to its own word: 8 on x86_64/aarch64, 4 on Xtensa, 2 on AVR).

| larch | core | what Samar makes |
| --- | --- | --- |
| `stm32f103` | Cortex-M3 (64 KiB flash, 20 KiB RAM) | `firmware.elf`, `.bin`, `.hex` |
| `stm32f205` | Cortex-M3 (128 KiB, 64 KiB) | `firmware.elf`, `.bin`, `.hex` |
| `stm32f405` | Cortex-M4F, hard float (1 MiB, 128 KiB) | `firmware.elf`, `.bin`, `.hex` |
| `esp32c3` | RISC-V rv32imc | `flash.bin` (bootloader, partitions and app, for 0x0), with ESP-IDF |

```sh
carla build -t llvm --larch:stm32f405
st-flash write target/llvm-stm32f405/native-bin/firmware.bin 0x08000000

. ~/esp/esp-idf/export.sh && carla build -t llvm --larch:esp32c3
esptool.py --chip esp32c3 write_flash 0x0 target/llvm-esp32c3/native-bin/flash.bin
```

The board support is C in `llvm/boards`, turned into IR by `llvm/boards/gen.sh` (`llvm/boards.hpp`, `board_ir`) and put in the program:

- **STM32**: the vector table, the reset (copies `.data`, zeroes `.bss`, turns the FPU on) and USART1 (PA9, 115200 baud at the reset clock), where `write()` goes. `alloc()` takes from the RAM after `.bss`, leaving 1 KiB for the stack; `dump()` frees nothing. The exit code of `main` is kept in `__carla_exit_code` and the core sleeps. The linker script is made from the chip's memories (`board.ld`).
- **ESP32-C3**: an ESP-IDF project (`carla-idf`) whose main component is the program (`libcarla.a`, with `app_main`): `write()` goes to the console of the ROM, `alloc()`/`dump()` are the IDF's `malloc`/`free`.

The Cortex-M cores need a runtime for floats and 64-bit division (`__aeabi_dadd`, `__aeabi_uldivmod`...): the libgcc of `arm-none-eabi-gcc`, clang's compiler-rt, or the library named by `MORGANA_RTLIB`.

The original ESP32 (Xtensa) has no LLVM in this toolchain: it is the native `xtensa_lx7` extensor, with ESP-IDF (`artifacts: [ "xtensa_lx7" ]`); there, Carla's `write()` and `alloc()` go to the IDF too.

- [See documentation here](https://morgana-lang.vercel.app/docs)
