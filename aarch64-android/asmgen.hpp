#pragma once

#include "aarch64-linux/asmgen.hpp"

/*
 * AArch64 / GNU as backend for Android: ELF objects, AAPCS64 and the Linux kernel, so the code
 * is the one of aarch64-linux. What changes is around it, in the behaviour:
 *
 *   - the libc is Bionic, and the dynamic linker /system/bin/linker64;
 *   - executables have to be position independent (PIE). The code of aarch64-linux already is:
 *     the data is reached with adrp, the functions through the GOT;
 *   - x18 belongs to the shadow call stack: the base class never touches it.
 *
 * `_start` is called by the dynamic linker after the libc is ready, so its functions can be
 * called; it ends with the `exit` syscall, like on Linux (the buffers of stdio aren't flushed).
 */
class aarch64_android : public aarch64_linux {
public:
    using aarch64_linux::aarch64_linux;
};
