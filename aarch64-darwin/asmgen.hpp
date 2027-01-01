#pragma once

#include <string>

#include "aarch64-linux/asmgen.hpp"

/*
 * AArch64 backend for macOS on Apple Silicon (Darwin/XNU): Mach-O objects, for the assembler of
 * clang (`clang -arch arm64` on a Mac, `clang --target=arm64-apple-macos11` elsewhere).
 *
 * The code is the one of aarch64-linux: Apple's convention is AAPCS64 for the calls between Carla's
 * functions, x18 belongs to the platform (the base class never touches it) and x29 is a frame
 * pointer. What changes:
 *
 *   - a function's symbol has `_` before its name (`_start` is `__start`, the entry of the linker);
 *   - the relocations are written `sym@PAGE`/`sym@PAGEOFF` (and `@GOTPAGE`/`@GOTPAGEOFF`), and
 *     Mach-O has no `.type`/`.size`; the strings go to __TEXT,__const after their function;
 *   - the system calls are XNU's (BSD numbers: write 4, exit 1, mmap 197...): the number in x16 and
 *     `svc #0x80`. On an error XNU sets the carry and gives the errno in x0; here it becomes -errno,
 *     as on Linux, so the code that checks a result is the same;
 *   - `_start` is the entry of LC_MAIN (dyld calls it once libSystem is ready) and ends with exit.
 *
 * Not done: Apple passes the variadic arguments of a C function on the stack, and the arguments
 * on the stack with their own size (not 8 bytes each). The signature of an extern doesn't say if
 * it is variadic, so an extern like printf gets its variadic arguments in registers, where it
 * won't look. Carla's own functions (the stdlib included) aren't affected.
 */
class aarch64_darwin : public aarch64_linux {
    std::string cdata;      // strings of the current function

protected:
    bool elf() const override { return false; }

    bool linux_kernel() const override { return false; }
    Lse lse() const override { return Lse::always; }            // since the M1

    std::string sym(const std::string& name) const override { return "_" + name; }

    void open_symbol(const std::string& name) override {
        const std::string id = sym(name);
        emit(".text\n"
             ".p2align 2\n"
             ".globl %s\n"
             "%s:\n",
             id.c_str(), id.c_str());
    }

    void close_symbol(const std::string&) override {
        if(! cdata.empty() ) emit(".section __TEXT,__const\n%s", c(cdata));
        cdata.clear();
        emit("\n");
    }

    void string_data(int id, const std::string& bytes) override {
        cdata += ".p2align 3\n.LS" + std::to_string(id) + ":\n" + byte_line(bytes);
    }

    void label_address(int r, const std::string& label) override {
        I("adrp", xr(r), label + "@PAGE");
        I("add", xr(r), xr(r), label + "@PAGEOFF");
    }

    // Through the GOT, as on Linux: a function of this object or of a dylib.
    void function_address(const std::string& fn, int r) override {
        I("adrp", xr(r), sym(fn) + "@GOTPAGE");
        I("ldr", xr(r), "[" + xr(r) + ", " + sym(fn) + "@GOTPAGEOFF]");
    }

    void system_call(long long number) override {
        load_imm(16, number);
        I("svc", "#0x80");
        I("cneg", "x0", "x0", "cs");    // carry: x0 is the errno
    }

    void close_entry() override {
        system_call(1);                 // exit(w0)
    }

public:
    using aarch64_linux::aarch64_linux;

    // Mach-O needs no declaration of an undefined symbol
    void extern_op(extern_op_t op) override { externs.insert(op.name); }
};
