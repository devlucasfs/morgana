#pragma once

#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

#include "aarch64-linux/asmgen.hpp"

/*
 * AArch64 / GNU as backend for Windows on ARM: PE/COFF objects and the ARM64 convention of
 * Windows.
 *
 * Everything that doesn't depend on the system is the aarch64-linux backend: the convention of
 * Windows is AAPCS64 for every function that isn't variadic. What changes:
 *
 *   - a C variadic function takes every argument in x0..x7, floats too. The signature of an
 *     extern doesn't say if it is variadic, so in a call to one (or to a pointer), when no
 *     integer comes after the first float and everything fits in registers, the bits of each
 *     float are also copied to the x register of its position: printf("%f", x) works;
 *   - the stack is committed one page at a time: big frames touch every page (grow_stack);
 *   - no GOT: the address of a function is the one of the function or of its import thunk;
 *   - `_start` ends in ExitProcess (kernel32). There's no stable syscall number on Windows, so
 *     `syscall` is an error: the system is reached with `extern`.
 *
 * x18 is the TEB here: the base class never touches it.
 */
class aarch64_windows : public aarch64_linux {
    std::string rdata;      // strings of the current function

protected:
    bool elf() const override { return false; }

    bool linux_kernel() const override { return false; }

    // In the page that Windows shares with every program, the table that IsProcessorFeaturePresent reads:
    // the byte 34 is PF_ARM_V81_ATOMIC_INSTRUCTIONS_AVAILABLE. A DLL can look too.
    void ask_lse() override {}
    void has_lse(int r) override {
        load_imm(r, 0x7FFE0000 + 0x274 + 34);
        I("ldrb", wr(r), "[" + xr(r) + "]");
    }

    void open_symbol(const std::string& name) override {
        const char* id = c(name);
        emit(".text\n"
             ".p2align 2\n"
             ".globl %s\n"
             ".def %s; .scl 2; .type 32; .endef\n"
             "%s:\n",
             repeat3(id));
    }

    // `.pushsection` only exists for ELF: the strings wait for the end of the function
    void close_symbol(const std::string&) override {
        if(! rdata.empty() ) emit(".section .rdata,\"dr\"\n%s", c(rdata));
        rdata.clear();
        emit("\n");
    }

    void string_data(int id, const std::string& bytes) override {
        rdata += ".p2align 3\n.LS" + std::to_string(id) + ":\n" + byte_line(bytes);
    }

    void function_address(const std::string& fn, int r) override { label_address(r, fn); }

    // The page below the stack is a guard: it has to be touched before the next one can be.
    // The arguments are still in their registers here; x17 is free.
    void grow_stack(std::size_t n) override {
        constexpr std::size_t page = 4096;
        if( n >= page ) {
            const std::string loop = ".LSP" + std::to_string(func);
            load_imm(FIX, static_cast<long long>(n / page));
            put_label(loop);
            I("sub", "sp", "sp", "#1", lsl(12));
            I("str", "xzr", "[sp]");
            I("subs", xr(FIX), xr(FIX), "#1");
            I("b.ne", loop);
            n %= page;
        }
        if( n ) I("sub", "sp", "sp", imm(static_cast<long long>(n)));
    }

    void close_entry() override {
        I("bl", "ExitProcess");     // w0: the exit code
    }

    void before_unknown_call(const std::vector<Place>& place, const std::vector<Ty>& types) override {
        if( place.size() > 8 ) return;

        bool floats = false;
        for( const Ty& t : types ) {
            if( is_float(t) )  floats = true;
            else if( floats )  return;      // the positions of the integers would change
        }

        for( std::size_t k = 0; k < place.size(); k++ ) {
            const std::size_t size = size_of(types[k]);
            if( place[k].fpr < 0 || size < 4 ) continue;
            const int x = static_cast<int>(k);
            I("fmov", size == 8 ? xr(x) : wr(x), fr(place[k].fpr, size));
        }
    }

public:
    using aarch64_linux::aarch64_linux;

    void syscall_op(syscall_op_t) override {
        throw std::runtime_error("codegen: there is no `syscall` on Windows ('" + current
                                 + "'): declare the function of the system with `extern`");
    }
};
