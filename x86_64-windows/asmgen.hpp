#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <stdexcept>
#include <string>

#include "x86_64-linux/asmgen.hpp"

/*
 * x86_64 / GNU as (AT&T) backend for Windows: PE/COFF objects and the Microsoft x64 convention.
 *
 * Everything that doesn't depend on the system (instruction selection, optimizer, register
 * allocation) is the x86_64-linux backend. What changes:
 *
 *   - arguments: rcx, rdx, r8, r9, then the stack, above 32 bytes ("home") that the caller
 *     always reserves for the callee. Each function reserves the biggest area its calls need
 *     once, at the bottom of its frame, so rsp doesn't move in the middle of the body;
 *   - rsi, rdi and xmm6..xmm15 belong to the caller: a function that changes them gives them back
 *     as they were. The upper half of ymm6..ymm15 belongs to nobody;
 *   - a float argument takes the place of an integer one: the third argument is in r8 or in xmm2;
 *   - the stack is committed one page at a time: big frames touch every page (grow_stack);
 *   - no PLT / GOT: the linker makes the jump to the dll;
 *   - `_start` ends in ExitProcess (kernel32). There's no stable syscall number on Windows, so
 *     `syscall` is an error: the system is reached with `extern`.
 *
 * Tuples are the same as in x86_64-linux: always by pointer, returned through a hidden pointer
 * in rcx. C agrees with that, except for structs of exactly 1, 2, 4 or 8 bytes (C uses a register).
 */
class x86_64_windows : public x86_64_linux {
    std::string rdata;      // strings of the current function
    std::string far_code;   // and what almost never runs (see `arrange`)

protected:
    bool elf() const override { return false; }

    const Abi& abi() const override {
        static const Abi win64 = {
            { RCX, RDX, R8, R9 },
            {
                { R8, R9, R11 },
                { RBX, RSI, RDI, R12, R13, R14, R15 },
                { RCX, RDX, R8, R9 },
                { XMM + 4, XMM + 5 },
                { XMM + 6, XMM + 7, XMM + 8, XMM + 9, XMM + 10, XMM + 11, XMM + 12, XMM + 13, XMM + 14, XMM + 15 },
            },
            32, R10, 2, 4, true, 16, 6,
        };
        return win64;
    }

    std::string extern_callee(const std::string& fn) override { return fn; }

    void extern_address(const std::string& fn, R r) override { I("leaq", fn + "(%rip)", rn(r, 8)); }

    void open_symbol(const std::string& name) override {
        const char* id = c(name);
        emit(".text\n"
             ".p2align 4\n"
             ".globl %s\n"
             ".def %s; .scl 2; .type 32; .endef\n"
             "%s:\n",
             repeat3(id));
    }

    // `.pushsection` only exists for ELF: the strings wait for the end of the function
    void close_symbol(const std::string&) override {
        emit("%s", c(far_code));
        far_code.clear();
        if(! rdata.empty() ) emit(".section .rdata,\"dr\"\n%s", c(rdata));
        rdata.clear();
        emit("\n");
    }

    // `.text 1` isn't in every assembler for PE/COFF: what is there goes after the function
    std::string arrange(std::string body) override {
        const std::string away = ".text 1\n", back = ".text 0\n";
        std::string text;
        for( std::size_t from = 0; ; ) {
            const std::size_t at = body.find(away, from);
            text.append(body, from, at == std::string::npos ? at : at - from);
            if( at == std::string::npos ) return text;
            const std::size_t end = body.find(back, at);
            far_code.append(body, at + away.size(), end - at - away.size());
            from = end + back.size();
        }
    }

    void string_data(int id, const std::string& bytes) override {
        rdata += ".LS" + std::to_string(id) + ":\n" + byte_line(bytes);
    }

    // The page below the stack is a guard: it has to be touched before the next one can be.
    // The arguments are still in their registers here; rax, r10 and r11 are free.
    void grow_stack(std::size_t n) override {
        constexpr std::size_t page = 4096;
        if( n >= page ) {
            const std::string loop = ".LSP" + std::to_string(func);
            I("movl", imm(static_cast<long long>(n / page)), "%eax");
            into = false;
            emit("%s:\n", c(loop));
            into = true;
            I("subq", imm(page), "%rsp");
            I("orq", "$0", "(%rsp)");
            I("decl", "%eax");
            I("jnz", loop);
            n %= page;
        }
        if( n ) I("subq", imm(static_cast<long long>(n)), "%rsp");
    }

    void open_entry() override { open_body(); }

    void close_entry() override {
        const std::string body = arrange(close_body());
        into = true;
        emit("xorl %%ebp, %%ebp\n"
             "andq $-16, %%rsp\n"
             "movq %%rsp, %%rbp\n");
        grow_stack(normalized_stacksz() + std::max(out_area, abi().home));    // ExitProcess is a call too
        std::fwrite(body.data(), 1, body.size(), output);
        into = false;
        emit(".LFE%d:\n", func);
        into = true;
        emit("movl %%eax, %%ecx\n"
             "call ExitProcess\n");
    }

public:
    using x86_64_linux::x86_64_linux;

    void thread_op(thread_op_t op) override { codegen_interface_methods::thread_op(op); }

    void syscall_op(syscall_op_t) override {
        throw std::runtime_error("codegen: there is no `syscall` on Windows ('" + current
                                 + "'): declare the function of the system with `extern`");
    }
};
