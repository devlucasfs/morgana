#pragma once


#define EXTENSORS(E) \
E("x86_64-linux", x86_64_linux, x86_64_linux_behaviour, "_start")       \
E("x86_64-windows", x86_64_windows, x86_64_windows_behaviour, "_start") \
E("aarch64-linux", aarch64_linux, aarch64_linux_behaviour, "_start")    \
E("aarch64-windows", aarch64_windows, aarch64_windows_behaviour, "_start") \
E("aarch64-android", aarch64_android, aarch64_android_behaviour, "_start") \
E("aarch64-darwin", aarch64_darwin, aarch64_darwin_behaviour, "_start") \
E("avr_atmega328p", avr_atmega328p, avr_atmega328p_behaviour, "_start") \
E("xtensa_lx7", xtensa_lx7, xtensa_lx7_behaviour, "app_main")           \
E("xtensa_lx6", xtensa_lx7, xtensa_lx6_behaviour, "app_main")           \
E("wasm64-web", wasm64_web, wasm64_web_behaviour, "_start")              \
E("llvm", llvm_ir, llvm_ir_behaviour, "__carla_start") 
#include "src/codegen/half/half.hpp"
#include <cmath>
#include <cstring>
// exports.hpp has a pasted copy of this file: `pragma once` alone can't see that it's the same one
#ifndef MORGANA_X86_64_LINUX_ASMGEN
#define MORGANA_X86_64_LINUX_ASMGEN

#ifdef _WIN32
#include <filesystem>
#include <process.h>   // _getpid
#endif
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "src/codegen/interface.hpp"
#include "src/codegen/passes.hpp"
#include "src/codegen/regalloc.hpp"
#include "x86_64-linux/wide.hpp"

/*
 * x86_64 / GNU as (AT&T) backend.
 *
 * The parser only hands over NAMES and TYPES. Everything physical lives here:
 *
 *   - sizes / alignment of every type (int, uint and ptr are 8 bytes; tuples use natural
 *     alignment, fields in order, size rounded up to the biggest alignment);
 *   - a register for every scalar that fits (see regalloc.hpp), always holding the value
 *     extended to 64 bits. rax, rcx, rdx and r10 are never given away: they are the scratch
 *     registers of the code below;
 *   - one rbp-relative stack slot for everything else. A function that doesn't need any has no
 *     frame, so its body is written to memory first (see finish_frame);
 *   - f32 and f64 live in xmm registers (xmm0..xmm2 are the scratch ones) or in the stack. A f16
 *     is kept as its 16 bits, like an integer, and is only widened to f32 to be used: that takes
 *     the F16C instructions, or with routines in an older processor. A float literal is the bits of the number;
 *   - System V calling convention: rdi, rsi, rdx, rcx, r8, r9, then the stack. Return in rax.
 *     Floats use xmm0..xmm7 and return in xmm0.
 *     A function that returns a tuple gets a hidden pointer in rdi (sret). A tuple ARGUMENT
 *     is passed by pointer (the callee copies it, so it still behaves like a value);
 *   - an integer of more than 64 bits is handled like a tuple of words (see wide.hpp).
 *
 * How a name is read:
 *   - a normal slot (alloc / call result / load / ...) is read as its CONTENTS, extended to
 *     64 bits by the signedness of its type;
 *   - the result of `ptr_to` is read as the ADDRESS of the slot it points to;
 *   - deref / storep / call_indirect follow the parser's `via_lea` flag: true means "the
 *     pointer is the address of the slot", false means "the pointer is stored in the slot".
 *
 * What depends on the system is in `Abi` and in the virtual methods next to it: x86_64-windows
 * is this class with those replaced.
 */

/*
 * What the processor of the program is known to have. The one that builds says it (`cpu=` in the extra
 * argument): `cpu=native` is the processor of this machine, and the program may not run in an older one.
 * Without it only what every x86_64 has is used, and the loops with AVX2 ask for it when they run.
 */
struct x86_cpu {
    bool avx2 = false, bmi2 = false, f16c = false;

    static x86_cpu of(const std::string& extra) {
        x86_cpu cpu;
#if defined(__x86_64__) || defined(_M_X64)
        if( extra == "cpu=native" ) {
            __builtin_cpu_init();                               // it also asks if the system saves the ymm registers
            cpu.avx2 = __builtin_cpu_supports("avx2");
            cpu.bmi2 = __builtin_cpu_supports("bmi2");
            cpu.f16c = cpu.avx2 && __builtin_cpu_supports("f16c");
        }
#endif
        return cpu;
    }
};

class x86_64_linux : public codegen_interface_methods {
public:
    const std::string entrypoint = "_start";
protected:
    std::size_t stack_sz = 0;
    long vscratch = 0;
    std::string current;
    int func = 0;

    // The body of a function is kept in memory until its end: only then it's known if it needs a frame.
    FILE*       out_file = nullptr;
    char*       body_text = nullptr;
    std::size_t body_size = 0;

    // ───────────── per-name bookkeeping ─────────────

    struct Entry {
        Ty          type;         // type of the value as seen by the expressions
        long        off  = 0;     // the slot starts at -off(%rbp)
        bool        addr = false; // `ptr_to` result: reads as the address of the slot
        std::size_t slot_bytes = 0;
        int         reg  = -1;    // lives in this register instead of the stack (XMM + k: %xmm<k>)
    };

    std::unordered_map<std::string, Entry>       vars;      // reset at every function
    std::unordered_map<std::string, std::string> fn_alias;  // `move g, f` where f is a function
    std::unordered_set<std::string>              externs;
    std::unordered_map<std::string, int>         strings;   // literal bytes -> .LS<n>
    int nstrings = 0;

    // current function
    Ty                 fn_ret;
    bool               fn_sret = false;
    long               sret_off = 0;
    std::vector<Entry> param_slots;

    enum R { RAX, RCX, RDX, RSI, RDI, R8, R9, R10, R11, RBX, R12, R13, R14, R15, RBP };

    static constexpr int XMM = 16;

    static int gpr_of(const Entry& e) { return e.reg < XMM ? e.reg : -1; }
    static int xmm_of(const Entry& e) { return e.reg >= XMM ? e.reg - XMM : -1; }

    struct Abi {
        std::vector<R>      args;           // registers of the first arguments
        regalloc::Pools pools;
        std::size_t         home;           // bytes the caller reserves for the callee below the stack arguments
        R                   early;          // scratch of early_return: not one of the first three arguments
        int                 vsum_temps;     // how many of xmm4.. can be lost
        std::size_t         fargs;          // floats are passed in xmm0..
        bool                positional;     // argument k is in register k of its kind, counting both kinds
        std::size_t         vmap_registers = 0;     // how many xmm a vectorized loop can lose: with 0 there are none
        int                 saved_xmm = 16;         // the first xmm that a function has to give back as it was
    };

    virtual const Abi& abi() const {
        static const Abi sysv = {
            { RDI, RSI, RDX, RCX, R8, R9 },
            {
                { RSI, RDI, R8, R9, R11 },
                { RBX, R12, R13, R14, R15 },
                { RDI, RSI, RDX, RCX, R8, R9 },
                { XMM + 8, XMM + 9, XMM + 10, XMM + 11, XMM + 12, XMM + 13, XMM + 14, XMM + 15 },
            },
            0, RCX, 4, 8, false, 16,
        };
        return sysv;
    }

    std::size_t out_area = 0;         // with `home`: bottom of the frame, where calls leave their arguments

    const Ins*          prog = nullptr;
    std::size_t         pc = 0, fn_first = 0;
    regalloc::Plan  plan;         // of the current function
    std::vector<Entry>  by_slot;      // storage of every slot of the plan
    std::vector<long>   saved_at;     // where the callee-saved registers were saved

    // Where an argument goes: one of the three. `stack` counts from the first one that is there.
    struct Place { int gpr = -1, xmm = -1; long stack = -1; };

    std::vector<Place> places(const std::vector<Ty>& types, bool sret, std::size_t& nstack) const {
        const Abi& a = abi();
        std::vector<Place> out;
        std::size_t ints = sret ? 1 : 0, floats = 0;
        nstack = 0;
        for( std::size_t k = 0; k < types.size(); k++ ) {
            const bool f = is_float(types[k]);
            std::size_t& at = f && ! a.positional ? floats : ints;
            Place p;
            if( at >= (f ? a.fargs : a.args.size()) ) p.stack = static_cast<long>(nstack++);
            else if( f )                              p.xmm = static_cast<int>(at++);
            else                                      p.gpr = a.args[at++];
            out.push_back(p);
        }
        return out;
    }

    static std::size_t align_up(std::size_t v, std::size_t a) {
        return (v + a - 1) & ~(a - 1);
    }

    static std::size_t size_of(const Ty& t);
    static std::size_t align_of(const Ty& t);

    static std::size_t tuple_layout(const morgana_tuple& t, std::size_t* align = nullptr,
                                    std::vector<std::size_t>* offsets = nullptr) {
        std::size_t off = 0, max_al = 1;

        for( const auto& el : t.elements ) {
            Ty e = make_ty(el.first, el.second);
            std::size_t a = align_of(e);

            off = align_up(off, a);
            if( offsets ) offsets->push_back(off);
            off += size_of(e);
            max_al = std::max(max_al, a);
        }

        if( align ) *align = max_al;
        return align_up(off, max_al);
    }

    static bool is_signed_kind(morgana_type k) {
        #define X(m, str, sgn, size) if( k == morgana_type::m ) return int(sgn) == 1;
        TYPE_SET(X)
        #undef X
        return false;
    }

    static std::string rn(R r, std::size_t size) {
        static const char* t[][4] = {
            { "%al",   "%ax",   "%eax",  "%rax" },
            { "%cl",   "%cx",   "%ecx",  "%rcx" },
            { "%dl",   "%dx",   "%edx",  "%rdx" },
            { "%sil",  "%si",   "%esi",  "%rsi" },
            { "%dil",  "%di",   "%edi",  "%rdi" },
            { "%r8b",  "%r8w",  "%r8d",  "%r8"  },
            { "%r9b",  "%r9w",  "%r9d",  "%r9"  },
            { "%r10b", "%r10w", "%r10d", "%r10" },
            { "%r11b", "%r11w", "%r11d", "%r11" },
            { "%bl",   "%bx",   "%ebx",  "%rbx" },
            { "%r12b", "%r12w", "%r12d", "%r12" },
            { "%r13b", "%r13w", "%r13d", "%r13" },
            { "%r14b", "%r14w", "%r14d", "%r14" },
            { "%r15b", "%r15w", "%r15d", "%r15" },
            { "%bpl",  "%bp",   "%ebp",  "%rbp" },
        };
        return t[r][size == 1 ? 0 : size == 2 ? 1 : size == 4 ? 2 : 3];
    }

    static std::string sfx(std::size_t size) {
        return size == 1 ? "b" : size == 2 ? "w" : size == 4 ? "l" : "q";
    }

    static std::string imm(long long v) { return "$" + std::to_string(v); }

    // Where the slots are: from rbp, or from rsp when rbp is a register like the others (see `frameless`). How far they
    // are from it is only known when the function ends: until then, the name isn't one of a register.
    bool rbp_is_free = false;
    const char* frame() const { return rbp_is_free ? "%FRAME" : "%rbp"; }
    std::string mem(long off, long delta = 0) const {
        return std::to_string(-off + delta) + "(" + frame() + ")";
    }

    static std::string rname(const std::string& n) {
        return (! n.empty() && n[0] == '%') ? n : "%" + n;
    }

    static std::uint64_t width_mask(std::size_t bits) {
        return bits >= 64 ? ~0ULL : ((1ULL << bits) - 1);
    }

    static long long parse_lit(const std::string& s) {
        try { return std::stoll(s); }
        catch( ... ) { return static_cast<long long>(std::stoull(s)); }
    }

    // one instruction: `mnemonic a, b`
    void I(const std::string& mn, const std::string& a = "", const std::string& b = "") {
        std::string s = mn;
        if(! a.empty() ) s += " " + a;
        if(! b.empty() ) s += ", " + b;
        emit("%s\n", s.c_str());
    }

    std::string label_of(const std::string& name) const {
        return ".L" + std::to_string(func) + "_" + name;
    }

    std::size_t normalized_stacksz() {
        return (stack_sz + 15) & ~static_cast<std::size_t>(15);
    }

    long alloca_bytes(std::size_t size, std::size_t align) {
        if( align == 0 ) align = 1;
        stack_sz = align_up(stack_sz + size, align);
        return static_cast<long>(stack_sz);
    }

    Entry make_slot(const Ty& t) {
        Entry e;
        e.type       = t;
        e.slot_bytes = size_of(t);
        e.off        = alloca_bytes(e.slot_bytes, align_of(t));
        return e;
    }

    Entry make_slot(const Ty& t, int id) {
        if( id < 0 ) return make_slot(t);
        const auto& slot = plan.slots[id];
        if( slot.same_as >= 0 ) return by_slot[id] = by_slot[slot.same_as];

        Entry e;
        if( slot.reg >= 0 ) {
            e.type       = t;
            e.slot_bytes = size_of(t);
            e.reg        = slot.reg;
        } else e = make_slot(t);
        return by_slot[id] = e;
    }

    // the slot of the value that the current instruction produces
    Entry make_result(const Ty& t) { return make_slot(t, plan.of_ins[pc - fn_first]); }

    bool fused(std::size_t at) const { return at >= fn_first && plan.fused[at - fn_first]; }

    // The folded address of the current memory access, if there is one. Uses rdx and rcx for what
    // isn't in a register.
    bool folded(std::string& m) { return folded(m, pc - fn_first); }
    bool folded(std::string& m, std::size_t at) {
        auto it = plan.address.find(at);
        if( it == plan.address.end() ) return false;

        const auto& a = it->second;
        auto in = [&](int slot, R tmp) {
            const Entry& e = by_slot[slot];
            if( gpr_of(e) >= 0 ) return rn(static_cast<R>(e.reg), 8);
            load_slot(tmp, e);
            return rn(tmp, 8);
        };
        m = (a.disp ? std::to_string(a.disp) : "") + "(" + in(a.base, RDX);
        if( a.index >= 0 ) m += "," + in(a.index, RCX) + "," + std::to_string(a.scale);
        m += ")";
        return true;
    }

    template<class T> const T* next_is() const {
        return pc + 1 < prog->set.size() ? std::get_if<T>(&prog->set[pc + 1]) : nullptr;
    }

    const Entry& var(const std::string& n) const {
        auto it = vars.find(n);
        if( it == vars.end() )
            throw std::runtime_error("codegen: unknown name '" + n + "' in " + current);
        return it->second;
    }

    std::string resolve(std::string name) const {
        for( auto it = fn_alias.find(name); it != fn_alias.end(); it = fn_alias.find(name) )
            name = it->second;
        return name;
    }

    void movq(R from, R to) { if( from != to ) I("movq", rn(from, 8), rn(to, 8)); }

    // memory -> register, extended to 64 bits
    void load_mem(R r, const std::string& m, std::size_t size, bool sg) {
        switch( size ) {
            case 1:  I(sg ? "movsbq" : "movzbl", m, rn(r, sg ? 8 : 4)); break;
            case 2:  I(sg ? "movswq" : "movzwl", m, rn(r, sg ? 8 : 4)); break;
            case 4:  I(sg ? "movslq" : "movl",   m, rn(r, sg ? 8 : 4)); break;
            default: I("movq", m, rn(r, 8)); break;
        }
    }

    void load_slot(R r, const Entry& e) {
        if( xmm_of(e) >= 0 ) from_xmm(xmm_of(e), r, e.slot_bytes);
        else if( e.reg >= 0 ) movq(static_cast<R>(e.reg), r);
        else             load_mem(r, mem(e.off), size_of(e.type), is_signed_kind(e.type.kind));
    }

    // ───────────── floats ─────────────

    static std::string xn(int x) { return "%xmm" + std::to_string(x); }

    // the bits, to and from a general register
    void from_xmm(int x, R r, std::size_t size) { I(size == 8 ? "movq" : "movd", xn(x), rn(r, size == 8 ? 8 : 4)); }
    void to_xmm(R r, int x, std::size_t size)   { I(size == 8 ? "movq" : "movd", rn(r, size == 8 ? 8 : 4), xn(x)); }

    static const char* fs(std::size_t size) { return size == 8 ? "sd" : "ss"; }

    std::string data_label(const std::string& bytes) {
        auto it = strings.find(bytes);
        if( it == strings.end() ) {
            it = strings.emplace(bytes, nstrings++).first;
            bool old = into;
            into = false;
            string_data(it->second, bytes);
            into = old;
        }
        return ".LS" + std::to_string(it->second);
    }

    // a constant in memory
    std::string fbits(std::uint64_t bits, std::size_t size) {
        std::string bytes;
        for( std::size_t k = 0; k < size; k++ ) bytes.push_back(static_cast<char>(bits >> (8 * k)));
        return data_label(bytes) + "(%rip)";
    }

    // the value as it is in memory -> xmm<x>. A f16 goes through rax
    void fload(int x, const Operand& o, const Ty& t) {
        const std::size_t size = size_of(t);
        const std::string mov = std::string("mov") + fs(size);
        if( o.literal ) {
            const std::uint64_t bits = static_cast<std::uint64_t>(parse_lit(o.text)) & width_mask(size * 8);
            if( bits == 0 )      I("xorps", xn(x), xn(x));
            else if( size == 2 ) { load_imm(RAX, static_cast<long long>(bits)); to_xmm(RAX, x, 4); }
            else                 I(mov, fbits(bits, size), xn(x));
            return;
        }
        const Entry& e = var(o.text);
        if( size == 2 )              { load_slot(RAX, e); to_xmm(RAX, x, 4); }
        else if( xmm_of(e) == x )    return;
        else if( xmm_of(e) >= 0 )    I("movaps", xn(xmm_of(e)), xn(x));
        else if( gpr_of(e) >= 0 )    to_xmm(static_cast<R>(e.reg), x, size);
        else                         I(mov, mem(e.off), xn(x));
    }

    // the other way around
    void fput(int x, const Entry& d) {
        if( d.slot_bytes == 2 )      { from_xmm(x, RAX, 4); put(RAX, d); }
        else if( xmm_of(d) == x )    return;
        else if( xmm_of(d) >= 0 )    I("movaps", xn(x), xn(xmm_of(d)));
        else if( gpr_of(d) >= 0 )    from_xmm(x, static_cast<R>(d.reg), d.slot_bytes);
        else                         I(std::string("mov") + fs(d.slot_bytes), xn(x), mem(d.off));
    }

    // A value ready to be used, in the register it is already in or in xmm<x>. A f16 becomes a f32.
    int fvalue(const Operand& o, const Ty& t, int x) {
        if(! o.literal && xmm_of(var(o.text)) >= 0 ) return xmm_of(var(o.text));
        fload(x, o, t);
        if( size_of(t) == 2 ) {
            if( cpu.f16c ) I("vcvtph2ps", xn(x), xn(x));
            else           half_call(".LVh2f", x, x);
        }
        return x;
    }

    // F16C isn't in every x86_64: a program that has to run in any of them does it by bits (see half.c)
    void half_call(const char* routine, int from, int to) {
        from_xmm(from, RAX, 4);
        I("call", routine);
        to_xmm(RAX, to, 4);
        uses_half = true;
    }

    // the same, for an instruction that also reads memory
    std::string fsource(const Operand& o, const Ty& t, int x) {
        const std::size_t size = size_of(t);
        if( size > 2 && o.literal && parse_lit(o.text) != 0 )
            return fbits(static_cast<std::uint64_t>(parse_lit(o.text)) & width_mask(size * 8), size);
        if( size > 2 && ! o.literal && var(o.text).reg < 0 ) return mem(var(o.text).off);
        return xn(fvalue(o, t, x));
    }

    // a value made by `fvalue` or by an operation, in xmm<x>
    void fresult(int x, const Entry& d) {
        if( d.slot_bytes == 2 ) { if( cpu.f16c ) I("vcvtps2ph", "$0, " + xn(x), xn(0)); else half_call(".LVf2h", x, 0); x = 0; }
        fput(x, d);
    }

    // where to compute a float that ends in `d`
    static int work_xmm(const Entry& d) { return xmm_of(d) >= 0 ? xmm_of(d) : 0; }

    std::string local_label(const char* tag) const {
        return ".LX" + std::to_string(func) + "_" + std::to_string(pc) + tag;
    }
    void put_label(const std::string& l) {
        bool old = into;
        into = false;
        emit("%s:\n", c(l));
        into = old;
    }

    // What almost never runs doesn't stay in the way: it goes after the functions, and comes back.
    virtual void cold(const std::string& l) {
        into = false;
        emit(".text 1\n%s:\n", c(l));
        into = true;
    }
    virtual std::string arrange(std::string body) { return body; }      // the whole code of a function, before it's written
    virtual void warm(const std::string& back) {
        I("jmp", back);
        into = false;
        emit(".text 0\n");
        into = true;
    }

    void float_op(const binary_op_t& op) {
        const Ty& t = op.operand;
        const std::size_t size = size_of(t);
        const std::string s = fs(size);
        const std::string& o = op.op;

        if( is_comparison_op(o) ) {
            // `a` and `ae` are the conditions that a NaN doesn't satisfy: a < b is asked as b > a
            if( o == "flt" || o == "fle" ) {
                const int a = fvalue(op.a, t, 0), b = fvalue(op.b, t, 1);
                I("ucomi" + s, xn(a), xn(b));
            } else {
                const int a = fvalue(op.a, t, 0);
                I("ucomi" + s, fsource(op.b, t, 1), xn(a));
            }
            if( fused(pc) ) return;                          // the branch reads the flags

            Entry d = make_result(op.result);
            if( o == "feq" )      { I("setnp", "%al"); I("sete", "%cl");  I("andb", "%cl", "%al"); }
            else if( o == "fne" ) { I("setp", "%al");  I("setne", "%cl"); I("orb", "%cl", "%al"); }
            else                  I(std::string("set") + cc_of(o), "%al");
            if( d.reg >= 0 || d.slot_bytes > 1 ) I("movzbl", "%al", "%eax");
            put(RAX, d, true);
            vars[op.dst] = d;
            return;
        }

        if( o == "frem" ) {                                  // exact, like fmod in C: only the x87 has it
            const long m = scratch();
            const std::string ld = size == 8 ? "fldl" : "flds", st = size == 8 ? "fstpl" : "fstps", l = local_label("");
            I("mov" + s, xn(fvalue(op.b, t, 0)), mem(m));
            I("mov" + s, xn(fvalue(op.a, t, 0)), mem(m, 8));
            I(ld, mem(m));
            I(ld, mem(m, 8));
            put_label(l);
            I("fprem");
            I("fnstsw", "%ax");
            I("testb", "$4", "%ah");
            I("jnz", l);
            I("fstp", "%st(1)");
            I(st, mem(m));
            Entry d = make_result(op.result);
            const int w = work_xmm(d);
            I("mov" + s, mem(m), xn(w));
            fresult(w, d);
            vars[op.dst] = d;
            return;
        }

        if( auto k = plan.memory.find(pc - fn_first); k != plan.memory.end() ) {
            const Operand& other = ! op.b.literal && ! vars.count(op.b.text) ? op.a : op.b;
            Entry d = make_result(op.result);
            const int w = work_xmm(d), x = fvalue(other, t, w);
            if( x != w && ! cpu.avx2 ) I("movaps", xn(x), xn(w));
            std::string m;
            folded(m, k->second);
            if( cpu.avx2 ) I("v" + o.substr(1) + s, m + ", " + xn(x), xn(w));
            else           I(o.substr(1) + s, m, xn(w));
            fresult(w, d);
            vars[op.dst] = d;
            return;
        }

        const std::string mnemonic = o == "fgreater" ? "max" : o == "fsmaller" ? "min" : o.substr(1);
        Operand a = op.a, b = op.b;
        auto reg = [&](const Operand& x) { return x.literal ? -1 : xmm_of(var(x.text)); };
        Entry d = make_result(op.result);
        int w = work_xmm(d);
        if( cpu.avx2 ) {                                        // the result goes to a register of its own
            const int x = fvalue(a, t, 0);
            const std::string y = fsource(b, t, 1);
            I("v" + mnemonic + s, y + ", " + xn(x), xn(w));
            fresult(w, d);
            vars[op.dst] = d;
            return;
        }
        if( xmm_of(d) >= 0 && reg(b) == w && reg(a) != w ) {        // must not destroy `b`
            if( o == "fadd" || o == "fmul" ) std::swap(a, b);
            else                             w = 0;
        }
        const int x = fvalue(a, t, w);
        if( x != w ) I("movaps", xn(x), xn(w));
        I(mnemonic + s, fsource(b, t, 1), xn(w));
        fresult(w, d);
        vars[op.dst] = d;
    }

    // f64 in xmm<x> -> f32 in xmm<w>, rounded to odd: rounding it again, to f16, gives what a
    // single rounding would.
    void round_to_odd(int x, int w) {
        const std::string done = local_label("_odd"), up = local_label("_up");
        I("cvtsd2ss", xn(x), xn(1));
        I("cvtss2sd", xn(1), xn(2));
        I("movd", xn(1), "%eax");
        I("ucomisd", xn(x), xn(2));
        I("jp", done);
        I("je", done);
        I("testb", "$1", "%al");
        I("jnz", done);
        // even and not exact: the number is the neighbour on the side of the value. In the bits,
        // one more is always further from zero
        I("seta", "%cl");
        I("testl", "%eax", "%eax");
        I("sets", "%dl");
        I("cmpb", "%cl", "%dl");
        I("je", up);
        I("subl", "$2", "%eax");
        put_label(up);
        I("addl", "$1", "%eax");
        put_label(done);
        I("movd", "%eax", xn(w));
    }

    static bool huge_unsigned(const Ty& t) {                 // has values that don't fit in an i64
        return size_of(t) == 8 && ! is_signed_kind(t.kind);
    }

    void float_cast(const cast_op_t& op) {
        const Operand src{ op.src, false };
        Entry d;

        if( op.from.kind == op.to.kind ) {
            d = make_result(op.to);
            const int w = work_xmm(d);
            fload(w, src, op.to);
            fput(w, d);
        }
        else if(! is_float(op.from) ) {                      // integer -> float
            load_operand(RAX, src);
            d = make_result(op.to);
            const int w = work_xmm(d);
            const std::size_t size = size_of(op.to) == 4 ? 4 : 8;       // a f16 comes from the f64
            const std::string cvt = std::string("cvtsi2") + fs(size) + "q";
            I("xorps", xn(w), xn(w));
            if( huge_unsigned(op.from) ) {
                const std::string big = local_label("_big"), done = local_label("");
                I("testq", "%rax", "%rax");
                I("js", big);
                I(cvt, "%rax", xn(w));
                put_label(done);
                cold(big);                                   // half of it, keeping the bit that decides the rounding
                I("movq", "%rax", "%rcx");
                I("shrq", "$1", "%rcx");
                I("andl", "$1", "%eax");
                I("orq", "%rax", "%rcx");
                I(cvt, "%rcx", xn(w));
                I(std::string("add") + fs(size), xn(w), xn(w));
                warm(done);
            } else I(cvt, "%rax", xn(w));
            if( size_of(op.to) == 2 ) round_to_odd(w, w);
            fresult(w, d);
        }
        else if(! is_float(op.to) ) {                        // float -> integer, towards zero
            const std::size_t size = size_of(op.from);
            const int x = fvalue(src, op.from, 0);
            const std::string cvt = std::string("cvtt") + fs(size) + "2siq";
            d = make_result(op.to);
            if( huge_unsigned(op.to) ) {
                const std::string big = local_label("_big"), done = local_label("");
                const std::string half = size == 8 ? fbits(0x43E0000000000000ULL, 8) : fbits(0x5F000000ULL, 4);     // 2^63
                I(std::string("ucomi") + fs(size), half, xn(x));
                I("jae", big);
                I(cvt, xn(x), "%rax");
                I("jmp", done);
                put_label(big);
                I("movaps", xn(x), xn(1));
                I(std::string("sub") + fs(size), half, xn(1));
                I(cvt, xn(1), "%rax");
                I("btcq", "$63", "%rax");
                put_label(done);
            } else I(cvt, xn(x), "%rax");
            put(RAX, d);
        }
        else {                                               // float -> float
            const int x = fvalue(src, op.from, 0);           // a f16 is a f32 from here on
            const bool wide = size_of(op.from) == 8;
            d = make_result(op.to);
            const int w = work_xmm(d);
            if( size_of(op.to) == 8 )            I("cvtss2sd", xn(x), xn(w));
            else if( wide && size_of(op.to) == 4 ) I("cvtsd2ss", xn(x), xn(w));
            else if( wide )                      round_to_odd(x, w);
            else if( x != w )                    I("movaps", xn(x), xn(w));
            fresult(w, d);
        }
        vars[op.dst] = d;
    }

    // ──────────────────────────────────

    void load_imm(R r, long long v) {
        if( v == 0 )                                  I("xorl", rn(r, 4), rn(r, 4));
        else if( v > 0 && v <= INT32_MAX )            I("movl", imm(v), rn(r, 4));
        else if( fits_imm(v) )                        I("movq", imm(v), rn(r, 8));
        else                                          I("movabsq", imm(v), rn(r, 8));
    }

    static bool fits_imm(long long v) { return v >= INT32_MIN && v <= INT32_MAX; }

    // `v` cut to `size` bytes and extended again
    static long long wrap(long long v, std::size_t size, bool sg) {
        if( size >= 8 ) return v;
        std::uint64_t m = width_mask(size * 8), u = static_cast<std::uint64_t>(v) & m;
        if( sg && (u >> (size * 8 - 1)) ) u |= ~m;
        return static_cast<long long>(u);
    }

    // value in `r` -> slot. A register always holds the extended value.
    void put(R r, const Entry& d, bool extended = false) {
        if( d.reg < 0 ) { store_reg(r, mem(d.off), d.slot_bytes); return; }
        if( xmm_of(d) >= 0 ) { to_xmm(r, xmm_of(d), d.slot_bytes); return; }
        if(! extended ) normalize(r, d.slot_bytes, is_signed_kind(d.type.kind));
        movq(r, static_cast<R>(d.reg));
    }

    // where to compute a result that ends in `d`
    static R work_reg(const Entry& d) { return gpr_of(d) >= 0 ? static_cast<R>(d.reg) : RAX; }

    static bool in_reg(const Entry* e, int r) { return e && ! e->addr && e->reg == r; }

    const Entry* entry(const Operand& o) const { return o.literal ? nullptr : &var(o.text); }

    // is the operand already extended from `size` bytes?
    bool extended(const Entry& e, std::size_t size, bool sg) const {
        if( size >= 8 || e.addr ) return true;
        return size_of(e.type) == size && is_signed_kind(e.type.kind) == sg;
    }

    // The operand as `size` bytes extended to 64 bits. Uses `r` only when there is no direct form.
    std::string source(const Operand& o, R r, std::size_t size, bool sg, bool allow_mem = true) {
        if( o.literal ) {
            long long v = wrap(parse_lit(o.text), size, sg);
            if( fits_imm(v) ) return imm(v);
            load_imm(r, v);
            return rn(r, 8);
        }
        const Entry& e = var(o.text);
        if(! e.addr && ! by_ref(e.type) && extended(e, size, sg) ) {
            if( gpr_of(e) >= 0 ) return rn(static_cast<R>(e.reg), 8);
            if( allow_mem && e.reg < 0 && size_of(e.type) == 8 ) return mem(e.off);
        }
        load_as(r, o, size, sg);
        return rn(r, 8);
    }

    void load_as(R r, const Operand& o, std::size_t size, bool sg) {
        if( o.literal ) { load_imm(r, wrap(parse_lit(o.text), size, sg)); return; }
        load_operand(r, o);
        if(! extended(var(o.text), size, sg) ) normalize(r, size, sg);
    }

    // Moves that happen "at the same time": nothing is overwritten before it is read.
    struct Move { R dst; int src; Operand op; long lea; };      // src: register it reads, or -1

    void move_all(std::vector<Move> todo) {
        while(! todo.empty() ) {
            bool done = false;
            for( std::size_t k = 0; k < todo.size() && ! done; k++ ) {
                bool blocked = false;
                for( std::size_t j = 0; j < todo.size(); j++ )
                    blocked |= j != k && todo[j].src == todo[k].dst;
                if( blocked ) continue;

                Move m = todo[k];
                if( m.src >= 0 )    movq(static_cast<R>(m.src), m.dst);
                else if( m.lea )    I("leaq", mem(m.lea), rn(m.dst, 8));
                else                load_operand(m.dst, m.op);
                todo.erase(todo.begin() + static_cast<long>(k));
                done = true;
            }
            if( done ) continue;

            // a cycle: rax keeps one of the values, for everyone that reads it
            int r = todo[0].src;
            movq(static_cast<R>(r), RAX);
            for( auto& m : todo ) if( m.src == r ) m.src = RAX;
        }
    }

    Move move_of(R dst, const Operand& o) {
        const Entry* e = entry(o);
        return Move{ dst, e && ! e->addr ? gpr_of(*e) : -1, o, 0 };
    }

    void load_operand(R r, const Operand& op) {
        if( op.literal ) { load_imm(r, parse_lit(op.text)); return; }

        const Entry& e = var(op.text);
        if( e.addr || by_ref(e.type) ) I("leaq", mem(e.off), rn(r, 8));
        else                             load_slot(r, e);
    }

    void normalize(R r, std::size_t size, bool sgn) {
        if( size >= 8 ) return;

        if( sgn ) {
            if( size == 1 )      I("movsbq", rn(r, 1), rn(r, 8));
            else if( size == 2 ) I("movswq", rn(r, 2), rn(r, 8));
            else                 I("movslq", rn(r, 4), rn(r, 8));
        } else {
            if( size == 1 )      I("movzbl", rn(r, 1), rn(r, 4));
            else if( size == 2 ) I("movzwl", rn(r, 2), rn(r, 4));
            else                 I("movl",   rn(r, 4), rn(r, 4));
        }
    }

    void store_reg(R r, const std::string& dst, std::size_t size) {
        I("mov" + sfx(size), rn(r, size), dst);
    }

    // memory -> memory through %r10: `n` bytes from disp(base) to disp(base)
    void copy(const std::string& sb, long sd, const std::string& db, long dd, std::size_t n) {
        std::size_t done = 0;

        while( done < n ) {
            std::size_t left  = n - done;
            std::size_t chunk = left >= 8 ? 8 : left >= 4 ? 4 : left >= 2 ? 2 : 1;

            I("mov" + sfx(chunk), std::to_string(sd + static_cast<long>(done)) + "(" + sb + ")", rn(R10, chunk));
            I("mov" + sfx(chunk), rn(R10, chunk), std::to_string(dd + static_cast<long>(done)) + "(" + db + ")");
            done += chunk;
        }
    }

    int vector_args = 0;                // of the call being made

    // what `call` gets for a function of another object
    virtual std::string extern_callee(const std::string& fn) {
        load_imm(RAX, vector_args);     // al: number of vector registers used, only read by C variadic functions
        return fn + "@PLT";
    }

    virtual void extern_address(const std::string& fn, R r) { I("movq", fn + "@GOTPCREL(%rip)", rn(r, 8)); }

    // ELF: a function without `export` is only of this file. In a library, one with the name of another of the program
    // (`write`, of the libc) would be changed by it, and who opens the library would see all of them.
    bool shown = true;
    virtual bool elf() const { return true; }

    // Without this note the system thinks that the code is run from the stack, and a new glibc doesn't open the library.
    void finish() override { if( elf() ) emit(".section .note.GNU-stack,\"\",%%progbits\n"); }

    virtual void open_symbol(const std::string& name) {
        const char* id = c(name);
        if(! shown ) emit(".hidden %s\n", id);
        emit(".text\n"
             ".p2align 4\n"
             ".globl %s\n"
             ".type %s, @function\n"
             "%s:\n",
             repeat3(id));
    }

    virtual void close_symbol(const std::string& name) {
        const char* id = c(name);
        emit(".size %s, .-%s\n\n", repeat2(id));
    }

    static std::string byte_line(const std::string& bytes) {
        if( bytes.empty() ) return "";
        std::string line = ".byte ";
        for( std::size_t k = 0; k < bytes.size(); k++ ) {
            if( k ) line += ",";
            line += std::to_string(static_cast<unsigned>(static_cast<unsigned char>(bytes[k])));
        }
        return line + "\n";
    }

    virtual void string_data(int id, const std::string& bytes) {
        emit(".pushsection .rodata\n.LS%d:\n", id);
        emit("%s", c(byte_line(bytes)));
        emit(".popsection\n");
    }

    virtual void grow_stack(std::size_t n) { I("subq", imm(static_cast<long long>(n)), "%rsp"); }

#ifdef _WIN32
    // Windows has no open_memstream: the body goes to a temporary file in %TEMP%,
    // which the C runtime deletes when it is closed ("D"), and is read back.
    static std::FILE* open_temp_body() {
        static unsigned counter = 0;
        auto path = std::filesystem::temp_directory_path()
                  / ("morgana-" + std::to_string(_getpid()) + "-" + std::to_string(counter++) + ".s");
        return _wfopen(path.c_str(), L"w+bD");
    }

    void open_body() {
        out_file = output;
        output   = open_temp_body();
        if(! output ) throw std::runtime_error("codegen: cannot create a temporary file");
    }

    std::string close_body() {
        std::fflush(output);
        long size = std::ftell(output);
        std::rewind(output);
        std::string body(size > 0 ? static_cast<std::size_t>(size) : 0, '\0');
        if( std::fread(body.data(), 1, body.size(), output) != body.size() )
            throw std::runtime_error("codegen: cannot read the temporary file back");
        std::fclose(output);
        output = out_file;
        return body;
    }
#else
    void open_body() {
        out_file = output;
        output   = open_memstream(&body_text, &body_size);
        if(! output ) throw std::runtime_error("codegen: out of memory");
    }

    std::string close_body() {
        std::fclose(output);
        output = out_file;
        std::string body(body_text, body_size);
        std::free(body_text);
        body_text = nullptr;
        return body;
    }
#endif

    // the entrypoint isn't called by a function: it has its own start and end
    // A program for the processor of who built it says so in an older one, and doesn't only stop with a SIGILL
    void check_processor() {
        if( ! cpu.avx2 && ! cpu.bmi2 ) return;
        const std::string why = "this program was built for a newer processor: build it with `carla build --cpu baseline`\n";
        const std::string text = data_label(why);
        for( int leaf : { 0, 7 } ) {
            I("movl", imm(leaf), "%eax");
            I("xorl", "%ecx", "%ecx");
            I("cpuid");
            if( leaf == 0 ) { I("cmpl", "$7", "%eax"); I("jb", ".LVold"); }
        }
        I("notl", "%ebx");
        I("testl", imm((cpu.avx2 ? 1 << 5 : 0) + (cpu.bmi2 ? 1 << 8 : 0)), "%ebx");
        I("jnz", ".LVold");
        cold(".LVold");
        I("movl", "$1", "%eax");                                // write(2, ...)
        I("movl", "$2", "%edi");
        I("leaq", text + "(%rip)", "%rsi");
        I("movl", imm(static_cast<long long>(why.size())), "%edx");
        I("syscall");
        I("movl", "$231", "%eax");                              // exit_group(132), as a shell shows a SIGILL
        I("movl", "$132", "%edi");
        I("syscall");
        warm(".LVold");
    }

    virtual void open_entry() {
        check_processor();
        emit("xorl %%ebp, %%ebp\n"
             "andq $-16, %%rsp\n"
             "movq %%rsp, %%rbp\n");
        emit("subq $.LFRAME%d, %%rsp\n", func);
    }

    virtual void close_entry() {
        into = false;
        emit(".set .LFRAME%d, %zu\n", func,  normalized_stacksz());
        emit(".LFE%d:\n", func);
        into = true;
        emit("movq %%rax, %%rdi\n"
             "movl $231, %%eax\n"
             "syscall\n");
    }

    // An integer of 128 bits goes to C in two registers, or in two words of the stack when only one is left, and a bigger one
    // always in the stack (the System V ABI). Between functions of Morgana it is an address, as a tuple.
    std::vector<Place> wide_to_c(std::vector<Operand>& args, std::vector<Ty>& types, bool sret, std::size_t& nstack) {
        const std::vector<R>& regs = abi().args;
        const std::vector<Operand> values = std::move(args);
        const std::vector<Ty> of = std::move(types);
        std::vector<Place> out;
        std::size_t ints = sret ? 1 : 0, floats = 0;
        args.clear();
        types.clear();
        nstack = 0;
        auto put = [&](const Operand& o, const Ty& t, Place p) { args.push_back(o); types.push_back(t); out.push_back(p); };
        auto stacked = [&] { Place p; p.stack = static_cast<long>(nstack++); return p; };
        const Ty word = make_ty(morgana_type::mu64);

        for( std::size_t k = 0; k < values.size(); k++ ) {
            if(! is_wide(of[k]) ) {
                Place p;
                if( is_float(of[k]) ? floats >= abi().fargs : ints >= regs.size() ) p = stacked();
                else if( is_float(of[k]) ) p.xmm = static_cast<int>(floats++);
                else                       p.gpr = regs[ints++];
                put(values[k], of[k], p);
                continue;
            }
            const std::size_t n = size_of(of[k]) / 8;
            const bool in_registers = n == 2 && ints + 2 <= regs.size();
            if( n == 2 && ! in_registers && (nstack & 1) ) put(Operand{ "0", true }, word, stacked());
            const Entry whole = var(values[k].text);
            for( std::size_t w = 0; w < n; w++ ) {
                const std::string name = "#word" + std::to_string(w) + ":" + values[k].text;
                Entry e = whole;
                e.type = word;
                e.off = whole.off - 8 * static_cast<long>(w);
                e.slot_bytes = 8;
                vars[name] = e;
                Place p;
                if( in_registers ) p.gpr = regs[ints++];
                else               p = stacked();
                put(Operand{ name, false }, word, p);
            }
        }
        return out;
    }

    void call_common(const std::string& dst, const Ty& ret, std::vector<Operand> args, std::vector<Ty> types,
                     bool sret, const std::string* direct, const Entry* target, bool target_lea) {
        for( std::size_t k = 0; k < args.size(); k++ ) {             // these go by pointer
            if(! args[k].literal || ! is_wide(types[k]) ) continue;
            const std::string name = "#" + args[k].text + ":" + std::to_string(size_of(types[k]));
            if(! vars.count(name) ) vars[name] = make_slot(types[k]);
            wide_copy(wide_words(args[k], size_of(types[k]) / 8), words_at(frame(), -vars[name].off), size_of(types[k]) / 8);
            args[k] = Operand{ name, false };
        }

        const std::vector<R>& ARG = abi().args;
        const std::size_t home = abi().home;

        Entry d;
        const bool has_ret = ! is_void(ret);
        if( has_ret ) d = make_result(ret);

        std::size_t nstack = 0;
        const bool to_c = direct && ! home && externs.count(resolve(*direct));
        const bool pair = to_c && is_wide(ret) && size_of(ret) == 16;          // it comes back in rax and rdx
        if( pair ) sret = false;
        const std::vector<Place> place = to_c && std::any_of(types.begin(), types.end(), [](const Ty& t) { return is_wide(t); })
            ? wide_to_c(args, types, sret, nstack) : places(types, sret, nstack);
        const std::size_t pad = ! home && (nstack & 1) ? 8 : 0;

        if( home ) out_area = std::max(out_area, align_up(home + 8 * nstack, 16));
        if( pad ) I("subq", "$8", "%rsp");

        for( std::size_t k = args.size(); k-- > 0; ) {
            if( place[k].stack < 0 ) continue;
            load_operand(RAX, args[k]);
            if( home ) I("movq", "%rax", std::to_string(home + 8 * static_cast<std::size_t>(place[k].stack)) + "(%rsp)");
            else       I("pushq", "%rax");
        }

        vector_args = 0;                                     // the values aren't in these registers (see Abi)
        for( std::size_t k = 0; k < args.size(); k++ )
            if( place[k].xmm >= 0 ) { fload(place[k].xmm, args[k], types[k]); vector_args++; }

        if( target ) {
            if( target_lea ) I("leaq", mem(target->off), "%r10");
            else             load_slot(R10, *target);
        }

        std::vector<Move> moves;
        if( sret ) moves.push_back({ ARG[0], -1, {}, d.off });
        for( std::size_t k = 0; k < args.size(); k++ )
            if( place[k].gpr >= 0 ) moves.push_back(move_of(static_cast<R>(place[k].gpr), args[k]));
        move_all(std::move(moves));

        auto variadic = [&] {                                // a C variadic function looks for them here
            if( abi().positional )
                for( const auto& p : place ) if( p.xmm >= 0 ) from_xmm(p.xmm, ARG[static_cast<std::size_t>(p.xmm)], 8);
        };

        if( direct ) {
            std::string fn = resolve(*direct);
            if( externs.count(fn) ) { variadic(); fn = extern_callee(fn); }
            I("call", known_calls.count(pc) ? ".LFR" + std::to_string(func) : fn);
        } else {
            variadic();
            load_imm(RAX, vector_args);
            I("call", "*%r10");
        }

        if( ! home && nstack + pad ) I("addq", imm(static_cast<long long>(nstack * 8 + pad)), "%rsp");

        if( pair ) {
            const Words to = words_at(frame(), -d.off);
            I("movq", "%rax", to.at(0));
            I("movq", "%rdx", to.at(1));
        }
        else if( has_ret && is_float(ret) )   fput(0, d);
        else if( has_ret && ! by_ref(ret) ) put(RAX, d);
        if(! dst.empty() && has_ret ) vars[dst] = d;
    }

    // ───────────── integers of more than 64 bits (see wide.hpp) ─────────────

    // where the words of a value are: `at(k)` is the operand for the word k
    struct Words {
        std::string base, label;
        long        disp = 0;
        std::string at(std::size_t k) const {
            const long d = disp + 8 * static_cast<long>(k);
            if( label.empty() ) return std::to_string(d) + "(" + base + ")";
            return label + (d ? "+" + std::to_string(d) : "") + "(%rip)";
        }
    };

    static Words words_at(const std::string& base, long disp) { return { base, "", disp }; }

    Words wide_words(const Operand& o, std::size_t n) {
        if(! o.literal ) {
            const Entry& e = var(o.text);
            if( e.addr || size_of(e.type) != n * 8 )
                throw std::runtime_error("codegen: '" + o.text + "' isn't an integer of " + std::to_string(n * 64) + " bits");
            return words_at(frame(), -e.off);
        }
        std::string bytes;
        for( std::uint64_t w : x86_wide::words_of(o.text, n) )
            for( int k = 0; k < 64; k += 8 ) bytes.push_back(static_cast<char>(w >> k));
        return { "", data_label(bytes), 0 };
    }

    void wide_copy(const Words& from, const Words& to, std::size_t n) {
        for( std::size_t k = 0; k < n; k += 2 ) { I("movups", from.at(k), "%xmm0"); I("movups", "%xmm0", to.at(k)); }
    }

    void copy_value(const Ty& t, const std::string& sb, long sd, const std::string& db, long dd) {
        if( is_wide(t) ) wide_copy(words_at(sb, sd), words_at(db, dd), size_of(t) / 8);
        else             copy(sb, sd, db, dd, size_of(t));
    }

    // Leaves the flags ready for the condition of `op`, which is never `>` nor `<=` (see program()).
    void wide_compare(const std::string& op, const Words& a, const Words& b, std::size_t n) {
        if( op != "eq" && op != "ne" ) {
            for( std::size_t k = 0; k < n; k++ ) {
                I("movq", a.at(k), "%rax");
                I(k ? "sbbq" : "cmpq", b.at(k), "%rax");
            }
            return;
        }
        if( n == 2 ) {
            I("movq", a.at(0), "%rax"); I("xorq", b.at(0), "%rax");
            I("movq", a.at(1), "%rcx"); I("xorq", b.at(1), "%rcx");
            I("orq", "%rcx", "%rax");
            return;
        }
        for( std::size_t k = 0; k < n; k += 2 ) {
            const std::string x = k ? "%xmm1" : "%xmm0";
            I("movdqu", a.at(k), x);
            I("movdqu", b.at(k), "%xmm2");
            I("pcmpeqd", "%xmm2", x);
            if( k ) I("pand", "%xmm1", "%xmm0");
        }
        I("pmovmskb", "%xmm0", "%eax");
        I("cmpl", "$65535", "%eax");
    }

    void wide_shift(const std::string& o, const Operand& amount, const Words& a, const Words& d, std::size_t n) {
        const bool left = o == "shl", sign = o == "sar";
        auto fill = [&] {                                   // what comes in from above, in r10
            if( sign ) { I("movq", a.at(n - 1), "%r10"); I("sarq", "$63", "%r10"); }
            else       I("xorl", "%r10d", "%r10d");
        };

        if( amount.literal ) {
            const std::size_t bits = x86_wide::words_of(amount.text, n)[0] & (n * 64 - 1), far = bits / 64, near = bits % 64;
            fill();
            for( std::size_t k = 0; k < n; k++ ) {
                const std::size_t i = left ? n - 1 - k : k;     // the order doesn't matter: `d` is a new slot
                auto word = [&](std::size_t up) -> std::string {    // `up` words further than the first one read
                    if( left ) return i >= far + up ? a.at(i - far - up) : "%r10";
                    return i + far + up < n ? a.at(i + far + up) : "%r10";
                };
                I("movq", word(0), "%rax");
                if( near ) { I("movq", word(1), "%rdx"); I(left ? "shldq" : "shrdq", imm(static_cast<long long>(near)) + ", %rdx", "%rax"); }
                I("movq", "%rax", d.at(i));
            }
            return;
        }

        // twice as long, with zeros (or the sign) next to it: the result is a window of it
        const Words buffer = words_at(frame(), -alloca_bytes(n * 16, 8)), count = wide_words(amount, n);
        const Words other = words_at(frame(), buffer.disp + static_cast<long>(n) * 8);
        if( sign ) { fill(); to_xmm(R10, 1, 8); I("punpcklqdq", "%xmm1", "%xmm1"); }
        else       I("pxor", "%xmm1", "%xmm1");
        for( std::size_t k = 0; k < n; k += 2 ) {
            I("movups", a.at(k), "%xmm0");
            I("movups", "%xmm0", (left ? other : buffer).at(k));
            I("movups", "%xmm1", (left ? buffer : other).at(k));
        }
        I("movl", count.at(0), "%ecx");
        I("andl", imm(static_cast<long long>(n * 64 - 1)), "%ecx");
        I("movl", "%ecx", "%r10d");
        I("shrl", "$6", "%r10d");
        if( left ) I("negq", "%r10");
        I("leaq", std::to_string((left ? other : buffer).disp) + "(%rbp,%r10,8)", "%r10");
        for( std::size_t k = 0; k < n; k++ ) {
            const long at = 8 * static_cast<long>(k);
            I("movq", std::to_string(at) + "(%r10)", "%rax");
            I("movq", std::to_string(left ? at - 8 : at + 8) + "(%r10)", "%rdx");
            I(left ? "shldq" : "shrdq", "%cl, %rdx", "%rax");
            I("movq", "%rax", d.at(k));
        }
    }

    bool uses_avx2 = false, wrote_avx2 = false;             // see `with_avx2`
    bool uses_multiply = false, uses_divide = false;        // the routines that this object needs
    bool wrote_multiply = false, wrote_divide = false;
    bool uses_half = false, wrote_half = false;             // see `half_call`

    const x86_cpu cpu = x86_cpu::of(chosen_cpu);

    void wide_routines() {
        if( uses_multiply && ! wrote_multiply ) { emit(".text%s\n", x86_wide::multiply); wrote_multiply = true; }
        if( uses_avx2 && ! wrote_avx2 ) {
            // .LVcpu: 0 if nobody asked yet, 1 if there is AVX2 (and the system saves its registers), 2 if not
            emit(".data\n.LVcpu: .byte 0\n.text\n.p2align 4\n.LVdetect:\n");
            into = true;
            for( const char* r : { "%rax", "%rbx", "%rcx", "%rdx" } ) I("pushq", r);
            I("movb", "$2", ".LVcpu(%rip)");
            I("xorl", "%eax", "%eax");
            I("cpuid");
            I("cmpl", "$7", "%eax");
            I("jb", ".LVdetected");
            I("movl", "$1", "%eax");
            I("cpuid");
            I("andl", "$0x18000000", "%ecx");
            I("cmpl", "$0x18000000", "%ecx");
            I("jne", ".LVdetected");
            I("xorl", "%ecx", "%ecx");
            I("xgetbv");
            I("andl", "$6", "%eax");
            I("cmpl", "$6", "%eax");
            I("jne", ".LVdetected");
            I("movl", "$7", "%eax");
            I("xorl", "%ecx", "%ecx");
            I("cpuid");
            I("testl", "$32", "%ebx");
            I("jz", ".LVdetected");
            I("movb", "$1", ".LVcpu(%rip)");
            into = false;
            emit(".LVdetected:\n");
            into = true;
            for( const char* r : { "%rdx", "%rcx", "%rbx", "%rax" } ) I("popq", r);
            I("ret");
            into = false;
            wrote_avx2 = true;
        }
        if( uses_half && ! wrote_half )         { emit(".text\n%s\n", half_routines::x86_64); wrote_half = true; }
        if( uses_divide && ! wrote_divide )     { emit(".text%s\n", x86_wide::divide);   wrote_divide = true; }
    }

    void wide_op(const binary_op_t& op) {
        const std::string& o = op.op;
        const std::size_t n = size_of(op.operand) / 8;
        const Words a = wide_words(op.a, n), b = wide_words(op.b, n);

        if( is_comparison_op(o) ) {
            const std::string cc = cc_of(o);
            wide_compare(o, a, b, n);
            if( fused(pc) ) return;                          // the branch reads the flags
            Entry d = make_result(op.result);
            I("set" + cc, "%al");
            I("movzbl", "%al", "%eax");
            put(RAX, d, true);
            vars[op.dst] = d;
            return;
        }

        Entry e = make_result(op.result);
        const Words d = words_at(frame(), -e.off);

        if( o == "add" || o == "sub" ) {
            for( std::size_t k = 0; k < n; k++ ) {
                I("movq", a.at(k), "%rax");
                I(o == "add" ? (k ? "adcq" : "addq") : (k ? "sbbq" : "subq"), b.at(k), "%rax");
                I("movq", "%rax", d.at(k));
            }
        } else if( o == "and" || o == "or" || o == "xor" ) {
            for( std::size_t k = 0; k < n; k += 2 ) {
                I("movdqu", a.at(k), "%xmm0");
                I("movdqu", b.at(k), "%xmm1");
                I("p" + o, "%xmm1", "%xmm0");
                I("movdqu", "%xmm0", d.at(k));
            }
        } else if( o == "mul" && n == 2 ) {
            I("movq", a.at(0), "%rcx");
            I("movq", a.at(1), "%r10");
            I("imulq", b.at(0), "%r10");
            I("movq", b.at(1), "%rax");
            I("imulq", "%rcx", "%rax");
            I("addq", "%rax", "%r10");
            I("movq", "%rcx", "%rax");
            I("mulq", b.at(0));
            I("addq", "%r10", "%rdx");
            I("movq", "%rax", d.at(0));
            I("movq", "%rdx", d.at(1));
        } else if( o == "shl" || o == "shr" || o == "sar" ) {
            wide_shift(o, op.b, a, d, n);
        } else {
            const bool product = o == "mul";
            (product ? uses_multiply : uses_divide) = true;
            I("leaq", d.at(0), "%r10");
            I("leaq", a.at(0), "%rax");
            I("leaq", b.at(0), "%rdx");
            const std::size_t flags = product ? 0 : (o[0] == 's' ? 256 : 0) + (o.substr(1) == "rem" ? 512 : 0);
            I("movl", imm(static_cast<long long>(n + flags)), "%ecx");
            I("call", product ? ".LWIDE_MUL" : ".LWIDE_DIV");
        }
        vars[op.dst] = e;
    }

    void wide_cast(const cast_op_t& op) {
        const std::size_t from = is_wide(op.from) ? size_of(op.from) / 8 : 1, to = size_of(op.to) / 8;
        const Operand src{ op.src, false };
        Entry e = make_result(op.to);

        if(! is_wide(op.to) ) {
            I("movq", wide_words(src, from).at(0), "%rax");
            put(RAX, e);
            vars[op.dst] = e;
            return;
        }

        const Words d = words_at(frame(), -e.off);
        const std::size_t same = std::min(from, to);
        if( is_wide(op.from) ) {
            const Words s = wide_words(src, from);
            wide_copy(s, d, same);
            if( to > from && is_signed_kind(op.from.kind) ) I("movq", s.at(from - 1), "%rax");
        } else {
            load_as(RAX, src, size_of(op.from), is_signed_kind(op.from.kind));
            I("movq", "%rax", d.at(0));
        }
        if( to > same ) {
            if( is_signed_kind(op.from.kind) ) I("sarq", "$63", "%rax");
            else                               I("xorl", "%eax", "%eax");
            for( std::size_t k = same; k < to; k++ ) I("movq", "%rax", d.at(k));
        }
        vars[op.dst] = e;
    }

    long scratch() {
        if(! vscratch ) vscratch = alloca_bytes(64, 16);
        return vscratch;
    }

    // ───────────── SIMD (vreg) ─────────────
    // Every access is unaligned (movups / vmovups): a slot is only guaranteed 16-byte aligned.
    // 64-bit vregs are MMX (%mmN): the program is responsible for `emms`.

    std::string vreg_name(const Loc& l) {
        const std::string want = l.bits == 64  ? "%mm"
                               : l.bits == 128 ? "%xmm"
                               : l.bits == 256 ? "%ymm" : "%zmm";
        std::string n = rname(l.name);

        if( n.size() <= want.size() || n.compare(0, want.size(), want) != 0
            || ! std::isdigit(static_cast<unsigned char>(n[want.size()])) )
            throw std::runtime_error("codegen: '" + l.name + "' is not a "
                                     + std::to_string(l.bits) + "-bit vector register");
        return n;
    }

    // register -> memory
    void vec_spill(const Loc& l, const std::string& m) {
        std::string r = vreg_name(l);
        if( l.bits == 64 )       I("movq",    r, m);
        else if( l.bits == 128 ) I("movups",  r, m);
        else                     I("vmovups", r, m);
    }

    // memory -> register
    void vec_fill(const Loc& l, const std::string& m) {
        std::string r = vreg_name(l);
        if( l.bits == 64 )       I("movq",    m, r);
        else if( l.bits == 128 ) I("movups",  m, r);
        else                     I("vmovups", m, r);
    }

    void vec_zero(const Loc& l) {
        std::string r = vreg_name(l);
        if( l.bits == 64 )       I("pxor",   r, r);
        else if( l.bits == 128 ) I("pxor",   r, r);
        else if( l.bits == 256 ) I("vpxor",  r + ", " + r, r);
        else                     I("vpxord", r + ", " + r, r);   // AVX-512F
    }

    static std::string sreg_name(const std::string& s) {
        std::string n = s;
        if(! n.empty() && n[0] == '%' ) n.erase(0, 1);
        for( auto& ch : n ) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        return n;
    }

    static bool is_flags(const std::string& n) { return n == "rflags" || n == "eflags" || n == "flags"; }
    static bool is_seg(const std::string& n) {
        return n == "cs" || n == "ds" || n == "es" || n == "fs" || n == "gs" || n == "ss";
    }
    static bool is_cr(const std::string& n) {
        return n.size() == 3 && n[0] == 'c' && n[1] == 'r'
            && (n[2] == '0' || n[2] == '2' || n[2] == '3' || n[2] == '4' || n[2] == '8');
    }

    void sreg_check(const std::string& n, std::size_t bits) {
        bool ok;
        if( is_flags(n) )                          ok = bits == 16 || bits == 32 || bits == 64;
        else if( n == "mxcsr" )                    ok = bits == 32;
        else if( is_seg(n) )                       ok = bits == 16;
        else if( n == "fsbase" || n == "gsbase" || n == "xcr0" || is_cr(n) ) ok = bits == 64;
        else throw std::runtime_error("codegen: unknown special register '" + n + "'");

        if(! ok )
            throw std::runtime_error("codegen: '" + n + "' can't be accessed with " + std::to_string(bits) + " bits");
    }

    void sreg_read(const Loc& l) {
        std::string n = sreg_name(l.name);
        sreg_check(n, l.bits);

        if( is_flags(n) )         { I("pushfq"); I("popq", "%rax"); }
        else if( n == "mxcsr" )   { long s = scratch(); I("stmxcsr", mem(s)); I("movl", mem(s), "%eax"); }
        else if( n == "fsbase" )  I("rdfsbase", "%rax");
        else if( n == "gsbase" )  I("rdgsbase", "%rax");
        else if( is_seg(n) )      I("movl", "%" + n, "%eax");
        else if( is_cr(n) )       I("movq", "%" + n, "%rax");
        else /* xcr0 */           {
            I("xorl", "%ecx", "%ecx");
            I("xgetbv");
            I("shlq", "$32", "%rdx");
            I("orq",  "%rdx", "%rax");
        }

        normalize(RAX, l.bits / 8, false);
    }

    void sreg_write(const Loc& l) {
        std::string n = sreg_name(l.name);
        sreg_check(n, l.bits);

        if( is_flags(n) )         { I("pushq", "%rax"); I("popfq"); }
        else if( n == "mxcsr" )   { long s = scratch(); I("movl", "%eax", mem(s)); I("ldmxcsr", mem(s)); }
        else if( n == "fsbase" )  I("wrfsbase", "%rax");
        else if( n == "gsbase" )  I("wrgsbase", "%rax");
        else if( is_seg(n) ) {
            if( n == "cs" ) throw std::runtime_error("codegen: cs can't be written with mov");
            I("movw", "%ax", "%" + n);
        }
        else if( is_cr(n) )       I("movq", "%rax", "%" + n);
        else  {
            I("movq", "%rax", "%rdx");
            I("shrq", "$32", "%rdx");
            I("xorl", "%ecx", "%ecx");
            I("xsetbv");
        }
    }

    void loc_read(const Loc& l) {
        switch( l.space ) {
            case Loc::Space::reg:
                if( l.bits == 8 )       I("movzbl", rname(l.name), "%eax");
                else if( l.bits == 16 ) I("movzwl", rname(l.name), "%eax");
                else if( l.bits == 32 ) I("movl",   rname(l.name), "%eax");
                else                    I("movq",   rname(l.name), "%rax");
                break;

            case Loc::Space::mem:
                I("movabsq", imm(static_cast<long long>(l.addr)), "%rdx");
                if( l.bits == 8 )       I("movzbl", "(%rdx)", "%eax");
                else if( l.bits == 16 ) I("movzwl", "(%rdx)", "%eax");
                else if( l.bits == 32 ) I("movl",   "(%rdx)", "%eax");
                else                    I("movq",   "(%rdx)", "%rax");
                break;

            case Loc::Space::io:
                if( l.bits == 64 ) throw std::runtime_error("codegen: io_* can't be 64 bits on x86");
                I("movl", imm(static_cast<long long>(l.addr)), "%edx");
                if( l.bits == 8 )       { I("xorl", "%eax", "%eax"); I("inb", "%dx", "%al"); }
                else if( l.bits == 16 ) { I("xorl", "%eax", "%eax"); I("inw", "%dx", "%ax"); }
                else                    I("inl", "%dx", "%eax");
                break;

            case Loc::Space::sreg: sreg_read(l);  break;
            case Loc::Space::vreg:
                throw std::runtime_error("codegen: a vector register can't be read as a scalar");
        }
    }

    void loc_write(const Loc& l) {
        const std::size_t bytes = l.bits / 8;

        switch( l.space ) {
            case Loc::Space::reg:
                I("mov" + sfx(bytes), rn(RAX, bytes), rname(l.name));
                break;

            case Loc::Space::mem:
                I("movabsq", imm(static_cast<long long>(l.addr)), "%rdx");
                I("mov" + sfx(bytes), rn(RAX, bytes), "(%rdx)");
                break;

            case Loc::Space::io:
                if( l.bits == 64 ) throw std::runtime_error("codegen: io_* can't be 64 bits on x86");
                I("movl", imm(static_cast<long long>(l.addr)), "%edx");
                I("out" + sfx(bytes), rn(RAX, bytes), "%dx");
                break;

            case Loc::Space::sreg: sreg_write(l); break;
            case Loc::Space::vreg:
                throw std::runtime_error("codegen: a vector register can't be written as a scalar");
        }
    }

public:
    using codegen_interface_methods::codegen_interface_methods;

    void program(Ins& ins) override {
        // `a > b` is `b < a`: a chain of `sbb` only answers `<` and `>=`
        for( auto& it : ins.set ) {
            auto* b = std::get_if<struct binary_op>(&it);
            if(! b || ! is_wide(b->operand) || b->op.size() != 3 ) continue;
            const std::string order = b->op.substr(1);
            if( order != "gt" && order != "le" ) continue;
            b->op = b->op[0] + std::string(order == "gt" ? "lt" : "ge");
            std::swap(b->a, b->b);
        }

        ir_passes::optimize_program(ins, entrypoint, [](const Ty& t) { return size_of(t); },
                                    ir_passes::Options{ .casts = true, .unrolls = true, .vector_sums = true, .vector_scans = abi().vmap_registers > 0,
                                                        .pairs = abi().vmap_registers > 0, .selects = true, .counts = abi().vmap_registers > 0, .lanes = abi().vmap_registers > 0, .answers = true, .unfold = 160, .recursion = 100,
                                                        .vector_maps = abi().vmap_registers });
        prog = &ins;
    }

    void at(std::size_t i) override { pc = i; }

    // A function that starts with `if cond : return x;` answers it before building its frame.
    std::pair<std::size_t, std::size_t> answered{ 1, 0 };       // instructions it makes useless
    std::string go_on;                                          // and where the body continues
    bool skipped() const { return pc >= answered.first && pc <= answered.second; }

    // Recursive calls made where the answer to that first test is known to be "go on", because the
    // parameter it looks at was tested and hasn't changed: they enter the function after the test.
    std::unordered_set<std::size_t> known_calls;

    template<class Args>
    void find_known_calls(const struct prologue& pro, const struct binary_op& cmp, const struct branch_op& branch, const Args& params) {
        if( cmp.a.literal || ! cmp.b.literal ) return;
        for( const auto& p : pro.params ) if( size_of(p) != 8 ) return;

        ir_passes::Code body;
        for( std::size_t i = fn_first; ; i++ ) {
            body.push_back(prog->set[i]);
            if( std::holds_alternative<struct epilogue>(prog->set[i]) ) break;
        }
        ir_passes::Shape s(body, false);
        const std::string p = s.root(cmp.a.text);
        std::size_t at = 0;
        while( at < params.size() && params[at].name != p ) at++;
        if( at == params.size() || ! s.plain(p) ) return;

        // before each instruction: does every way to get here go through the test?
        std::vector<char> holds(body.size() + 1, 1);
        holds[0] = 0;
        for( bool changed = true; changed; ) {
            changed = false;
            auto reach = [&](std::size_t k, bool v) { if( holds[k] && ! v ) { holds[k] = 0; changed = true; } };
            for( std::size_t i = 0; i < body.size(); i++ ) {
                const bool now = holds[i];
                if( auto* st = std::get_if<struct store_op>(&body[i]) ) { reach(i + 1, now && s.root(st->target) != p); continue; }
                if( std::holds_alternative<struct ret_op>(body[i]) ) continue;
                if( auto* br = std::get_if<struct br_op>(&body[i]) ) {
                    if( auto l = s.labels.find(br->target); l != s.labels.end() ) reach(l->second, now);
                    continue;
                }
                auto* br = std::get_if<struct branch_op>(&body[i]);
                if(! br ) { reach(i + 1, now); continue; }
                auto* t = i ? std::get_if<struct binary_op>(&body[i - 1]) : nullptr;
                const bool same = t && t->dst == br->cond && t->op == cmp.op && t->operand.kind == cmp.operand.kind
                               && ! t->a.literal && s.root(t->a.text) == p && t->b.literal && t->b.text == cmp.b.text;
                if( auto l = s.labels.find(br->target); l != s.labels.end() )
                    reach(l->second, now || (same && br->nonzero == branch.nonzero));
                reach(i + 1, now || (same && br->nonzero != branch.nonzero));
            }
        }
        for( std::size_t i = 0; i < body.size(); i++ ) {
            auto* call = std::get_if<struct call_op>(&body[i]);
            if(! call || resolve(call->callee) != current || call->args.size() != params.size() ) continue;
            const bool passes = holds[i] && ! call->args[at].literal && s.root(call->args[at].text) == p;
            // the test is for 0, and it goes on with anything else
            const bool other  = at < 32 && (call->not_zero >> at & 1) && cmp.b.text == "0" && (cmp.op == "eq" || cmp.op == "ne") && (cmp.op == "eq") != branch.nonzero;
            if( passes || other ) known_calls.insert(fn_first + i);
        }
    }

    void early_return(const struct prologue& pro) {
        const std::vector<R>& ARG = abi().args;        // the first three: compare() needs rax and `early`

        if( current == entrypoint || by_ref(pro.ret) || is_float(pro.ret) || pro.params.empty() || pro.params.size() > 3 ) return;
        for( const auto& p : pro.params )
            if( is_tuple(p) || is_vec(p) || is_float(p) || size_of(p) > 8 ) return;

        std::size_t k = pc + 1;
        auto* names = std::get_if<struct destroyer_op>(&prog->set[k]);
        if(! names || names->args.size() != pro.params.size() ) return;

        std::unordered_map<std::string, Entry> seen;
        for( std::size_t i = 0; i < pro.params.size(); i++ ) {
            Entry e;
            e.type       = pro.params[i];
            e.slot_bytes = size_of(e.type);
            e.reg        = ARG[i];
            seen[names->args[i].name] = e;
        }

        auto loads = [&] {
            for( k++; ; k++ ) {
                auto* l = std::get_if<struct load_op>(&prog->set[k]);
                if(! l || ! seen.count(l->src) ) return;
                Entry e = seen[l->src];
                seen[l->dst] = e;
            }
        };
        auto known = [&](const Operand& o) { return o.literal || seen.count(o.text); };

        loads();
        auto* cmp = std::get_if<struct binary_op>(&prog->set[k]);
        if(! cmp || ! fused(k) || ! known(cmp->a) || ! known(cmp->b) ) return;
        const std::size_t from = k++;
        if(! std::holds_alternative<struct branch_op>(prog->set[k]) ) return;
        const auto& branch = std::get<struct branch_op>(prog->set[k]);
        loads();
        static const std::unordered_map<std::string, std::string> simple = {
            { "add", "addq" }, { "sub", "subq" }, { "mul", "imulq" }, { "and", "andq" }, { "or", "orq" }, { "xor", "xorq" } };
        const struct binary_op* sum = std::get_if<struct binary_op>(&prog->set[k]);      // return x + 1
        if( sum ) {
            if(! simple.count(sum->op) || size_of(sum->operand) != 8 || size_of(sum->result) != 8
                || ! known(sum->a) || ! known(sum->b) ) return;
            k++;
        }
        auto* ret = std::get_if<struct ret_op>(&prog->set[k]);
        if(! ret || (sum ? ret->value.literal || ret->value.text != sum->dst : ! known(ret->value)) ) return;

        // already answered: the body doesn't have to ask again
        answered = { from, k };
        go_on    = branch.target;

        find_known_calls(pro, *cmp, branch, names->args);

        vars = std::move(seen);
        for( std::size_t i = 0; i < pro.params.size(); i++ )
            normalize(ARG[i], size_of(pro.params[i]), is_signed_kind(pro.params[i].kind));

        const std::string cc = cc_of(cmp->op), frame = ".LFR" + std::to_string(func);
        compare(*cmp, size_of(cmp->operand), abi().early);
        I("j" + (branch.nonzero ? cc : std::string(inverse(cc))), frame);
        load_operand(RAX, sum ? sum->a : ret->value);
        if( sum ) {
            I(simple.at(sum->op), source(sum->b, abi().early, 8, false), "%rax");
        }
        emit("ret\n");
        into = false;
        emit("%s:\n", c(frame));
        into = true;
        vars.clear();
    }

    // Can this function do without a frame, so that rbp is one more register? Only with what never needs a slot of
    // more than a register, nor moves the stack.
    bool frameless(const struct prologue& pro, std::size_t last) const {
        if( abi().vmap_registers == 0 || pro.identifier == entrypoint ) return false;
        auto simple = [](const Ty& t) { return is_void(t) || (ir_passes::scalar(t) && ! is_wide(t)); };
        auto fits = [&](const std::vector<Ty>& types) {
            std::size_t ints = 0, floats = 0;
            for( const auto& t : types ) { if(! simple(t) || is_void(t) ) return false; (is_float(t) ? floats : ints)++; }
            return abi().positional ? ints + floats <= abi().args.size() : ints <= abi().args.size() && floats <= abi().fargs;
        };
        if(! simple(pro.ret) || ! fits(pro.params) ) return false;
        for( std::size_t k = fn_first + 1; k < last; k++ ) {
            const auto& i = prog->set[k];
            if( auto* o = std::get_if<struct call_op>(&i) )       { if( o->sret || ! simple(o->ret) || o->args.size() > 5 ) return false; }
            else if( auto* o = std::get_if<struct alloc_op>(&i) )  { if(! simple(o->type) ) return false; }
            else if( auto* o = std::get_if<struct deref_op>(&i) )  { if(! simple(o->type) ) return false; }
            else if( auto* o = std::get_if<struct storep_op>(&i) ) { if(! simple(o->type) ) return false; }
            else if( auto* o = std::get_if<struct cast_op>(&i) )   { if(! simple(o->to) || ! simple(o->from) ) return false; }
            else if( auto* o = std::get_if<struct binary_op>(&i) ) { if(! simple(o->operand) || ! simple(o->result) || o->op == "frem" ) return false; }
            else if( ! std::holds_alternative<struct load_op>(i) && ! std::holds_alternative<struct store_op>(i) && ! std::holds_alternative<struct ptr_to_op>(i)
                  && ! std::holds_alternative<struct ret_op>(i) && ! std::holds_alternative<struct label_op>(i) && ! std::holds_alternative<struct br_op>(i)
                  && ! std::holds_alternative<struct branch_op>(i) && ! std::holds_alternative<struct select_op>(i) && ! std::holds_alternative<struct str_op>(i)
                  && ! std::holds_alternative<struct destroyer_op>(i) && ! std::holds_alternative<struct syscall_op>(i) && ! std::holds_alternative<struct vsum_op>(i)
                  && ! std::holds_alternative<struct vmap_op>(i) && ! std::holds_alternative<struct vlanes_op>(i) && ! std::holds_alternative<struct count_op>(i) && ! std::holds_alternative<struct vtotal_op>(i) && ! std::holds_alternative<struct vscan_op>(i)
                  && ! std::holds_alternative<struct prefetch_op>(i) && ! std::holds_alternative<struct vreverse_op>(i) && ! std::holds_alternative<struct vshift_op>(i) && ! std::holds_alternative<struct vdiv_op>(i) && ! std::holds_alternative<struct vhigh_op>(i)
                  && ! std::holds_alternative<std::monostate>(i) ) return false;
        }
        return true;
    }

    void prologue(prologue_t prologue) override {
        std::size_t last = pc;
        while( ! std::holds_alternative<struct epilogue>(prog->set[last]) ) last++;

        fn_first = pc;
        regalloc::Pools pools = abi().pools;
        rbp_is_free = frameless(prologue, last);
        if( rbp_is_free ) pools.saved.push_back(RBP);
        std::size_t float_params = 0;
        bool leaf = abi().vmap_registers > 0;
        for( const auto& p : prologue.params ) float_params += is_float(p);
        for( std::size_t k = pc; k < last; k++ )
            leaf &= ! std::holds_alternative<struct call_op>(prog->set[k]) && ! std::holds_alternative<struct call_indirect_op>(prog->set[k]);
        if( leaf && float_params <= 3 && (! abi().positional || prologue.params.size() <= 3) )      // nothing else arrives in them, or leaves
            for( int x = 7; x >= 3; x-- ) if(! std::count(pools.floats.begin(), pools.floats.end(), XMM + x) && x < abi().saved_xmm ) pools.floats.push_back(XMM + x);
        lose_registers(pools, last);
        plan = regalloc::Pass(prog->set, pc, last, pools).run(
            [](const Ty& t) { return size_of(t); }, [](morgana_type k) { return is_signed_kind(k); });
        plan.used_saved.insert(plan.used_saved.end(), lost.begin(), lost.end());
        by_slot.assign(plan.slots.size(), {});
        saved_at.clear();
        answered = { 1, 0 };
        known_calls.clear();

        stack_sz = 0, vscratch = 0, out_area = 0;
        needs_frame = false;
        current  = prologue.identifier;
        vars.clear();
        param_slots.clear();

        into = false;
        // A function that calls itself is entered all the time, and what it costs changes a lot with its place in the
        // line of the cache (ackermann: 110 to 152 ms, the same code). This way it's always the same.
        for( std::size_t k = fn_first; k < last; k++ )
            if( auto* call = std::get_if<struct call_op>(&prog->set[k]); call && resolve(call->callee) == current ) { emit(".p2align 6\n"); break; }
        shown = prologue.exported || current == entrypoint;
        open_symbol(current);
        emit(".LFP%d:\n", func);

        into = true;
        early_return(prologue);

        if( current == entrypoint ) open_entry();
        else                        open_body();

        const std::vector<R>& ARG = abi().args;

        fn_ret  = prologue.ret;
        fn_sret = by_ref(fn_ret);

        if( fn_sret ) {
            sret_off = alloca_bytes(8, 8);
            I("movq", rn(ARG[0], 8), mem(sret_off));
        }
        std::size_t nstack = 0;
        const std::vector<Place> place = places(prologue.params, fn_sret, nstack);

        if( current != entrypoint && ! rbp_is_free )
            for( std::size_t k = 0; k < plan.used_saved.size(); k++ ) saved_at.push_back(alloca_bytes(8, 8));

        // Memory first, then the registers all at once, then what came on the stack: the new
        // home of a parameter can be the register another one arrived in.
        std::vector<Move> moves;
        const std::size_t nparams = prologue.params.size();

        for( std::size_t k = 0; k < nparams; k++ ) {
            const Ty& p = prologue.params[k];
            Entry e = make_slot(p, static_cast<int>(k));
            param_slots.push_back(e);
            if( place[k].gpr < 0 ) continue;

            R arg = static_cast<R>(place[k].gpr);
            if( by_ref(p) )       copy(rn(arg, 8), 0, frame(), -e.off, e.slot_bytes);
            else if( e.reg >= 0 ) moves.push_back({ static_cast<R>(e.reg), arg, {}, 0 });
            else                  store_reg(arg, mem(e.off), e.slot_bytes);
        }

        move_all(std::move(moves));

        for( std::size_t k = 0; k < nparams; k++ ) {
            const Entry& e = param_slots[k];

            if( place[k].xmm >= 0 ) { fput(place[k].xmm, e); continue; }
            if( place[k].gpr >= 0 ) {
                if( e.reg >= 0 ) normalize(static_cast<R>(e.reg), e.slot_bytes, is_signed_kind(e.type.kind));
                continue;
            }

            I("movq", std::to_string(16 + abi().home + 8 * static_cast<std::size_t>(place[k].stack)) + "(%rbp)", "%rax");
            if( by_ref(e.type) )   copy("%rax", 0, frame(), -e.off, e.slot_bytes);
            else                   put(RAX, e);
        }
    }

    // Where the function has to give back rsi, rdi and xmm6.. as they were: the loops of vectors use all of them, so there
    // they are registers that a call loses, and saved once.
    std::vector<int> lost;
    void lose_registers(regalloc::Pools& pools, std::size_t last) {
        lost.clear();
        if( abi().saved_xmm > 15 ) return;
        bool vectors = false;
        for( std::size_t k = fn_first; k < last; k++ )
            vectors |= std::holds_alternative<struct vmap_op>(prog->set[k]) || std::holds_alternative<struct vlanes_op>(prog->set[k]);
        if(! vectors ) return;
        for( int r : { RSI, RDI } ) {
            pools.saved.erase(std::remove(pools.saved.begin(), pools.saved.end(), r), pools.saved.end());
            pools.volatile_.push_back(r);
            lost.push_back(r);
        }
        pools.floats.insert(pools.floats.end(), pools.saved_floats.begin(), pools.saved_floats.end());
        pools.saved_floats.clear();
    }

    // of those that belong to the caller, which ones does this code change?
    std::vector<int> changed_xmm(const std::string& body) const {
        std::vector<int> out;
        for( int x = abi().saved_xmm; x < 16; x++ ) {
            bool used = false;
            for( const char* kind : { "%xmm", "%ymm" } ) {
                const std::string name = kind + std::to_string(x);
                for( std::size_t at = 0; ! used && (at = body.find(name, at)) != std::string::npos; at += name.size() )
                    used = at + name.size() == body.size() || ! std::isdigit(static_cast<unsigned char>(body[at + name.size()]));
            }
            if( used ) out.push_back(x);
        }
        return out;
    }

    // Writes the function around its body, with the cheapest prologue that works.
    bool needs_frame = false;           // an `asm` can call a function: rsp has to be where they want it
    void finish_frame() {
        std::string body = close_body();
        const std::vector<int> xmms = changed_xmm(body);
        body = arrange(std::move(body));
        long xmm_at = 0;                                        // the lowest of them: from rbp, or from rsp without a frame

        const auto& saved = plan.used_saved;
        const bool frame = ! rbp_is_free && (needs_frame || body.find("%rbp") != std::string::npos);
        const bool calls = body.find("\tcall ") != std::string::npos;
        const std::size_t room = 16 * xmms.size();
        std::size_t pad = frame || (! calls && ! room) ? 0
                        : out_area + room + (saved.size() % 2 == 0 ? 8 : 0);  // rsp is a multiple of 16 in a call
        if( frame && room ) xmm_at = -alloca_bytes(room, 16);
        else xmm_at = static_cast<long>(out_area);
        if( rbp_is_free && body.find("(%FRAME)") != std::string::npos ) {
            pad = align_up(stack_sz, 16) + out_area + room + (saved.size() % 2 == 0 ? 8 : 0);
            std::string text;
            std::size_t from = 0;
            for( std::size_t at; (at = body.find("(%FRAME)", from)) != std::string::npos; from = at + 8 ) {
                std::size_t number = at;
                while( number > from && (std::isdigit(static_cast<unsigned char>(body[number - 1])) || body[number - 1] == '-') ) number--;
                text.append(body, from, number - from);
                text += std::to_string(static_cast<long>(pad) + std::atol(body.substr(number, at - number).c_str())) + "(%rsp)";
            }
            body = text + body.substr(from);
        }
        auto reg = [&](std::size_t k) { return rn(static_cast<R>(saved[k]), 8); };
        auto keep = [&](std::size_t k) { return std::to_string(xmm_at + 16 * static_cast<long>(k)) + (frame ? "(%rbp)" : "(%rsp)"); };

        into = true;
        if( frame ) {
            emit("pushq %%rbp\n"
                 "movq %%rsp, %%rbp\n");
            if( std::size_t n = normalized_stacksz() + out_area ) grow_stack(n);
            for( std::size_t k = 0; k < saved.size(); k++ ) I("movq", reg(k), mem(saved_at[k]));
        } else {
            for( std::size_t k = 0; k < saved.size(); k++ ) I("pushq", reg(k));
            if( pad ) grow_stack(pad);
        }
        for( std::size_t k = 0; k < xmms.size(); k++ ) I("movups", xn(xmms[k]), keep(k));

        // without a frame, returning from the middle is as short as jumping to the end
        std::string leave;
        if(! frame && xmms.empty() && saved.size() <= 3 ) {
            if( pad ) leave += "\taddq " + imm(static_cast<long long>(pad)) + ", %rsp\n";
            for( std::size_t k = saved.size(); k-- > 0; ) leave += "\tpopq " + reg(k) + "\n";
            leave += "\tret\n";
        }
        const std::string jump = "\tjmp .LFE" + std::to_string(func) + "\n";
        std::string text;
        for( std::size_t from = 0; ; ) {
            const std::size_t at = leave.empty() ? std::string::npos : body.find(jump, from);
            text.append(body, from, at == std::string::npos ? at : at - from);
            if( at == std::string::npos ) break;
            text += leave;
            from = at + jump.size();
        }
        std::fwrite(text.data(), 1, text.size(), output);
        into = false;
        emit(".LFE%d:\n", func);
        into = true;
        for( std::size_t k = 0; k < xmms.size(); k++ ) I("movups", keep(k), xn(xmms[k]));

        if( frame ) {
            for( std::size_t k = 0; k < saved.size(); k++ ) I("movq", mem(saved_at[k]), reg(k));
            emit("leave\n");
        } else {
            if( pad ) I("addq", imm(static_cast<long long>(pad)), "%rsp");
            for( std::size_t k = saved.size(); k-- > 0; ) I("popq", reg(k));
        }
        emit("ret\n");
    }

    void epilogue(epilogue_t epilogue) override {
        if( current == entrypoint ) close_entry();
        else                        finish_frame();

        into = false;
        close_symbol(current);
        wide_routines();

        func++;
    }

    void extern_op(extern_op_t op) override {
        externs.insert(op.name);

        bool old = into;
        into = false;
        emit(".extern %s\n", c(op.name));
        into = old;
    }

    void unfold_op(unfold_op_t) override {}

    void destroyer_op(destroyer_op_t op) override {
        for( std::size_t k = 0; k < op.args.size() && k < param_slots.size(); k++ )
            vars[op.args[k].name] = param_slots[k];
    }

    void alloc_op(alloc_op_t op) override {
        vars[op.dst] = make_result(op.type);
    }

    void ptr_to_op(ptr_to_op_t op) override {
        const Ty ptr = make_ty(morgana_type::mptr);

        if( op.function ) {
            std::string fn = resolve(op.target);
            Entry d = make_result(ptr);
            R w = work_reg(d);

            if( externs.count(fn) ) extern_address(fn, w);
            else                    I("leaq", fn + "(%rip)", rn(w, 8));

            put(w, d);
            vars[op.dst] = d;
            return;
        }

        Entry e = var(op.target);
        e.type = ptr;
        e.addr = true;
        vars[op.dst] = e;
    }

    void move_op(move_op_t op) override {
        auto it = vars.find(op.src);
        if( it != vars.end() ) { vars[op.dst] = it->second; return; }

        fn_alias[op.dst] = resolve(op.src);
    }

    void load_op(load_op_t op) override {
        // another name for an address that went into its instruction (see fold_addresses)
        if(! vars.count(op.src) ) return;
        Entry e = var(op.src);
        e.addr = false;
        vars[op.dst] = e;
    }

    void pack_op(pack_op_t op) override {
        Entry d = make_result(op.type);

        std::vector<std::size_t> offs;
        tuple_layout(op.type.tuple, nullptr, &offs);

        for( std::size_t k = 0; k < op.elements.size(); k++ ) {
            const auto& decl = op.type.tuple.elements[k];
            Ty el = make_ty(decl.first, decl.second);
            const Entry& s = var(op.elements[k]);
            long to = static_cast<long>(offs[k]);

            if( s.addr ) {
                I("leaq", mem(s.off), "%rax");
                store_reg(RAX, mem(d.off, to), 8);
            } else if( xmm_of(s) >= 0 ) {
                I(std::string("mov") + fs(s.slot_bytes), xn(xmm_of(s)), mem(d.off, to));
            } else if( s.reg >= 0 ) {
                store_reg(static_cast<R>(s.reg), mem(d.off, to), size_of(el));
            } else {
                copy(frame(), -s.off, frame(), -d.off + to, size_of(el));
            }
        }

        vars[op.dst] = d;
    }

    void deref_op(deref_op_t op) override {
        if( plan.skip[pc - fn_first] ) return;               // read by the next instruction
        if( std::string m; folded(m) ) {
            Entry d = make_result(op.type);
            if( xmm_of(d) >= 0 ) I(std::string("mov") + fs(d.slot_bytes), m, xn(xmm_of(d)));
            else if( d.reg >= 0 ) load_mem(static_cast<R>(d.reg), m, d.slot_bytes, is_signed_kind(op.type.kind));
            else { load_mem(RAX, m, d.slot_bytes, false); store_reg(RAX, mem(d.off), d.slot_bytes); }
            vars[op.dst] = d;
            return;
        }

        const Entry src = var(op.src);
        R base = RAX;
        if( op.via_lea )         I("leaq", mem(src.off), "%rax");
        else if( src.addr || src.reg < 0 ) I("movq", mem(src.off), "%rax");
        else                     base = static_cast<R>(src.reg);

        Entry d = make_result(op.type);
        if( xmm_of(d) >= 0 )
            I(std::string("mov") + fs(d.slot_bytes), "(" + rn(base, 8) + ")", xn(xmm_of(d)));
        else if( d.reg >= 0 )
            load_mem(static_cast<R>(d.reg), "(" + rn(base, 8) + ")", d.slot_bytes, is_signed_kind(op.type.kind));
        else
            copy_value(op.type, rn(base, 8), 0, frame(), -d.off);
        vars[op.dst] = d;
    }

    void store_op(store_op_t op) override {
        const Entry t = var(op.target);
        const std::size_t n = t.slot_bytes;
        const bool scalar = n == 1 || n == 2 || n == 4 || n == 8;

        if( is_wide(t.type) ) { wide_copy(wide_words(op.value, n / 8), words_at(frame(), -t.off), n / 8); return; }

        if(! op.value.literal ) {
            const Entry& s = var(op.value.text);

            if( is_tuple(s.type) && ! s.addr ) {
                copy(frame(), -s.off, frame(), -t.off, std::min(n, size_of(s.type)));
                return;
            }
        }

        if(! scalar ) throw std::runtime_error("codegen: can't store a scalar into '" + op.target + "'");

        const bool sg = is_signed_kind(t.type.kind);

        if( xmm_of(t) >= 0 ) { fload(xmm_of(t), op.value, t.type); return; }

        if( op.value.literal ) {
            long long v = wrap(parse_lit(op.value.text), n, sg);
            if( t.reg >= 0 )        load_imm(static_cast<R>(t.reg), v);
            else if( fits_imm(v) )  I("mov" + sfx(n), imm(v), mem(t.off));
            else                    { load_imm(RAX, v); store_reg(RAX, mem(t.off), n); }
            return;
        }

        const Entry& s = var(op.value.text);
        const bool same = t.reg >= 0 ? s.reg == t.reg : s.reg < 0 && s.off == t.off;
        if( same && ! s.addr && ! t.addr ) return;          // already there (see merge_stores)

        if( t.reg >= 0 ) {
            R r = static_cast<R>(t.reg);
            load_operand(r, op.value);
            if(! extended(s, n, sg) || (s.addr && n < 8) ) normalize(r, n, sg);
            return;
        }
        if( xmm_of(s) >= 0 ) { fput(xmm_of(s), t); return; }
        if( s.reg >= 0 && ! s.addr ) { store_reg(static_cast<R>(s.reg), mem(t.off), n); return; }
        load_operand(RAX, op.value);
        store_reg(RAX, mem(t.off), n);
    }

    void storep_op(storep_op_t op) override {
        if( auto u = plan.update.find(pc - fn_first); u != plan.update.end() ) {
            const auto& b = std::get<struct binary_op>(prog->set[fn_first + u->second]);
            const std::size_t size = size_of(op.type);
            std::string m;
            folded(m);
            std::string with;
            if( b.b.literal ) with = imm(parse_lit(b.b.text));
            else {
                load_operand(RAX, b.b);
                const Entry& e = var(b.b.text);
                with = gpr_of(e) >= 0 ? rn(static_cast<R>(e.reg), size) : rn(RAX, size);
            }
            I(b.op + sfx(size), with, m);
            return;
        }
        std::string address;
        const bool ready = folded(address);
        const Entry p = ready ? Entry{} : var(op.ptr);

        if( by_ref(op.type) ) {
            if( op.via_lea ) I("leaq", mem(p.off), "%rdx");
            else             load_slot(RDX, p);
            if( is_wide(op.type) ) {
                const std::size_t n = size_of(op.type) / 8;
                wide_copy(wide_words(op.value, n), words_at("%rdx", 0), n);
                return;
            }
            const Entry& s = var(op.value.text);
            copy(frame(), -s.off, "%rdx", 0, size_of(op.type));
            return;
        }

        const std::size_t n = size_of(op.type);
        const Entry* v = entry(op.value);
        std::string value, mov = "mov" + sfx(n);

        if( v && xmm_of(*v) >= 0 ) { value = xn(xmm_of(*v)); mov = std::string("mov") + fs(n); }
        else if( op.value.literal && fits_imm(wrap(parse_lit(op.value.text), n, true)) )
            value = imm(wrap(parse_lit(op.value.text), n, true));
        else if( v && ! v->addr && v->reg >= 0 )
            value = rn(static_cast<R>(v->reg), n);
        else { load_operand(RAX, op.value); value = rn(RAX, n); }

        if( ready ) { I(mov, value, address); return; }

        R base = RDX;
        if( op.via_lea )                 I("leaq", mem(p.off), "%rdx");
        else if( p.reg >= 0 && ! p.addr ) base = static_cast<R>(p.reg);
        else                             I("movq", mem(p.off), "%rdx");
        I(mov, value, "(" + rn(base, 8) + ")");
    }

    void str_op(str_op_t op) override {
        const std::string label = data_label(op.bytes);
        Entry d = make_result(make_ty(morgana_type::mptr));
        R w = work_reg(d);
        I("leaq", label + "(%rip)", rn(w, 8));
        put(w, d);
        vars[op.dst] = d;
    }

    void call_op(call_op_t op) override {
        call_common(op.dst, op.ret, op.args, op.types, op.sret, &op.callee, nullptr, false);
    }

    void call_indirect_op(call_indirect_op_t op) override {
        Entry t = var(op.target);
        call_common(op.dst, op.ret, op.args, op.types, op.sret, nullptr, &t, op.via_lea);
    }

    void ret_op(ret_op_t op) override {
        if( skipped() ) return;
        if( is_wide(fn_ret) ) {
            const std::size_t n = size_of(fn_ret) / 8;
            I("movq", mem(sret_off), "%rax");
            wide_copy(wide_words(op.value, n), words_at("%rax", 0), n);
        } else if( fn_sret ) {
            if( op.value.literal )
                throw std::runtime_error("codegen: a tuple function can't return a literal");

            const Entry& s = var(op.value.text);
            I("movq", mem(sret_off), "%rax");
            copy(frame(), -s.off, "%rax", 0, size_of(fn_ret));
        } else if( is_float(fn_ret) ) {
            fload(0, op.value, fn_ret);
        } else {
            load_operand(RAX, op.value);
        }

        if(! next_is<struct epilogue>() ) I("jmp", ".LFE" + std::to_string(func));
    }

    void syscall_op(syscall_op_t op) override {
        static const R ARG[6] = { RDI, RSI, RDX, R10, R8, R9 };

        std::vector<Move> moves;
        for( std::size_t k = 0; k < op.args.size(); k++ )
            moves.push_back(move_of(ARG[k], op.args[k]));
        move_all(std::move(moves));

        load_imm(RAX, parse_lit(op.number));
        I("syscall");

        Entry d = make_result(make_ty(morgana_type::mi64));
        put(RAX, d);
        vars[op.dst] = d;
    }

    // The address in rcx and the values in rdx and r8, which every ABI lets a call lose. A `mov` is
    // enough to read; what stores is locked (`xchg` always is), so it's never seen out of order.
    void atomic_op(atomic_op_t op) override {
        // The processor only lets a load go before an older store: nothing but seq_cst has to stop that
        const bool total = op.order == "seq_cst";
        if( op.op == "fence" ) { if( total ) I("mfence"); return; }
        if( op.op == "pause" ) { I("pause"); return; }

        static const R ARG[3] = { RCX, RDX, R8 };
        std::vector<Move> moves;
        for( std::size_t k = 0; k < op.args.size(); k++ ) moves.push_back(move_of(ARG[k], op.args[k]));
        move_all(std::move(moves));

        const std::size_t n = size_of(op.type);
        const std::string s = sfx(n), at = "(%rcx)", ax = rn(RAX, n), dx = rn(RDX, n), r8 = rn(R8, n);
        R out = RDX;

        if( op.op == "store" && ! total )         I("mov" + s, dx, at);
        else if( op.op == "store" || op.op == "swap" ) I("xchg" + s, dx, at);
        else if( op.op == "load" )                { I("mov" + s, at, ax); out = RAX; }
        else if( op.dst.empty() && op.op != "cas" ) I("lock " + op.op + s, dx, at);      // add, sub, and, or, xor
        else if( op.op == "add" )                 I("lock xadd" + s, dx, at);
        else if( op.op == "sub" )                 { I("neg" + s, dx); I("lock xadd" + s, dx, at); }
        else if( op.op == "cas" ) {
            I("movq", "%rdx", "%rax");
            I("lock cmpxchg" + s, r8, at);
            out = RAX;
        } else {                                                        // and, or, xor
            const std::string again = ".LAT" + std::to_string(func) + "_" + std::to_string(pc);
            I("mov" + s, at, ax);
            into = false; emit("%s:\n", c(again)); into = true;
            I("movq", "%rax", "%r8");
            I(op.op + s, dx, r8);
            I("lock cmpxchg" + s, r8, at);
            I("jne", again);
            out = RAX;
        }
        if( op.dst.empty() ) return;

        Entry d = make_result(op.type);
        put(out, d);
        vars[op.dst] = d;
    }

    // al, ax, eax and rax are the same one. xmm<k> and ymm<k> are XMM + k.
    static int asm_register(std::string n, bool operand) {
        if(! n.empty() && n[0] == '%' ) n.erase(0, 1);
        for( auto& ch : n ) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        for( int r = RAX; r <= RBP; r++ )
            for( std::size_t size : { 8, 4, 2, 1 } )
                if( rn(static_cast<R>(r), size) == "%" + n ) {
                    if( r == RBP ) throw std::runtime_error("codegen: asm: `" + n + "` belongs to the frame of the function");
                    return r;
                }
        if( n == "rsp" || n == "esp" || n == "sp" || n == "spl" ) throw std::runtime_error("codegen: asm: `" + n + "` belongs to the stack of the function");
        const std::string kind = n.substr(0, 3), number = n.size() > 3 ? n.substr(3) : "";
        if( (kind == "xmm" || (kind == "ymm" && ! operand)) && ! number.empty() && number.size() < 3 && number.find_first_not_of("0123456789") == std::string::npos && std::stoi(number) < 16 )
            return XMM + std::stoi(number);
        if(! operand ) {
            for( const char* h : { "ah", "bh", "ch", "dh" } ) if( n == h ) return n[0] == 'a' ? RAX : n[0] == 'b' ? RBX : n[0] == 'c' ? RCX : RDX;
            for( const char* o : { "memory", "flags", "cc", "mxcsr" } ) if( n == o ) return -1;
            for( const char* o : { "mm", "st", "k" } )      // nothing is ever kept in these
                if( const std::size_t l = std::strlen(o); n.size() == l + 1 && n.compare(0, l, o) == 0 && n[l] >= '0' && n[l] <= '7' ) return -1;
        }
        throw std::runtime_error("codegen: asm: there is no register `" + n + "` in x86_64");
    }

    // What it gets is loaded right before, and what it makes is stored right after: a call loses all the registers that
    // are given away here first. One that a call would keep is saved around it.
    void asm_op(asm_op_t op) override {
        const Abi& a = abi();
        std::vector<int> general{ RCX, RDX }, vectors;
        for( int r : a.pools.volatile_ ) if( r < XMM ) general.push_back(r);
        for( int r : { R10, RAX } ) general.push_back(r);
        for( int r : a.pools.saved ) if( r != RBP ) general.push_back(r);
        for( int x = 0; x < 16; x++ ) vectors.push_back(XMM + x);
        const AsmRegisters regs = asm_registers(op, general, vectors, asm_register, [](const Ty&) { return 1; });
        for( std::size_t k = 0; k < op.parts.size(); k++ )
            if( regs.at[k] >= XMM && size_of(op.parts[k].type) < 4 ) throw std::runtime_error("codegen: asm: a vreg holds 4 or 8 bytes, not a " + type_name(op.parts[k].type));

        auto slot = [&](std::size_t n = 8) { return mem(alloca_bytes(n, n)); };
        std::unordered_map<int, std::string> kept;
        for( int r : regs.lost ) {
            if( r >= XMM ? r - XMM < a.saved_xmm : ! std::count(a.pools.saved.begin(), a.pools.saved.end(), r) ) continue;
            kept[r] = slot(r >= XMM ? 16 : 8);
            if( r >= XMM ) I("movups", xn(r - XMM), kept[r]);
            else           I("movq", rn(static_cast<R>(r), 8), kept[r]);
        }

        // An address that isn't of a slot waits in one, and so does a value whose register gets another operand first
        std::vector<std::string> address(op.parts.size()), early(op.parts.size());
        bool indirect = false;
        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            const auto& p = op.parts[k];
            if( p.place >= 0 && ! var(op.args[p.place].text).addr ) {
                indirect = true;
                load_operand(RAX, op.args[p.place]);
                I("movq", "%rax", address[k] = slot());
            }
            const Entry* e = p.value >= 0 ? entry(op.args[p.value]) : nullptr;
            if( e && ! e->addr && e->reg >= 0 && e->reg != regs.at[k] && regs.loses(e->reg) ) {
                load_slot(RAX, *e);
                I("movq", "%rax", early[k] = slot());
            }
        }
        for( int kind = 0; kind < 3; kind++ )       // the vectors, the others and then rax: a literal goes through it
            for( std::size_t k = 0; k < op.parts.size(); k++ ) {
                const int r = regs.at[k], v = op.parts[k].value;
                if( v < 0 || kind != (r >= XMM ? 0 : r == RAX ? 2 : 1) ) continue;
                if( r >= XMM && ! early[k].empty() )        I("movq", early[k], xn(r - XMM));
                else if( r >= XMM && op.args[v].literal )   { load_operand(RAX, op.args[v]); I("movq", "%rax", xn(r - XMM)); }
                else if( r >= XMM )                         fload(r - XMM, op.args[v], op.parts[k].type);
                else if(! early[k].empty() )                I("movq", early[k], rn(static_cast<R>(r), 8));
                else                                        load_operand(static_cast<R>(r), op.args[v]);
            }

        const std::string text = asm_text(op, [&](std::size_t k, const std::string& form) {
            const int r = regs.at[k];
            const std::size_t bits = form.empty() ? 8 * size_of(op.parts[k].type) : form.size() < 4 && form.find_first_not_of("0123456789") == std::string::npos ? std::stoul(form) : 0;
            if( r >= XMM && (form.empty() || bits == 128) ) return "xmm" + std::to_string(r - XMM);
            if( r >= XMM && bits == 256 )                   return "ymm" + std::to_string(r - XMM);
            if( r < XMM && (bits == 8 || bits == 16 || bits == 32 || bits == 64) ) return rn(static_cast<R>(r), bits / 8).substr(1);
            throw std::runtime_error("codegen: asm: `{" + std::to_string(k) + ":" + form + "}`: a reg is seen as 8, 16, 32 or 64, and a vreg as 128 or 256");
        });
        if(! text.empty() ) emit("%s", c(".intel_syntax noprefix\n" + text + ".att_syntax prefix\n"));
        // what a function that is called there finds
        if( text.find("call") != std::string::npos || text.find("sp") != std::string::npos ) needs_frame = true;

        int result = -1;
        std::string waits;
        Ty type;
        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            const auto& p = op.parts[k];
            const int r = regs.at[k];
            const std::size_t n = size_of(p.type);
            const bool gives = p.place < 0 && p.value < 0;
            if( gives ) { result = r; type = p.type; }
            if( gives ? ! indirect : p.place < 0 ) continue;
            const std::string to = gives ? waits = slot() : ! address[k].empty() ? early[k] = slot() : mem(var(op.args[p.place].text).off);
            if( r >= XMM ) I(std::string("mov") + fs(n), xn(r - XMM), to);
            else           store_reg(static_cast<R>(r), to, n);
        }
        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            if( address[k].empty() ) continue;
            const std::size_t n = size_of(op.parts[k].type);
            I("movq", address[k], "%rcx");
            I("mov" + sfx(n), early[k], rn(RAX, n));
            I("mov" + sfx(n), rn(RAX, n), "(%rcx)");
        }
        if( ! waits.empty() ) {
            if( result >= XMM ) I(std::string("mov") + fs(size_of(type)), waits, xn(0));
            else                I("mov" + sfx(size_of(type)), waits, rn(RAX, size_of(type)));
            result = result >= XMM ? XMM : RAX;
        }
        if( kept.count(result) ) {
            if( result >= XMM ) I("movaps", xn(result - XMM), xn(0));
            else                movq(static_cast<R>(result), RAX);
            result = result >= XMM ? XMM : RAX;
        }
        for( const auto& [r, at] : kept ) {
            if( r >= XMM ) I("movups", at, xn(r - XMM));
            else           I("movq", at, rn(static_cast<R>(r), 8));
        }
        if( op.dst.empty() ) return;

        Entry d = make_result(type);
        if( result >= XMM && ! is_float(type) ) { from_xmm(result - XMM, RAX, size_of(type)); result = RAX; }
        if( result >= XMM ) fput(result - XMM, d);
        else                put(static_cast<R>(result), d);
        vars[op.dst] = d;
    }

    // clone and exit go straight to the kernel. What the new thread needs is left in its stack: when it
    // wakes up it has no frame, and none of this function's variables.
    void thread_op(thread_op_t op) override {
        std::vector<Move> moves;
        if( op.op == "end" ) {
            moves.push_back(move_of(RDI, op.args[0]));
            moves.push_back(move_of(RSI, op.args[1]));
            move_all(std::move(moves));
            emit("movl $11, %%eax\n" "syscall\n" "xorl %%edi, %%edi\n" "movl $60, %%eax\n" "syscall\n" "ud2\n");
            return;
        }
        static const R ARG[5] = { R8, R9, RSI, RDI, RDX };      // function, argument, stack, flags, id
        for( std::size_t k = 0; k < 5; k++ ) moves.push_back(move_of(ARG[k], op.args[k]));
        move_all(std::move(moves));

        const std::string old = ".LTH" + std::to_string(func) + "_" + std::to_string(pc);
        emit("movq %%r8, -16(%%rsi)\n"
             "movq %%r9, -8(%%rsi)\n"
             "subq $16, %%rsi\n"
             "movq %%rdx, %%r10\n"
             "xorl %%r8d, %%r8d\n"
             "movl $56, %%eax\n"
             "syscall\n"
             "testq %%rax, %%rax\n"
             "jnz %s\n"
             "xorl %%ebp, %%ebp\n"
             "popq %%rax\n"
             "popq %%rdi\n"
             "call *%%rax\n"
             "xorl %%edi, %%edi\n"
             "movl $60, %%eax\n"
             "syscall\n", c(old));
        into = false; emit("%s:\n", c(old)); into = true;

        Entry d = make_result(make_ty(morgana_type::mi64));
        put(RAX, d);
        vars[op.dst] = d;
    }

    static const char* cc_of(const std::string& o) {
        static const std::unordered_map<std::string, const char*> cc = {
            { "eq", "e" },   { "ne", "ne" },
            { "slt", "l" },  { "sle", "le" }, { "sgt", "g" }, { "sge", "ge" },
            { "ult", "b" },  { "ule", "be" }, { "ugt", "a" }, { "uge", "ae" },
            { "flt", "a" },  { "fle", "ae" }, { "fgt", "a" }, { "fge", "ae" },     // see float_op
        };
        auto it = cc.find(o);
        if( it == cc.end() ) throw std::runtime_error("codegen: unknown binary operation '" + o + "'");
        return it->second;
    }

    static const char* inverse(const std::string& cc) {
        static const std::unordered_map<std::string, const char*> inv = {
            { "e", "ne" }, { "ne", "e" }, { "l", "ge" }, { "ge", "l" }, { "g", "le" }, { "le", "g" },
            { "b", "ae" }, { "ae", "b" }, { "a", "be" }, { "be", "a" },
        };
        return inv.at(cc);
    }

    // k when the literal is 2^k (as an operand of `size` bytes), otherwise -1
    static int power_of_two(const Operand& o, std::size_t size, bool sg) {
        if(! o.literal ) return -1;
        long long v = wrap(parse_lit(o.text), size, sg);
        std::uint64_t u = static_cast<std::uint64_t>(v);
        if( u == 0 || (u & (u - 1)) || (sg && v < 0) ) return -1;
        int k = 0;
        while( u >>= 1 ) k++;
        return k;
    }

    void compare(const binary_op_t& op, std::size_t size, R tmp = RCX) {
        // equality only needs both sides extended the same way
        const bool sg = op.op[0] == 's' || (op.op[1] != 'l' && op.op[1] != 'g' && is_signed_kind(op.operand.kind));

        if( auto m = plan.mask.find(pc - fn_first); m != plan.mask.end() ) {
            const auto& prev = std::get<struct binary_op>(prog->set[pc - 1]);
            I("testq", imm(m->second), source(prev.a, RAX, size_of(prev.operand), false));
            return;
        }

        std::string a;
        if( op.a.literal ) { load_as(RAX, op.a, size, sg); a = "%rax"; }
        else               a = source(op.a, RAX, size, sg);

        if( auto k = plan.memory.find(pc - fn_first); k != plan.memory.end() ) {
            if( a[0] != '%' ) { I("movq", a, "%rax"); a = "%rax"; }
            std::string m;
            folded(m, k->second);
            I("cmpq", m, a);
            return;
        }

        std::string b = source(op.b, tmp, size, sg);
        if( a[0] != '%' && b[0] != '%' && b[0] != '$' ) { I("movq", a, "%rax"); a = "%rax"; }

        if( b == "$0" && a[0] == '%' ) I("testq", a, a);
        else                           I("cmpq", b, a);
    }

    // x / d is the high half of x * (2^k / d), corrected (Hacker's Delight, chapter 10).
    bool multiply_instead(const binary_op_t& op, std::size_t size, bool sg, bool rem) {
        const long long d = wrap(parse_lit(op.b.text), size, sg);
        if( d < 3 || d > INT32_MAX || op.a.literal ) return false;

        using u128 = unsigned __int128;
        const std::uint64_t ud = static_cast<std::uint64_t>(d);
        std::string x = source(op.a, RCX, size, sg);         // stays where it is until the end

        if( sg ) {
            // smallest shift whose multiplier is exact enough for 63 bits
            int s = 0;
            std::uint64_t m = 0;
            for( ; s < 63; s++ ) {
                const u128 p = static_cast<u128>(1) << (64 + s);
                const u128 q = p / ud + 1;
                if( (q * ud - p) <= (static_cast<u128>(1) << (s + 1)) && q < (static_cast<u128>(1) << 64) ) { m = static_cast<std::uint64_t>(q); break; }
            }
            if(! m ) return false;
            I("movabsq", "$" + std::to_string(static_cast<std::int64_t>(m)), "%rax");
            I("imulq", x);
            if( static_cast<std::int64_t>(m) < 0 ) I("addq", x, "%rdx");
            if( s ) I("sarq", imm(s), "%rdx");
            I("movq", x, "%rax");
            I("sarq", "$63", "%rax");
            I("subq", "%rax", "%rdx");
        } else {
            int l = 0;                                       // 2^(l-1) < d < 2^l
            while( l < 63 && (1ULL << l) < ud ) l++;
            auto fits = [&](int s, int bits) {               // multiplier for x < 2^bits
                const u128 p = static_cast<u128>(1) << (64 + s);
                const u128 q = p / ud + 1;
                return q < (static_cast<u128>(1) << 64) && (q * ud - p) <= (static_cast<u128>(1) << (64 + s - bits))
                    ? static_cast<std::uint64_t>(q) : 0;
            };
            const int bits = static_cast<int>(size * 8);
            int pre = 0, s = 0;
            std::uint64_t m = 0;
            for( s = 0; s < l && ! m; s++ ) m = fits(s, bits);
            if( m ) s--;
            if(! m && ! (ud & 1) ) {                         // even: the zeros are taken out first
                while(! ((ud >> pre) & 1) ) pre++;
                const std::uint64_t odd = ud >> pre;
                for( s = 0; s < l && ! m; s++ ) {
                    const u128 p = static_cast<u128>(1) << (64 + s), q = p / odd + 1;
                    if( q < (static_cast<u128>(1) << 64) && (q * odd - p) <= (static_cast<u128>(1) << (s + pre + 64 - bits)) ) m = static_cast<std::uint64_t>(q);
                }
                if( m ) s--;
            }
            if( m ) {
                if( pre ) {
                    I("movq", x, "%rax");
                    I("shrq", imm(pre), "%rax");
                    I("movabsq", "$" + std::to_string(m), "%rdx");
                    I("mulq", "%rdx");
                } else {
                    I("movabsq", "$" + std::to_string(m), "%rax");
                    I("mulq", x);
                }
                if( s ) I("shrq", imm(s), "%rdx");
            } else {                                         // the multiplier has 65 bits
                const u128 q = (static_cast<u128>(1) << 127) / ud;      // 2^(64+l) / d, without overflow
                const u128 full = (q >> (63 - l)) + 1;
                I("movabsq", "$" + std::to_string(static_cast<std::uint64_t>(full)), "%rax");
                I("mulq", x);
                I("movq", x, "%rax");
                I("subq", "%rdx", "%rax");
                I("shrq", "$1", "%rax");
                I("addq", "%rax", "%rdx");
                I("shrq", imm(l - 1), "%rdx");
            }
        }

        if( rem ) {
            I("imulq", imm(d) + ", %rdx", "%rax");
            if( x != "%rcx" ) I("movq", x, "%rcx");
            I("subq", "%rax", "%rcx");
        }
        Entry r = make_result(op.result);
        put(rem ? RCX : RDX, r);
        vars[op.dst] = r;
        return true;
    }

    void divide(const binary_op_t& op, std::size_t size) {
        const bool sg  = op.op[0] == 's';
        const bool rem = op.op.compare(1, 3, "rem") == 0;
        const int  k   = power_of_two(op.b, size, sg);

        if( k >= 0 && ! sg ) {
            Entry d = make_result(op.result);
            R w = work_reg(d);
            load_as(w, op.a, size, false);
            if(! rem )         { if( k ) I("shrq", imm(k), rn(w, 8)); }
            else if( k <= 31 ) I("andl", "$" + std::to_string(static_cast<std::int32_t>((1LL << k) - 1)), rn(w, 4));
            else               { load_imm(RCX, static_cast<long long>(width_mask(k))); I("andq", "%rcx", rn(w, 8)); }
            put(w, d);
            vars[op.dst] = d;
            return;
        }

        if( k < 0 && op.b.literal && multiply_instead(op, size, sg, rem) ) return;

        if( op.pipelined && ! sg && ! op.b.literal ) { divide_pipelined(op, size); return; }

        load_as(RAX, op.a, size, sg);

        if( k >= 1 && k <= 30 ) {              // signed: round towards zero
            I("cqto");
            I("andl", imm((1LL << k) - 1), "%edx");
            I("addq", "%rdx", "%rax");
            if( rem ) { I("andl", imm((1LL << k) - 1), "%eax"); I("subq", "%rdx", "%rax"); }
            else      I("sarq", imm(k), "%rax");
            Entry d = make_result(op.result);
            put(RAX, d);
            vars[op.dst] = d;
            return;
        }

        std::string b = source(op.b, RCX, size, sg);
        if( b[0] == '$' ) { load_as(RCX, op.b, size, sg); b = "%rcx"; }

        if( sg ) { I("cqto"); I("idivq", b); }
        else     { I("xorl", "%edx", "%edx"); I("divq", b); }

        Entry d = make_result(op.result);
        put(rem ? RDX : RAX, d);
        vars[op.dst] = d;
    }

    void binary_op(binary_op_t op) override {
        static const std::unordered_map<std::string, std::string> simple = {
            { "add", "addq" }, { "sub", "subq" }, { "mul", "imulq" },
            { "and", "andq" }, { "or", "orq" },   { "xor", "xorq" },
        };

        const std::string& o = op.op;
        const std::size_t size = size_of(op.operand);

        if( plan.skip[pc - fn_first] || skipped() ) return;

        if( is_float_op(o) || o == "fgreater" || o == "fsmaller" ) { float_op(op); return; }
        if( is_wide(op.operand) ) { wide_op(op); return; }

        if( o == "sdiv" || o == "srem" || o == "udiv" || o == "urem" ) { divide(op, size); return; }

        if( o == "shl" || o == "shr" || o == "sar" ) {
            if( cpu.bmi2 && ! op.b.literal ) {                // the amount in any register, and the result in another
                const std::string amount = source(op.b, RCX, 8, false, false);
                std::string from = o == "shl" ? "" : source(op.a, RAX, size, o == "sar");
                if( o == "shl" ) {                              // what is over the size goes away in the end
                    const Entry* e = entry(op.a);
                    if( e && ! e->addr && gpr_of(*e) >= 0 ) from = rn(static_cast<R>(e->reg), 8);
                    else { load_operand(RAX, op.a); from = "%rax"; }
                }
                else if( from[0] == '$' ) { load_as(RAX, op.a, size, o == "sar"); from = "%rax"; }
                Entry d = make_result(op.result);
                const R w = work_reg(d);
                I(o + "xq", amount + ", " + from, rn(w, 8));
                put(w, d);
                vars[op.dst] = d;
                return;
            }
            if(! op.b.literal ) load_operand(RCX, op.b);     // before the result overwrites it
            Entry d = make_result(op.result);
            R w = work_reg(d);

            if( o == "shl" ) load_operand(w, op.a);
            else             load_as(w, op.a, size, o == "sar");
            I(o + "q", op.b.literal ? imm(parse_lit(op.b.text) & 63) : "%cl", rn(w, 8));
            put(w, d);
            vars[op.dst] = d;
            return;
        }

        auto it = simple.find(o);
        if( it == simple.end() ) {
            const char* cc = cc_of(o);
            compare(op, size);
            if( fused(pc) ) return;                          // the branch reads the flags

            Entry d = make_result(op.result);
            I(std::string("set") + cc, "%al");
            if( d.reg >= 0 || d.slot_bytes > 1 ) I("movzbl", "%al", "%eax");
            put(RAX, d, true);
            vars[op.dst] = d;
            return;
        }

        if( auto t = plan.triple.find(pc - fn_first); t != plan.triple.end() ) {
            const Entry& a = by_slot[t->second.first];
            Entry d = make_result(op.result);
            R w = work_reg(d), from = a.reg >= 0 ? static_cast<R>(a.reg) : RAX;
            if( a.reg < 0 ) load_slot(RAX, a);
            const long long c = parse_lit(op.b.text);
            I("leaq", std::to_string(o == "add" ? c : -c) + "(" + rn(from, 8) + "," + rn(from, 8) + "," + std::to_string(t->second.second) + ")", rn(w, 8));
            put(w, d);
            vars[op.dst] = d;
            return;
        }

        if( auto k = plan.memory.find(pc - fn_first); k != plan.memory.end() ) {
            Entry d = make_result(op.result);
            R w = work_reg(d);
            std::string m;
            folded(m, k->second);
            if(! in_reg(entry(op.a), w) && m.find(rn(w, 8)) != std::string::npos ) {     // the address needs it
                load_mem(RCX, m, 8, false);
                m = "%rcx";
            }
            load_operand(w, op.a);
            I(it->second, m, rn(w, 8));
            put(w, d);
            vars[op.dst] = d;
            return;
        }

        if( o != "sub" && op.a.literal && ! op.b.literal ) std::swap(op.a, op.b);

        Entry d = make_result(op.result);
        R w = work_reg(d);

        // computing in place must not destroy `b`
        if( in_reg(entry(op.b), w) && ! in_reg(entry(op.a), w) ) {
            if( o != "sub" ) std::swap(op.a, op.b);
            else             w = RAX;
        }

        const Entry* a = entry(op.a);
        const bool a_reg = a && ! a->addr && a->reg >= 0;
        const long long lit = op.b.literal ? parse_lit(op.b.text) : 0;
        const bool small = op.b.literal && fits_imm(lit) && fits_imm(-lit);

        if( o == "mul" && power_of_two(op.b, 8, true) >= 0 ) {
            load_operand(w, op.a);
            if( int k = power_of_two(op.b, 8, true) ) I("shlq", imm(k), rn(w, 8));
        }
        else if( o == "mul" && a_reg && small && (lit == 3 || lit == 5 || lit == 9) ) {
            std::string r = rn(static_cast<R>(a->reg), 8);
            I("leaq", "(" + r + "," + r + "," + std::to_string(lit - 1) + ")", rn(w, 8));
        }
        else if( o == "mul" && small && a_reg ) {
            I("imulq", imm(lit) + ", " + rn(static_cast<R>(a->reg), 8), rn(w, 8));
        }
        else if( a_reg && a->reg != w && (o == "add" || o == "sub") && small ) {
            I("leaq", std::to_string(o == "add" ? lit : -lit) + "(" + rn(static_cast<R>(a->reg), 8) + ")", rn(w, 8));
        }
        else if( a_reg && a->reg != w && o == "add" && entry(op.b) && ! entry(op.b)->addr && entry(op.b)->reg >= 0 ) {
            I("leaq", "(" + rn(static_cast<R>(a->reg), 8) + "," + rn(static_cast<R>(entry(op.b)->reg), 8) + ")", rn(w, 8));
        }
        else {
            load_operand(w, op.a);

            std::string b;
            const Entry* e = entry(op.b);
            if( small )                                          b = imm(lit);
            else if( e && ! e->addr && e->reg >= 0 )             b = rn(static_cast<R>(e->reg), 8);
            else if( e && ! e->addr && size_of(e->type) == 8 )   b = mem(e->off);
            else { load_operand(RCX, op.b); b = "%rcx"; }
            I(it->second, b, rn(w, 8));
        }

        put(w, d);
        vars[op.dst] = d;
    }

    // Goes to `otherwise` if this processor has no AVX2. It's asked once in each run.
    void with_avx2(const std::string& otherwise) {
        if( cpu.avx2 ) return;
        const std::string known = local_label("_known"), ask = local_label("_ask");
        uses_avx2 = true;
        I("cmpb", "$1", ".LVcpu(%rip)");
        I("jne", ask);
        put_label(known);
        cold(ask);
        I("cmpb", "$0", ".LVcpu(%rip)");
        I("jne", otherwise);
        I("call", ".LVdetect");
        I("cmpb", "$1", ".LVcpu(%rip)");
        I("jne", otherwise);
        warm(known);
    }

    // x / d with `divsd`: exact for numbers of 52 bits, as the error is smaller than 1 / d
    void divide_pipelined(const binary_op_t& op, std::size_t size) {
        const std::string slow = local_label("_slow"), done = local_label("_done");
        load_as(RAX, op.a, size, false);
        load_as(RCX, op.b, size, false);
        if( size == 8 ) {
            I("movq", "%rax", "%rdx");
            I("orq", "%rcx", "%rdx");
            I("shrq", "$52", "%rdx");
            I("jnz", slow);
        }
        I("testq", "%rcx", "%rcx");                             // `div` is the one that fails
        I("jz", slow);
        I("xorps", "%xmm0", "%xmm0");
        I("xorps", "%xmm1", "%xmm1");
        I("cvtsi2sdq", "%rax", "%xmm0");
        I("cvtsi2sdq", "%rcx", "%xmm1");
        I("divsd", "%xmm1", "%xmm0");
        I("cvttsd2siq", "%xmm0", "%rdx");
        if( op.op == "urem" ) {
            I("imulq", "%rcx", "%rdx");
            I("subq", "%rdx", "%rax");
        }
        else I("movq", "%rdx", "%rax");
        put_label(done);
        cold(slow);
        I("xorl", "%edx", "%edx");
        I("divq", "%rcx");
        if( op.op == "urem" ) I("movq", "%rdx", "%rax");
        warm(done);
        Entry d = make_result(op.result);
        put(RAX, d);
        vars[op.dst] = d;
    }

    void vdiv_op(vdiv_op_t op) override {
        fload(1, op.b, op.type);
        I("unpcklpd", xn(fvalue(op.d, op.type, 2)), "%xmm1");
        fload(0, op.a, op.type);
        const bool same = op.a.text == op.c.text && op.a.literal == op.c.literal;
        I("unpcklpd", same ? "%xmm0" : xn(fvalue(op.c, op.type, 2)), "%xmm0");
        I("divpd", "%xmm1", "%xmm0");
        Entry d = make_result(op.type);
        fput(0, d);
        vars[op.dst] = d;
    }

    void vreverse_op(vreverse_op_t op) override {
        const std::string l = ".LV" + std::to_string(func) + "_" + std::to_string(pc), end = l + "_end";
        load_operand(RDX, op.low);
        load_operand(RCX, op.high);
        I("xorl", "%eax", "%eax");
        const long long size = static_cast<long long>(op.size);
        I("leaq", imm(size - 32).substr(1) + "(%rcx)", "%rcx");         // the last 32 bytes
        I("leaq", "32(%rdx)", "%r10");
        I("cmpq", "%r10", "%rcx");
        I("jb", end);
        with_avx2(end);
        if( op.size <= 2 ) {
            std::string bytes;
            for( int k = 0; k < 32; k++ ) bytes.push_back(static_cast<char>(op.size == 1 ? 15 - k % 16 : (14 - k % 16 / 2 * 2) + k % 2));
            I("vmovdqu", data_label(bytes) + "(%rip)", "%ymm2");
        }
        auto turned = [&](const std::string& m, const std::string& y) {
            if( op.size == 8 ) { I("vpermq", "$0x1b, " + m, y); return; }
            I("vpermq", "$0x4e, " + m, y);
            if( op.size == 4 ) I("vpshufd", "$0x1b, " + y, y);
            else               I("vpshufb", "%ymm2, " + y, y);
        };
        into = false;
        emit(".p2align 5\n%s:\n", c(l));
        into = true;
        turned("(%rdx)", "%ymm0");
        turned("(%rcx)", "%ymm1");
        I("vmovdqu", "%ymm1", "(%rdx)");
        I("vmovdqu", "%ymm0", "(%rcx)");
        I("addq", imm(32 / size), "%rax");
        I("addq", "$32", "%rdx");
        I("subq", "$32", "%rcx");
        I("leaq", "32(%rdx)", "%r10");
        I("cmpq", "%r10", "%rcx");
        I("jae", l);
        I("vzeroupper");
        put_label(end);
        Entry d = make_result(op.type);
        put(RAX, d);
        vars[op.dst] = d;
    }

    void prefetch_op(prefetch_op_t op) override {
        std::string m;
        if(! folded(m) ) { load_operand(RAX, Operand{ op.src, false }); m = "(%rax)"; }
        I("prefetcht0", m);
    }

    void vtotal_op(vtotal_op_t op) override {                   // right after vmap_op
        Entry d = make_result(op.type);
        from_xmm(op.at, RAX, size_of(op.type));
        if( op.flipped ) I("btcq", "$63", "%rax");
        put(RAX, d);
        vars[op.dst] = d;
    }

    void vhigh_op(vhigh_op_t op) override {                     // right after vdiv_op: xmm0 still has both
        Entry d = make_result(op.type);
        I("unpckhpd", "%xmm0", "%xmm0");
        fput(0, d);
        vars[op.dst] = d;
    }

    void vshift_op(vshift_op_t op) override {
        const std::string l = ".LV" + std::to_string(func) + "_" + std::to_string(pc), end = l + "_end";
        const bool wide = op.size == 8, more = op.test.substr(1) == "gt", sg = op.test[0] == 's';
        const std::string q = wide ? "q" : "d";
        load_operand(R10, op.limit);
        load_operand(RDX, op.from);
        I("movq", "%r10", "%xmm1");
        std::string count = source(op.count, RCX, 8, false);
        if( count[0] == '$' ) { load_operand(RCX, op.count); count = "%rcx"; }
        I("movq", count, "%xmm0");
        I("xorl", "%eax", "%eax");
        I("movq", "%xmm0", "%rcx");                             // how many are left
        const int turn = wide ? 4 : 8;
        I("cmpq", imm(turn), "%rcx");
        I("jb", end);
        with_avx2(end);
        I("vpbroadcast" + q, "%xmm1", "%ymm1");
        if(! sg ) {                                             // as signed: with the highest bit changed
            I("vpcmpeqd", "%ymm2, %ymm2", "%ymm2");
            I("vpsll" + q, wide ? "$63, %ymm2" : "$31, %ymm2", "%ymm2");
            I("vpxor", "%ymm2, %ymm1", "%ymm1");
        }
        const std::string first = std::to_string(-32 + static_cast<int>(op.size)) + "(%rdx)", place = std::to_string(-32 + 2 * static_cast<int>(op.size)) + "(%rdx)";
        into = false;
        emit(".p2align 5\n%s:\n", c(l));
        into = true;
        I("movl", "%edx", "%r10d");                             // they start in the page of the last one?
        I("andl", "$4095", "%r10d");
        I("cmpl", imm(32 - static_cast<int>(op.size)), "%r10d");
        I("jb", l + "_edge");
        I("vmovdqu", first, "%ymm0");
        std::string value = "%ymm0";
        if(! sg ) { I("vpxor", "%ymm2, %ymm0", "%ymm3"); value = "%ymm3"; }
        I("vpcmpgt" + q, more ? "%ymm1, " + value : value + ", %ymm1", "%ymm3");
        I("vpmovmskb", "%ymm3", "%r10d");
        I("cmpl", "$-1", "%r10d");
        I("jne", l + "_out");
        I("vmovdqu", "%ymm0", place);
        I("subq", "$32", "%rdx");
        I("addq", imm(turn), "%rax");
        I("subq", imm(turn), "%rcx");
        I("cmpq", imm(turn), "%rcx");
        I("jae", l);
        put_label(l + "_out");
        I("vzeroupper");
        put_label(end);
        cold(l + "_edge");                                      // only one of them
        I(wide ? "vmovq" : "vmovd", "(%rdx)", "%xmm0");
        value = "%xmm0";
        if(! sg ) { I("vpxor", "%xmm2, %xmm0", "%xmm3"); value = "%xmm3"; }
        I("vpcmpgt" + q, more ? "%xmm1, " + value : value + ", %xmm1", "%xmm3");
        I("vpmovmskb", "%xmm3", "%r10d");
        I("testl", "$1", "%r10d");
        I("jz", l + "_out");
        I(wide ? "vmovq" : "vmovd", "%xmm0", std::to_string(op.size) + "(%rdx)");
        I("subq", imm(static_cast<long long>(op.size)), "%rdx");
        I("addq", "$1", "%rax");
        I("subq", "$1", "%rcx");
        I("cmpq", imm(turn), "%rcx");
        I("jae", l);
        warm(l + "_out");
        Entry d = make_result(op.type);
        put(RAX, d);
        vars[op.dst] = d;
    }

    void vscan_op(vscan_op_t op) override {
        const std::string l = ".LV" + std::to_string(func) + "_" + std::to_string(pc);
        const std::string one = op.size == 1 ? "b" : op.size == 2 ? "w" : "l", lanes = op.size == 1 ? "b" : op.size == 2 ? "w" : "d";
        static constexpr R homes[] = { RDX, R10 };
        const bool wide = cpu.avx2;                             // 32 bytes in each turn, and not 16
        const long long turn = wide ? 32 : 16;
        auto reg_of = [&](int k) { return (wide ? "%ymm" : "%xmm") + std::to_string(k); };
        // a = a op b
        auto both = [&](const std::string& what, int b, int a) { if( wide ) I("v" + what, reg_of(b) + ", " + reg_of(a), reg_of(a)); else I(what, reg_of(b), reg_of(a)); };
        std::vector<std::string> at;                            // of each pointer: its number in this turn
        std::vector<std::string> reg;
        for( std::size_t k = 0; k < op.pointers.size(); k++ ) {
            reg.push_back(source(op.pointers[k], homes[k], 8, false, false));
            if( reg.back()[0] == '$' ) { load_operand(homes[k], op.pointers[k]); reg.back() = rn(homes[k], 8); }
            at.push_back("(" + reg.back() + ",%rax)");
        }
        std::string limit;
        if( op.bounded ) limit = op.limit.literal ? imm(parse_lit(op.limit.text)) : source(op.limit, RCX, 8, false);
        // the tests that want the same number go first: what goes on is all of them, and not the others
        auto tests = op.tests;
        std::stable_sort(tests.begin(), tests.end(), [](const auto& a, const auto& b) { return a.equal > b.equal; });
        const bool wants = tests[0].equal;

        I("xorl", "%eax", "%eax");
        into = false;
        emit(".p2align 4\n%s:\n", c(l));
        into = true;
        for( const auto& r : reg ) {                            // `turn` bytes that end in the same page?
            I("leaq", "(" + r + ",%rax)", "%rcx");
            I("andl", "$4095", "%ecx");
            I("cmpl", imm(4096 - turn), "%ecx");
            I("ja", l + "_edge");
        }
        for( std::size_t k = 0; k < tests.size(); k++ ) {
            const auto& t = tests[k];
            const int x = k ? 1 : 0;
            const char* load = wide ? "vmovdqu" : "movdqu";
            I(load, at[static_cast<std::size_t>(t.a)], reg_of(x));
            if( t.b >= 0 )            I(load, at[static_cast<std::size_t>(t.b)], reg_of(2));
            else if( t.number == 0 )  both("pxor", 2, 2);
            else {
                std::string bytes;
                for( long long b = 0; b < turn; b++ ) bytes.push_back(static_cast<char>(t.number >> (8 * (static_cast<std::size_t>(b) % op.size))));
                I(load, data_label(bytes) + "(%rip)", reg_of(2));
            }
            both("pcmpeq" + lanes, 2, x);
            if(! k ) continue;
            if(! wants )       both("por", 1, 0);
            else if( t.equal ) both("pand", 1, 0);
            else { both("pandn", 0, 1); I(wide ? "vmovdqa" : "movdqa", reg_of(1), reg_of(0)); }
        }
        I(wide ? "vpmovmskb" : "pmovmskb", reg_of(0), "%ecx");
        if( wants ) I("xorl", wide ? "$-1" : "$65535", "%ecx");
        else        I("testl", "%ecx", "%ecx");
        I("jnz", l + "_found");
        I("addq", imm(turn), "%rax");
        auto again = [&] {
            if(! op.bounded ) { I("jmp", l); return; }
            I("cmpq", limit, "%rax");
            I("jb", l);
            I("jmp", l + "_end");
        };
        again();
        put_label(l + "_edge");                                 // one number, in the order of the program
        for( const auto& t : op.tests ) {
            const std::string x = op.size == 1 ? "%cl" : op.size == 2 ? "%cx" : "%ecx";
            I("mov" + one, at[static_cast<std::size_t>(t.a)], x);
            I("cmp" + one, t.b >= 0 ? at[static_cast<std::size_t>(t.b)] : imm(static_cast<long long>(t.number)), x);
            I(t.equal ? "jne" : "je", l + "_end");
        }
        I("addq", imm(static_cast<long long>(op.size)), "%rax");
        again();
        put_label(l + "_found");
        I("bsfl", "%ecx", "%ecx");
        I("addq", "%rcx", "%rax");
        put_label(l + "_end");
        if( wide ) I("vzeroupper");
        if( op.bounded ) {
            if( limit[0] == '$' ) { load_operand(RCX, op.limit); limit = "%rcx"; }
            I("cmpq", limit, "%rax");
            I("cmovaq", limit, "%rax");
        }
        if( op.size > 1 ) I("shrq", op.size == 2 ? "$1" : "$2", "%rax");
        Entry d = make_result(op.type);
        put(RAX, d);
        vars[op.dst] = d;
    }

    void vsum_op(vsum_op_t op) override {
        const std::string l = ".LV" + std::to_string(func) + "_" + std::to_string(pc);
        load_operand(RDX, op.ptr);
        load_operand(RCX, op.count);
        if( abi().vmap_registers ) {
            I("cmpq", "$32", "%rcx");
            I("jb", l + "_sse");
            with_avx2(l + "_sse");
            I("vpxor", "%xmm0, %xmm0", "%xmm0");
            for( const char* x : { "%xmm1", "%xmm3", "%xmm4" } ) I("vpxor", std::string(x) + ", " + x, x);
            I("leaq", "(%rdx,%rcx,8)", "%rcx");
            auto single = [&] {
                I("vmovq", "(%rdx)", "%xmm2");
                I("vpaddq", "%ymm2, %ymm0", "%ymm0");
                I("addq", "$8", "%rdx");
            };
            put_label(l + "_align");
            I("testb", "$31", "%dl");
            I("jz", l + "_ready");
            I("testb", "$7", "%dl");                            // it never will be
            I("jnz", l + "_ready");
            single();
            I("jmp", l + "_align");
            put_label(l + "_ready");
            I("leaq", "-128(%rcx)", "%rax");
            into = false;
            emit(".p2align 5\n%s_wide:\n", c(l));
            into = true;
            I("vpaddq", "(%rdx), %ymm0", "%ymm0");
            I("vpaddq", "32(%rdx), %ymm1", "%ymm1");
            I("vpaddq", "64(%rdx), %ymm3", "%ymm3");
            I("vpaddq", "96(%rdx), %ymm4", "%ymm4");
            I("addq", "$128", "%rdx");
            I("cmpq", "%rax", "%rdx");
            I("jbe", l + "_wide");
            put_label(l + "_tail");
            I("cmpq", "%rcx", "%rdx");
            I("je", l + "_fold");
            single();
            I("jmp", l + "_tail");
            put_label(l + "_fold");
            for( const char* y : { "%ymm1", "%ymm3", "%ymm4" } ) I("vpaddq", std::string(y) + ", %ymm0", "%ymm0");
            I("vextracti128", "$1, %ymm0", "%xmm1");
            I("vpaddq", "%xmm1, %xmm0", "%xmm0");
            I("vpunpckhqdq", "%xmm0, %xmm0", "%xmm1");
            I("vpaddq", "%xmm1, %xmm0", "%xmm0");
            I("vmovq", "%xmm0", "%rax");
            I("vzeroupper");
            I("jmp", l + "_done");
            put_label(l + "_sse");
        }
        for( const char* x : { "%xmm0", "%xmm1", "%xmm2", "%xmm3" } ) I("pxor", x, x);
        I("leaq", "(%rdx,%rcx,8)", "%rcx");
        I("cmpq", "%rcx", "%rdx");
        I("je", l + "_end");

        // 8 bytes off: the first and the last number on their own leave aligned pairs in the middle
        I("movl", "%edx", "%eax");
        I("andl", "$15", "%eax");
        I("cmpl", "$8", "%eax");
        I("jne", l);
        I("movq", "(%rdx)", "%xmm0");
        I("movq", "-8(%rcx)", "%xmm1");
        I("addq", "$8", "%rdx");
        I("subq", "$56", "%rcx");
        I("cmpq", "%rcx", "%rdx");
        I("je", l + "_rest");
        into = false;
        emit(".p2align 5\n%s_pairs:\n", c(l));
        into = true;
        for( int k = 0; k < 4; k++ ) I("paddq", std::to_string(16 * k) + "(%rdx)", "%xmm" + std::to_string(k));
        I("addq", "$64", "%rdx");
        I("cmpq", "%rcx", "%rdx");
        I("jne", l + "_pairs");
        into = false;
        emit("%s_rest:\n", c(l));
        into = true;
        for( int k = 0; k < 3; k++ ) I("paddq", std::to_string(16 * k) + "(%rdx)", "%xmm" + std::to_string(k));
        I("jmp", l + "_end");
        into = false;
        emit(".p2align 4\n%s:\n", c(l));
        into = true;
        for( int k = 0; k < 4; k++ ) {
            const std::string tmp = "%xmm" + std::to_string(4 + k % abi().vsum_temps);
            I("movdqu", std::to_string(16 * k) + "(%rdx)", tmp);
            I("paddq", tmp, "%xmm" + std::to_string(k));
        }
        I("addq", "$64", "%rdx");
        I("cmpq", "%rcx", "%rdx");
        I("jne", l);
        into = false;
        emit("%s_end:\n", c(l));
        into = true;
        I("paddq", "%xmm1", "%xmm0");
        I("paddq", "%xmm3", "%xmm2");
        I("paddq", "%xmm2", "%xmm0");
        I("movhlps", "%xmm0", "%xmm1");
        I("paddq", "%xmm1", "%xmm0");
        I("movq", "%xmm0", "%rax");
        put_label(l + "_done");
        Entry d = make_result(op.type);
        put(RAX, d);
        vars[op.dst] = d;
    }

    // `map_vectors`: the loop of `op.steps`, that ends with the new index in rcx
    // Every operand goes to the stack first. rcx: the index of the first lane, rdx: the limit, r8: where base[index] is
    void count_op(count_op_t op) override {
        load_operand(RAX, op.value);
        auto where = [&](const Operand& o, R r) { const Entry* e = entry(o); if( e && ! e->addr && gpr_of(*e) >= 0 ) return rn(static_cast<R>(e->reg), 8); load_operand(r, o); return rn(r, 8); };
        const std::string a = where(op.a, RCX), b = where(op.b, RDX);
        I("cmpq", b, a);
        I("adcq", "$0", "%rax");
        Entry d = make_result(op.type);
        put(RAX, d);
        vars[op.dst] = d;
    }

    // The copies between registers that aren't needed: with less registers, two groups can be done at the same time
    static void tidy(vlanes_op_t& op) {
        auto& s = op.steps;
        auto ends = [](const lane_step& x) { return x.jumps() || x.tests() || x.op == "any"; };
        auto reads = [](const lane_step& x, int r) { return ((x.one() || x.tests()) && x.a == r) || ((x.two() || x.tests()) && x.b == r) || (x.three() && x.c == r); };
        auto rename = [](lane_step& x, int from, int to) {
            if( (x.one() || x.tests()) && x.a == from ) x.a = to;
            if( (x.two() || x.tests()) && x.b == from ) x.b = to;
            if( x.three() && x.c == from ) x.c = to;
        };
        auto kept = [&](int r) { bool is = r == op.small_at; for( const auto& t : op.totals ) is |= t.at == r; return is; };
        for( bool again = true; again; ) {
            again = false;
            for( std::size_t q = 0; q < s.size() && ! again; q++ ) {
                if( s[q].op != "vmovdqu" || s[q].a < 0 ) continue;
                const int to = s[q].dst, from = s[q].a;
                if( to == from ) { s.erase(s.begin() + static_cast<long>(q)); again = true; break; }

                // who reads the copy reads the original, while neither changes
                if(! kept(to) ) {
                    std::size_t last = q + 1;
                    while( last < s.size() && ! ends(s[last]) && ! (s[last].writes() && (s[last].dst == to || s[last].dst == from)) ) last++;
                    if( last < s.size() && ! ends(s[last]) ) last++;            // this one still reads what was there
                    bool all = true;
                    for( std::size_t k = 0; k < s.size(); k++ ) all &= (k > q && k < last) || ! reads(s[k], to);
                    if( all ) {
                        for( std::size_t k = q + 1; k < last; k++ ) rename(s[k], to, from);
                        s.erase(s.begin() + static_cast<long>(q));
                        again = true;
                        break;
                    }
                }

                // what is only made to be copied is made there
                if( kept(from) ) continue;
                std::size_t p = q;
                bool fine = false;
                while( p-- > 0 && ! ends(s[p]) ) {
                    if( s[p].writes() && s[p].dst == from ) { fine = true; break; }
                    if( reads(s[p], to) || (s[p].writes() && s[p].dst == to) ) break;
                }
                if(! fine ) continue;
                for( std::size_t k = 0; k < s.size(); k++ ) fine &= (k > p && k <= q) || ! reads(s[k], from);
                if(! fine ) continue;
                s[p].dst = to;
                for( std::size_t k = p + 1; k < q; k++ ) rename(s[k], from, to);
                s.erase(s.begin() + static_cast<long>(q));
                again = true;
            }
        }
    }

    void vlanes_op(vlanes_op_t op) override {
        tidy(op);
        const std::string l = ".LL" + std::to_string(func) + "_" + std::to_string(pc), done = l + "_done", out = l + "_out";
        auto yn = [](int x) { return "%ymm" + std::to_string(x); };
        auto all = [&](std::uint64_t v) {
            std::string bytes;
            for( std::size_t k = 0; k < 32; k++ ) bytes.push_back(static_cast<char>(v >> (8 * (k % 8))));
            return data_label(bytes) + "(%rip)";
        };
        auto keep = [&](const Operand& o, std::size_t bytes) { const long at = alloca_bytes(bytes, 8); load_operand(RAX, o); I("movq", "%rax", mem(at)); return at; };

        const long index = keep(op.index, 8), limit = keep(op.limit, 8), base = op.writes ? keep(op.base, 8) : 0;
        std::vector<long> starts, slots;
        for( const auto& t : op.totals ) starts.push_back(t.extreme ? keep(t.start, 8) : 0);
        for( const auto& p : op.pool )   slots.push_back(p.fixed ? keep(p.value, 32) : 0);
        for( std::size_t k = 0; k < op.totals.size(); k++ ) {
            if( op.totals[k].extreme ) I("movq", mem(starts[k]), xn(op.totals[k].at));
            else I("pxor", xn(op.totals[k].at), xn(op.totals[k].at));
        }
        I("movq", mem(index), "%rcx");
        I("movq", mem(limit), "%rdx");
        if(! op.search ) {
        I("cmpq", "%rdx", "%rcx");                              // are there four turns?
        I(op.equal ? (op.is_signed ? "jg" : "ja") : (op.is_signed ? "jge" : "jae"), done);
        I("movq", "%rdx", "%rax");
        I("subq", "%rcx", "%rax");
        const std::string needs = imm(3 * op.by + (op.equal ? 0 : 1));
        I("cmpq", needs, "%rax");
        I("jb", done);
        I("subq", needs, "%rdx");                               // the last index that has them
        }
        with_avx2(done);
        for( const auto& t : op.totals ) if( t.extreme ) I("vpbroadcastq", xn(t.at), yn(t.at));
        for( std::size_t k = 0; k < op.pool.size(); k++ ) if( op.pool[k].fixed ) {
            if( op.pool[k].small ) {
                I("movq", mem(slots[k]), "%rax");
                I("movq", "%rax", "%r10");
                I("shrq", "$52", "%r10");
                I("jnz", out);
                I("vcvtsi2sdq", "%rax, %xmm0", "%xmm0");
                I("vmovsd", "%xmm0", mem(slots[k]));
            }
            I("vbroadcastsd", mem(slots[k]), "%ymm0");
            I("vmovdqu", "%ymm0", mem(slots[k]));
        }
        if( op.writes ) I("movq", mem(base), "%rsi");
        const long window = op.writes ? alloca_bytes(32, 8) : 0;

        auto src = [&](int r) {
            if( r >= 0 ) return yn(r);
            const auto k = static_cast<std::size_t>(-r - 1);
            return op.pool[k].fixed ? mem(slots[k]) : all(op.pool[k].number);
        };
        auto first_lane = [&](int r, const char* to) {
            if( r >= 0 ) { I("vmovq", xn(r), to); return; }
            const auto k = static_cast<std::size_t>(-r - 1);
            I("movq", op.pool[k].fixed ? mem(slots[k]) : all(op.pool[k].number), to);
        };
        // With two groups at the same time (`pair`) the names are others, and a group that can't be done leaves to the loop of one
        std::string names = l, leave = out;
        bool pair = false;
        auto place = [&](long long number) { return names + "_" + std::to_string(number); };
        auto align = [&](const std::string& name) { into = false; emit(".p2align 5\n%s:\n", c(name)); into = true; };
        // `bytes` from rax are read: not if the store of this group touches them
        auto apart = [&](long long bytes) {
            if( ! op.writes ) return;
            I("leaq", std::to_string(bytes - 1) + "(%rax)", "%r10");
            I("subq", "%r8", "%r10");
            I("cmpq", imm(bytes + (pair ? 63 : 31)), "%r10");
            I("jb", leave);
        };

        std::vector<bool> of_floats(16, false);
        bool counts = false;
        for( const auto& st : op.steps ) counts |= st.op == "any";
        if( counts ) { I("movl", "$64", "%edi"); I("movl", "$256", "%r9d"); }
        if( op.small_at >= 0 ) {
            std::string bytes;
            for( long long k = 0; k < 4; k++ ) { const double d = static_cast<double>(k * op.by); bytes.append(reinterpret_cast<const char*>(&d), 8); }
            I("vcvtsi2sdq", "%rcx, %xmm0", "%xmm0");
            I("vbroadcastsd", "%xmm0", "%ymm0");
            I("vaddpd", data_label(bytes) + "(%rip), %ymm0", yn(op.small_at));
        }
        // A step of the group that begins at the index, or of the one after it
        auto one_step = [&](const lane_step& st, bool second) {
            const std::string& o = st.op;
            if( o == "label" )      align(place(st.number));
            else if( o == "jump" )  I("jmp", place(st.number));
            else if( o == "any" ) {
                I("vmovmskpd", yn(st.a), "%eax");
                I("addl", "$1", "%edi");
                I("popcntl", "%eax", "%r10d");
                I("addq", "%r10", "%r9");
                I("testl", "%eax", "%eax");
                I("jnz", place(st.number));
            }
            else if( st.tests() ) {
                static const std::unordered_map<std::string, std::pair<const char*, const char*>> cc = {
                    { "eq", { "je", "jne" } },  { "ne", { "jne", "je" } },
                    { "slt", { "jl", "jge" } }, { "sle", { "jle", "jg" } }, { "sgt", { "jg", "jle" } }, { "sge", { "jge", "jl" } },
                    { "ult", { "jb", "jae" } }, { "ule", { "jbe", "ja" } }, { "ugt", { "ja", "jbe" } }, { "uge", { "jae", "jb" } } };
                const auto& how = cc.at(o.substr(o.find(' ') + 1));
                first_lane(st.a, "%rax");
                first_lane(st.b, "%r10");
                I("cmpq", "%r10", "%rax");
                I(o[0] == 'i' ? how.first : how.second, place(st.number));
            }
            else if( o == "index" ) {
                std::string bytes;
                for( long long k = 0; k < 4; k++ ) for( int b = 0; b < 8; b++ ) bytes.push_back(static_cast<char>(((second ? k + 4 : k) * op.by) >> (8 * b)));
                I("vmovq", "%rcx", "%xmm0");
                I("vpbroadcastq", "%xmm0", "%ymm0");
                I("vpaddq", data_label(bytes) + "(%rip), %ymm0", yn(st.dst));
            }
            else if( o == "blend" )   I(st.a >= 0 && of_floats[static_cast<std::size_t>(st.a)] ? "vblendvpd" : "vpblendvb", yn(st.b) + ", " + src(st.a) + ", " + yn(st.c), yn(st.dst));
            else if( o == "vmovdqu" ) { if( st.dst != st.a ) I(st.a >= 0 ? "vmovdqa" : "vmovdqu", src(st.a), yn(st.dst)); }
            else if( o == "vpsllq" && st.number == 1 ) I("vpaddq", yn(st.a) + ", " + yn(st.a), yn(st.dst));
            else if( o == "vpsllq" || o == "vpsrlq" ) I(o, imm(st.number) + ", " + yn(st.a), yn(st.dst));
            else if( o == "vcmppd" )  I(o, imm(st.number) + ", " + src(st.b) + ", " + yn(st.a), yn(st.dst));
            else if( o == "mul" ) {                             // the low 64 bits, with products of 32
                I("vpsrlq", "$32, " + yn(st.a), "%ymm0");
                I("vpmuludq", src(st.b) + ", %ymm0", "%ymm0");
                if( st.b >= 0 ) I("vpsrlq", "$32, " + yn(st.b), "%ymm1");
                else            { I("vmovdqu", src(st.b), "%ymm1"); I("vpsrlq", "$32, %ymm1", "%ymm1"); }
                I("vpmuludq", "%ymm1, " + yn(st.a), "%ymm1");
                I("vpaddq", "%ymm1, %ymm0", "%ymm0");
                I("vpsllq", "$32, %ymm0", "%ymm0");
                I("vpmuludq", src(st.b) + ", " + yn(st.a), "%ymm1");
                I("vpaddq", "%ymm1, %ymm0", yn(st.dst));
            }
            else if( o == "unsigned" || o == "signed" ) {       // the two halves are exact, and only their sum is rounded
                const bool sign = o == "signed";
                I("vpsrlq", "$32, " + yn(st.a), "%ymm0");
                I("vpxor", all(sign ? 0x4530000080000000ULL : 0x4530000000000000ULL) + ", %ymm0", "%ymm0");
                I("vpblendd", "$0xaa, " + all(0x4330000000000000ULL) + ", " + yn(st.a), "%ymm1");
                I("vsubpd", all(sign ? 0x4530000080100000ULL : 0x4530000000100000ULL) + ", %ymm0", "%ymm0");
                I("vaddpd", "%ymm1, %ymm0", yn(st.dst));
            }
            else if( o == "load" )  { first_lane(st.a, "%rax"); apart(8);  I("vbroadcastsd", "(%rax)", yn(st.dst)); }
            else if( o == "row" )   { first_lane(st.a, "%rax"); apart(32); I("vmovdqu", "(%rax)", yn(st.dst)); }
            else if( o == "gather" ) {
                if( op.writes ) {                               // address - r8 + 7 < 39, in any lane
                    I("vpsubq", mem(window) + ", " + yn(st.a), "%ymm0");
                    I("vpaddq", all(7) + ", %ymm0", "%ymm0");
                    I("vpxor", all(1ULL << 63) + ", %ymm0", "%ymm0");
                    I("vmovdqu", all((1ULL << 63) + 39), "%ymm1");
                    I("vpcmpgtq", "%ymm0, %ymm1", "%ymm0");
                    I("vptest", "%ymm0", "%ymm0");
                    I("jnz", leave);
                }
                I("vextracti128", "$1, " + yn(st.a), "%xmm1");
                I("vmovq", xn(st.a), "%rax");
                I("vpextrq", "$1, " + xn(st.a), "%r10");
                I("vmovsd", "(%rax)", "%xmm0");
                I("vmovhpd", "(%r10), %xmm0", "%xmm0");
                I("vmovq", "%xmm1", "%rax");
                I("vpextrq", "$1, %xmm1", "%r10");
                I("vmovsd", "(%rax)", "%xmm1");
                I("vmovhpd", "(%r10), %xmm1", "%xmm1");
                I("vinsertf128", "$1, %xmm1, %ymm0", yn(st.dst));
            }
            else if( o == "store" ) I("vmovdqu", yn(st.a), second ? "32(%r8)" : "(%r8)");
            else if( o == "leave" ) { I("vptest", yn(st.a), yn(st.a)); I("jnz", leave); }
            else if( o == "smallindex" ) {}                     // it's `small_at`
            else if( o == "small" ) {
                I("vpsrlq", "$52, " + yn(st.a), "%ymm0");
                I("vptest", src(st.c), "%ymm0");
                I("jnz", leave);
                I("vpor", all(0x4330000000000000ULL) + ", " + yn(st.a), "%ymm0");      // 2^52 + a
                I("vsubpd", all(0x4330000000000000ULL) + ", %ymm0", yn(st.dst));
            }
            else if( o == "whole" ) {
                I("vaddpd", all(0x4330000000000000ULL) + ", " + yn(st.a), "%ymm0");
                I("vpxor", all(0x4330000000000000ULL) + ", %ymm0", yn(st.dst));
            }
            else if( o == "nonzero" ) {                         // the loop below does what the program says
                I("vpcmpeqq", all(0) + ", " + yn(st.a), "%ymm0");
                I("vptest", src(st.c), "%ymm0");
                I("jnz", leave);
            }
            else if( o == "rem" || o == "quot" ) {
                I("vdivpd", src(st.b) + ", " + yn(st.a), "%ymm1");
                I("vroundpd", "$3, %ymm1", o == "quot" ? yn(st.dst) : "%ymm1");
                if( o == "rem" ) { I("vmulpd", src(st.b) + ", %ymm1", "%ymm1"); I("vsubpd", "%ymm1, " + yn(st.a), yn(st.dst)); }
            }
            else if( o == "near" ) {                            // with an inverse a bit smaller: the quotient is right, or one less
                const double m = static_cast<double>(st.number), inverse = std::nextafter(std::nextafter(1.0 / m, 0.0), 0.0);
                std::uint64_t mb = 0, ib = 0;
                std::memcpy(&mb, &m, 8); std::memcpy(&ib, &inverse, 8);
                I("vmulpd", all(ib) + ", " + yn(st.a), "%ymm1");
                I("vroundpd", "$3, %ymm1", "%ymm1");
                I("vmulpd", all(mb) + ", %ymm1", "%ymm1");
                I("vsubpd", "%ymm1, " + yn(st.a), "%ymm0");
                I("vsubpd", all(mb) + ", %ymm0", "%ymm1");
                I("vblendvpd", "%ymm1, %ymm0, %ymm1", yn(st.dst));                      // less than 0: the one before
            }
            else I(o, src(st.b) + ", " + yn(st.a), yn(st.dst));

            if( st.writes() )                                   // there are two kinds of blend, and the wrong one takes longer
                of_floats[static_cast<std::size_t>(st.dst)] = o.size() == 6 && o.substr(4) == "pd" ? true
                    : o == "signed" || o == "unsigned" || o == "small" || o == "smallindex" || o == "rem" || o == "quot" || o == "near" || ((o == "blend" || o == "vmovdqu") && st.a >= 0 && of_floats[static_cast<std::size_t>(st.a)]);
        };

        // Two groups at the same time: a loop inside waits for each result before the next turn, and the processor has
        // room for the other group there. A group that ended stays as it is, as a lane does.
        std::vector<int> other(16, -1);
        bool pairs = counts && ! op.search && (! op.writes || op.by == 1);
        if( pairs ) {
            std::set<int> used;
            auto use = [&](int x) { if( x >= 0 ) used.insert(x); };
            for( const auto& st : op.steps ) {
                pairs &= ! (op.writes && st.op == "gather");
                if( st.writes() ) use(st.dst);
                if( st.one() || st.tests() )   use(st.a);
                if( st.two() || st.tests() )   use(st.b);
                if( st.three() ) use(st.c);
            }
            if( op.small_at >= 0 ) use(op.small_at);
            for( const auto& t : op.totals ) { use(t.at); pairs &= ! t.extreme; }
            int next = 2;
            for( int x : used ) {
                pairs &= x > 1;
                while( next < 16 && used.count(next) ) next++;
                if( next >= 16 ) { pairs = false; break; }
                other[static_cast<std::size_t>(x)] = next++;
            }
        }
        if( pairs ) {
            const std::string both = l + "_pair", alone = l + "_alone";
            auto to = [&](int x) { return x >= 0 ? other[static_cast<std::size_t>(x)] : x; };
            for( const auto& t : op.totals ) I("vpxor", yn(to(t.at)) + ", " + yn(to(t.at)), yn(to(t.at)));
            if( op.small_at >= 0 ) {
                const double d = static_cast<double>(4 * op.by);
                std::uint64_t as = 0;
                std::memcpy(&as, &d, 8);
                I("vaddpd", all(as) + ", " + yn(op.small_at), yn(to(op.small_at)));
            }
            names = both, leave = alone, pair = true;
            align(both);
            I("leaq", std::to_string(4 * op.by) + "(%rcx)", "%rax");
            I("cmpq", "%rdx", "%rax");
            I(op.is_signed ? "jg" : "ja", alone);
            if( op.small_at >= 0 ) {
                I("cmpq", imm((1LL << 26) - 7 * op.by), "%rcx");
                I("jae", alone);
            }
            if( op.writes ) I("leaq", std::to_string(op.offset) + "(%rsi,%rcx,8)", "%r8");
            for( const auto& st : op.steps ) {
                if( st.op == "any" ) {
                    I("vmovmskpd", yn(st.a), "%eax");
                    I("vmovmskpd", yn(to(st.a)), "%r10d");
                    I("shll", "$4", "%r10d");
                    I("addl", "$2", "%edi");
                    I("orl", "%r10d", "%eax");
                    I("popcntl", "%eax", "%r10d");
                    I("addq", "%r10", "%r9");
                    I("testl", "%eax", "%eax");
                    I("jnz", place(st.number));
                    continue;
                }
                one_step(st, false);
                if( st.jumps() || st.tests() ) continue;        // what is the same in all the lanes is the same in both
                lane_step twin = st;
                if( st.writes() ) twin.dst = to(st.dst);
                if( st.one() )    twin.a = to(st.a);
                if( st.two() )    twin.b = to(st.b);
                if( st.three() )  twin.c = to(st.c);
                one_step(twin, true);
            }
            I("addq", imm(8 * op.by), "%rcx");
            if( op.small_at >= 0 ) {
                const double d = static_cast<double>(8 * op.by);
                std::uint64_t as = 0;
                std::memcpy(&as, &d, 8);
                for( int x : { op.small_at, to(op.small_at) } ) I("vaddpd", all(as) + ", " + yn(x), yn(x));
            }
            I("leaq", "(%rdi,%rdi,2)", "%rax");
            I("leaq", "(%r9,%r9)", "%r10");
            I("cmpq", "%rax", "%r10");
            I("jae", both);
            put_label(alone);
            for( const auto& t : op.totals ) I("vpaddq", yn(to(t.at)) + ", " + yn(t.at), yn(t.at));
            I("cmpq", "%rdx", "%rcx");
            I(op.is_signed ? "jg" : "ja", out);
            names = l, leave = out, pair = false;
            of_floats.assign(16, false);
        }

        align(l);
        if( op.small_at >= 0 ) {                                // 26 bits: its square is exact too
            I("cmpq", imm((1LL << 26) - 3 * op.by), "%rcx");
            I("jae", out);
        }
        if( op.writes ) {
            I("leaq", std::to_string(op.offset) + "(%rsi,%rcx,8)", "%r8");
            bool gathers = false;
            for( const auto& st : op.steps ) gathers |= st.op == "gather";
            if( gathers ) {
                I("vmovq", "%r8", "%xmm0");
                I("vpbroadcastq", "%xmm0", "%ymm0");
                I("vmovdqu", "%ymm0", mem(window));
            }
        }
        for( const auto& st : op.steps ) one_step(st, false);
        I("addq", imm(4 * op.by), "%rcx");
        if( op.small_at >= 0 ) {
            const double d = static_cast<double>(4 * op.by);
            std::uint64_t as = 0;
            std::memcpy(&as, &d, 8);
            I("vaddpd", all(as) + ", " + yn(op.small_at), yn(op.small_at));
        }
        if( counts ) {                                          // rdi: turns of the loops inside, r9: lanes that were in them
            I("leaq", "(%rdi,%rdi,2)", "%rax");                 // when it's less than one and a half, one by one is faster
            I("leaq", "(%r9,%r9)", "%r10");
            I("cmpq", "%rax", "%r10");
            I("jb", out);
        }
        if( op.search ) I("jmp", l);
        else {
        I("cmpq", "%rdx", "%rcx");
        I(op.is_signed ? "jle" : "jbe", l);
        }

        put_label(out);
        for( const auto& t : op.totals ) {                      // the lanes together, in the lowest
            auto join = [&] {                                   // with xmm0
                if(! t.extreme ) { I("vpaddq", "%xmm0, " + xn(t.at), xn(t.at)); return; }
                I("vmovq", xn(t.at), "%rax");
                I("vmovq", "%xmm0", "%r10");
                I("cmpq", "%rax", "%r10");
                I(t.extreme > 0 ? (t.sign ? "cmovg" : "cmova") : (t.sign ? "cmovl" : "cmovb"), "%r10", "%rax");
                I("vmovq", "%rax", xn(t.at));
            };
            if( t.extreme ) {                                   // one by one
                I("vextracti128", "$1, " + yn(t.at), "%xmm0");
                I("vpextrq", "$1, " + xn(t.at), "%r11");
                join();
                I("vpunpckhqdq", "%xmm0, %xmm0", "%xmm0");
                join();
                I("vmovq", "%r11", "%xmm0");
                join();
                continue;
            }
            I("vextracti128", "$1, " + yn(t.at), "%xmm0");
            join();
            I("vpshufd", "$0x4e, " + xn(t.at), "%xmm0");
            join();
        }
        I("vzeroupper");
        put_label(done);
        I("movq", "%rcx", "%rax");
        Entry d = make_result(op.type);
        put(RAX, d);
        vars[op.dst] = d;
    }

    void vmap_op(vmap_op_t op) override {
        static constexpr R homes[] = { RSI, RDI, R8, R9, R10, R11 };
        const std::string l = ".LV" + std::to_string(func) + "_" + std::to_string(pc), done = l + "_end";
        const long long turn = static_cast<long long>((op.avx2 ? 32 : 16) / op.lane);       // how many numbers
        const bool flipped = op.extreme && op.lane == 8 && ! op.extreme_signed;     // compared as signed
        if( op.extreme ) {
            load_operand(RAX, op.start);
            if( flipped ) I("btcq", "$63", "%rax");
            I("movq", "%rax", xn(op.total_at));
        }
        else if( op.total_at >= 0 ) I("pxor", xn(op.total_at), xn(op.total_at));
        auto extreme = [&](const std::string& value, const std::string& all, const std::string& tmp) {      // all = the one of both
            if( op.lane == 4 ) { I(std::string("vp") + (op.extreme > 0 ? "max" : "min") + (op.extreme_signed ? "sd" : "ud"), value + ", " + all, all); return; }
            I("vpcmpgtq", op.extreme > 0 ? all + ", " + value : value + ", " + all, tmp);
            I("vblendvpd", tmp + ", " + value + ", " + all, all);
        };

        // some of them can be in the registers that the others go to: first all of them to xmm
        std::vector<Operand> general = { op.index, op.limit };
        general.insert(general.end(), op.bases.begin(), op.bases.end());
        bool in_xmm = false;
        for( const auto* all : { &op.scalars, &general } ) for( const auto& o : *all ) in_xmm |= ! o.literal && xmm_of(var(o.text)) >= 0;
        for( std::size_t k = 0; k < op.scalars.size(); k++ ) {
            const Entry* e = entry(op.scalars[k]);
            if( ! in_xmm && e && ! e->addr && gpr_of(*e) >= 0 ) { I("movq", rn(static_cast<R>(e->reg), 8), xn(op.scalar_at[k])); continue; }
            load_operand(RAX, op.scalars[k]);
            I("movq", "%rax", xn(op.scalar_at[k]));
        }
        if( ! in_xmm ) {
            std::vector<Move> moves;
            for( std::size_t k = 0; k < general.size(); k++ ) moves.push_back(move_of(k == 0 ? RCX : k == 1 ? RDX : homes[k - 2], general[k]));
            move_all(std::move(moves));
        }
        else {
        for( std::size_t k = 0; k < general.size(); k++ ) { load_operand(RAX, general[k]); I("movq", "%rax", xn(static_cast<int>(k))); }
        I("movq", "%xmm0", "%rcx");
        I("movq", "%xmm1", "%rdx");
        for( std::size_t k = 0; k < op.bases.size(); k++ ) I("movq", xn(static_cast<int>(k) + 2), rn(homes[k], 8));
        }

        I("cmpq", "%rdx", "%rcx");
        if( op.down ) {
            I(op.down == 2 ? (op.is_signed ? "jl" : "jb") : (op.is_signed ? "jle" : "jbe"), done);
            I("subq", "%rcx", "%rdx");                          // minus how many
            if( op.down == 2 ) I("subq", "$1", "%rdx");
            I("negq", "%rdx");
            I("andq", imm(-turn), "%rdx");
        }
        else {
            I(op.is_signed ? "jge" : "jae", done);
            I("subq", "%rcx", "%rdx");
            I("andq", imm(-turn), "%rdx");
        }
        I("je", done);
        // Is the array written where a turn could still have to read? With `more` bytes in each turn than 16.
        auto near = [&](long long more, const std::string& then) {
            for( const auto& o : op.overlaps ) {
                I("leaq", imm(-o.first).substr(1) + "(" + rn(homes[op.out], 8) + ")", "%rax");
                I("subq", rn(homes[o.base], 8), "%rax");
                I("cmpq", imm(o.last - o.first + more), "%rax");
                I("jbe", then);
            }
        };
        const bool both = ! op.avx2 && op.lane == op.size && op.twice;      // 32 bytes at a time, and then 16
        const std::string tight = l + "_tight", narrow = l + "_narrow";
        if( both ) near(16, tight);
        else       near(0, done);
        if( op.down ) I("negq", "%rdx");
        I("addq", "%rcx", "%rdx");
        for( const auto& o : op.apart ) {                       // the memory read and the one written, from the first turn to the last
            const std::string ok = l + "_apart" + std::to_string(&o - op.apart.data()), out = rn(homes[op.out], 8), read = rn(homes[o.base], 8);
            auto at = [](long long constant, const std::string& base, const char* index, std::size_t size) { return std::to_string(constant) + "(" + base + "," + index + "," + std::to_string(size) + ")"; };
            I("leaq", at(o.store, out, "%rcx", op.size), "%r10");
            I("leaq", at(o.last, read, "%rdx", o.size), "%r11");
            I("cmpq", "%r10", "%r11");
            I("jbe", ok);
            I("leaq", at(o.store, out, "%rdx", op.size), "%r10");
            I("leaq", at(o.first, read, "%rcx", o.size), "%r11");
            I("cmpq", "%r11", "%r10");
            I("ja", done);
            put_label(ok);
        }
        if( op.avx2 ) with_avx2(done);

        auto spread = [&](const std::string& x) {               // the first lane to all of them
            if( op.lane == 8 ) { I("punpcklqdq", x, x); return; }
            if( op.lane == 1 ) I("punpcklbw", x, x);
            if( op.lane <= 2 ) I("pshuflw", "$0, " + x, x);
            I("pshufd", "$0, " + x, x);
        };
        auto constants = [&] {
            for( int at : op.scalar_at ) spread(xn(at));
            for( const auto& [at, v] : op.numbers ) {
                if( v == 0 ) { I("pxor", xn(at), xn(at)); continue; }
                std::string bytes;
                for( std::size_t k = 0; k < 16; k++ ) bytes.push_back(static_cast<char>(v >> (8 * (k % op.lane))));
                I("movdqu", data_label(bytes) + "(%rip)", xn(at));
            }
        };
        constants();
        std::string iota;
        if( op.iota_at >= 0 ) {
            std::string bytes;
            for( long long k = 0; k < 32 / static_cast<long long>(op.lane); k++ )
                for( std::size_t b = 0; b < op.lane; b++ ) bytes.push_back(static_cast<char>((op.down ? k - (turn - 1) : k) >> (8 * b)));
            iota = data_label(bytes) + "(%rip)";
            if(! op.avx2 ) I("movdqu", iota, xn(op.iota_at));
        }
        if( op.iota_at >= 0 ) op.other_total = -1;              // the second turn has other numbers

        const std::size_t wider = op.lane / op.size;
        auto yn = [](int x) { return "%ymm" + std::to_string(x); };
        const std::string lanes = op.lane == 1 ? "b" : op.lane == 2 ? "w" : op.lane == 4 ? "d" : "q";
        auto count_from = [&] {                                 // i, i + 1, i + 2...
            if( op.iota_at < 0 ) return;
            I("vmovq", "%rcx", xn(op.iota_at));
            I("vpbroadcast" + lanes, xn(op.iota_at), yn(op.iota_at));
            I("vpadd" + lanes, iota + ", " + yn(op.iota_at), yn(op.iota_at));
        };
        auto count_on = [&](long long by) {
            if( op.iota_at < 0 ) return;
            std::string bytes;
            for( std::size_t k = 0; k < 32; k++ ) bytes.push_back(static_cast<char>(by >> (8 * (k % op.lane))));
            I("vpadd" + lanes, data_label(bytes) + "(%rip), " + yn(op.iota_at), yn(op.iota_at));
        };
        auto widen = [&](int x) { I("vinserti128", "$1, " + xn(x) + ", " + yn(x), yn(x)); };
        auto wide_steps = [&](long long further = 0, int total = -1) {     // the turns after this one, in another total
            if( total < 0 ) total = op.total_at;
            int guards = 0;
            for( const auto& st : op.steps ) {
                const std::size_t own = st.size ? st.size : op.size;
                const long long back = op.down ? (turn - 1) * static_cast<long long>(own) : 0;     // the lowest address of this turn
                const std::string m = st.base < 0 ? "" : std::to_string(st.number - back + further * static_cast<long long>(own)) + "(" + rn(homes[st.base], 8) + ",%rcx," + std::to_string(own) + ")";
                if( st.op == "index" ) I("vmovdqa", yn(st.b), yn(st.dst));
                else if( st.op == "cvtdq2ps" ) I("vcvtdq2ps", yn(st.a), yn(st.dst));
                else if( st.op == "load" && own < op.lane )
                    I(std::string("vpmov") + (st.sign ? "s" : "z") + "x" + (own == 1 ? "b" : own == 2 ? "w" : "d") + (op.lane == 2 ? "w" : op.lane == 4 ? "d" : "q"), m, yn(st.dst));
                else if( st.op == "load" )  I("vmovdqu", m, yn(st.dst));
                else if( st.op == "store" ) I("vmovdqu", yn(st.a), m);
                else if( st.op == "extreme" ) extreme(yn(st.a), yn(total), yn(st.dst));
                else if( st.op == "sum" )   I(op.lane == 8 ? "vpaddq" : "vpaddd", yn(st.a) + ", " + yn(total), yn(total));
                else if( st.op == "guard" ) {                   // nothing to store is what happens most
                    const std::string none = l + "_none" + std::to_string(guards), some = l + "_some" + std::to_string(guards++);
                    I(op.lane == 8 ? "vmovmskpd" : "vmovmskps", yn(st.b), "%eax");
                    I("testl", "%eax", "%eax");
                    I("jz", none);
                    I("cmpl", op.lane == 8 ? "$15" : "$255", "%eax");
                    I("jne", some);
                    I("vmovdqu", yn(st.a), m);                  // all of them: the other store is much slower
                    cold(some);
                    I(op.lane == 8 ? "vpmaskmovq" : "vpmaskmovd", yn(st.a) + ", " + yn(st.b), m);
                    warm(none);
                    put_label(none);
                }
                else I("v" + st.op, (st.b >= 0 ? yn(st.b) : imm(st.number)) + ", " + yn(st.a), yn(st.dst));
            }
        };
        if( op.avx2 ) {
            for( int at : op.scalar_at ) widen(at);
            for( const auto& number : op.numbers ) widen(number.first);
            count_from();
            if( op.extreme ) I(op.lane == 8 ? "vpbroadcastq" : "vpbroadcastd", xn(op.total_at), yn(op.total_at));
            if( op.other_total >= 0 ) {                         // two turns at a time
                const std::string one = l + "_one", two = l + "_two", joined = l + "_joined";
                I("movq", "%rdx", "%rax");
                I("subq", "%rcx", "%rax");
                if( op.down ) I("negq", "%rax");
                I("andq", imm(-2 * turn), "%rax");
                I("jz", one);
                if( op.down ) I("negq", "%rax");
                I("addq", "%rcx", "%rax");
                if( op.extreme ) I("vmovdqa", yn(op.total_at), yn(op.other_total));
                else             I("vpxor", xn(op.other_total) + ", " + xn(op.other_total), xn(op.other_total));
                into = false;
                emit(".p2align 5\n%s:\n", c(two));
                into = true;
                wide_steps();
                wide_steps(op.down ? -turn : turn, op.other_total);
                I(op.down ? "subq" : "addq", imm(2 * turn), "%rcx");
                I("cmpq", "%rax", "%rcx");
                I("jne", two);
                if( op.extreme ) extreme(yn(op.other_total), yn(op.total_at), "%ymm0");
                else             I(op.lane == 8 ? "vpaddq" : "vpaddd", yn(op.other_total) + ", " + yn(op.total_at), yn(op.total_at));
                I("cmpq", "%rdx", "%rcx");
                I("je", joined);
                put_label(one);
            }
            into = false;
            emit(".p2align 5\n%s_wide:\n", c(l));
            into = true;
            wide_steps();
            count_on(op.down ? -turn : turn);
            I(op.down ? "subq" : "addq", imm(turn), "%rcx");
            I("cmpq", "%rdx", "%rcx");
            I("jne", l + "_wide");
            if( op.other_total >= 0 ) put_label(l + "_joined");
            if( op.total_at >= 0 ) {
                const std::string x = xn(op.total_at), add = op.lane == 8 ? "vpaddq" : "vpaddd";
                I("vextracti128", "$1, " + yn(op.total_at), "%xmm0");
                if( op.extreme ) {
                    extreme("%xmm0", x, "%xmm1");
                    I("vpshufd", "$0x4e, " + x, "%xmm0");
                    extreme("%xmm0", x, "%xmm1");
                    if( op.lane == 4 ) { I("vpshufd", "$0xb1, " + x, "%xmm0"); extreme("%xmm0", x, "%xmm1"); }
                }
                else {
                I(add, "%xmm0, " + x, x);
                I("vpshufd", "$0x4e, " + x, "%xmm0");
                I(add, "%xmm0, " + x, x);
                if( op.lane == 4 ) { I("vpshufd", "$0xb1, " + x, "%xmm0"); I(add, "%xmm0, " + x, x); }
                }
            }
            I("vzeroupper");
            put_label(done);
            I("movq", "%rcx", "%rax");
            Entry d = make_result(op.type);
            put(RAX, d);
            vars[op.dst] = d;
            return;
        }
        if( wider == 1 && op.twice ) {                          // 32 bytes at a time, and at most one turn is left
            I("leaq", imm(turn).substr(1) + "(%rcx)", "%rax");
            I("cmpq", "%rdx", "%rax");
            I("je", narrow);
            with_avx2(narrow);
            for( int at : op.scalar_at ) widen(at);
            for( const auto& number : op.numbers ) widen(number.first);
            count_from();
            I("movq", "%rdx", "%rax");
            I("subq", "%rcx", "%rax");
            I("andq", imm(-2 * turn), "%rax");
            I("addq", "%rcx", "%rax");
            into = false;
            emit(".p2align 5\n%s_wide:\n", c(l));
            into = true;
            wide_steps();
            count_on(2 * turn);
            I("addq", imm(2 * turn), "%rcx");
            I("cmpq", "%rax", "%rcx");
            I("jne", l + "_wide");
            I("vzeroupper");
            I("cmpq", "%rdx", "%rcx");
            I("je", done);
            if( op.iota_at >= 0 ) I("movdqu", iota, xn(op.iota_at));
            put_label(narrow);
            if( ! op.overlaps.empty() ) {                       // too near for 32 bytes: for 16?
                cold(tight);
                near(0, done);
                if( op.down ) I("negq", "%rdx");
                I("addq", "%rcx", "%rdx");
                constants();
                if( op.iota_at >= 0 ) I("movdqu", iota, xn(op.iota_at));
                warm(narrow);
            }
        }

        into = false;
        emit(".p2align 5\n%s:\n", c(l));
        into = true;
        for( const auto& st : op.steps ) {
            const std::string d = xn(st.dst);
            const std::string m = st.base < 0 ? "" : std::to_string(st.number) + "(" + rn(homes[st.base], 8) + ",%rcx," + std::to_string(op.size) + ")";
            if( st.op == "load" ) {
                I(wider == 1 ? "movdqu" : wider == 2 ? "movq" : "movd", m, d);
                const std::string with = st.sign ? d : xn(st.b);
                for( std::size_t w = op.size; w < op.lane; w *= 2 ) I(w == 1 ? "punpcklbw" : w == 2 ? "punpcklwd" : "punpckldq", with, d);
                if( st.sign && wider > 1 ) I(op.lane == 2 ? "psraw" : "psrad", imm(static_cast<long long>(8 * (op.lane - op.size))), d);
            }
            else if( st.op == "index" ) {
                I("movq", "%rcx", d);
                spread(d);
                I(op.lane == 1 ? "paddb" : op.lane == 2 ? "paddw" : op.lane == 4 ? "paddd" : "paddq", xn(st.b), d);
            }
            else if( st.op == "cvtdq2ps" ) I("cvtdq2ps", xn(st.a), d);
            else if( st.op == "store" ) {
                if( wider == 1 ) { I("movdqu", xn(st.a), m); continue; }
                if( st.a != st.dst ) I("movdqa", xn(st.a), d);
                if( op.size == 1 ) {
                    if( op.lane == 4 ) I("packssdw", d, d);
                    I("packuswb", d, d);
                }
                else {
                    if( op.size == 2 ) { I("pshuflw", "$8, " + d, d); I("pshufhw", "$8, " + d, d); }
                    I("pshufd", "$8, " + d, d);
                }
                I(wider == 2 ? "movq" : "movd", d, m);
            }
            else {
                if( st.a != st.dst ) I("movdqa", xn(st.a), d);
                I(st.op, st.b >= 0 ? xn(st.b) : imm(st.number), d);
            }
        }
        I("addq", imm(turn), "%rcx");
        I("cmpq", "%rdx", "%rcx");
        I("jne", l);
        into = false;
        emit("%s:\n", c(done));
        into = true;
        I("movq", "%rcx", "%rax");
        Entry d = make_result(op.type);
        put(RAX, d);
        vars[op.dst] = d;
    }

    void select_op(select_op_t op) override {
        std::string cc = "ne";
        if( fused(pc - 1) ) cc = cc_of(std::get<struct binary_op>(prog->set[pc - 1]).op);
        else { load_operand(RAX, Operand{ op.cond, false }); I("testq", "%rax", "%rax"); }

        Entry d = make_result(op.type);
        R w = work_reg(d);
        if( in_reg(entry(op.a), w) && ! in_reg(entry(op.b), w) ) { std::swap(op.a, op.b); cc = inverse(cc); }

        const bool sg = is_signed_kind(op.type.kind);
        auto ready = [&](const Operand& o) { return o.literal || (! var(o.text).addr && extended(var(o.text), d.slot_bytes, sg)); };
        auto load = [&](R r, const Operand& o) {                // without touching the flags
            if(! o.literal ) { load_operand(r, o); return; }
            long long v = wrap(parse_lit(o.text), d.slot_bytes, sg);
            I(fits_imm(v) ? "movq" : "movabsq", imm(v), rn(r, 8));
        };

        load(w, op.b);
        const Entry* a = entry(op.a);
        R from = RCX;
        if( a && ! a->addr && gpr_of(*a) >= 0 ) from = static_cast<R>(a->reg);
        else                                    load(RCX, op.a);
        if( from != w ) I("cmov" + cc, rn(from, 8), rn(w, 8));
        put(w, d, ready(op.a) && ready(op.b));
        vars[op.dst] = d;
    }

    void cast_op(cast_op_t op) override {
        if( is_float(op.from) || is_float(op.to) ) { float_cast(op); return; }
        if( is_wide(op.from) || is_wide(op.to) )   { wide_cast(op); return; }

        const Entry s = var(op.src);
        Entry d = make_result(op.to);
        R w = work_reg(d);

        load_operand(w, Operand{ op.src, false });
        put(w, d, extended(s, d.slot_bytes, is_signed_kind(op.to.kind)) && ! s.addr);
        vars[op.dst] = d;
    }

    void label_op(label_op_t op) override {
        bool old = into;
        into = false;
        // start of the body of a rotated loop
        if( op.name.size() > 3 && op.name.compare(op.name.size() - 3, 3, "_in") == 0 )
            emit(op.name.rfind("Lnext", 0) == 0 ? ".p2align 6\n" : ".p2align 5\n");
        emit("%s:\n", c(label_of(op.name)));
        into = old;
    }

    void br_op(br_op_t op) override {
        // nothing to jump over
        for( std::size_t k = pc + 1; k < prog->set.size(); k++ ) {
            auto* l = std::get_if<struct label_op>(&prog->set[k]);
            if(! l ) break;
            if( l->name == op.target ) return;
        }
        I("jmp", label_of(op.target));
    }

    void branch_op(branch_op_t op) override {
        if( skipped() ) {
            for( std::size_t k = answered.second + 1; k < prog->set.size(); k++ ) {
                auto* l = std::get_if<struct label_op>(&prog->set[k]);
                if(! l ) break;
                if( l->name == go_on ) return;
            }
            I("jmp", label_of(go_on));
            return;
        }
        if( pc > 0 && fused(pc - 1) ) {
            std::string cc = cc_of(std::get<struct binary_op>(prog->set[pc - 1]).op);
            I("j" + (op.nonzero ? cc : std::string(inverse(cc))), label_of(op.target));
            return;
        }

        const Entry& e = var(op.cond);
        if(! e.addr && e.reg >= 0 ) I("testq", rn(static_cast<R>(e.reg), 8), rn(static_cast<R>(e.reg), 8));
        else if(! e.addr )          I("cmp" + sfx(size_of(e.type)), "$0", mem(e.off));
        else                        { load_operand(RAX, Operand{ op.cond, false }); I("testq", "%rax", "%rax"); }
        I(op.nonzero ? "jnz" : "jz", label_of(op.target));
    }

    void loc_load_op(loc_load_op_t op) override {
        if( op.loc.space == Loc::Space::vreg ) {
            Entry d = make_result(make_vec(op.loc.bits));
            vec_spill(op.loc, mem(d.off));
            vars[op.dst] = d;
            return;
        }

        loc_read(op.loc);
        Entry d = make_result(unsigned_type(op.loc.bits));
        put(RAX, d);
        vars[op.dst] = d;
    }

    void loc_store_op(loc_store_op_t op) override {
        if( op.loc.space == Loc::Space::vreg ) {
            if( op.value.literal ) vec_zero(op.loc);
            else                   vec_fill(op.loc, mem(var(op.value.text).off));
            return;
        }

        load_operand(RAX, op.value);
        loc_write(op.loc);
    }

    void loc_get_op(loc_get_op_t op) override {
        if( op.loc.space == Loc::Space::vreg ) {
            const long s  = scratch();
            const long at = static_cast<long>(op.lo / 8);
            const std::size_t n = op.width / 8;

            vec_spill(op.loc, mem(s));
            Entry d = make_result(op.type);

            if( n <= 8 ) {
                if( n == 1 )      I("movzbl", mem(s, at), "%eax");
                else if( n == 2 ) I("movzwl", mem(s, at), "%eax");
                else if( n == 4 ) I("movl",   mem(s, at), "%eax");
                else              I("movq",   mem(s, at), "%rax");
                store_reg(RAX, mem(d.off), d.slot_bytes);
            } else {
                copy(frame(), -s + at, frame(), -d.off, n);
            }

            vars[op.dst] = d;
            return;
        }

        loc_read(op.loc);

        if( op.lo ) I("shrq", imm(static_cast<long long>(op.lo)), "%rax");
        if( op.width < 64 ) {
            load_imm(RCX, static_cast<long long>(width_mask(op.width)));
            I("andq", "%rcx", "%rax");
        }

        Entry d = make_result(op.type);
        put(RAX, d);
        vars[op.dst] = d;
    }

    void loc_set_op(loc_set_op_t op) override {
        if( op.loc.space == Loc::Space::vreg ) {
            const long s  = scratch();
            const long at = static_cast<long>(op.lo / 8);
            const std::size_t n = op.width / 8;

            vec_spill(op.loc, mem(s));

            if( n <= 8 ) {
                load_operand(RAX, op.value);
                store_reg(RAX, mem(s, at), n);
            } else if( op.value.literal ) {
                for( std::size_t k = 0; k < n; k += 8 )
                    I("movq", "$0", mem(s, at + static_cast<long>(k)));
            } else {
                copy(frame(), -var(op.value.text).off, frame(), -s + at, n);
            }

            vec_fill(op.loc, mem(s));
            return;
        }

        load_operand(R10, op.value);

        if( op.width < 64 ) {
            load_imm(RCX, static_cast<long long>(width_mask(op.width)));
            I("andq", "%rcx", "%r10");
        }
        if( op.lo ) I("shlq", imm(static_cast<long long>(op.lo)), "%r10");

        loc_read(op.loc);

        std::uint64_t field = width_mask(op.width) << op.lo;
        std::uint64_t keep  = ~field & width_mask(op.loc.bits);

        load_imm(RCX, static_cast<long long>(keep));
        I("andq", "%rcx", "%rax");
        I("orq",  "%r10", "%rax");

        loc_write(op.loc);
    }
};

inline std::size_t x86_64_linux::size_of(const Ty& t) {
    if( is_tuple(t) ) return tuple_layout(t.tuple);
    if( is_void(t) )  return 0;
    if( auto s = fixed_size(t.kind) ) return *s;
    return 8;   // int, uint, ptr
}

inline std::size_t x86_64_linux::align_of(const Ty& t) {
    if( is_tuple(t) ) {
        std::size_t a = 1;
        tuple_layout(t.tuple, &a);
        return a;
    }
    std::size_t s = size_of(t);
    return s == 0 ? 1 : std::min<std::size_t>(s, 8);
}

#endif 
#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include <filesystem>
#include <string>
#include <cstdlib>
#include "libs.hpp"
#include "samar.hpp"

class x86_64_linux_behaviour : public behaviour_interface_methods {
public:
    x86_64_linux_behaviour() { max_int = 2048; }
    bool supports_libs() const override { return true; }
    void build(char *sake, std::filesystem::path path, std::string output, std::string extra) override {
        auto _asm     = path / "asm.s";
        auto  obj     = path / "m.o";
        auto  bin     = path / "bin";
        auto  archive = path / "archive.a";
        auto  shared  = path / "shared.so";
        std::string link_flags = linker_flags(output);
        SamarState *samar = __samar_load(sake);
        samar_path(samar, "asm", _asm);
        samar_path(samar, "obj", obj);
        samar_path(samar, "bin", bin);
        samar_path(samar, "archive", archive);
        samar_path(samar, "shared", shared);
        __samar_push_arg   (samar, (char*) "libs",    (char*) link_flags.c_str());
        __samar_call_runner(samar, (char*) ("x86_64::linux::" + runner(output)).c_str());
    }
private:
    static std::string sh_quote(const std::string &s) {
        std::string r = "'";
        for( char c : s ) {
            if( c == '\'' ) r += "'\\''";
            else            r += c;
        }
        return r + "'";
    }
    std::string linker_flags(const std::string &output) const {
        if( libs.empty() || output == "static-archive" ) return "";

        auto lib_dir = (std::filesystem::current_path() / "libs").string();

        const char* home = std::getenv("HOME");
        auto home_lib = home
            ? (std::filesystem::path(home) / ".carla" / "shared").string()
            : std::string{};

        std::string flags = "-L " + sh_quote(lib_dir);
        if( !home_lib.empty() )
            flags += " -L " + sh_quote(home_lib);

        bool has_shared = false;
        for( const auto &lib : libs ) {
            switch(lib.kind) {
                case lib_kind::shared:
                    flags += " -l" + lib.name;
                    has_shared = true;
                    break;
                case lib_kind::static_:
                    flags += " -Bstatic -l" + lib.name + " -Bdynamic";
                    break;
            }
        }
        if( has_shared && output == "native-bin" ) {
            flags += " -rpath " + sh_quote(lib_dir);
            if( !home_lib.empty() )
                flags += " -rpath " + sh_quote(home_lib);
            flags += " -dynamic-linker /lib64/ld-linux-x86-64.so.2";
        }
        return flags;
    }
};  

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
#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include <filesystem>
#include <string>
#include <cstdlib>
#include "libs.hpp"
#include "samar.hpp"

class x86_64_windows_behaviour : public behaviour_interface_methods {
public:
    x86_64_windows_behaviour() { max_int = 2048; }
    bool supports_libs() const override { return true; }
    void build(char *sake, std::filesystem::path path, std::string output, std::string extra) override {
        auto _asm     = (path / "asm.s").string();
        auto  obj     = (path / "m.o").string();
        auto  bin     = (path / "bin.exe").string();
        auto  archive = (path / "archive.a").string();
        auto  shared  = (path / "shared.dll").string();
        std::string link_flags = linker_flags(output);
        SamarState *samar = __samar_load(sake);
        samar_path(samar, "asm", _asm);
        samar_path(samar, "obj", obj);
        samar_path(samar, "bin", bin);
        samar_path(samar, "archive", archive);
        samar_path(samar, "shared", shared);
        __samar_push_arg   (samar, (char*) "libs",    (char*) link_flags.c_str());
        __samar_call_runner(samar, (char*) ("x86_64::windows::" + runner(output)).c_str());
    }
private:
#if defined(_WIN32)
    static constexpr bool on_windows = true;
#else
    static constexpr bool on_windows = false;
#endif
    // Samar runs the commands with system(): cmd.exe on Windows, where only "..." is a quote
    static std::string sh_quote(const std::string &s) {
        if( on_windows ) return '"' + s + '"';
        std::string r = "'";
        for( char c : s ) {
            if( c == '\'' ) r += "'\\''";
            else            r += c;
        }
        return r + "'";
    }
    // There's no rpath on Windows: a dll is found next to the .exe or in the PATH.
    std::string linker_flags(const std::string &output) const {
        if( output == "static-archive" ) return "";

        std::string flags;
        if(! libs.empty() ) {
            flags += "-L " + sh_quote((std::filesystem::current_path() / "libs").string());
            if( const char* home = std::getenv(on_windows ? "USERPROFILE" : "HOME") )
                flags += " -L " + sh_quote((std::filesystem::path(home) / ".carla" / "shared").string());
        }

        for( const auto &lib : libs ) {
            switch(lib.kind) {
                case lib_kind::shared:
                    flags += " -l" + lib.name;
                    break;
                case lib_kind::static_:
                    flags += " -Bstatic -l" + lib.name + " -Bdynamic";
                    break;
            }
        }

        // the native ld doesn't always look in the libraries of its own MSYS2 environment
        if( on_windows )
            if( const char* mingw = std::getenv("MINGW_PREFIX") )
                flags += " -L " + sh_quote(std::string(mingw) + "/lib");

        // always there: the entrypoint needs ExitProcess, and libc is a dll of the system.
        // An import library that nobody uses adds nothing to the binary.
        return flags + " -lmsvcrt -lkernel32";
    }
};  
// exports.hpp has a pasted copy of this file: `pragma once` alone can't see that it's the same one
#ifndef MORGANA_AARCH64_LINUX_ASMGEN
#define MORGANA_AARCH64_LINUX_ASMGEN

#ifdef _WIN32
#include <filesystem>
#include <process.h>   // _getpid
#endif
#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "src/codegen/interface.hpp"
#include "src/codegen/passes.hpp"
#include "src/codegen/regalloc.hpp"
#include "aarch64-linux/wide.hpp"

/*
 * AArch64 (ARMv8-A) / GNU as backend for Linux: ELF objects and the AAPCS64 convention.
 *
 * The parser only hands over NAMES and TYPES. Everything physical lives here:
 *
 *   - sizes / alignment of every type (int, uint and ptr are 8 bytes; tuples use natural
 *     alignment, fields in order, size rounded up to the biggest alignment);
 *   - a register for every integer scalar that fits (see src/codegen/regalloc.hpp): x19..x28,
 *     saved by the function that uses them, and x0..x7 and x15 for what doesn't live across a
 *     call (the arguments of a call and the parameters move in parallel, see move_all). A
 *     register always holds the value extended to 64 bits by the signedness of its type.
 *     f32 and f64 get d8..d15 (saved, only their low 64 bits count) or v20..v31 (lost in a
 *     call); a f16 stays in the frame;
 *   - every other value has a slot in the frame, at x29 - off. x29 points to the frame record
 *     (saved x29 and x30), so the arguments that came on the stack are at x29 + 16. The frame
 *     size is only known at the end, so the body of a function is written to memory first;
 *   - a value is always read from its slot extended to 64 bits by the signedness of its type,
 *     and written with the size of the slot;
 *   - a comparison that only feeds the branch or the select after it leaves its answer in the
 *     flags (b.cc, csel);
 *   - f32 and f64 are computed in s / d registers. A f16 is kept as its 16 bits and computed as
 *     a f32 (`fcvt` to and from h, ARMv8.0 has them): every operation rounds once. frem is exact,
 *     like fmod in C (a routine, see wide.hpp). A float literal is the bits of the number;
 *   - AAPCS64: x0..x7 for the integers and pointers, v0..v7 for the floats, counted apart, then
 *     the stack (8 bytes each). Return in x0 / v0.
 *     A function that returns a tuple (or an integer of more than 64 bits) gets a hidden pointer
 *     in x8. A tuple ARGUMENT is passed by pointer (the callee copies it, so it still behaves
 *     like a value). C agrees with that for structs of more than 16 bytes;
 *   - an integer of more than 64 bits is handled like a tuple of words (see wide.hpp).
 *
 * Scratch registers (never live from one statement to the next):
 *     x9  accumulator / result    x10 second operand / address    x11..x13 bases of the words
 *     x14 copies                  x16 target of call_indirect     x17 addresses out of reach
 *     (the routines of wide.hpp change x0..x17: for the registers they count as a call)
 *     v16, v17 floats and copies
 * x18 is never touched: it belongs to the platform on Windows and on Android.
 *
 * How a name is read:
 *   - a normal slot (alloc / call result / load / ...) is read as its CONTENTS;
 *   - the result of `ptr_to` is read as the ADDRESS of the slot it points to;
 *   - deref / storep / call_indirect follow the parser's `via_lea` flag: true means "the
 *     pointer is the address of the slot", false means "the pointer is stored in the slot".
 *
 * Loc spaces:
 *   - reg : x0..x30 / w0..w30 (also fp, lr and sp);
 *   - sreg: system registers, by their name for mrs / msr (nzcv, fpcr, fpsr, tpidr_el0, ...);
 *   - vreg: v0..v31, 64 (d) or 128 (q) bits. 256 and 512 would need SVE: not supported;
 *   - mem : absolute address. io is the same: ARM has no port I/O, devices are memory-mapped.
 *
 * Division by zero gives 0 (AArch64 doesn't trap on it), not a signal like on x86_64.
 *
 * What depends on the system is in the virtual methods: aarch64-windows, aarch64-android and
 * aarch64-darwin are this class with those replaced.
 */
class aarch64_linux : public codegen_interface_methods {
protected:
    std::size_t stack_sz = 0;
    long vscratch = 0;
    std::string current;
    int func = 0;

    // The body of a function is kept in memory until its end: only then the size of the frame is known.
    FILE*       out_file = nullptr;
    char*       body_text = nullptr;
    std::size_t body_size = 0;

    // ───────────── per-name bookkeeping ─────────────

    struct Entry {
        Ty          type;         // type of the value as seen by the expressions
        long        off  = 0;     // the slot starts at x29 - off
        bool        addr = false; // `ptr_to` result: reads as the address of the slot
        std::size_t slot_bytes = 0;
        int         reg  = -1;    // lives in x<reg> instead of the frame
        int         freg = -1;    // a f32 / f64 that lives in v<freg>
    };

    std::unordered_map<std::string, Entry>       vars;      // reset at every function
    std::unordered_map<std::string, std::string> fn_alias;  // `move g, f` where f is a function
    std::unordered_set<std::string>              externs;
    std::unordered_map<std::string, int>         strings;   // literal bytes -> .LS<n>
    int nstrings = 0;

    // current function
    Ty                 fn_ret;
    bool               fn_sret = false;
    long               sret_off = 0;
    std::vector<Entry> param_slots;

    const Ins*  prog = nullptr;
    std::size_t pc = 0;

    // registers of the current function (see src/codegen/regalloc.hpp)
    regalloc::Plan     plan;
    std::vector<Entry> by_slot;       // storage of every slot of the plan
    std::size_t        fn_first = 0;  // index of the prologue
    std::vector<long>  saved_at;      // where plan.used_saved are kept while the function runs
    std::vector<long>  fsaved_at;     // and plan.used_saved_floats
    std::size_t        flags_at = static_cast<std::size_t>(-1);    // comparison left in the flags
    const char*        flags_cc = "";

    static const regalloc::Pools& pools() {
        // vector registers are 32 + v
        static const regalloc::Pools p{ { 0, 1, 2, 3, 4, 5, 6, 7, 15 }, { 19, 20, 21, 22, 23, 24, 25, 26, 27, 28 }, { 0, 1, 2, 3, 4, 5, 6, 7 },
                                        { 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63 },
                                        { 40, 41, 42, 43, 44, 45, 46, 47 } };
        return p;
    }

    static constexpr int A = 9, B = 10, C = 11, D = 12, E = 13, T = 14, TGT = 16, FIX = 17;
    static constexpr int F0 = 16, F1 = 17;      // v16, v17

    bool uses_multiply = false, uses_divide = false, uses_shift = false, uses_fmod = false;
    bool wrote_multiply = false, wrote_divide = false, wrote_shift = false, wrote_fmod = false;

    static std::size_t align_up(std::size_t v, std::size_t a) {
        return (v + a - 1) & ~(a - 1);
    }

    static std::size_t size_of(const Ty& t);
    static std::size_t align_of(const Ty& t);

    static std::size_t tuple_layout(const morgana_tuple& t, std::size_t* align = nullptr,
                                    std::vector<std::size_t>* offsets = nullptr) {
        std::size_t off = 0, max_al = 1;

        for( const auto& el : t.elements ) {
            Ty e = make_ty(el.first, el.second);
            std::size_t a = align_of(e);

            off = align_up(off, a);
            if( offsets ) offsets->push_back(off);
            off += size_of(e);
            max_al = std::max(max_al, a);
        }

        if( align ) *align = max_al;
        return align_up(off, max_al);
    }

    static bool is_signed_kind(morgana_type k) {
        #define X(m, str, sgn, size) if( k == morgana_type::m ) return int(sgn) == 1;
        TYPE_SET(X)
        #undef X
        return false;
    }

    static std::string xr(int r) { return r == 31 ? "xzr" : "x" + std::to_string(r); }
    static std::string wr(int r) { return r == 31 ? "wzr" : "w" + std::to_string(r); }

    // v<k> seen with `size` bytes: h, s, d or q
    static std::string fr(int v, std::size_t size) {
        const char* p = size == 2 ? "h" : size == 4 ? "s" : size == 8 ? "d" : "q";
        return p + std::to_string(v);
    }

    static std::string imm(long long v) { return "#" + std::to_string(v); }
    static std::string lsl(int k) { return "lsl #" + std::to_string(k); }

    static std::uint64_t width_mask(std::size_t bits) {
        return bits >= 64 ? ~0ULL : ((1ULL << bits) - 1);
    }

    static long long parse_lit(const std::string& s) {
        try { return std::stoll(s); }
        catch( ... ) { return static_cast<long long>(std::stoull(s)); }
    }

    // `v` cut to `size` bytes and extended again
    static long long wrap(long long v, std::size_t size, bool sg) {
        if( size >= 8 ) return v;
        std::uint64_t m = width_mask(size * 8), u = static_cast<std::uint64_t>(v) & m;
        if( sg && (u >> (size * 8 - 1)) ) u |= ~m;
        return static_cast<long long>(u);
    }

    // one instruction: `mnemonic a, b, c, d`
    void I(const std::string& mn, const std::string& a = "", const std::string& b = "",
           const std::string& c = "", const std::string& d = "") {
        std::string s = mn;
        const std::string* ops[4] = { &a, &b, &c, &d };
        bool first = true;

        for( const std::string* o : ops ) {
            if( o->empty() ) break;
            s += first ? " " : ", ";
            s += *o;
            first = false;
        }

        emit("%s\n", s.c_str());
    }

    void put_label(const std::string& l) {
        bool old = into;
        into = false;
        emit("%s:\n", c(l));
        into = old;
    }

    std::string label_of(const std::string& name) const {
        return ".L" + std::to_string(func) + "_" + name;
    }

    std::string local_label(const char* tag) const {
        return ".LX" + std::to_string(func) + "_" + std::to_string(pc) + tag;
    }

    std::size_t normalized_stacksz() const {
        return (stack_sz + 15) & ~static_cast<std::size_t>(15);
    }

    long alloca_bytes(std::size_t size, std::size_t align) {
        if( align == 0 ) align = 1;
        stack_sz = align_up(stack_sz + size, align);
        return static_cast<long>(stack_sz);
    }

    Entry make_slot(const Ty& t) {
        Entry e;
        e.type       = t;
        e.slot_bytes = size_of(t);
        e.off        = alloca_bytes(e.slot_bytes, align_of(t));
        return e;
    }

    // the storage of slot `id` of the plan: a register, or a new place in the frame
    Entry make_slot(const Ty& t, int id) {
        if( id < 0 || id >= static_cast<int>(plan.slots.size()) ) return make_slot(t);
        const auto& slot = plan.slots[id];
        if( slot.same_as >= 0 ) {
            const Entry& shared = by_slot[slot.same_as];
            if( shared.reg >= 0 || shared.slot_bytes ) return by_slot[id] = shared;
            return by_slot[id] = make_slot(t);      // not made yet: the store after it copies
        }
        Entry e;
        if( slot.reg >= 0 ) {
            e.type       = t;
            e.slot_bytes = size_of(t);
            (slot.reg >= 32 ? e.freg : e.reg) = slot.reg >= 32 ? slot.reg - 32 : slot.reg;
        } else e = make_slot(t);
        return by_slot[id] = e;
    }

    // the storage of the value that the current instruction makes
    Entry make_result(const Ty& t) {
        const std::size_t at = pc - fn_first;
        return make_slot(t, pc >= fn_first && at < plan.of_ins.size() ? plan.of_ins[at] : -1);
    }

    bool fused(std::size_t at) const {
        return at >= fn_first && at - fn_first < plan.fused.size() && plan.fused[at - fn_first];
    }

    // the flags hold the answer of the instruction right before this one
    bool flags_ready() const { return pc > 0 && flags_at == pc - 1; }

    // the register that receives a result: its own, or x9
    static int target(const Entry& d) { return d.reg >= 0 ? d.reg : A; }

    long scratch() {
        if(! vscratch ) vscratch = alloca_bytes(16, 16);
        return vscratch;
    }

    template<class T> const T* next_is() const {
        return prog && pc + 1 < prog->set.size() ? std::get_if<T>(&prog->set[pc + 1]) : nullptr;
    }

    const Entry& var(const std::string& n) const {
        auto it = vars.find(n);
        if( it == vars.end() )
            throw std::runtime_error("codegen: unknown name '" + n + "' in " + current);
        return it->second;
    }

    std::string resolve(std::string name) const {
        for( auto it = fn_alias.find(name); it != fn_alias.end(); it = fn_alias.find(name) )
            name = it->second;
        return name;
    }

    // ───────────── immediates and addresses ─────────────

    void load_imm(int r, long long v) {
        const std::uint64_t u = static_cast<std::uint64_t>(v);
        int zeros = 0, ones = 0;
        for( int k = 0; k < 4; k++ ) {
            const std::uint64_t h = (u >> (16 * k)) & 0xffff;
            zeros += h == 0;
            ones  += h == 0xffff;
        }

        // from all ones (movn) or from all zeros (movz), whichever leaves less to fill with movk
        const bool neg = ones > zeros;
        bool first = true;
        for( int k = 0; k < 4; k++ ) {
            const std::uint64_t h = (u >> (16 * k)) & 0xffff;
            if( h == (neg ? 0xffffULL : 0) ) continue;
            const std::string shift = k ? lsl(16 * k) : "";
            if( first ) I(neg ? "movn" : "movz", xr(r), imm(static_cast<long long>(neg ? ~h & 0xffff : h)), shift);
            else        I("movk", xr(r), imm(static_cast<long long>(h)), shift);
            first = false;
        }
        if( first ) I(neg ? "movn" : "movz", xr(r), "#0");
    }

    // x<dst> = base + d
    void add_imm(int dst, const std::string& base, long long d) {
        const char* op = d < 0 ? "sub" : "add";
        const std::uint64_t u = d < 0 ? 0 - static_cast<std::uint64_t>(d) : static_cast<std::uint64_t>(d);

        if( u < 4096 ) {
            if( u == 0 && xr(dst) == base ) return;
            I(op, xr(dst), base, imm(static_cast<long long>(u)));
        } else if( u < (1ULL << 24) ) {
            I(op, xr(dst), base, imm(static_cast<long long>(u >> 12)), lsl(12));
            if( u & 0xfff ) I(op, xr(dst), xr(dst), imm(static_cast<long long>(u & 0xfff)));
        } else {
            if( xr(dst) == base ) throw std::runtime_error("codegen: offset too far in " + current);
            load_imm(dst, static_cast<long long>(u));
            I(op, xr(dst), base, xr(dst));
        }
    }

    // the address of `disp(base)` for an access of `size` bytes. Out of reach of the
    // instruction, it is computed in x17
    struct Mem { std::string text; bool unscaled; };

    Mem address(const std::string& base, long d, std::size_t size) {
        const long s = static_cast<long>(size);
        if( d >= 0 && d % s == 0 && d / s <= 4095 )
            return { "[" + base + (d ? ", " + imm(d) : "") + "]", false };
        if( d >= -256 && d <= 255 )
            return { "[" + base + ", " + imm(d) + "]", true };
        add_imm(FIX, base, d);
        return { "[x17]", false };
    }

    // memory -> x<r>, extended to 64 bits
    void ld(int r, std::size_t size, bool sg, const std::string& base, long d) { ld(r, size, sg, address(base, d, size)); }
    void st(int r, std::size_t size, const std::string& base, long d)          { st(r, size, address(base, d, size)); }
    void fld(int v, std::size_t size, const std::string& base, long d)         { fld(v, size, address(base, d, size)); }
    void fst(int v, std::size_t size, const std::string& base, long d)         { fst(v, size, address(base, d, size)); }

    void ld(int r, std::size_t size, bool sg, const Mem& m) {
        std::string mn = m.unscaled ? "ldur" : "ldr";
        std::string reg = sg ? xr(r) : wr(r);

        switch( size ) {
            case 1:  mn += sg ? "sb" : "b"; break;
            case 2:  mn += sg ? "sh" : "h"; break;
            case 4:  if( sg ) mn += "sw";   break;
            default: reg = xr(r);           break;
        }
        I(mn, reg, m.text);
    }

    // the low `size` bytes of x<r> -> memory
    void st(int r, std::size_t size, const Mem& m) {
        std::string mn = m.unscaled ? "stur" : "str";
        if( size == 1 ) mn += "b";
        if( size == 2 ) mn += "h";
        I(mn, size == 8 ? xr(r) : wr(r), m.text);
    }

    void fld(int v, std::size_t size, const Mem& m) {
        I(m.unscaled ? "ldur" : "ldr", fr(v, size), m.text);
    }

    void fst(int v, std::size_t size, const Mem& m) {
        I(m.unscaled ? "stur" : "str", fr(v, size), m.text);
    }

    void slot_addr(int r, const Entry& e) { add_imm(r, "x29", -e.off); }

    void normalize(int r, std::size_t size, bool sg) {
        if( size >= 8 ) return;
        if( size == 1 )      I(sg ? "sxtb" : "uxtb", sg ? xr(r) : wr(r), wr(r));
        else if( size == 2 ) I(sg ? "sxth" : "uxth", sg ? xr(r) : wr(r), wr(r));
        else if( sg )        I("sxtw", xr(r), wr(r));
        else                 I("mov", wr(r), wr(r));
    }

    void load_operand(int r, const Operand& op) {
        if( op.literal ) { load_imm(r, parse_lit(op.text)); return; }

        const Entry& e = var(op.text);
        if( e.addr || by_ref(e.type) ) slot_addr(r, e);
        else if( e.reg >= 0 )          { if( r != e.reg ) I("mov", xr(r), xr(e.reg)); }
        else if( e.freg >= 0 )         I("fmov", e.slot_bytes == 8 ? xr(r) : wr(r), fr(e.freg, e.slot_bytes));
        else                           ld(r, size_of(e.type), is_signed_kind(e.type.kind), "x29", -e.off);
    }

    // the register that holds the operand: its own, or `r` with it loaded
    int in(int r, const Operand& op) {
        if(! op.literal ) {
            const Entry& e = var(op.text);
            if( e.reg >= 0 && ! e.addr ) return e.reg;
        }
        load_operand(r, op);
        return r;
    }

    // the 8 bytes kept in a name (a pointer, when `via_lea` is false)
    void load_word(int r, const Entry& e) {
        if( e.reg >= 0 && ! e.addr ) { if( r != e.reg ) I("mov", xr(r), xr(e.reg)); }
        else                         ld(r, 8, false, "x29", -e.off);
    }

    // x<r>, a value extended to 64 bits -> the storage of `d` (cut to its size; a register holds
    // it extended again by the signedness of its type)
    void put(int r, const Entry& d) {
        if( d.freg >= 0 ) { I("fmov", fr(d.freg, d.slot_bytes), d.slot_bytes == 8 ? xr(r) : wr(r)); return; }
        if( d.reg < 0 ) { st(r, d.slot_bytes, "x29", -d.off); return; }
        const bool sg = is_signed_kind(d.type.kind);
        switch( d.slot_bytes ) {
            case 1:  I(sg ? "sxtb" : "uxtb", sg ? xr(d.reg) : wr(d.reg), wr(r)); break;
            case 2:  I(sg ? "sxth" : "uxth", sg ? xr(d.reg) : wr(d.reg), wr(r)); break;
            case 4:  if( sg ) I("sxtw", xr(d.reg), wr(r)); else I("mov", wr(d.reg), wr(r)); break;
            default: if( r != d.reg ) I("mov", xr(d.reg), xr(r)); break;
        }
    }

    // is the operand already extended from `size` bytes?
    bool extended(const Entry& e, std::size_t size, bool sg) const {
        if( size >= 8 || e.addr ) return true;
        return size_of(e.type) == size && is_signed_kind(e.type.kind) == sg;
    }

    // the operand as `size` bytes extended to 64 bits, the way `sg` says
    void load_as(int r, const Operand& o, std::size_t size, bool sg) {
        if( o.literal ) { load_imm(r, wrap(parse_lit(o.text), size, sg)); return; }
        load_operand(r, o);
        if(! extended(var(o.text), size, sg) ) normalize(r, size, sg);
    }

    // like `in`, with the operand extended the way `load_as` does
    int in_as(int r, const Operand& o, std::size_t size, bool sg) {
        if(! o.literal ) {
            const Entry& e = var(o.text);
            if( e.reg >= 0 && ! e.addr && extended(e, size, sg) ) return e.reg;
        }
        load_as(r, o, size, sg);
        return r;
    }

    // memory -> memory: `n` bytes from disp(base) to disp(base), through x14 and v16
    void copy(const std::string& sb, long sd, const std::string& db, long dd, std::size_t n) {
        std::size_t done = 0;

        while( done < n ) {
            const std::size_t left  = n - done;
            const std::size_t chunk = left >= 16 ? 16 : left >= 8 ? 8 : left >= 4 ? 4 : left >= 2 ? 2 : 1;
            const long at = static_cast<long>(done);

            if( chunk == 16 ) {
                fld(F0, 16, sb, sd + at);
                fst(F0, 16, db, dd + at);
            } else {
                ld(T, chunk, false, sb, sd + at);
                st(T, chunk, db, dd + at);
            }
            done += chunk;
        }
    }

    // ───────────── data ─────────────

    static std::string byte_line(const std::string& bytes) {
        if( bytes.empty() ) return "";
        std::string line = ".byte ";
        for( std::size_t k = 0; k < bytes.size(); k++ ) {
            if( k ) line += ",";
            line += std::to_string(static_cast<unsigned>(static_cast<unsigned char>(bytes[k])));
        }
        return line + "\n";
    }

    std::string data_label(const std::string& bytes) {
        auto it = strings.find(bytes);
        if( it == strings.end() ) {
            it = strings.emplace(bytes, nstrings++).first;
            bool old = into;
            into = false;
            string_data(it->second, bytes);
            into = old;
        }
        return ".LS" + std::to_string(it->second);
    }

    // ───────────── what depends on the system ─────────────

    // the name of a function in the object file (Mach-O puts `_` before it)
    virtual std::string sym(const std::string& name) const { return name; }

    virtual void label_address(int r, const std::string& label) {
        I("adrp", xr(r), label);
        I("add", xr(r), xr(r), ":lo12:" + label);
    }

    // the system call itself: the arguments are already in x0..x5, the result comes in x0
    virtual void system_call(long long number) {
        load_imm(8, number);
        I("svc", "#0");
    }

    // ELF: a function without `export` is only of this file. In a library, one with the name of another of the program
    // (`write`, of the libc) would be changed by it, and who opens the library would see all of them.
    bool shown = true;
    virtual bool elf() const { return true; }

    // Without this note the system thinks that the code is run from the stack, and a new glibc doesn't open the library.
    void finish() override { if( elf() ) emit(".section .note.GNU-stack,\"\",%%progbits\n"); }

    virtual void open_symbol(const std::string& name) {
        const char* id = c(name);
        if(! shown ) emit(".hidden %s\n", id);
        emit(".text\n"
             ".p2align 2\n"
             ".globl %s\n"
             ".type %s, %%function\n"
             "%s:\n",
             repeat3(id));
    }

    virtual void close_symbol(const std::string& name) {
        const char* id = c(name);
        emit(".size %s, .-%s\n\n", repeat2(id));
    }

    virtual void string_data(int id, const std::string& bytes) {
        emit(".pushsection .rodata\n.p2align 3\n.LS%d:\n", id);
        emit("%s", c(byte_line(bytes)));
        emit(".popsection\n");
    }

    // Through the GOT: it works for a function of this object and of another one, in an
    // executable, in a PIE and in a shared library.
    virtual void function_address(const std::string& fn, int r) {
        I("adrp", xr(r), ":got:" + fn);
        I("ldr", xr(r), "[" + xr(r) + ", :got_lo12:" + fn + "]");
    }

    virtual void grow_stack(std::size_t n) {
        if( n < (1ULL << 24) ) {
            if( n >> 12 ) I("sub", "sp", "sp", imm(static_cast<long long>(n >> 12)), lsl(12));
            if( n & 0xfff ) I("sub", "sp", "sp", imm(static_cast<long long>(n & 0xfff)));
        } else {
            load_imm(FIX, static_cast<long long>(n));
            I("sub", "sp", "sp", xr(FIX));
        }
    }

    // the entrypoint isn't called by a function: it has its own start and end
    virtual void open_entry(std::size_t frame) {
        I("mov", "x29", "sp");
        if( frame ) grow_stack(frame);
    }

    virtual void close_entry() {
        I("mov", "x8", "#94");      // exit_group: the other threads end too
        I("svc", "#0");
    }

    // right before a call to a function whose convention isn't known for sure (extern / indirect)
    struct Place { int gpr = -1, fpr = -1; long stack = -1; };
    virtual void before_unknown_call(const std::vector<Place>&, const std::vector<Ty>&) {}

#ifdef _WIN32
    // Windows has no open_memstream: the body goes to a temporary file in %TEMP%,
    // which the C runtime deletes when it is closed ("D"), and is read back.
    static std::FILE* open_temp_body() {
        static unsigned counter = 0;
        auto path = std::filesystem::temp_directory_path()
                  / ("morgana-a64-" + std::to_string(_getpid()) + "-" + std::to_string(counter++) + ".s");
        return _wfopen(path.c_str(), L"w+bD");
    }

    void open_body() {
        out_file = output;
        output   = open_temp_body();
        if(! output ) throw std::runtime_error("codegen: cannot create a temporary file");
    }

    std::string close_body() {
        std::fflush(output);
        long size = std::ftell(output);
        std::rewind(output);
        std::string body(size > 0 ? static_cast<std::size_t>(size) : 0, '\0');
        if( std::fread(body.data(), 1, body.size(), output) != body.size() )
            throw std::runtime_error("codegen: cannot read the temporary file back");
        std::fclose(output);
        output = out_file;
        return body;
    }
#else
    void open_body() {
        out_file = output;
        output   = open_memstream(&body_text, &body_size);
        if(! output ) throw std::runtime_error("codegen: out of memory");
    }

    std::string close_body() {
        std::fclose(output);
        output = out_file;
        std::string body(body_text, body_size);
        std::free(body_text);
        body_text = nullptr;
        return body;
    }
#endif

    // ───────────── calls ─────────────

    static std::vector<Place> places(const std::vector<Ty>& types, std::size_t& nstack) {
        std::vector<Place> out;
        int ngrn = 0, nsrn = 0;
        nstack = 0;
        for( const Ty& t : types ) {
            Place p;
            if( is_float(t) ) { if( nsrn < 8 ) p.fpr = nsrn++; else p.stack = static_cast<long>(nstack++); }
            else              { if( ngrn < 8 ) p.gpr = ngrn++; else p.stack = static_cast<long>(nstack++); }
            out.push_back(p);
        }
        return out;
    }

    // `fmov <reg>, #imm` takes ±n/16 * 2^r, n in 16..31 and r in -3..4: the number, as text
    static bool fmov_immediate(std::uint64_t bits, std::size_t size, std::string& text) {
        if( size != 4 && size != 8 ) return false;
        for( int sign = 0; sign < 2; sign++ )
            for( int n = 16; n < 32; n++ )
                for( int r = -3; r <= 4; r++ ) {
                    double x = n / 16.0 * (r >= 0 ? double(1 << r) : 1.0 / double(1 << -r));
                    if( sign ) x = -x;
                    std::uint64_t b;
                    if( size == 8 ) { std::memcpy(&b, &x, 8); }
                    else { float f = static_cast<float>(x); std::uint32_t u; std::memcpy(&u, &f, 4); b = u; }
                    if( b != bits ) continue;
                    char buf[32];
                    std::snprintf(buf, sizeof buf, "#%.10g", x);
                    text = buf;
                    if( text.find_first_of(".e") == std::string::npos ) text += ".0";
                    return true;
                }
        return false;
    }

    // Writes of registers that happen together: `dst` (or -1: no register) gets what `go` makes
    // from `src` (or -1: it reads no register), given the register that holds it by then.
    struct Move { int dst; int src; std::function<void(int)> go; };

    void move_all(std::vector<Move> todo) {
        while(! todo.empty() ) {
            bool done = false;
            for( std::size_t k = 0; k < todo.size() && ! done; k++ ) {
                bool blocked = false;
                for( std::size_t j = 0; j < todo.size(); j++ )
                    blocked |= j != k && todo[k].dst >= 0 && todo[j].src == todo[k].dst;
                if( blocked ) continue;
                Move m = std::move(todo[k]);
                todo.erase(todo.begin() + static_cast<long>(k));
                m.go(m.src);
                done = true;
            }
            if( done ) continue;

            // a cycle: x13 keeps one of the values, for everyone that reads it
            const int r = todo[0].src;
            I("mov", xr(E), xr(r));
            for( auto& m : todo ) if( m.src == r ) m.src = E;
        }
    }

    // an argument -> x<dst>
    Move move_of(int dst, const Operand& o) {
        if(! o.literal ) {
            const Entry& e = var(o.text);
            if( e.reg >= 0 && ! e.addr && ! by_ref(e.type) )
                return { dst, e.reg, [this, dst](int r) { if( r != dst ) I("mov", xr(dst), xr(r)); } };
        }
        return { dst, -1, [this, dst, o](int) { load_operand(dst, o); } };
    }

    // the bits of a value -> v<v>, as they are (h, s or d)
    void fraw(int v, const Operand& o, std::size_t size) {
        if( o.literal ) {
            const std::uint64_t bits = static_cast<std::uint64_t>(parse_lit(o.text)) & width_mask(size * 8);
            if( bits == 0 ) { I("movi", fr(v, 8), "#0"); return; }
            if( std::string text; fmov_immediate(bits, size, text) ) { I("fmov", fr(v, size), text); return; }
            load_imm(A, static_cast<long long>(bits));
            I("fmov", fr(v, size == 8 ? 8 : 4), size == 8 ? xr(A) : wr(A));
            return;
        }
        const Entry& e = var(o.text);
        if( e.addr || by_ref(e.type) ) {
            slot_addr(A, e);
            I("fmov", fr(v, 8), xr(A));
            return;
        }
        if( e.freg >= 0 && e.slot_bytes == size ) { if( v != e.freg ) I("fmov", fr(v, size), fr(e.freg, size)); return; }
        if( e.reg < 0 && e.freg < 0 && size_of(e.type) == size ) { fld(v, size, "x29", -e.off); return; }
        load_operand(A, o);
        I("fmov", fr(v, size == 8 ? 8 : 4), size == 8 ? xr(A) : wr(A));
    }

    void call_common(const std::string& dst, const Ty& ret, std::vector<Operand> args, const std::vector<Ty>& types,
                     bool sret, const std::string* direct, const Entry* target, bool target_lea) {
        for( std::size_t k = 0; k < args.size(); k++ ) {             // these go by pointer
            if(! args[k].literal || ! is_wide(types[k]) ) continue;
            const std::size_t n = size_of(types[k]);
            const std::string name = "#" + args[k].text + ":" + std::to_string(n);
            if(! vars.count(name) ) vars[name] = make_slot(types[k]);
            wide_base(B, args[k], n / 8);
            copy(xr(B), 0, "x29", -vars[name].off, n);
            args[k] = Operand{ name, false };
        }

        Entry d;
        const bool has_ret = ! is_void(ret);
        if( has_ret ) d = make_result(ret);

        std::size_t nstack = 0;
        const std::vector<Place> place = places(types, nstack);
        const long area = static_cast<long>(align_up(8 * nstack, 16));

        if( area ) I("sub", "sp", "sp", imm(area));
        for( std::size_t k = 0; k < args.size(); k++ ) {
            if( place[k].stack < 0 ) continue;
            load_operand(A, args[k]);
            st(A, 8, "sp", 8 * place[k].stack);
        }

        for( std::size_t k = 0; k < args.size(); k++ )
            if( place[k].fpr >= 0 ) fraw(place[k].fpr, args[k], size_of(types[k]));

        if( target ) {
            if( target_lea ) slot_addr(TGT, *target);
            else             load_word(TGT, *target);
        }

        std::vector<Move> moves;
        for( std::size_t k = 0; k < args.size(); k++ )
            if( place[k].gpr >= 0 ) moves.push_back(move_of(place[k].gpr, args[k]));
        move_all(std::move(moves));

        if( sret ) slot_addr(8, d);

        if( direct ) {
            const std::string fn = resolve(*direct);
            if( externs.count(fn) ) before_unknown_call(place, types);
            I("bl", known_calls.count(pc) ? ".LFR" + std::to_string(func) : sym(fn));
        } else {
            before_unknown_call(place, types);
            I("blr", xr(TGT));
        }

        if( area ) I("add", "sp", "sp", imm(area));

        if( has_ret && is_float(ret) )      fput(0, d, d.slot_bytes);
        else if( has_ret && ! by_ref(ret) ) put(0, d);
        if(! dst.empty() && has_ret ) vars[dst] = d;
    }

    // ───────────── floats ─────────────

    // A value ready to be used, in v<v>: f64 in d, f32 in s, a f16 becomes a f32.
    void fvalue(int v, const Operand& o, const Ty& t) {
        const std::size_t size = size_of(t);
        fraw(v, o, size);
        if( size == 2 ) I("fcvt", fr(v, 4), fr(v, 2));
    }

    // the bits of a float, `size` bytes in v<v> -> the storage of `d`
    void fput(int v, const Entry& d, std::size_t size) {
        if( d.freg >= 0 ) { if( v != d.freg ) I("fmov", fr(d.freg, size), fr(v, size)); }
        else              fst(v, size, "x29", -d.off);
    }

    // a value made by `fvalue` or by an operation, in v<v> -> its slot
    void fresult(int v, const Entry& d) {
        if( d.slot_bytes == 2 ) I("fcvt", fr(v, 2), fr(v, 4));
        fput(v, d, d.slot_bytes);
    }

    // like `fvalue`, but a f32 / f64 that is in a register is used where it is
    int fin(int v, const Operand& o, const Ty& t) {
        if(! o.literal && size_of(t) >= 4 ) {
            const Entry& e = var(o.text);
            if( e.freg >= 0 && e.slot_bytes == size_of(t) ) return e.freg;
        }
        fvalue(v, o, t);
        return v;
    }

    static std::size_t work(std::size_t size) { return size == 8 ? 8 : 4; }

    // A NaN satisfies none of these, except `ne`.
    static const char* fcc_of(const std::string& o) {
        if( o == "feq" ) return "eq";
        if( o == "fne" ) return "ne";
        if( o == "flt" ) return "mi";
        if( o == "fle" ) return "ls";
        if( o == "fgt" ) return "gt";
        return "ge";
    }

    void float_op(const binary_op_t& op) {
        const Ty& t = op.operand;
        const std::size_t size = size_of(t), w = work(size);
        const std::string& o = op.op;

        if( is_comparison_op(o) ) {
            const int fa = fin(F0, op.a, t), fb = fin(F1, op.b, t);
            I("fcmp", fr(fa, w), fr(fb, w));
            Entry d = make_result(op.result);
            vars[op.dst] = d;
            // only the branch or the select right after reads it: the answer stays in the flags
            const auto* br  = next_is<struct branch_op>();
            const auto* sel = next_is<struct select_op>();
            if( fused(pc) && ((br && br->cond == op.dst) || (sel && sel->cond == op.dst)) ) {
                flags_at = pc;
                flags_cc = fcc_of(o);
                return;
            }
            I("cset", wr(target(d)), fcc_of(o));
            if( d.reg < 0 ) put(A, d);
            return;
        }

        Entry d = make_result(op.result);
        if( o == "frem" ) {
            fvalue(F0, op.a, t);
            fvalue(F1, op.b, t);
            uses_fmod = true;
            if( w == 4 ) { I("fcvt", fr(F0, 8), fr(F0, 4)); I("fcvt", fr(F1, 8), fr(F1, 4)); }
            I("bl", ".LFMOD");
            if( w == 4 ) I("fcvt", fr(F0, 4), fr(F0, 8));     // exact: the result fits
            fresult(F0, d);
        } else {
            const int fa = fin(F0, op.a, t), fb = fin(F1, op.b, t);
            const int dv = d.freg >= 0 ? d.freg : F0;           // made in its own register
            I(o, fr(dv, w), fr(fa, w), fr(fb, w));
            fresult(dv, d);
        }
        vars[op.dst] = d;
    }

    static bool huge_unsigned(const Ty& t) {                 // has values that don't fit in an i64
        return size_of(t) == 8 && ! is_signed_kind(t.kind);
    }

    void float_cast(const cast_op_t& op) {
        const Operand src{ op.src, false };
        Entry d = make_result(op.to);

        if( op.from.kind == op.to.kind ) {
            put(in(A, src), d);
        }
        else if(! is_float(op.from) ) {                      // integer -> float
            const int r = in(A, src);                        // extended by its own signedness
            const char* cvt = huge_unsigned(op.from) ? "ucvtf" : "scvtf";
            // A f16 comes from the f64: every integer that two roundings would get wrong is
            // beyond the biggest f16 anyway
            const std::size_t via = d.slot_bytes == 4 ? 4 : 8;
            const int v = d.freg >= 0 ? d.freg : F0;
            I(cvt, fr(v, via), xr(r));
            if( d.slot_bytes == 2 ) I("fcvt", fr(v, 2), fr(v, 8));
            fput(v, d, d.slot_bytes);
        }
        else if(! is_float(op.to) ) {                        // float -> integer, towards zero
            const std::size_t w = work(size_of(op.from));
            const int v = fin(F0, src, op.from);
            I(huge_unsigned(op.to) ? "fcvtzu" : "fcvtzs", xr(target(d)), fr(v, w));
            put(target(d), d);
        }
        else {                                               // float -> float, one rounding
            const std::size_t from = size_of(op.from), to = d.slot_bytes;
            fraw(F0, src, from);
            if( from == 2 ) { I("fcvt", fr(F0, to == 8 ? 8 : 4), fr(F0, 2)); }
            else            I("fcvt", fr(F0, to), fr(F0, from));
            fput(F0, d, to);
        }
        vars[op.dst] = d;
    }

    // ───────────── integers of more than 64 bits (see wide.hpp) ─────────────

    // x<r> = the address of the words of a value
    void wide_base(int r, const Operand& o, std::size_t n) {
        if( o.literal ) {
            std::string bytes;
            for( std::uint64_t w : aarch64_wide::words_of(o.text, n) )
                for( int k = 0; k < 64; k += 8 ) bytes.push_back(static_cast<char>(w >> k));
            label_address(r, data_label(bytes));
            return;
        }
        const Entry& e = var(o.text);
        if( e.addr || size_of(e.type) != n * 8 )
            throw std::runtime_error("codegen: '" + o.text + "' isn't an integer of " + std::to_string(n * 64) + " bits");
        slot_addr(r, e);
    }

    static std::string word(int base, std::size_t k) {
        return "[" + xr(base) + (k ? ", " + imm(static_cast<long long>(8 * k)) : "") + "]";
    }

    void wide_op(const binary_op_t& op) {
        const std::string& o = op.op;
        const std::size_t n = size_of(op.operand) / 8;

        if( is_comparison_op(o) ) {
            // `a > b` is `b < a`: a chain of `sbcs` only answers `<` and `>=`
            std::string cmp = o;
            Operand a = op.a, b = op.b;
            if( cmp.size() == 3 && (cmp.substr(1) == "gt" || cmp.substr(1) == "le") ) {
                cmp = cmp[0] + std::string(cmp.substr(1) == "gt" ? "lt" : "ge");
                std::swap(a, b);
            }
            wide_base(C, a, n);
            wide_base(D, b, n);

            const char* cc;
            if( cmp == "eq" || cmp == "ne" ) {
                for( std::size_t k = 0; k < n; k++ ) {
                    I("ldr", xr(A), word(C, k));
                    I("ldr", xr(B), word(D, k));
                    if( k ) { I("eor", xr(A), xr(A), xr(B)); I("orr", xr(E), xr(E), xr(A)); }
                    else    I("eor", xr(E), xr(A), xr(B));
                }
                I("cmp", xr(E), "#0");
                cc = cmp == "eq" ? "eq" : "ne";
            } else {
                for( std::size_t k = 0; k < n; k++ ) {
                    I("ldr", xr(A), word(C, k));
                    I("ldr", xr(B), word(D, k));
                    I(k ? "sbcs" : "subs", "xzr", xr(A), xr(B));
                }
                cc = cmp == "slt" ? "lt" : cmp == "sge" ? "ge" : cmp == "ult" ? "lo" : "hs";
            }

            I("cset", wr(A), cc);
            Entry d = make_result(op.result);
            put(A, d);
            vars[op.dst] = d;
            return;
        }

        Entry e = make_slot(op.result);

        if( o == "add" || o == "sub" ) {
            wide_base(C, op.a, n);
            wide_base(D, op.b, n);
            slot_addr(E, e);
            for( std::size_t k = 0; k < n; k++ ) {
                I("ldr", xr(A), word(C, k));
                I("ldr", xr(B), word(D, k));
                I(o == "add" ? (k ? "adcs" : "adds") : (k ? "sbcs" : "subs"), xr(A), xr(A), xr(B));
                I("str", xr(A), word(E, k));
            }
        } else if( o == "and" || o == "or" || o == "xor" ) {
            const std::string v = o == "and" ? "and" : o == "or" ? "orr" : "eor";
            wide_base(C, op.a, n);
            wide_base(D, op.b, n);
            slot_addr(E, e);
            for( std::size_t k = 0; k < n; k += 2 ) {
                const std::string at = imm(static_cast<long long>(8 * k));
                I("ldr", fr(F0, 16), "[" + xr(C) + ", " + at + "]");
                I("ldr", fr(F1, 16), "[" + xr(D) + ", " + at + "]");
                I(v, "v16.16b", "v16.16b", "v17.16b");
                I("str", fr(F0, 16), "[" + xr(E) + ", " + at + "]");
            }
        } else if( o == "mul" && n == 2 ) {
            wide_base(C, op.a, n);
            wide_base(D, op.b, n);
            slot_addr(E, e);
            I("ldp", xr(A), xr(B), word(C, 0));          // a0, a1
            I("ldp", xr(C), xr(D), word(D, 0));          // b0, b1
            I("mul", xr(T), xr(A), xr(D));               // a0 * b1
            I("madd", xr(T), xr(B), xr(C), xr(T));       // + a1 * b0
            I("umulh", xr(B), xr(A), xr(C));
            I("add", xr(T), xr(T), xr(B));
            I("mul", xr(A), xr(A), xr(C));
            I("stp", xr(A), xr(T), word(E, 0));
        } else if( o == "shl" || o == "shr" || o == "sar" ) {
            uses_shift = true;
            if( op.b.literal ) load_imm(2, static_cast<long long>(aarch64_wide::words_of(op.b.text, n)[0]));
            else             { wide_base(2, op.b, n); I("ldr", "x2", "[x2]"); }
            wide_base(1, op.a, n);
            slot_addr(0, e);
            load_imm(3, static_cast<long long>(n));
            load_imm(4, o == "shl" ? 0 : o == "shr" ? 1 : 2);
            I("bl", ".LWIDE_SHIFT");
        } else {
            const bool product = o == "mul";
            (product ? uses_multiply : uses_divide) = true;
            wide_base(1, op.a, n);
            wide_base(2, op.b, n);
            slot_addr(0, e);
            load_imm(3, static_cast<long long>(n));
            if(! product ) load_imm(4, (o[0] == 's' ? 1 : 0) + (o.substr(1) == "rem" ? 2 : 0));
            I("bl", product ? ".LWIDE_MUL" : ".LWIDE_DIV");
        }
        vars[op.dst] = e;
    }

    void wide_cast(const cast_op_t& op) {
        const std::size_t from = is_wide(op.from) ? size_of(op.from) / 8 : 1, to = size_of(op.to) / 8;
        const Operand src{ op.src, false };
        const bool sg = is_signed_kind(op.from.kind);
        Entry e = make_result(op.to);

        if(! is_wide(op.to) ) {                              // the low word, cut to the size
            wide_base(C, src, from);
            I("ldr", xr(A), word(C, 0));
            put(A, e);
            vars[op.dst] = e;
            return;
        }

        slot_addr(E, e);
        const std::size_t same = std::min(from, to);
        if( is_wide(op.from) ) {
            wide_base(C, src, from);
            copy(xr(C), 0, xr(E), 0, same * 8);
            if( to > from && sg ) I("ldr", xr(A), word(C, from - 1));
        } else {
            load_as(A, src, size_of(op.from), sg);
            I("str", xr(A), word(E, 0));
        }
        if( to > same ) {
            if( sg ) I("asr", xr(A), xr(A), "#63");
            else     I("mov", xr(A), "xzr");
            for( std::size_t k = same; k < to; k++ ) I("str", xr(A), word(E, k));
        }
        vars[op.dst] = e;
    }

    void routines() {
        auto put = [&](bool uses, bool& wrote, const char* text) {
            if( uses && ! wrote ) { emit(".text%s\n", text); wrote = true; }
        };
        put(uses_multiply, wrote_multiply, aarch64_wide::multiply);
        put(uses_divide,   wrote_divide,   aarch64_wide::divide);
        put(uses_shift,    wrote_shift,    aarch64_wide::shift);
        put(uses_fmod,     wrote_fmod,     aarch64_wide::fmod);
    }

    // ───────────── locations ─────────────

    static std::string lower(std::string n) {
        if(! n.empty() && n[0] == '%' ) n.erase(0, 1);
        for( auto& ch : n ) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        return n;
    }

    // the 64 and 32-bit names of a general register
    static std::pair<std::string, std::string> gpr_name(const std::string& name) {
        std::string n = lower(name);
        if( n == "fp" ) n = "x29";
        if( n == "lr" ) n = "x30";
        if( n == "sp" || n == "wsp" ) return { "sp", "wsp" };
        if( n == "xzr" || n == "wzr" ) return { "xzr", "wzr" };

        if( n.size() >= 2 && (n[0] == 'x' || n[0] == 'w') && n.find_first_not_of("0123456789", 1) == std::string::npos
            && n.size() <= 3 ) {
            const int k = std::stoi(n.substr(1));
            if( k <= 30 ) return { xr(k), wr(k) };
        }
        throw std::runtime_error("codegen: '" + name + "' is not a general register of aarch64");
    }

    // v<k> of a vreg location
    static int vreg_of(const Loc& l) {
        if( l.bits != 64 && l.bits != 128 )
            throw std::runtime_error("codegen: vector registers of " + std::to_string(l.bits)
                                     + " bits need SVE, which aarch64 extensors don't support (use 64 or 128)");
        const std::string n = lower(l.name);
        if( n.size() >= 2 && (n[0] == 'v' || n[0] == 'q' || n[0] == 'd')
            && n.size() <= 3 && n.find_first_not_of("0123456789", 1) == std::string::npos ) {
            const int k = std::stoi(n.substr(1));
            if( k <= 31 ) return k;
        }
        throw std::runtime_error("codegen: '" + l.name + "' is not a vector register (v0..v31)");
    }

    // location -> x9
    void loc_read(const Loc& l) {
        const std::size_t bytes = l.bits / 8;

        switch( l.space ) {
            case Loc::Space::reg: {
                auto [x, w] = gpr_name(l.name);
                if( l.bits == 32 ) { I("mov", wr(A), w); break; }
                I("mov", xr(A), x);
                if( l.bits < 64 ) I("ubfx", xr(A), xr(A), "#0", imm(static_cast<long long>(l.bits)));
                break;
            }

            case Loc::Space::sreg:
                I("mrs", xr(A), lower(l.name));
                if( l.bits < 64 ) I("ubfx", xr(A), xr(A), "#0", imm(static_cast<long long>(l.bits)));
                break;

            case Loc::Space::io:            // no port I/O on ARM: io_* is memory-mapped, like mem_*
            case Loc::Space::mem:
                load_imm(B, static_cast<long long>(l.addr));
                ld(A, bytes, false, xr(B), 0);
                break;

            case Loc::Space::vreg:
                throw std::runtime_error("codegen: a vector register can't be read as a scalar");
        }
    }

    // x9 -> location
    void loc_write(const Loc& l) {
        const std::size_t bytes = l.bits / 8;

        switch( l.space ) {
            case Loc::Space::reg: {
                auto [x, w] = gpr_name(l.name);
                if( l.bits == 64 )      I("mov", x, xr(A));
                else if( l.bits == 32 ) I("mov", w, wr(A));
                else                    I("bfi", x, xr(A), "#0", imm(static_cast<long long>(l.bits)));
                break;
            }

            case Loc::Space::sreg:
                I("msr", lower(l.name), xr(A));
                break;

            case Loc::Space::io:
            case Loc::Space::mem:
                load_imm(B, static_cast<long long>(l.addr));
                st(A, bytes, xr(B), 0);
                break;

            case Loc::Space::vreg:
                throw std::runtime_error("codegen: a vector register can't be written as a scalar");
        }
    }

public:
    using codegen_interface_methods::codegen_interface_methods;

    // The passes of src/codegen/passes.hpp, all of them: `select` is a csel, `vsum` uses NEON.
    void program(Ins& ins) override {
        ir_passes::optimize_program(ins, entrypoint, [](const Ty& t) { return size_of(t); },
                                    ir_passes::Options{ .vector_sums = true, .selects = true });
        prog = &ins;
    }
    void at(std::size_t i) override { pc = i; }

    // instructions made with a routine of wide.hpp (a `bl`): they lose x0..x17 like a call
    static bool calls_routine(const Instruction& it) {
        if( std::holds_alternative<struct syscall_op>(it) ) return true;     // x0 comes back changed
        auto* b = std::get_if<struct binary_op>(&it);
        return b && (is_wide(b->operand) || b->op == "frem");
    }

    // A function that starts with `if cond : return x;` answers it before building its frame (as
    // x86_64 does): the test on the argument registers, the answer in x0, `ret`.
    std::pair<std::size_t, std::size_t> answered{ 1, 0 };       // instructions it makes useless
    std::string go_on;                                          // and where the body continues
    bool skipped() const { return pc >= answered.first && pc <= answered.second; }

    // Recursive calls made where the answer to that first test is known to be "go on", because the
    // parameter it looks at was tested and hasn't changed: they enter the function after the test.
    std::unordered_set<std::size_t> known_calls;

    template<class Args>
    void find_known_calls(const struct prologue& pro, const struct binary_op& cmp, const struct branch_op& branch, const Args& params) {
        if( cmp.a.literal || ! cmp.b.literal ) return;
        for( const auto& p : pro.params ) if( size_of(p) != 8 ) return;

        ir_passes::Code body;
        for( std::size_t i = fn_first; ; i++ ) {
            body.push_back(prog->set[i]);
            if( std::holds_alternative<struct epilogue>(prog->set[i]) ) break;
        }
        ir_passes::Shape s(body, false);
        const std::string p = s.root(cmp.a.text);
        std::size_t at = 0;
        while( at < params.size() && params[at].name != p ) at++;
        if( at == params.size() || ! s.plain(p) ) return;

        // before each instruction: does every way to get here go through the test?
        std::vector<char> holds(body.size() + 1, 1);
        holds[0] = 0;
        for( bool changed = true; changed; ) {
            changed = false;
            auto reach = [&](std::size_t k, bool v) { if( holds[k] && ! v ) { holds[k] = 0; changed = true; } };
            for( std::size_t i = 0; i < body.size(); i++ ) {
                const bool now = holds[i];
                if( auto* st = std::get_if<struct store_op>(&body[i]) ) { reach(i + 1, now && s.root(st->target) != p); continue; }
                if( std::holds_alternative<struct ret_op>(body[i]) ) continue;
                if( auto* br = std::get_if<struct br_op>(&body[i]) ) {
                    if( auto l = s.labels.find(br->target); l != s.labels.end() ) reach(l->second, now);
                    continue;
                }
                auto* br = std::get_if<struct branch_op>(&body[i]);
                if(! br ) { reach(i + 1, now); continue; }
                auto* t = i ? std::get_if<struct binary_op>(&body[i - 1]) : nullptr;
                const bool same = t && t->dst == br->cond && t->op == cmp.op && t->operand.kind == cmp.operand.kind
                               && ! t->a.literal && s.root(t->a.text) == p && t->b.literal && t->b.text == cmp.b.text;
                if( auto l = s.labels.find(br->target); l != s.labels.end() )
                    reach(l->second, now || (same && br->nonzero == branch.nonzero));
                reach(i + 1, now || (same && br->nonzero != branch.nonzero));
            }
        }
        for( std::size_t i = 0; i < body.size(); i++ ) {
            auto* call = std::get_if<struct call_op>(&body[i]);
            if( call && holds[i] && resolve(call->callee) == current && call->args.size() == params.size()
                && ! call->args[at].literal && s.root(call->args[at].text) == p ) known_calls.insert(fn_first + i);
        }
    }

    void early_return(const struct prologue& pro) {
        if( current == entrypoint || by_ref(pro.ret) || is_float(pro.ret) || is_wide(pro.ret)
            || pro.params.empty() || pro.params.size() > 8 ) return;
        for( const auto& p : pro.params )
            if( is_tuple(p) || is_vec(p) || is_float(p) || size_of(p) > 8 ) return;

        std::size_t k = pc + 1;
        auto* names = std::get_if<struct destroyer_op>(&prog->set[k]);
        if(! names || names->args.size() != pro.params.size() ) return;

        std::unordered_map<std::string, Entry> seen;
        for( std::size_t i = 0; i < pro.params.size(); i++ ) {
            Entry e;
            e.type       = pro.params[i];
            e.slot_bytes = size_of(e.type);
            e.reg        = static_cast<int>(i);
            seen[names->args[i].name] = e;
        }

        auto loads = [&] {
            for( k++; ; k++ ) {
                auto* l = std::get_if<struct load_op>(&prog->set[k]);
                if(! l || ! seen.count(l->src) ) return;
                Entry e = seen[l->src];
                seen[l->dst] = e;
            }
        };
        auto known = [&](const Operand& o) { return o.literal || seen.count(o.text); };

        loads();
        auto* cmp = std::get_if<struct binary_op>(&prog->set[k]);
        if(! cmp || ! regalloc::is_compare(cmp->op) || is_float_op(cmp->op) || is_wide(cmp->operand)
            || ! fused(k) || ! known(cmp->a) || ! known(cmp->b) ) return;
        const std::size_t from = k++;
        if(! std::holds_alternative<struct branch_op>(prog->set[k]) ) return;
        const auto& branch = std::get<struct branch_op>(prog->set[k]);
        if( branch.cond != cmp->dst ) return;
        loads();
        static const std::unordered_map<std::string, std::string> simple = {
            { "add", "add" }, { "sub", "sub" }, { "mul", "mul" }, { "and", "and" }, { "or", "orr" }, { "xor", "eor" } };
        const struct binary_op* sum = std::get_if<struct binary_op>(&prog->set[k]);      // return x + 1
        if( sum ) {
            if(! simple.count(sum->op) || size_of(sum->operand) != 8 || size_of(sum->result) != 8
                || ! known(sum->a) || ! known(sum->b) ) return;
            k++;
        }
        auto* ret = std::get_if<struct ret_op>(&prog->set[k]);
        if(! ret || (sum ? ret->value.literal || ret->value.text != sum->dst : ! known(ret->value)) ) return;

        // already answered: the body doesn't have to ask again
        answered = { from, k };
        go_on    = branch.target;

        find_known_calls(pro, *cmp, branch, names->args);

        vars = std::move(seen);
        for( std::size_t i = 0; i < pro.params.size(); i++ )
            normalize(static_cast<int>(i), size_of(pro.params[i]), is_signed_kind(pro.params[i].kind));

        // the test, as binary_op makes it (x9 / x10 are not argument registers)
        const std::size_t size = size_of(cmp->operand);
        const std::string& o = cmp->op;
        const bool sg = o[0] == 's' || ((o == "eq" || o == "ne") && is_signed_kind(cmp->operand.kind));
        const char* cc = cc_of(o);
        const int ra = in_as(A, cmp->a, size, sg);
        long long v = 0;
        if( cmp->b.literal && (v = wrap(parse_lit(cmp->b.text), size, sg)) > -4096 && v < 4096 ) {
            I(v < 0 ? "cmn" : "cmp", xr(ra), imm(v < 0 ? -v : v));
        } else {
            const int rb = in_as(B, cmp->b, size, sg);
            I("cmp", xr(ra), xr(rb));
        }
        const std::string frame = ".LFR" + std::to_string(func);
        I(std::string("b.") + (branch.nonzero ? cc : inverse_cc(cc)), frame);

        // the answer, in x0 (the arguments are read before x0 is written)
        if( sum ) {
            const int a = in(A, sum->a), b = in(B, sum->b);
            I(simple.at(sum->op), "x0", xr(a), xr(b));
        } else {
            load_operand(0, ret->value);
        }
        I("ret");
        put_label(frame);
        vars.clear();
    }

    void prologue(prologue_t prologue) override {
        stack_sz = 0, vscratch = 0;
        current  = prologue.identifier;
        vars.clear();
        param_slots.clear();

        std::size_t last = pc;
        while( ! std::holds_alternative<struct epilogue>(prog->set[last]) ) last++;
        fn_first = pc;
        plan = regalloc::Pass(prog->set, pc, last, pools()).run(
            [](const Ty& t) { return size_of(t); }, [](morgana_type k) { return is_signed_kind(k); },
            regalloc::Features{ .x86_folds = false, .float_registers = true, .half_in_gpr = false, .a64_addresses = true },
            calls_routine);
        by_slot.assign(plan.slots.size(), {});
        saved_at.clear();
        flags_at = static_cast<std::size_t>(-1);
        answered = { 1, 0 };
        known_calls.clear();

        into = false;
        shown = prologue.exported || current == entrypoint;
        open_symbol(current);
        emit(".LFP%d:\n", func);
        into = true;

        early_return(prologue);
        open_body();

        fn_ret  = prologue.ret;
        fn_sret = by_ref(fn_ret);

        if( fn_sret ) {
            sret_off = alloca_bytes(8, 8);
            st(8, 8, "x29", -sret_off);
        }

        fsaved_at.clear();
        if( current != entrypoint ) {
            for( std::size_t k = 0; k < plan.used_saved.size(); k++ )        saved_at.push_back(alloca_bytes(8, 8));
            for( std::size_t k = 0; k < plan.used_saved_floats.size(); k++ ) fsaved_at.push_back(alloca_bytes(8, 8));
        }

        std::size_t nstack = 0;
        const std::vector<Place> place = places(prologue.params, nstack);

            // a parameter can be given a register where another one arrives: they move in parallel,
        // after what only reads them
        std::vector<Move> moves;
        for( std::size_t k = 0; k < prologue.params.size(); k++ ) {
            const Ty& p = prologue.params[k];
            Entry e = make_slot(p, static_cast<int>(k));
            param_slots.push_back(e);

            const Place& at = place[k];
            if( at.fpr >= 0 ) {
                fput(at.fpr, e, e.slot_bytes);
            } else if( at.gpr >= 0 ) {
                if( by_ref(p) ) copy(xr(at.gpr), 0, "x29", -e.off, e.slot_bytes);
                else            moves.push_back({ e.reg, at.gpr, [this, e](int r) { put(r, e); } });
            } else {
                // the caller's stack arguments, right above the frame record
                const long from = 16 + 8 * at.stack;
                if( by_ref(p) ) {
                    ld(A, 8, false, "x29", from);
                    copy(xr(A), 0, "x29", -e.off, e.slot_bytes);
                } else {
                    moves.push_back({ e.reg, -1, [this, e, from](int) { ld(A, e.slot_bytes, false, "x29", from); put(A, e); } });
                }
            }
        }
        move_all(std::move(moves));
    }

    void epilogue(epilogue_t) override {
        const std::string body = close_body();
        const std::size_t frame = normalized_stacksz();
        const bool entry = current == entrypoint;

        into = true;
        if( entry ) {
            if( lse() == Lse::asks && uses_atomics() ) ask_lse();
            open_entry(frame);
        } else {
            I("stp", "x29", "x30", "[sp, #-16]!");
            I("mov", "x29", "sp");
            if( frame ) grow_stack(frame);
            for( std::size_t k = 0; k < saved_at.size(); k++ )  st(plan.used_saved[k], 8, "x29", -saved_at[k]);
            for( std::size_t k = 0; k < fsaved_at.size(); k++ ) fst(plan.used_saved_floats[k] - 32, 8, "x29", -fsaved_at[k]);
        }

        std::fwrite(body.data(), 1, body.size(), output);
        put_label(".LFE" + std::to_string(func));

        if( entry ) {
            close_entry();
        } else {
            for( std::size_t k = 0; k < saved_at.size(); k++ )  ld(plan.used_saved[k], 8, false, "x29", -saved_at[k]);
            for( std::size_t k = 0; k < fsaved_at.size(); k++ ) fld(plan.used_saved_floats[k] - 32, 8, "x29", -fsaved_at[k]);
            I("mov", "sp", "x29");
            I("ldp", "x29", "x30", "[sp], #16");
            I("ret");
        }

        into = false;
        close_symbol(current);
        routines();

        func++;
    }

    void extern_op(extern_op_t op) override {
        externs.insert(op.name);

        bool old = into;
        into = false;
        emit(".extern %s\n", c(op.name));
        into = old;
    }

    void unfold_op(unfold_op_t) override {}

    void destroyer_op(destroyer_op_t op) override {
        for( std::size_t k = 0; k < op.args.size() && k < param_slots.size(); k++ )
            vars[op.args[k].name] = param_slots[k];
    }

    void alloc_op(alloc_op_t op) override {
        vars[op.dst] = make_result(op.type);
    }

    void ptr_to_op(ptr_to_op_t op) override {
        const Ty ptr = make_ty(morgana_type::mptr);

        if( op.function ) {
            Entry d = make_result(ptr);
            function_address(resolve(op.target), target(d));
            put(target(d), d);
            vars[op.dst] = d;
            return;
        }

        Entry e = var(op.target);
        e.type = ptr;
        e.addr = true;
        vars[op.dst] = e;
    }

    void move_op(move_op_t op) override {
        auto it = vars.find(op.src);
        if( it != vars.end() ) { vars[op.dst] = it->second; return; }

        fn_alias[op.dst] = resolve(op.src);
    }

    void load_op(load_op_t op) override {
        Entry e = var(op.src);
        e.addr = false;
        vars[op.dst] = e;
    }

    void pack_op(pack_op_t op) override {
        Entry d = make_slot(op.type);

        std::vector<std::size_t> offs;
        tuple_layout(op.type.tuple, nullptr, &offs);

        for( std::size_t k = 0; k < op.elements.size(); k++ ) {
            const auto& decl = op.type.tuple.elements[k];
            Ty el = make_ty(decl.first, decl.second);
            const Entry& s = var(op.elements[k]);
            const long to = -d.off + static_cast<long>(offs[k]);

            if( s.addr ) {
                slot_addr(A, s);
                st(A, 8, "x29", to);
            } else if( s.reg >= 0 ) {
                st(s.reg, size_of(el), "x29", to);
            } else if( s.freg >= 0 ) {
                fst(s.freg, size_of(el), "x29", to);
            } else {
                copy("x29", -s.off, "x29", to, size_of(el));
            }
        }

        vars[op.dst] = d;
    }

    // <dst> = extract <type> <tuple>, <index>
    void extract_op(extract_op_t op) override {
        const Entry& s = var(op.src);

        std::vector<std::size_t> offs;
        tuple_layout(s.type.tuple, nullptr, &offs);

        Entry d = make_result(op.type);
        const long from = -s.off + static_cast<long>(offs[op.index]);
        if( d.reg >= 0 )       ld(d.reg, d.slot_bytes, is_signed_kind(d.type.kind), "x29", from);
        else if( d.freg >= 0 ) fld(d.freg, d.slot_bytes, "x29", from);
        else                   copy("x29", from, "x29", -d.off, d.slot_bytes);
        vars[op.dst] = d;
    }

    // The address that regalloc folded into the access at `pc`, of `size` bytes (see
    // Features::a64_addresses): its registers are x10 and x11 when the values aren't in one.
    bool folded(Mem& m, std::size_t size) {
        auto it = plan.address.find(pc - fn_first);
        if( it == plan.address.end() ) return false;
        const regalloc::Address& a = it->second;
        auto reg = [&](int slot, int tmp) {
            const Entry& e = by_slot[slot];
            if( e.reg >= 0 && ! e.addr ) return e.reg;
            load_word(tmp, e);
            return tmp;
        };
        const int base = reg(a.base, B);
        if( a.index < 0 ) { m = address(xr(base), a.disp, size); return true; }
        const int index = reg(a.index, C);
        std::string text = "[" + xr(base) + ", " + xr(index);
        if( a.scale > 1 ) text += ", lsl #" + std::to_string(a.scale == 2 ? 1 : a.scale == 4 ? 2 : 3);
        m = { text + "]", false };
        return true;
    }

    void deref_op(deref_op_t op) override {
        if( plan.skip[pc - fn_first] ) return;
        if( Mem m; folded(m, size_of(op.type)) ) {
            Entry d = make_result(op.type);
            const std::size_t n = d.slot_bytes;
            if( d.reg >= 0 )       ld(d.reg, n, is_signed_kind(d.type.kind), m);
            else if( d.freg >= 0 ) fld(d.freg, n, m);
            else                 { ld(A, n, false, m); st(A, n, "x29", -d.off); }
            vars[op.dst] = d;
            return;
        }
        const Entry src = var(op.src);

        int base = B;
        if( op.via_lea ) slot_addr(B, src);
        else if( src.reg >= 0 && ! src.addr ) base = src.reg;
        else             load_word(B, src);

        Entry d = make_result(op.type);
        if( d.reg >= 0 )       ld(d.reg, d.slot_bytes, is_signed_kind(d.type.kind), xr(base), 0);
        else if( d.freg >= 0 ) fld(d.freg, d.slot_bytes, xr(base), 0);
        else                   copy(xr(base), 0, "x29", -d.off, d.slot_bytes);
        vars[op.dst] = d;
    }

    void store_op(store_op_t op) override {
        const Entry t = var(op.target);
        const std::size_t n = t.slot_bytes;

        if( is_wide(t.type) ) {
            wide_base(B, op.value, n / 8);
            copy(xr(B), 0, "x29", -t.off, n);
            return;
        }

        if(! op.value.literal ) {
            const Entry& s = var(op.value.text);

            if( is_tuple(s.type) && ! s.addr ) {
                copy("x29", -s.off, "x29", -t.off, std::min(n, size_of(s.type)));
                return;
            }
        }

        if( n != 1 && n != 2 && n != 4 && n != 8 )
            throw std::runtime_error("codegen: can't store a scalar into '" + op.target + "'");

        if( t.freg >= 0 ) {                                  // the bits, as they are
            if(! op.value.literal ) {
                const Entry& s = var(op.value.text);
                if( s.freg == t.freg ) return;
            }
            fraw(t.freg, op.value, n);
            return;
        }
        if( t.reg >= 0 ) {
            if( op.value.literal ) {
                load_imm(t.reg, wrap(parse_lit(op.value.text), n, is_signed_kind(t.type.kind)));
                return;
            }
            const Entry& s = var(op.value.text);
            if( s.reg == t.reg && ! s.addr && extended(s, n, is_signed_kind(t.type.kind)) ) return;    // the same place
            put(in(A, op.value), t);
            return;
        }
        st(in(A, op.value), n, "x29", -t.off);
    }

    void storep_op(storep_op_t op) override {
        if( plan.address.count(pc - fn_first) ) {
            const std::size_t n = size_of(op.type);
            if(! op.value.literal && n >= 4 ) {
                const Entry& v = var(op.value.text);
                if( v.freg >= 0 && v.slot_bytes == n ) { Mem m; folded(m, n); fst(v.freg, n, m); return; }
            }
            const int r = in(A, op.value);       // first: reading it can use x17, which the address can too
            Mem m;
            folded(m, n);
            st(r, n, m);
            return;
        }
        const Entry p = var(op.ptr);

        int base = B;
        if( op.via_lea ) slot_addr(B, p);
        else if( p.reg >= 0 && ! p.addr ) base = p.reg;
        else             load_word(B, p);

        if( is_wide(op.type) ) {
            const std::size_t n = size_of(op.type);
            wide_base(C, op.value, n / 8);
            copy(xr(C), 0, xr(base), 0, n);
            return;
        }
        if( is_tuple(op.type) ) {
            const Entry& s = var(op.value.text);
            copy("x29", -s.off, xr(base), 0, size_of(op.type));
            return;
        }

        st(in(A, op.value), size_of(op.type), xr(base), 0);
    }

    void str_op(str_op_t op) override {
        Entry d = make_result(make_ty(morgana_type::mptr));
        label_address(target(d), data_label(op.bytes));
        put(target(d), d);
        vars[op.dst] = d;
    }

    void call_op(call_op_t op) override {
        call_common(op.dst, op.ret, op.args, op.types, op.sret, &op.callee, nullptr, false);
    }

    void call_indirect_op(call_indirect_op_t op) override {
        Entry t = var(op.target);
        call_common(op.dst, op.ret, op.args, op.types, op.sret, nullptr, &t, op.via_lea);
    }

    void ret_op(ret_op_t op) override {
        if( skipped() ) return;
        if( is_wide(fn_ret) ) {
            const std::size_t n = size_of(fn_ret);
            ld(A, 8, false, "x29", -sret_off);
            wide_base(B, op.value, n / 8);
            copy(xr(B), 0, xr(A), 0, n);
        } else if( fn_sret ) {
            if( op.value.literal )
                throw std::runtime_error("codegen: a tuple function can't return a literal");

            const Entry& s = var(op.value.text);
            ld(A, 8, false, "x29", -sret_off);
            copy("x29", -s.off, xr(A), 0, size_of(fn_ret));
        } else if( is_float(fn_ret) ) {
            fraw(0, op.value, size_of(fn_ret));
        } else {
            load_operand(0, op.value);
        }

        if(! next_is<struct epilogue>() ) I("b", ".LFE" + std::to_string(func));
    }

    // Linux: number in x8, arguments in x0..x5, result in x0
    void syscall_op(syscall_op_t op) override {
        std::vector<Move> moves;
        for( std::size_t k = 0; k < op.args.size(); k++ )
            moves.push_back(move_of(static_cast<int>(k), op.args[k]));
        move_all(std::move(moves));

        system_call(parse_lit(op.number));

        Entry d = make_result(make_ty(morgana_type::mi64));
        put(0, d);
        vars[op.dst] = d;
    }

    // ARMv8.1 does each operation in one instruction, and the first ARM64 don't have them.
    enum class Lse { always, asks };
    virtual Lse lse() const { return Lse::asks; }

    // w<r> <- not zero if this processor has them. The entry of the program asked Linux.
    virtual void has_lse(int r) {
        I("adrp", xr(r), "__morgana_lse");
        I("ldrb", wr(r), "[" + xr(r) + ", :lo12:__morgana_lse]");
    }

    bool uses_atomics() const {
        for( const auto& it : prog->set )
            if( auto* o = std::get_if<atomic_op_t>(&it); o && ! o->args.empty() && o->op != "load" && o->op != "store" ) return true;
        return false;
    }

    // What the kernel leaves in the stack: argc, argv, 0, the environment, 0, and pairs that tell about the
    // machine. The 16 is what the processor has, and its bit 8 these instructions. A library has no entry:
    // it stays with 0, and with the loops, that work in all.
    virtual void ask_lse() {
        emit(".comm __morgana_lse, 1, 1\n.hidden __morgana_lse\n"
             "ldr x9, [sp]\n"
             "add x10, sp, #16\n"
             "add x10, x10, x9, lsl #3\n"
             ".LSEa: ldr x9, [x10], #8\n"
             "cbnz x9, .LSEa\n"
             ".LSEb: ldp x9, x11, [x10], #16\n"
             "cbz x9, .LSEc\n"
             "cmp x9, #16\n"
             "b.ne .LSEb\n"
             "ubfx x11, x11, #8, #1\n"
             "adrp x9, __morgana_lse\n"
             "strb w11, [x9, :lo12:__morgana_lse]\n"
             ".LSEc:\n");
    }

    // The address in x0 and the values in x1 and x2. ldaxr / stlxr and ldar / stlr are in every ARM64,
    // and among them they are seen in one order by all the cores. The `a` is who acquires, the `l` who
    // releases, and the monotonic ones have none.
    void atomic_op(atomic_op_t op) override {
        if( op.op == "fence" ) { I("dmb", op.order == "acquire" ? "ishld" : "ish"); return; }
        if( op.op == "pause" ) { I("yield"); return; }

        std::vector<Move> moves;
        for( std::size_t k = 0; k < op.args.size(); k++ ) moves.push_back(move_of(static_cast<int>(k), op.args[k]));
        move_all(std::move(moves));

        const std::size_t n = size_of(op.type);
        const std::string s = n == 1 ? "b" : n == 2 ? "h" : "";
        auto r = [&](int k) { return n == 8 ? xr(k) : wr(k); };
        const std::string label = ".LAT" + std::to_string(func) + "_" + std::to_string(pc);

        const std::string how = std::string(op.acquires() ? "a" : "") + (op.releases() ? "l" : "") + s;
        const std::string ld = (op.acquires() ? "ldaxr" : "ldxr") + s, st = (op.releases() ? "stlxr" : "stxr") + s;

        if( op.op == "store" )     { I((op.releases() ? "stlr" : "str") + s, r(1), "[x0]"); return; }
        if( op.op == "load" ) {
            I((op.acquires() ? "ldar" : "ldr") + s, r(3), "[x0]");
            Entry d = make_result(op.type);
            put(3, d);
            vars[op.dst] = d;
            return;
        }

        const bool asks = lse() == Lse::asks;
        if( asks ) { has_lse(6); I("cbz", "w6", label + "o"); }
        emit(".arch_extension lse\n");
        if( op.op == "add" )       I("ldadd" + how, r(1), r(3), "[x0]");
        else if( op.op == "sub" )  { I("neg", r(4), r(1)); I("ldadd" + how, r(4), r(3), "[x0]"); }
        else if( op.op == "and" )  { I("mvn", r(4), r(1)); I("ldclr" + how, r(4), r(3), "[x0]"); }
        else if( op.op == "or" )   I("ldset" + how, r(1), r(3), "[x0]");
        else if( op.op == "xor" )  I("ldeor" + how, r(1), r(3), "[x0]");
        else if( op.op == "swap" ) I("swp" + how, r(1), r(3), "[x0]");
        else                       { I("mov", r(3), r(1)); I("cas" + how, r(3), r(2), "[x0]"); }
        if( asks ) { I("b", label + "d"); put_label(label + "o"); }

        if(! asks ) {}
        else if( op.op == "cas" ) {
            if( n < 4 ) I(n == 1 ? "uxtb" : "uxth", "w1", "w1");
            put_label(label);
            I(ld, r(3), "[x0]");
            I("cmp", r(3), r(1));
            I("b.ne", label + "e");
            I(st, "w5", r(2), "[x0]");
            I("cbnz", "w5", label);
            put_label(label + "e");
        } else {
            put_label(label);
            I(ld, r(3), "[x0]");
            if( op.op != "swap" ) I(op.op == "or" ? "orr" : op.op == "xor" ? "eor" : op.op, r(4), r(3), r(1));
            I(st, "w5", r(op.op == "swap" ? 1 : 4), "[x0]");
            I("cbnz", "w5", label);
        }
        if( asks ) put_label(label + "d");
        if( op.dst.empty() ) return;

        Entry d = make_result(op.type);
        put(3, d);
        vars[op.dst] = d;
    }

    // x<k>, w<k>, or 32 + k for v<k> (also b, h, s, d and q)
    static int asm_register(std::string n, bool operand) {
        for( auto& ch : n ) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        if( n == "lr" ) n = "x30";
        if( n == "fp" ) n = "x29";
        if( ! operand ) for( const char* o : { "memory", "flags", "cc", "nzcv", "fpsr" } ) if( n == o ) return -1;
        const std::string number = n.size() > 1 ? n.substr(1) : "";
        if( ! number.empty() && number.size() < 3 && number.find_first_not_of("0123456789") == std::string::npos ) {
            const int k = std::stoi(number);
            if( std::string("vbhsdq").find(n[0]) != std::string::npos && k < 32 ) return 32 + k;
            if( (n[0] == 'x' || n[0] == 'w') && k <= 30 ) {
                if( k == 18 || k == 29 )        throw std::runtime_error("codegen: asm: `" + n + "` belongs to the system or to the frame of the function");
                if( operand && (k == 17 || k == 30) ) throw std::runtime_error("codegen: asm: `" + n + "` can't hold an operand");
                return k;
            }
        }
        throw std::runtime_error("codegen: asm: there is no register `" + n + "` in aarch64");
    }

    // As in x86_64: the operands are loaded right before and stored right after, and what a call would keep is saved
    void asm_op(asm_op_t op) override {
        std::vector<int> general, vectors;
        for( int r = 0; r < 16; r++ ) general.push_back(r);
        for( int r = 19; r < 29; r++ ) general.push_back(r);
        for( int v = 0; v < 32; v++ ) vectors.push_back(32 + (v < 8 ? v : v < 24 ? v + 8 : v - 16));     // v8..v15 last
        const AsmRegisters regs = asm_registers(op, general, vectors, asm_register, [](const Ty&) { return 1; });
        for( std::size_t k = 0; k < op.parts.size(); k++ )
            if( regs.at[k] >= 32 && size_of(op.parts[k].type) < 4 ) throw std::runtime_error("codegen: asm: a vreg holds 4 or 8 bytes, not a " + type_name(op.parts[k].type));

        auto keep  = [&](int r, long off) { if( r >= 32 ) fst(r - 32, 8, "x29", -off); else st(r, 8, "x29", -off); };
        auto fetch = [&](int r, long off) { if( r >= 32 ) fld(r - 32, 8, "x29", -off); else ld(r, 8, false, "x29", -off); };

        std::vector<std::pair<int, long>> kept;
        for( int r : regs.lost ) if( (r >= 19 && r <= 28) || (r >= 40 && r <= 47) ) { kept.push_back({ r, alloca_bytes(8, 8) }); keep(r, kept.back().second); }

        std::vector<long> address(op.parts.size()), waits(op.parts.size());
        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            const auto& p = op.parts[k];
            if( p.place >= 0 && ! var(op.args[p.place].text).addr ) {
                load_operand(TGT, op.args[p.place]);
                st(TGT, 8, "x29", -(address[k] = alloca_bytes(8, 8)));
            }
            if( p.value < 0 || op.args[p.value].literal ) continue;
            const Entry& e = var(op.args[p.value].text);
            const int from = e.addr ? -1 : e.reg >= 0 ? e.reg : e.freg >= 0 ? 32 + e.freg : -1;
            if( from >= 0 && from != regs.at[k] && regs.loses(from) ) {
                load_operand(TGT, op.args[p.value]);
                st(TGT, 8, "x29", -(waits[k] = alloca_bytes(8, 8)));
            }
        }
        for( bool vector : { true, false } )        // a literal goes to a vector through x16
            for( std::size_t k = 0; k < op.parts.size(); k++ ) {
                const int r = regs.at[k], v = op.parts[k].value;
                if( v < 0 || vector != (r >= 32) ) continue;
                if( waits[k] )    fetch(r, waits[k]);
                else if( vector ) { load_operand(TGT, op.args[v]); I("fmov", fr(r - 32, 8), xr(TGT)); }
                else              load_operand(r, op.args[v]);
            }

        emit("%s", c(asm_text(op, [&](std::size_t k, const std::string& form) {
            const int r = regs.at[k];
            const std::size_t n = size_of(op.parts[k].type);
            if( r < 32 && (form.empty() ? n <= 4 : form == "32") ) return wr(r);
            if( r < 32 && (form.empty() || form == "64") )         return xr(r);
            if( r >= 32 && form.empty() )                          return fr(r - 32, n);
            if( r >= 32 && form == "v" )                           return "v" + std::to_string(r - 32);
            for( std::size_t size : { 4, 8, 16 } ) if( r >= 32 && form == std::to_string(8 * size) ) return fr(r - 32, size);
            throw std::runtime_error("codegen: asm: `{" + std::to_string(k) + ":" + form + "}`: a reg is seen as 32 or 64, and a vreg as 32, 64, 128 or v");
        })));

        // all to the frame, and from there to where they go: x16 is only an operand until here
        long result = 0;
        Ty type;
        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            const auto& p = op.parts[k];
            const bool gives = p.place < 0 && p.value < 0;
            if( p.place < 0 && ! gives ) continue;
            keep(regs.at[k], waits[k] = alloca_bytes(8, 8));
            if( gives ) { result = waits[k]; type = p.type; }
        }
        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            if( op.parts[k].place < 0 ) continue;
            const std::size_t n = size_of(op.parts[k].type);
            ld(A, 8, false, "x29", -waits[k]);
            if( address[k] ) { ld(TGT, 8, false, "x29", -address[k]); st(A, n, "x16", 0); }
            else             st(A, n, "x29", -var(op.args[op.parts[k].place].text).off);
        }
        for( const auto& [r, off] : kept ) fetch(r, off);
        if( op.dst.empty() ) return;

        Entry d = make_result(type);
        ld(A, 8, false, "x29", -result);
        put(A, d);
        vars[op.dst] = d;
    }

    virtual bool linux_kernel() const { return true; }

    // clone and exit go straight to the kernel. What the new thread needs is left in its stack: when it
    // wakes up it has no frame, and none of this function's variables.
    void thread_op(thread_op_t op) override {
        if(! linux_kernel() ) { codegen_interface_methods::thread_op(op); return; }

        std::vector<Move> moves;
        if( op.op == "end" ) {
            for( int k = 0; k < 2; k++ ) moves.push_back(move_of(k, op.args[static_cast<std::size_t>(k)]));
            move_all(std::move(moves));
            system_call(215);
            I("mov", "x0", "xzr");
            system_call(93);
            return;
        }
        static const int ARG[5] = { 3, 4, 1, 0, 2 };            // function, argument, stack, flags, id
        for( std::size_t k = 0; k < 5; k++ ) moves.push_back(move_of(ARG[k], op.args[k]));
        move_all(std::move(moves));

        const std::string old = ".LTH" + std::to_string(func) + "_" + std::to_string(pc);
        I("stp", "x3", "x4", "[x1, #-16]!");
        I("mov", "x4", "x2");
        I("mov", "x3", "xzr");
        system_call(220);
        I("cbnz", "x0", old);
        I("mov", "x29", "xzr");
        I("mov", "x30", "xzr");
        I("ldp", "x1", "x0", "[sp], #16");
        I("blr", "x1");
        I("mov", "x0", "xzr");
        system_call(93);
        put_label(old);

        Entry d = make_result(make_ty(morgana_type::mi64));
        put(0, d);
        vars[op.dst] = d;
    }

    static const char* cc_of(const std::string& o) {
        static const std::unordered_map<std::string, const char*> cc = {
            { "eq", "eq" },  { "ne", "ne" },
            { "slt", "lt" }, { "sle", "le" }, { "sgt", "gt" }, { "sge", "ge" },
            { "ult", "lo" }, { "ule", "ls" }, { "ugt", "hi" }, { "uge", "hs" },
        };
        auto it = cc.find(o);
        if( it == cc.end() ) throw std::runtime_error("codegen: unknown binary operation '" + o + "'");
        return it->second;
    }

    static const char* inverse_cc(const char* cc) {
        static const std::unordered_map<std::string, const char*> inv = {
            { "eq", "ne" }, { "ne", "eq" }, { "lt", "ge" }, { "ge", "lt" }, { "le", "gt" }, { "gt", "le" },
            { "lo", "hs" }, { "hs", "lo" }, { "ls", "hi" }, { "hi", "ls" }, { "mi", "pl" }, { "pl", "mi" },
        };
        return inv.at(cc);
    }

    void binary_op(binary_op_t op) override {
        if( skipped() ) return;
        const std::string& o = op.op;

        if( is_float_op(o) ) { float_op(op); return; }
        if( is_wide(op.operand) ) { wide_op(op); return; }

        const std::size_t size = size_of(op.operand);

        // the result is made in its own register when it has one, else in x9 and stored
        Entry d = make_result(op.result);
        const int rd = target(d);
        auto finish = [&](int r) {
            put(r, d);
            vars[op.dst] = d;
        };

        // b as an immediate of add / sub / cmp, when it fits
        auto small = [&](long long& v) {
            if(! op.b.literal ) return false;
            v = wrap(parse_lit(op.b.text), size, o[0] == 's' || is_signed_kind(op.operand.kind));
            return v > -4096 && v < 4096;
        };

        if( o == "add" || o == "sub" || o == "mul" || o == "and" || o == "or" || o == "xor" ) {
            if( o != "sub" && op.a.literal && ! op.b.literal ) std::swap(op.a, op.b);
            const int ra = in(A, op.a);

            long long v = 0;
            if( (o == "add" || o == "sub") && small(v) ) {
                const bool neg = (o == "sub") != (v < 0);
                if( v )            I(neg ? "sub" : "add", xr(rd), xr(ra), imm(v < 0 ? -v : v));
                else if( rd != ra ) I("mov", xr(rd), xr(ra));
            } else {
                const int rb = in(B, op.b);
                const char* mn = o == "or" ? "orr" : o == "xor" ? "eor" : o.c_str();
                I(mn, xr(rd), xr(ra), xr(rb));
            }
            finish(rd);
            return;
        }

        if( o == "shl" || o == "shr" || o == "sar" ) {
            const int ra = o == "shl" ? in(A, op.a) : in_as(A, op.a, size, o == "sar");
            const char* mn = o == "shl" ? "lsl" : o == "shr" ? "lsr" : "asr";
            if( op.b.literal ) {
                if( const long long k = parse_lit(op.b.text) & 63 ) I(mn, xr(rd), xr(ra), imm(k));
                else if( rd != ra )                                 I("mov", xr(rd), xr(ra));
            } else {
                const int rb = in(B, op.b);
                I(mn, xr(rd), xr(ra), xr(rb));
            }
            finish(rd);
            return;
        }

        if( o == "sdiv" || o == "udiv" || o == "srem" || o == "urem" ) {
            const bool sg = o[0] == 's';
            const int ra = in_as(A, op.a, size, sg), rb = in_as(B, op.b, size, sg);
            I(sg ? "sdiv" : "udiv", xr(C), xr(ra), xr(rb));
            if( o.substr(1) == "rem" ) I("msub", xr(C), xr(C), xr(rb), xr(ra));
            finish(C);
            return;
        }

        // comparisons. Equality only needs both sides extended the same way
        const bool sg = o[0] == 's' || ((o == "eq" || o == "ne") && is_signed_kind(op.operand.kind));
        const char* cc = cc_of(o);

        const int ra = in_as(A, op.a, size, sg);
        long long v = 0;
        if( op.b.literal && (v = wrap(parse_lit(op.b.text), size, sg)) > -4096 && v < 4096 ) {
            I(v < 0 ? "cmn" : "cmp", xr(ra), imm(v < 0 ? -v : v));
        } else {
            const int rb = in_as(B, op.b, size, sg);
            I("cmp", xr(ra), xr(rb));
        }

        // only the branch or the select right after reads it: the answer stays in the flags
        const auto* br  = next_is<struct branch_op>();
        const auto* sel = next_is<struct select_op>();
        if( fused(pc) && ((br && br->cond == op.dst) || (sel && sel->cond == op.dst)) ) {
            flags_at = pc;
            flags_cc = cc;
            vars[op.dst] = d;
            return;
        }
        I("cset", wr(rd), cc);              // 0 or 1: already what any register of it holds
        if( d.reg < 0 ) put(rd, d);
        vars[op.dst] = d;
    }

    // made by the optimizer: cond ? a : b, with no jump
    void select_op(select_op_t op) override {
        Entry d = make_result(op.type);
        const int rd = target(d);
        const char* cc = "ne";
        if( flags_ready() ) {
            cc = flags_cc;
            flags_at = static_cast<std::size_t>(-1);
        } else {
            I("cmp", xr(in(A, Operand{ op.cond, false })), "#0");
        }
        // loads, movz and movk leave the flags alone
        const int ra = in(B, op.a), rb = in(C, op.b);
        I("csel", xr(rd), xr(ra), xr(rb), cc);
        put(rd, d);
        vars[op.dst] = d;
    }

    // made by the optimizer: the sum of `count` 8-byte integers from `ptr`, count a multiple of 8.
    // Eight per turn, in two vectors of two lanes each (v16, v17), loaded through v18 and v19.
    void vsum_op(vsum_op_t op) override {
        const std::string loop = local_label("vs"), done = local_label("vd");
        load_operand(A, op.ptr);
        load_operand(B, op.count);
        I("movi", "v16.2d", "#0");
        I("movi", "v17.2d", "#0");
        I("cbz", xr(B), done);
        put_label(loop);
        for( int half = 0; half < 2; half++ ) {
            I("ldp", "q18", "q19", "[" + xr(A) + "]", "#32");
            I("add", "v16.2d", "v16.2d", "v18.2d");
            I("add", "v17.2d", "v17.2d", "v19.2d");
        }
        I("subs", xr(B), xr(B), "#8");
        I("b.ne", loop);
        put_label(done);
        I("add", "v16.2d", "v16.2d", "v17.2d");
        I("addp", "d16", "v16.2d");
        Entry d = make_result(op.type);
        I("fmov", xr(target(d)), "d16");
        put(target(d), d);
        vars[op.dst] = d;
    }

    void cast_op(cast_op_t op) override {
        if( is_float(op.from) || is_float(op.to) ) { float_cast(op); return; }
        if( is_wide(op.from) || is_wide(op.to) )   { wide_cast(op); return; }

        Entry d = make_result(op.to);
        put(in(A, Operand{ op.src, false }), d);            // extended by the source, cut by the slot
        vars[op.dst] = d;
    }

    void label_op(label_op_t op) override {
        put_label(label_of(op.name));
    }

    void br_op(br_op_t op) override {
        I("b", label_of(op.target));
    }

    void branch_op(branch_op_t op) override {
        if( skipped() ) {
            for( std::size_t k = answered.second + 1; k < prog->set.size(); k++ ) {
                auto* l = std::get_if<struct label_op>(&prog->set[k]);
                if(! l ) break;
                if( l->name == go_on ) return;
            }
            I("b", label_of(go_on));
            return;
        }
        if( flags_ready() ) {
            flags_at = static_cast<std::size_t>(-1);
            I(std::string("b.") + (op.nonzero ? flags_cc : inverse_cc(flags_cc)), label_of(op.target));
            return;
        }
        I(op.nonzero ? "cbnz" : "cbz", xr(in(A, Operand{ op.cond, false })), label_of(op.target));
    }

    void loc_load_op(loc_load_op_t op) override {
        if( op.loc.space == Loc::Space::vreg ) {
            const int v = vreg_of(op.loc);
            Entry d = make_slot(make_vec(op.loc.bits));
            fst(v, op.loc.bits / 8, "x29", -d.off);
            vars[op.dst] = d;
            return;
        }

        loc_read(op.loc);
        Entry d = make_result(unsigned_type(op.loc.bits));
        put(A, d);
        vars[op.dst] = d;
    }

    void loc_store_op(loc_store_op_t op) override {
        if( op.loc.space == Loc::Space::vreg ) {
            const int v = vreg_of(op.loc);
            if( op.value.literal ) I("movi", op.loc.bits == 64 ? fr(v, 8) : "v" + std::to_string(v) + ".2d", "#0");
            else                   fld(v, op.loc.bits / 8, "x29", -var(op.value.text).off);
            return;
        }

        load_operand(A, op.value);
        loc_write(op.loc);
    }

    void loc_get_op(loc_get_op_t op) override {
        if( op.loc.space == Loc::Space::vreg ) {
            const int v = vreg_of(op.loc);
            const long s = scratch();
            const long at = -s + static_cast<long>(op.lo / 8);
            const std::size_t n = op.width / 8;

            fst(v, op.loc.bits / 8, "x29", -s);
            Entry d = make_slot(op.type);
            if( n <= 8 ) {
                ld(A, n, false, "x29", at);
                st(A, d.slot_bytes, "x29", -d.off);
            } else {
                copy("x29", at, "x29", -d.off, n);
            }
            vars[op.dst] = d;
            return;
        }

        loc_read(op.loc);
        I("ubfx", xr(A), xr(A), imm(static_cast<long long>(op.lo)), imm(static_cast<long long>(op.width)));

        Entry d = make_result(op.type);
        put(A, d);
        vars[op.dst] = d;
    }

    void loc_set_op(loc_set_op_t op) override {
        if( op.loc.space == Loc::Space::vreg ) {
            const int v = vreg_of(op.loc);
            const long s = scratch();
            const long at = -s + static_cast<long>(op.lo / 8);
            const std::size_t n = op.width / 8;

            fst(v, op.loc.bits / 8, "x29", -s);
            if( n <= 8 ) {
                load_operand(A, op.value);
                st(A, n, "x29", at);
            } else if( op.value.literal ) {
                for( std::size_t k = 0; k < n; k += 8 ) st(31, 8, "x29", at + static_cast<long>(k));
            } else {
                copy("x29", -var(op.value.text).off, "x29", at, n);
            }
            fld(v, op.loc.bits / 8, "x29", -s);
            return;
        }

        load_operand(C, op.value);
        loc_read(op.loc);
        I("bfi", xr(A), xr(C), imm(static_cast<long long>(op.lo)), imm(static_cast<long long>(op.width)));
        loc_write(op.loc);
    }
};

inline std::size_t aarch64_linux::size_of(const Ty& t) {
    if( is_tuple(t) ) return tuple_layout(t.tuple);
    if( is_vec(t) )   return t.bits / 8;
    if( is_void(t) )  return 0;
    if( auto s = fixed_size(t.kind) ) return *s;
    return 8;   // int, uint, ptr
}

inline std::size_t aarch64_linux::align_of(const Ty& t) {
    if( is_tuple(t) ) {
        std::size_t a = 1;
        tuple_layout(t.tuple, &a);
        return a;
    }
    std::size_t s = size_of(t);
    return s == 0 ? 1 : std::min<std::size_t>(s, 8);
}

#endif 
#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include <filesystem>
#include <string>
#include <cstdlib>
#include "libs.hpp"
#include "samar.hpp"

class aarch64_linux_behaviour : public behaviour_interface_methods {
public:
    aarch64_linux_behaviour() { max_int = 2048; }
    bool supports_libs() const override { return true; }
    void build(char *sake, std::filesystem::path path, std::string output, std::string extra) override {
        auto _asm     = path / "asm.s";
        auto  obj     = path / "m.o";
        auto  bin     = path / "bin";
        auto  archive = path / "archive.a";
        auto  shared  = path / "shared.so";
        std::string link_flags = linker_flags(output);
        SamarState *samar = __samar_load(sake);
        samar_path(samar, "asm", _asm);
        samar_path(samar, "obj", obj);
        samar_path(samar, "bin", bin);
        samar_path(samar, "archive", archive);
        samar_path(samar, "shared", shared);
        __samar_push_arg   (samar, (char*) "libs",    (char*) link_flags.c_str());
        __samar_call_runner(samar, (char*) ("aarch64::linux::" + runner(output)).c_str());
    }
private:
    static std::string sh_quote(const std::string &s) {
        std::string r = "'";
        for( char c : s ) {
            if( c == '\'' ) r += "'\\''";
            else            r += c;
        }
        return r + "'";
    }
    std::string linker_flags(const std::string &output) const {
        if( libs.empty() || output == "static-archive" ) return "";

        auto lib_dir = (std::filesystem::current_path() / "libs").string();

        const char* home = std::getenv("HOME");
        auto home_lib = home
            ? (std::filesystem::path(home) / ".carla" / "shared").string()
            : std::string{};

        std::string flags = "-L " + sh_quote(lib_dir);
        if( !home_lib.empty() )
            flags += " -L " + sh_quote(home_lib);

        bool has_shared = false;
        for( const auto &lib : libs ) {
            switch(lib.kind) {
                case lib_kind::shared:
                    flags += " -l" + lib.name;
                    has_shared = true;
                    break;
                case lib_kind::static_:
                    flags += " -Bstatic -l" + lib.name + " -Bdynamic";
                    break;
            }
        }
        if( has_shared && output == "native-bin" ) {
            flags += " -rpath " + sh_quote(lib_dir);
            if( !home_lib.empty() )
                flags += " -rpath " + sh_quote(home_lib);
            flags += " -dynamic-linker /lib/ld-linux-aarch64.so.1";
        }
        return flags;
    }
};  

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
#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include <filesystem>
#include <string>
#include <cstdlib>
#include "libs.hpp"
#include "samar.hpp"

class aarch64_windows_behaviour : public behaviour_interface_methods {
public:
    aarch64_windows_behaviour() { max_int = 2048; }
    bool supports_libs() const override { return true; }
    void build(char *sake, std::filesystem::path path, std::string output, std::string extra) override {
        auto _asm     = (path / "asm.s").string();
        auto  obj     = (path / "m.o").string();
        auto  bin     = (path / "bin.exe").string();
        auto  archive = (path / "archive.a").string();
        auto  shared  = (path / "shared.dll").string();
        std::string link_flags = linker_flags(output);
        SamarState *samar = __samar_load(sake);
        samar_path(samar, "asm", _asm);
        samar_path(samar, "obj", obj);
        samar_path(samar, "bin", bin);
        samar_path(samar, "archive", archive);
        samar_path(samar, "shared", shared);
        __samar_push_arg   (samar, (char*) "libs",    (char*) link_flags.c_str());
        __samar_call_runner(samar, (char*) ("aarch64::windows::" + runner(output)).c_str());
    }
private:
#if defined(_WIN32)
    static constexpr bool on_windows = true;
#else
    static constexpr bool on_windows = false;
#endif
    // Samar runs the commands with system(): cmd.exe on Windows, where only "..." is a quote
    static std::string sh_quote(const std::string &s) {
        if( on_windows ) return '"' + s + '"';
        std::string r = "'";
        for( char c : s ) {
            if( c == '\'' ) r += "'\\''";
            else            r += c;
        }
        return r + "'";
    }
    // There's no rpath on Windows: a dll is found next to the .exe or in the PATH.
    std::string linker_flags(const std::string &output) const {
        if( output == "static-archive" ) return "";

        std::string flags;
        if(! libs.empty() ) {
            flags += "-L " + sh_quote((std::filesystem::current_path() / "libs").string());
            if( const char* home = std::getenv(on_windows ? "USERPROFILE" : "HOME") )
                flags += " -L " + sh_quote((std::filesystem::path(home) / ".carla" / "shared").string());
        }

        for( const auto &lib : libs ) {
            switch(lib.kind) {
                case lib_kind::shared:
                    flags += " -l" + lib.name;
                    break;
                case lib_kind::static_:
                    flags += " -Bstatic -l" + lib.name + " -Bdynamic";
                    break;
            }
        }

        // always there: the entrypoint needs ExitProcess, and libc is a dll of the system.
        // An import library that nobody uses adds nothing to the binary.
        return flags + " -lmsvcrt -lkernel32";
    }
};  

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
#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include <filesystem>
#include <string>
#include <cstdlib>
#include "libs.hpp"
#include "samar.hpp"

// Android is linked by the clang of the NDK: it knows where Bionic is, makes the executable PIE
// and gives it /system/bin/linker64. So the flags here are the ones of the clang driver.
class aarch64_android_behaviour : public behaviour_interface_methods {
public:
    aarch64_android_behaviour() { max_int = 2048; }
    bool supports_libs() const override { return true; }
    void build(char *sake, std::filesystem::path path, std::string output, std::string extra) override {
        auto _asm     = path / "asm.s";
        auto  obj     = path / "m.o";
        auto  bin     = path / "bin";
        auto  archive = path / "archive.a";
        auto  shared  = path / "shared.so";
        std::string link_flags = linker_flags(output);
        SamarState *samar = __samar_load(sake);
        samar_path(samar, "asm", _asm);
        samar_path(samar, "obj", obj);
        samar_path(samar, "bin", bin);
        samar_path(samar, "archive", archive);
        samar_path(samar, "shared", shared);
        __samar_push_arg   (samar, (char*) "libs",    (char*) link_flags.c_str());
        __samar_call_runner(samar, (char*) ("aarch64::android::" + runner(output)).c_str());
    }
private:
    static std::string sh_quote(const std::string &s) {
        std::string r = "'";
        for( char c : s ) {
            if( c == '\'' ) r += "'\\''";
            else            r += c;
        }
        return r + "'";
    }
    // The libs are searched in ./libs and ~/.carla/shared, like on Linux, but they have to be
    // libraries built for Android. A shared one has to be pushed to the device with the program:
    // the rpath points to where they are on this machine, which only helps if the paths are the same.
    std::string linker_flags(const std::string &output) const {
        if( libs.empty() || output == "static-archive" ) return "";

        auto lib_dir = (std::filesystem::current_path() / "libs").string();

        const char* home = std::getenv("HOME");
        auto home_lib = home
            ? (std::filesystem::path(home) / ".carla" / "shared").string()
            : std::string{};

        std::string flags = "-L " + sh_quote(lib_dir);
        if( !home_lib.empty() )
            flags += " -L " + sh_quote(home_lib);

        bool has_shared = false;
        for( const auto &lib : libs ) {
            switch(lib.kind) {
                case lib_kind::shared:
                    flags += " -l" + lib.name;
                    has_shared = true;
                    break;
                case lib_kind::static_:
                    flags += " -Wl,-Bstatic -l" + lib.name + " -Wl,-Bdynamic";
                    break;
            }
        }
        if( has_shared && output == "native-bin" ) {
            flags += " -Wl,-rpath," + sh_quote(lib_dir);
            if( !home_lib.empty() )
                flags += " -Wl,-rpath," + sh_quote(home_lib);
        }
        return flags;
    }
};  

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
#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include "libs.hpp"
#include "samar.hpp"

/*
 * macOS: on a Mac, clang links with the SDK of Xcode (libSystem). Anywhere else, ld64.lld does,
 * with the SDK of MACOS_SDK (or SDKROOT) when there is one, and otherwise with a description of
 * libSystem made here ({tbd}): every Mach-O executable has to load libSystem, and a program with
 * no extern only needs its name. With that one, an extern is looked up when the program runs
 * (-undefined dynamic_lookup), as nothing here can check it.
 *
 * What the Sake receives besides the usual paths: {libs} (-L, -l, -rpath) and {sys}, what links
 * libSystem when cross compiling.
 */
class aarch64_darwin_behaviour : public behaviour_interface_methods {
public:
    aarch64_darwin_behaviour() { max_int = 2048; }
    bool supports_libs() const override { return true; }
    void build(char *sake, std::filesystem::path path, std::string output, std::string extra) override {
        auto _asm     = (path / "asm.s").string();
        auto  obj     = (path / "m.o").string();
        auto  bin     = (path / "bin").string();
        auto  archive = (path / "archive.a").string();
        auto  shared  = (path / "shared.dylib").string();
        std::string link_flags = linker_flags(output);
        std::string sys = cross_system(path);
        SamarState *samar = __samar_load(sake);
        samar_path(samar, "asm", _asm);
        samar_path(samar, "obj", obj);
        samar_path(samar, "bin", bin);
        samar_path(samar, "archive", archive);
        samar_path(samar, "shared", shared);
        __samar_push_arg   (samar, (char*) "libs",    (char*) link_flags.c_str());
        __samar_push_arg   (samar, (char*) "sys",     (char*) sys.c_str());
        __samar_call_runner(samar, (char*) ("aarch64::darwin::" + runner(output)).c_str());
    }
private:
    static std::string sh_quote(const std::string &s) {
        std::string r = "'";
        for( char c : s ) {
            if( c == '\'' ) r += "'\\''";
            else            r += c;
        }
        return r + "'";
    }

    // libSystem for ld64.lld (not used on a Mac, where clang knows the SDK)
    static std::string cross_system(const std::filesystem::path& path) {
        for( const char* var : { "MACOS_SDK", "SDKROOT" } )
            if( const char* sdk = std::getenv(var); sdk && *sdk )
                return "-syslibroot " + sh_quote(sdk) + " -lSystem";

        auto tbd = path / "libSystem.tbd";
        std::ofstream(tbd) <<
            "--- !tapi-tbd\n"
            "tbd-version: 4\n"
            "targets: [ arm64-macos ]\n"
            "install-name: '/usr/lib/libSystem.B.dylib'\n"
            "current-version: 1311\n"
            "exports:\n"
            "  - targets: [ arm64-macos ]\n"
            "    symbols: [ dyld_stub_binder ]\n"
            "...\n";
        return sh_quote(tbd.string()) + " -undefined dynamic_lookup";
    }

    // The libs are searched in ./libs and ~/.carla/shared, like on Linux; a dylib is found by
    // the rpath when the program runs.
    std::string linker_flags(const std::string &output) const {
        if( libs.empty() || output == "static-archive" ) return "";

        auto lib_dir = (std::filesystem::current_path() / "libs").string();
        const char* home = std::getenv("HOME");
        auto home_lib = home
            ? (std::filesystem::path(home) / ".carla" / "shared").string()
            : std::string{};

        std::string flags = "-L " + sh_quote(lib_dir);
        if( !home_lib.empty() )
            flags += " -L " + sh_quote(home_lib);

        bool has_shared = false;
        for( const auto &lib : libs ) {
            switch(lib.kind) {
                case lib_kind::shared:
                    flags += " -l" + lib.name;
                    has_shared = true;
                    break;
                case lib_kind::static_:
                    // ld64 has no -Bstatic: the archive itself
                    flags += " " + sh_quote(lib_dir + "/lib" + lib.name + ".a");
                    break;
            }
        }
        if( has_shared && output != "static-archive" ) {
            flags += " -rpath " + sh_quote(lib_dir);
            if( !home_lib.empty() )
                flags += " -rpath " + sh_quote(home_lib);
        }
        return flags;
    }
};  

#include <algorithm>
#include <cctype>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "src/codegen/interface.hpp"
#include "src/codegen/passes.hpp"
#include "src/codegen/regalloc.hpp"
#include "src/codegen/half/half.hpp"

/*
 * AVR ATmega328P / GNU as (avr-as) backend.
 *
 * The parser only hands over NAMES and TYPES. Everything physical lives here:
 *
 *   - sizes of every type: i8/u8 = 1, i16/u16 = 2, i32/u32 = 4, i64/u64 = 8 and
 *     int, uint and ptr are 2 bytes (like avr-gcc). Nothing is aligned (alignment 1), tuples
 *     are packed in field order;
 *   - one slot per name, addressed as `Y+off` (Y = r29:r28 is the frame pointer and points at
 *     the BOTTOM of the frame, slots grow upwards from Y+1). `ldd/std` only reach Y+63, so a
 *     slot that doesn't fit is reached through a pointer computed in X/Z;
 *   - frame size is only known at the end of the function: the prologue uses
 *     `subi r28, lo8(.LFRAME<n>)` and the epilogue `.set`s it;
 *   - calling convention = avr-gcc's, restricted to r25..r18 for register arguments:
 *       * arguments are allocated from r25 downwards, each one rounded up to an even number of
 *         bytes (1 byte -> r24, 2 -> r25:r24, 4 -> r25:r22, 8 -> r25:r18); an argument that
 *         doesn't fit in r25..r18 goes to the stack (pushed right to left, little endian,
 *         caller pops);
 *       * return value in the same registers (1 byte -> r24, 2 -> r25:r24, ...);
 *       * a tuple RETURN gets a hidden pointer as first argument (sret); a tuple ARGUMENT is
 *         passed by pointer (the callee copies it, so it still behaves like a value);
 *       * the callee keeps Y (r29:r28), r1 (always zero) and r2..r17 (avr-gcc's callee-saved
 *         registers). Scratch: r0, r18..r27, r30, r31.
 *   - registers of values (src/codegen/regalloc.hpp): a scalar of 1 or 2 bytes whose address is
 *     never taken can live in a pair of r2..r17 (r2:r3, ..., r16:r17), which a call keeps; the
 *     function pushes the pairs it uses. Such a slot has a fake offset, REG_OFF + register, so
 *     that the byte helpers (and `off + k`) see it like a slot of the frame.
 *     NOTE: the caller doesn't see the type of a literal argument. When the callee was already
 *     emitted its parameter sizes are used; otherwise a literal is passed as `int` (2 bytes),
 *     widened to 4/8 bytes only if the value needs it.
 *
 * How a name is read:
 *   - a normal slot (alloc / call result / load / ...) is read as its CONTENTS, extended to
 *     the width of the operation by the signedness of its type;
 *   - the result of `ptr_to` is read as the ADDRESS of the slot it points to (2 bytes);
 *   - deref / storep / call_indirect follow the parser's `via_lea` flag: true means "the
 *     pointer is the address of the slot", false means "the pointer is stored in the slot".
 *
 * Other AVR specifics:
 *   - the entry function (`_start`) sets up r1, SREG, SP (RAMEND = 0x08FF), copies `.data` from
 *     flash to SRAM (string literals live in `.data`) and ends in an infinite loop. A vector
 *     table with the reset vector pointing to it is emitted in `.vectors`;
 *   - function pointers (`ptr_to` of a function) are WORD addresses (what `icall` wants);
 *   - mul / div / rem: 8 and 16-bit mul with `mul`, the rest calls avr-libgcc (64 bits: __muldi3,
 *     __divdi3, ...);
 *   - floats are soft: f32 calls avr-libc's libm (__addsf3, ..., fmodf), f64 avr-libgcc's
 *     (__adddf3, ..., __fmod: DFmode is 64 bits even where C's double is 32). A f16 is computed
 *     as a f32 (one rounding at the end) through src/codegen/half. The routines take A in r25..
 *     (f32: r25:r22, 8 bytes: r25:r18) and B after it (f32: r21:r18, 8 bytes: r17:r10), the
 *     answer comes back where A was. A comparison answers in r24: <0 / 0 / >0 for libm (f32), the
 *     truth (0 or 1) for avr-libgcc (f64). Its __nedf2 says a NaN equals itself: fne is the
 *     opposite of __eqdf2;
 *     r10..r17 are arguments there: the pairs of values among them are pushed around the call;
 *   - syscall doesn't exist on bare metal: use the loc ops. Loc spaces are:
 *       reg -> a register ("r24", "x", "y", "z"), wider locs use the following registers;
 *       mem -> absolute data-space address (lds/sts);
 *       io  -> I/O-space address 0..63 (in/out). Extended I/O (>= 0x60) is `mem`.
 *
 *   assemble & link:
 *       avr-gcc -mmcu=atmega328p -nostartfiles out.s -o out.elf
 */
class avr_atmega328p : public codegen_interface_methods {
public:
    const std::string entrypoint = "_start";
private:
    std::size_t stack_sz = 0;
    std::string current;
    int func    = 0;
    int nlabels = 0;

    // ───────────── per-name bookkeeping ─────────────

    struct Entry {
        Ty          type;         // type of the value as seen by the expressions
        long        off  = 0;     // the slot starts at Y+off
        bool        addr = false; // `ptr_to` result: reads as the address of the slot
        std::size_t slot_bytes = 0;
    };

    struct ArgLoc {
        bool        reg  = false;
        int         base = 0;     // first (lowest) register when `reg`
        std::size_t wire = 0;     // bytes the argument takes (always even)
    };

    std::unordered_map<std::string, Entry>                    vars;      // reset at every function
    std::unordered_map<std::string, std::string>              fn_alias;  // `move g, f` where f is a function
    std::unordered_set<std::string>                           externs;
    long                                                      frame_text[4] = { -1, -1, -1, -1 };   // where the prologue makes the frame
    bool                                                      any_stack = false;   // parameters on the stack
    std::unordered_map<std::string, int>                      strings;   // literal bytes -> .LS<n>
    std::unordered_map<std::string, std::vector<std::size_t>> fn_sigs;   // parameter sizes on the wire
    int nstrings = 0;

    // current function
    Ty                 fn_ret;
    bool               fn_sret = false;
    long               sret_off = 0;
    std::vector<Entry> param_slots;

    const Ins*  prog = nullptr;
    std::size_t pc = 0;

    // registers of the current function (see src/codegen/regalloc.hpp): the low register of a pair
    regalloc::Plan     plan;
    std::vector<Entry> by_slot;
    std::size_t        fn_first = 0;
    std::vector<int>   pushed_pairs;  // pairs of r2..r17 the function keeps for its caller
    std::size_t        branch_done = static_cast<std::size_t>(-1);  // made by the comparison before it

    bool fused(std::size_t at) const {
        return at >= fn_first && at - fn_first < plan.fused.size() && plan.fused[at - fn_first];
    }

    // after cp / cpc (the flags of A - B): to `target` when `cond` holds. The conditional
    // branches only reach 64 words, so they skip over a `jmp`
    void jump_if(std::string cond, const std::string& target) {
        const std::string skip = new_label();
        static const std::unordered_map<std::string, const char*> unless = {   // one branch says "no"
            { "eq", "brne" }, { "ne", "breq" }, { "slt", "brge" }, { "sge", "brlt" }, { "ult", "brsh" }, { "uge", "brlo" } };
        if( auto it = unless.find(cond); it != unless.end() ) {
            I(it->second, skip);
        } else if( cond == "sgt" || cond == "ugt" ) {          // neither equal nor below
            I("breq", skip);
            I(cond == "sgt" ? "brlt" : "brlo", skip);
        } else {                                                // sle / ule: equal or below
            const std::string yes = new_label();
            I("breq", yes);
            I(cond == "sle" ? "brlt" : "brlo", yes);
            I("rjmp", skip);
            L(yes);
        }
        I("jmp", target);
        L(skip);
    }

    static constexpr long REG_OFF = -10000;
    static bool in_reg(long off) { return off < REG_OFF / 2; }
    static int  reg_at(long off) { return static_cast<int>(off - REG_OFF); }

    static const regalloc::Pools& pools() {
        static const regalloc::Pools p{ {}, { 2, 4, 6, 8, 10, 12, 14, 16 }, {}, {} };
        return p;
    }

    // ───────────── small helpers ─────────────

    static std::size_t size_of(const Ty& t);
    static std::size_t align_of(const Ty& t);

    static std::size_t even(std::size_t n) {
        return n < 2 ? 2 : (n + 1) & ~static_cast<std::size_t>(1);
    }

    static std::size_t tuple_layout(const morgana_tuple& t, std::size_t* align = nullptr,
                                    std::vector<std::size_t>* offsets = nullptr) {
        std::size_t off = 0, max_al = 1;

        for( const auto& el : t.elements ) {
            Ty e = make_ty(el.first, el.second);
            std::size_t a = align_of(e);

            off = (off + a - 1) & ~(a - 1);
            if( offsets ) offsets->push_back(off);
            off += size_of(e);
            max_al = std::max(max_al, a);
        }

        if( align ) *align = max_al;
        return (off + max_al - 1) & ~(max_al - 1);
    }

    static bool is_signed_kind(morgana_type k) {
        #define X(m, str, sgn, size) if( k == morgana_type::m ) return int(sgn) == 1;
        TYPE_SET(X)
        #undef X
        return false;
    }

    static std::string rg(int r)                       { return "r" + std::to_string(r); }
    static std::string rk(int base, std::size_t k)     { return rg(base + static_cast<int>(k)); }
    static std::string num(long long v)                { return std::to_string(v); }
    static std::string ypl(long off, std::size_t k = 0) {
        return "Y+" + std::to_string(off + static_cast<long>(k));
    }

    // can `ldd/std` reach the `n` bytes starting at Y+off?
    static bool reach(long off, std::size_t n) {
        return n == 0 || off + static_cast<long>(n) - 1 <= 63;
    }

    static std::uint64_t width_mask(std::size_t bits) {
        return bits >= 64 ? ~0ULL : ((1ULL << bits) - 1);
    }

    static long long parse_lit(const std::string& s) {
        try { return std::stoll(s); }
        catch( ... ) { return static_cast<long long>(std::stoull(s)); }
    }

    static int reg_of(std::string n) {
        if(! n.empty() && n[0] == '%' ) n.erase(0, 1);
        for( auto& ch : n ) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));

        if( n == "x" ) return 26;
        if( n == "y" ) return 28;
        if( n == "z" ) return 30;

        if( n.size() >= 2 && n[0] == 'r' ) {
            try {
                int v = std::stoi(n.substr(1));
                if( v >= 0 && v < 32 ) return v;
            } catch( ... ) {}
        }

        throw std::runtime_error("codegen: unknown AVR register '" + n + "'");
    }

    // one instruction: `mnemonic a, b`
    void I(const std::string& mn, const std::string& a = "", const std::string& b = "") {
        std::string s = mn;
        if(! a.empty() ) s += " " + a;
        if(! b.empty() ) s += ", " + b;
        emit("%s\n", s.c_str());
    }

    void L(const std::string& name) {
        bool old = into;
        into = false;
        emit("%s:\n", c(name));
        into = old;
    }

    std::string new_label() {
        return ".LX" + std::to_string(func) + "_" + std::to_string(nlabels++);
    }

    std::string label_of(const std::string& name) const {
        return ".L" + std::to_string(func) + "_" + name;
    }

    std::size_t normalized_stacksz() {
        return stack_sz;
    }

    // slots grow upwards from Y+1
    long alloca_bytes(std::size_t size) {
        long off = static_cast<long>(stack_sz) + 1;
        stack_sz += size;
        return off;
    }

    Entry make_slot(const Ty& t) {
        Entry e;
        e.type       = t;
        e.slot_bytes = size_of(t);
        e.off        = alloca_bytes(e.slot_bytes);
        return e;
    }

    Entry make_slot(const Ty& t, int id) {
        if( id < 0 || id >= static_cast<int>(plan.slots.size()) ) return make_slot(t);
        const auto& slot = plan.slots[id];
        if( slot.same_as >= 0 ) {
            const Entry& shared = by_slot[slot.same_as];
            if( shared.slot_bytes ) return by_slot[id] = shared;
            return by_slot[id] = make_slot(t);      // not made yet: the store after it copies
        }
        Entry e;
        if( slot.reg >= 0 ) {
            e.type       = t;
            e.slot_bytes = size_of(t);
            e.off        = REG_OFF + slot.reg;
        } else e = make_slot(t);
        return by_slot[id] = e;
    }

    Entry make_result(const Ty& t) {
        const std::size_t at = pc - fn_first;
        return make_slot(t, pc >= fn_first && at < plan.of_ins.size() ? plan.of_ins[at] : -1);
    }

    const Entry& var(const std::string& n) const {
        auto it = vars.find(n);
        if( it == vars.end() )
            throw std::runtime_error("codegen: unknown name '" + n + "' in " + current);
        return it->second;
    }

    std::string resolve(std::string name) const {
        for( auto it = fn_alias.find(name); it != fn_alias.end(); it = fn_alias.find(name) )
            name = it->second;
        return name;
    }

    // ───────────── addresses and bytes (these clobber SREG) ─────────────

    // register pair (lo, lo+1) <- Y + disp
    void addr_to_pair(int lo, long disp) {
        if( in_reg(disp) ) throw std::runtime_error("codegen: the address of a value kept in a register, in " + current);
        I("movw", rg(lo), "r28");
        if( disp ) {
            long c16 = (-disp) & 0xFFFF;
            I("subi", rg(lo),     num(c16 & 0xFF));
            I("sbci", rg(lo + 1), num((c16 >> 8) & 0xFF));
        }
    }

    // regs base.. <- n bytes of the slot at Y+off (far slots go through Z)
    void load_slot_bytes(int base, std::size_t n, long off) {
        if( in_reg(off) ) {
            const int r = reg_at(off);
            if( n == 2 && ! (base & 1) && ! (r & 1) ) { if( base != r ) I("movw", rg(base), rg(r)); return; }
            for( std::size_t k = 0; k < n; k++ ) if( base + static_cast<int>(k) != r + static_cast<int>(k) ) I("mov", rk(base, k), rk(r, k));
            return;
        }
        if( reach(off, n) ) {
            for( std::size_t k = 0; k < n; k++ ) I("ldd", rk(base, k), ypl(off, k));
        } else {
            addr_to_pair(30, off);
            for( std::size_t k = 0; k < n; k++ ) I("ld", rk(base, k), "Z+");
        }
    }

    // n bytes of the slot at Y+off <- regs base..
    void store_slot_bytes(int base, std::size_t n, long off) {
        if( in_reg(off) ) {
            const int r = reg_at(off);
            if( n == 2 && ! (base & 1) && ! (r & 1) ) { if( base != r ) I("movw", rg(r), rg(base)); return; }
            for( std::size_t k = 0; k < n; k++ ) if( base + static_cast<int>(k) != r + static_cast<int>(k) ) I("mov", rk(r, k), rk(base, k));
            return;
        }
        if( reach(off, n) ) {
            for( std::size_t k = 0; k < n; k++ ) I("std", ypl(off, k), rk(base, k));
        } else {
            addr_to_pair(30, off);
            for( std::size_t k = 0; k < n; k++ ) I("st", "Z+", rk(base, k));
        }
    }

    // pair lo (26 = X, 30 = Z) <- 2-byte pointer stored in the slot at Y+off.
    // A far slot uses the other pair as a helper.
    void load_ptr_slot(int lo, long off) {
        if( in_reg(off) ) { I("movw", rg(lo), rg(reg_at(off))); return; }
        if( reach(off, 2) ) {
            I("ldd", rg(lo),     ypl(off));
            I("ldd", rg(lo + 1), ypl(off, 1));
        } else {
            int tmp = lo == 30 ? 26 : 30;
            std::string p = tmp == 26 ? "X" : "Z";
            addr_to_pair(tmp, off);
            I("ld", rg(lo),     p + "+");
            I("ld", rg(lo + 1), p);
        }
    }

    // regs base..base+n-1 <- value of the operand, truncated / extended to n bytes (n <= 8).
    // Clobbers Z (and SREG).
    void load_operand_bytes(int base, std::size_t n, const Operand& op) {
        if( n == 0 ) return;
        if( n > 8 ) throw std::runtime_error("codegen: value wider than 8 bytes in a register");

        if( op.literal ) {
            long long v = parse_lit(op.text);
            for( std::size_t k = 0; k < n; k++ ) I("ldi", rk(base, k), num((v >> (8 * k)) & 0xFF));
            return;
        }

        const Entry& e = var(op.text);

        if( e.addr || is_tuple(e.type) ) {          // value = address of the slot
            addr_to_pair(30, e.off);
            for( std::size_t k = 0; k < n; k++ ) {
                if( k == 0 )      I("mov", rk(base, k), "r30");
                else if( k == 1 ) I("mov", rk(base, k), "r31");
                else              I("ldi", rk(base, k), "0");
            }
            return;
        }

        const std::size_t m = std::min(e.slot_bytes, n);
        const bool sg = is_signed_kind(e.type.kind);

        load_slot_bytes(base, m, e.off);

        if( n > m ) {
            if( sg && m > 0 ) {
                I("mov", rk(base, m), rk(base, m - 1));
                I("lsl", rk(base, m));
                I("sbc", rk(base, m), rk(base, m));
                for( std::size_t k = m + 1; k < n; k++ ) I("mov", rk(base, k), rk(base, m));
            } else {
                for( std::size_t k = m; k < n; k++ ) I("ldi", rk(base, k), "0");
            }
        }
    }

    // slot of `d` <- the n bytes in regs base.., truncated / extended (by `sg`) to the slot size
    void store_regs(const Entry& d, int base, std::size_t n, bool sg) {
        const std::size_t m = std::min(d.slot_bytes, n);
        store_slot_bytes(base, m, d.off);

        if( d.slot_bytes > m ) {
            if( sg && m > 0 ) {
                I("mov", "r26", rk(base, m - 1));
                I("lsl", "r26");
                I("sbc", "r26", "r26");
            } else {
                I("ldi", "r26", "0");
            }
            for( std::size_t k = m; k < d.slot_bytes; k++ ) store_slot_bytes(26, 1, d.off + static_cast<long>(k));
        }
    }

    // ───────────── memory -> memory ─────────────

    // X = source, Z = destination, copies n bytes and advances both
    void block_copy(std::size_t n) {
        if( n <= 8 ) {
            for( std::size_t k = 0; k < n; k++ ) { I("ld", "r0", "X+"); I("st", "Z+", "r0"); }
            return;
        }

        const bool wide = n > 255;
        const std::string top = new_label();

        if( wide ) I("push", "r24");
        I("push", "r25");

        if( wide ) { I("ldi", "r24", num(n & 0xFF)); I("ldi", "r25", num((n >> 8) & 0xFF)); }
        else         I("ldi", "r25", num(n));

        L(top);
        I("ld", "r0", "X+");
        I("st", "Z+", "r0");
        if( wide ) I("sbiw", "r24", "1");
        else       I("dec", "r25");
        I("brne", top);

        I("pop", "r25");
        if( wide ) I("pop", "r24");
    }

    void copy_slot_slot(long soff, long doff, std::size_t n) {
        if( in_reg(soff) || in_reg(doff) ) {       // through r0, byte by byte
            for( std::size_t k = 0; k < n; k++ ) {
                const long s = soff + static_cast<long>(k), d = doff + static_cast<long>(k);
                if( in_reg(s) && in_reg(d) ) { I("mov", rg(reg_at(d)), rg(reg_at(s))); continue; }
                if( in_reg(s) ) store_slot_bytes(reg_at(s), 1, d);
                else            load_slot_bytes(reg_at(d), 1, s);
            }
            return;
        }
        if( n <= 8 && reach(soff, n) && reach(doff, n) ) {
            for( std::size_t k = 0; k < n; k++ ) { I("ldd", "r0", ypl(soff, k)); I("std", ypl(doff, k), "r0"); }
            return;
        }
        addr_to_pair(26, soff);
        addr_to_pair(30, doff);
        block_copy(n);
    }

    // source pointer already in X
    void copy_ptrX_to_slot(long doff, std::size_t n) {
        if( in_reg(doff) ) {
            for( std::size_t k = 0; k < n; k++ ) I("ld", rk(reg_at(doff), k), "X+");
            return;
        }
        if( n <= 8 && reach(doff, n) ) {
            for( std::size_t k = 0; k < n; k++ ) { I("ld", "r0", "X+"); I("std", ypl(doff, k), "r0"); }
            return;
        }
        addr_to_pair(30, doff);
        block_copy(n);
    }

    // destination pointer already in Z
    void copy_slot_to_ptrZ(long soff, std::size_t n) {
        if( in_reg(soff) ) {
            for( std::size_t k = 0; k < n; k++ ) I("st", "Z+", rk(reg_at(soff), k));
            return;
        }
        if( n <= 8 && reach(soff, n) ) {
            for( std::size_t k = 0; k < n; k++ ) { I("ldd", "r0", ypl(soff, k)); I("st", "Z+", "r0"); }
            return;
        }
        addr_to_pair(26, soff);
        block_copy(n);
    }

    // SP += n
    void sp_pop(long n) {
        if( n <= 4 ) {
            for( long k = 0; k < n; k++ ) I("pop", "r0");
            return;
        }

        I("in", "r26", "0x3d");
        I("in", "r27", "0x3e");

        if( n <= 63 ) {
            I("adiw", "r26", num(n));
        } else {
            long c16 = (-n) & 0xFFFF;
            I("subi", "r26", num(c16 & 0xFF));
            I("sbci", "r27", num((c16 >> 8) & 0xFF));
        }

        I("in", "r0", "0x3f");
        I("cli");
        I("out", "0x3e", "r27");
        I("out", "0x3f", "r0");
        I("out", "0x3d", "r26");
    }

    // ───────────── calling convention ─────────────

    static std::vector<ArgLoc> plan_args(const std::vector<std::size_t>& wires) {
        std::vector<ArgLoc> out;
        int top = 26;

        for( std::size_t w : wires ) {
            ArgLoc a;
            a.wire = w;

            if( top - static_cast<int>(w) >= 18 ) {
                top -= static_cast<int>(w);
                a.reg  = true;
                a.base = top;
            }

            out.push_back(a);
        }

        return out;
    }

    // size on the wire of an argument whose callee isn't known
    std::size_t arg_wire(const Operand& op) const {
        if( op.literal ) {
            long long v = parse_lit(op.text);
            if( v >= -32768 && v <= 65535 )                       return 2;
            if( v >= INT32_MIN && v <= static_cast<long long>(UINT32_MAX) ) return 4;
            return 8;
        }

        const Entry& e = var(op.text);
        if( e.addr || is_tuple(e.type) ) return 2;
        return even(e.slot_bytes);
    }

    void call_common(const std::string& dst, const Ty& ret, const std::vector<Operand>& args,
                     const std::vector<Ty>& types,
                     bool sret, const std::string* direct, const Entry* target, bool target_lea) {
        Entry d;
        const bool has_ret = ! is_void(ret);
        if( has_ret ) d = make_result(ret);

        std::string fn;
        const std::vector<std::size_t>* sig = nullptr;

        if( direct ) {
            fn = resolve(*direct);
            auto it = fn_sigs.find(fn);
            if( it != fn_sigs.end() ) sig = &it->second;
        }

        std::vector<std::size_t> wires;
        if( sret ) wires.push_back(2);
        // the callee's own sizes; else the type the parser gave the argument (a literal says nothing)
        auto typed = [&](std::size_t k) {
            const Ty& t = types[k];
            return is_tuple(t) ? std::size_t(2) : even(size_of(t));
        };
        for( std::size_t k = 0; k < args.size(); k++ )
            wires.push_back(sig && k < sig->size() ? (*sig)[k]
                          : k < types.size() && types[k].kind != morgana_type::unknown ? typed(k) : arg_wire(args[k]));

        const std::vector<ArgLoc> plan = plan_args(wires);
        const std::size_t sh = sret ? 1 : 0;

        // stack arguments, last one first (little endian: the LSB ends up at the lowest address)
        long pushed = 0;
        for( std::size_t k = args.size(); k-- > 0; ) {
            const ArgLoc& a = plan[k + sh];
            if( a.reg ) continue;

            load_operand_bytes(18, a.wire, args[k]);
            for( std::size_t b = a.wire; b-- > 0; ) I("push", rk(18, b));
            pushed += static_cast<long>(a.wire);
        }

        // register arguments
        if( sret ) addr_to_pair(plan[0].base, d.off);

        for( std::size_t k = 0; k < args.size(); k++ ) {
            const ArgLoc& a = plan[k + sh];
            if( a.reg ) load_operand_bytes(a.base, a.wire, args[k]);
        }

        if( target ) {
            if( target_lea ) addr_to_pair(30, target->off);
            else             load_ptr_slot(30, target->off);
            I("icall");
        } else {
            I("call", fn);
        }

        if( pushed ) sp_pop(pushed);

        if( has_ret && ! is_tuple(ret) ) {
            std::size_t n = size_of(ret);
            store_slot_bytes(26 - static_cast<int>(even(n)), n, d.off);
        }

        if(! dst.empty() && has_ret ) vars[dst] = d;
    }

    // ───────────── accumulator r18.. helpers ─────────────

    void acc_shl_const(std::size_t N, unsigned n) {
        const std::size_t q = n / 8;
        const unsigned    r = n % 8;

        for( std::size_t k = N; k-- > 0; ) {
            if( k < q )   I("ldi", rk(18, k), "0");
            else if( q )  I("mov", rk(18, k), rk(18, k - q));
        }

        for( unsigned i = 0; i < r; i++ ) {
            I("lsl", "r18");
            for( std::size_t k = 1; k < N; k++ ) I("rol", rk(18, k));
        }
    }

    void acc_shr_const(std::size_t N, unsigned n) {
        const std::size_t q = n / 8;
        const unsigned    r = n % 8;

        for( std::size_t k = 0; k < N; k++ ) {
            if( k + q >= N ) I("ldi", rk(18, k), "0");
            else if( q )     I("mov", rk(18, k), rk(18, k + q));
        }

        for( unsigned i = 0; i < r; i++ ) {
            I("lsr", rk(18, N - 1));
            for( std::size_t k = N - 1; k-- > 0; ) I("ror", rk(18, k));
        }
    }

    // keep only the low `width` bits
    void acc_mask(std::size_t N, std::size_t width) {
        for( std::size_t k = 0; k < N; k++ ) {
            long b = static_cast<long>(width) - 8 * static_cast<long>(k);

            if( b >= 8 )     continue;
            if( b <= 0 )     I("ldi",  rk(18, k), "0");
            else             I("andi", rk(18, k), num((1L << b) - 1));
        }
    }

    // ───────────── loc (registers / memory / I/O) ─────────────

    static std::size_t loc_bytes(const Loc& l) {
        std::size_t n = l.bits / 8;
        if( n == 0 || n > 8 ) throw std::runtime_error("codegen: loc must be 8, 16, 32 or 64 bits wide");
        return n;
    }

    void loc_rd(int dst, const Loc& l, std::size_t k) {
        switch( l.space ) {
            case Loc::Space::reg: {
                int r = reg_of(l.name) + static_cast<int>(k);
                if( r > 31 ) throw std::runtime_error("codegen: loc runs past r31");
                I("mov", rg(dst), rg(r));
                break;
            }
            case Loc::Space::mem:
                // the first 64 ports are also instructions: 1 cycle, not 2
                if( l.addr + k >= 0x20 && l.addr + k < 0x60 ) { I("in", rg(dst), num(static_cast<long long>(l.addr + k) - 0x20)); break; }
                I("lds", rg(dst), num(static_cast<long long>(l.addr) + static_cast<long long>(k)));
                break;
            case Loc::Space::io:
                if( static_cast<long long>(l.addr) + static_cast<long long>(k) > 63 )
                    throw std::runtime_error("codegen: io_* address must be 0..63 on AVR (use mem_* for extended I/O)");
                I("in", rg(dst), num(static_cast<long long>(l.addr) + static_cast<long long>(k)));
                break;
        }
    }

    void loc_wr(int src, const Loc& l, std::size_t k) {
        switch( l.space ) {
            case Loc::Space::reg: {
                int r = reg_of(l.name) + static_cast<int>(k);
                if( r > 31 ) throw std::runtime_error("codegen: loc runs past r31");
                I("mov", rg(r), rg(src));
                break;
            }
            case Loc::Space::mem:
                if( l.addr + k >= 0x20 && l.addr + k < 0x60 ) { I("out", num(static_cast<long long>(l.addr + k) - 0x20), rg(src)); break; }
                I("sts", num(static_cast<long long>(l.addr) + static_cast<long long>(k)), rg(src));
                break;
            case Loc::Space::io:
                if( static_cast<long long>(l.addr) + static_cast<long long>(k) > 63 )
                    throw std::runtime_error("codegen: io_* address must be 0..63 on AVR (use mem_* for extended I/O)");
                I("out", num(static_cast<long long>(l.addr) + static_cast<long long>(k)), rg(src));
                break;
        }
    }

    // r18.. <- the loc (little endian)
    void loc_read(const Loc& l) {
        const std::size_t N = loc_bytes(l);

        if( l.space == Loc::Space::reg && reg_of(l.name) < 18 ) {
            for( std::size_t k = 0; k < N; k++ ) loc_rd(18 + static_cast<int>(k), l, k);
        } else if( l.space == Loc::Space::reg ) {
            for( std::size_t k = N; k-- > 0; ) loc_rd(18 + static_cast<int>(k), l, k);   // may overlap r18..
        } else {
            for( std::size_t k = 0; k < N; k++ ) loc_rd(18 + static_cast<int>(k), l, k);
        }
    }

    // the loc <- r18..
    void loc_write(const Loc& l) {
        const std::size_t N = loc_bytes(l);

        // the high byte of a register of 16 bits waits for the low one, that writes the two
        if( l.space != Loc::Space::reg || reg_of(l.name) > 18 ) {
            for( std::size_t k = N; k-- > 0; ) loc_wr(18 + static_cast<int>(k), l, k);   // may overlap r18..
        } else {
            for( std::size_t k = 0; k < N; k++ ) loc_wr(18 + static_cast<int>(k), l, k);
        }
    }

    void emit_vectors(const char* entry_id) {
        bool old = into;
        into = false;

        // the time of the stdlib's HAL: a program that declares one of these has the counter, in which
        // the timer 0 adds one each 256 of its ticks
        const bool clock = externs.count("__carla_avr_ticks") || externs.count("__carla_avr_overflows");

        emit(".section .vectors,\"ax\",@progbits\n"
             ".global __vectors\n"
             "__vectors:\n"
             "jmp %s\n"
             ".rept 15\n"
             "jmp __bad_interrupt\n"
             ".endr\n"
             "jmp %s\n"
             ".rept 9\n"
             "jmp __bad_interrupt\n"
             ".endr\n"
             ".weak __bad_interrupt\n\n",
             entry_id, clock ? "__carla_avr_timer" : "__bad_interrupt");

        if( clock )
            emit(".section .data\n"
                 "__carla_avr_count: .long 0\n"
                 ".section .text.__carla_avr_timer,\"ax\",@progbits\n"
                 "__carla_avr_timer:\n"
                 "\tpush r24\n\tin r24, 0x3f\n\tpush r24\n"
                 "\tlds r24, __carla_avr_count\n\tsubi r24, 0xFF\n\tsts __carla_avr_count, r24\n"
                 "\tlds r24, __carla_avr_count+1\n\tsbci r24, 0xFF\n\tsts __carla_avr_count+1, r24\n"
                 "\tlds r24, __carla_avr_count+2\n\tsbci r24, 0xFF\n\tsts __carla_avr_count+2, r24\n"
                 "\tlds r24, __carla_avr_count+3\n\tsbci r24, 0xFF\n\tsts __carla_avr_count+3, r24\n"
                 "\tpop r24\n\tout 0x3f, r24\n\tpop r24\n\treti\n"
                 // uint32: how many times the timer went round
                 "__carla_avr_overflows:\n"
                 "\tin r18, 0x3f\n\tcli\n"
                 "\tlds r22, __carla_avr_count\n\tlds r23, __carla_avr_count+1\n"
                 "\tlds r24, __carla_avr_count+2\n\tlds r25, __carla_avr_count+3\n"
                 "\tout 0x3f, r18\n\tret\n"
                 // uint32: its ticks, with the ones of a round that the interrupt still has to add
                 "__carla_avr_ticks:\n"
                 "\tin r18, 0x3f\n\tcli\n"
                 "\tin r22, 0x26\n"
                 "\tlds r23, __carla_avr_count\n\tlds r24, __carla_avr_count+1\n\tlds r25, __carla_avr_count+2\n"
                 "\tsbis 0x15, 0\n\trjmp 1f\n\tcpi r22, 0xFF\n\tbreq 1f\n"
                 "\tsubi r23, 0xFF\n\tsbci r24, 0xFF\n\tsbci r25, 0xFF\n"
                 "1:\tout 0x3f, r18\n\tret\n\n");

        // void (uint16 n): 4n cycles
        if( externs.count("__carla_avr_wait") )
            emit(".section .text.__carla_avr_wait,\"ax\",@progbits\n__carla_avr_wait:\n\tsbiw r24, 1\n\tbrne __carla_avr_wait\n\tret\n\n");

        into = old;
    }

public:
    using codegen_interface_methods::codegen_interface_methods;

    // The passes of src/codegen/passes.hpp. No `vsum`: the AVR has no vectors (and no 64-bit
    // sums of its own). `select` is a short jump. There are 32 KiB of flash: what copies code has a small limit.
    void program(Ins& ins) override {
        ir_passes::optimize_program(ins, entrypoint, [](const Ty& t) { return size_of(t); },
                                    ir_passes::Options{ .vector_sums = false, .selects = true, .counts = true, .answers = true, .powers = true, .word = 2, .unfold = 32, .recursion = 40 });
        prog = &ins;
    }

    void at(std::size_t i) override { pc = i; }

    // made by the optimizer: cond ? a : b. The AVR has no conditional move: the value that
    // isn't wanted is skipped, but there is one store and no jump to the labels of the program
    void select_op(select_op_t op) override {
        const Entry& c = var(op.cond);
        const std::size_t n = std::min<std::size_t>(c.addr || is_tuple(c.type) ? 2 : c.slot_bytes, 8);
        const std::size_t N = size_of(op.type);
        if( n == 0 || N == 0 || N > 8 ) throw std::runtime_error("codegen: unsupported size in select");

        load_operand_bytes(18, n, Operand{ op.cond, false });
        for( std::size_t k = 1; k < n; k++ ) I("or", "r18", rk(18, k));
        if( n == 1 ) I("tst", "r18");

        const std::string yes = new_label(), no = new_label(), end = new_label();
        I("brne", yes);
        I("rjmp", no);
        L(yes);
        load_operand_bytes(18, N, op.a);
        I("rjmp", end);
        L(no);
        load_operand_bytes(18, N, op.b);
        L(end);

        Entry d = make_result(op.type);
        store_regs(d, 18, N, is_signed_kind(op.type.kind));
        vars[op.dst] = d;
    }

    // made by the optimizer: value + (a < b), with no sign. The comparison leaves the answer in the carry
    void count_op(count_op_t op) override {
        load_operand_bytes(22, 2, op.value);
        load_operand_bytes(18, 2, op.a);
        load_operand_bytes(20, 2, op.b);
        I("cp",  "r18", "r20");
        I("cpc", "r19", "r21");
        I("adc", "r22", "r1");
        I("adc", "r23", "r1");
        Entry d = make_result(op.type);
        store_regs(d, 22, 2, false);
        vars[op.dst] = d;
    }

    void prologue(prologue_t prologue) override {
        stack_sz = 0;
        current  = prologue.identifier;
        vars.clear();
        param_slots.clear();

        std::size_t last = pc;
        while( ! std::holds_alternative<struct epilogue>(prog->set[last]) ) last++;
        fn_first = pc;
        plan = regalloc::Pass(prog->set, pc, last, pools()).run(
            [](const Ty& t) { return size_of(t); }, [](morgana_type k) { return is_signed_kind(k); },
            regalloc::Features{ .x86_folds = false, .float_registers = false, .half_in_gpr = true,
                                .a64_addresses = false, .max_size = 2 },
            [](const Instruction&) { return false; });
        by_slot.assign(plan.slots.size(), {});
        branch_done = static_cast<std::size_t>(-1);
        pushed_pairs.clear();
        if( current != entrypoint ) {
            pushed_pairs = plan.used_saved;
            bool routines = false;                              // they get a number of 8 bytes in r10..r17, that are the caller's
            for( std::size_t k = pc; k < last && ! routines; k++ )
                if( auto* b = std::get_if<struct binary_op>(&prog->set[k]) )
                    routines = ! is_tuple(b->operand) && size_of(b->operand) > 4
                            && (is_float_op(b->op) || b->op == "mul" || b->op == "sdiv" || b->op == "udiv" || b->op == "srem" || b->op == "urem");
            if( routines )
                for( int r : { 10, 12, 14, 16 } )
                    if(! std::count(pushed_pairs.begin(), pushed_pairs.end(), r) ) pushed_pairs.push_back(r);
        }

        const char *id = c(current);
        const std::string f = std::to_string(func);
        const bool is_entry = current == entrypoint;

        if( is_entry ) emit_vectors(id);

        into = false;
        // its own section: the linker leaves out the ones that nobody calls
        emit(".section .text.%s,\"ax\",@progbits\n"
             ".globl %s\n"
             ".type %s, @function\n"
             "%s:\n"
             ".LFP%d:\n",
             id, repeat3(id),
             func);

        into = true;

        if( is_entry ) {
            I("clr", "r1");
            I("out", "0x3f", "r1");
            I("ldi", "r28", "0xFF");                 // RAMEND = 0x08FF
            I("ldi", "r29", "0x08");
            I("out", "0x3e", "r29");
            I("out", "0x3d", "r28");

            // .data: flash -> SRAM (what avr-libc's __do_copy_data does)
            const std::string cp = new_label(), chk = new_label();

            I("ldi", "r26", "lo8(__data_start)");
            I("ldi", "r27", "hi8(__data_start)");
            I("ldi", "r30", "lo8(__data_load_start)");
            I("ldi", "r31", "hi8(__data_load_start)");
            I("ldi", "r16", "hi8(__data_end)");
            I("rjmp", chk);
            L(cp);
            I("lpm", "r0", "Z+");
            I("st", "X+", "r0");
            L(chk);
            I("cpi", "r26", "lo8(__data_end)");
            I("cpc", "r27", "r16");
            I("brne", cp);
        } else {
            frame_text[0] = std::ftell(output);
            I("push", "r28");
            I("push", "r29");
            frame_text[1] = std::ftell(output);
            for( int r : pushed_pairs ) { I("push", rg(r)); I("push", rg(r + 1)); }
        }

        // Y = SP; Y -= frame; SP = Y   (slots live at Y+1 .. Y+frame)
        frame_text[2] = std::ftell(output);
        I("in", "r28", "0x3d");
        I("in", "r29", "0x3e");
        I("subi", "r28", "lo8(.LFRAME" + f + ")");
        I("sbci", "r29", "hi8(.LFRAME" + f + ")");
        I("in", "r0", "0x3f");
        I("cli");
        I("out", "0x3e", "r29");
        I("out", "0x3f", "r0");
        I("out", "0x3d", "r28");
        frame_text[3] = std::ftell(output);

        fn_ret  = prologue.ret;
        fn_sret = is_tuple(fn_ret);

        std::vector<std::size_t> wires;
        if( fn_sret ) wires.push_back(2);
        for( const auto& p : prologue.params ) wires.push_back(is_tuple(p) ? 2 : even(size_of(p)));

        fn_sigs[current] = std::vector<std::size_t>(wires.begin() + (fn_sret ? 1 : 0), wires.end());

        const std::vector<ArgLoc> plan = plan_args(wires);
        std::size_t idx = 0;

        if( fn_sret ) {
            sret_off = alloca_bytes(2);
            store_slot_bytes(plan[0].base, 2, sret_off);
            idx = 1;
        }

        for( std::size_t k = 0; k < prologue.params.size(); k++ )
            param_slots.push_back(make_slot(prologue.params[k], static_cast<int>(k)));

        // parameters that arrive in registers
        any_stack = false;

        for( std::size_t k = 0; k < prologue.params.size(); k++ ) {
            const ArgLoc& a = plan[idx + k];
            const Entry&  e = param_slots[k];

            if(! a.reg ) { any_stack = true; continue; }

            if( is_tuple(prologue.params[k]) ) {
                I("movw", "r26", rg(a.base));
                copy_ptrX_to_slot(e.off, e.slot_bytes);
            } else {
                store_slot_bytes(a.base, e.slot_bytes, e.off);
            }
        }

        // parameters that arrive on the stack: they start at (frame top) + 5 + the kept pairs
        // (return address 2 + saved Y 2 + the free byte SP points to). r22:r23 is the cursor.
        if( any_stack ) {
            const std::string above = std::to_string(5 + 2 * pushed_pairs.size());
            I("movw", "r26", "r28");
            I("ldi", "r24", "lo8(.LFRAME" + f + "+" + above + ")");
            I("ldi", "r25", "hi8(.LFRAME" + f + "+" + above + ")");
            I("add", "r26", "r24");
            I("adc", "r27", "r25");
            I("movw", "r22", "r26");

            for( std::size_t k = 0; k < prologue.params.size(); k++ ) {
                const ArgLoc& a = plan[idx + k];
                const Entry&  e = param_slots[k];

                if( a.reg ) continue;

                I("movw", "r26", "r22");

                if( is_tuple(prologue.params[k]) ) {
                    I("ld", "r24", "X+");
                    I("ld", "r25", "X+");
                    I("movw", "r22", "r26");
                    I("movw", "r26", "r24");
                    copy_ptrX_to_slot(e.off, e.slot_bytes);
                } else {
                    copy_ptrX_to_slot(e.off, e.slot_bytes);
                    if( a.wire > e.slot_bytes ) I("adiw", "r26", num(static_cast<long long>(a.wire - e.slot_bytes)));
                    I("movw", "r22", "r26");
                }
            }
        }
    }

    void epilogue(epilogue_t) override {
        const char *id = c(current);
        const std::size_t frame = normalized_stacksz();

        // nothing in the frame: Y isn't used, and what made it is taken out (pins, registers: the
        // functions of a HAL are 2 or 3 instructions)
        const bool bare = current != entrypoint && frame == 0 && !any_stack && frame_text[0] >= 0;
        if( bare ) {
            const long end = std::ftell(output);
            for( int k = 0; k < 4; k += 2 ) {
                std::fseek(output, frame_text[k], SEEK_SET);
                for( long at = frame_text[k]; at < frame_text[k + 1]; at++ ) std::fputc('\n', output);
            }
            std::fseek(output, end, SEEK_SET);
        }

        into = false;
        emit(".set .LFRAME%d, %zu\n", func,  frame);
        emit(".LFE%d:\n", func);

        into = true;

        if( current == entrypoint ) {
            const std::string halt = ".LHALT" + std::to_string(func);

            I("cli");
            L(halt);
            I("rjmp", halt);
        } else {
            if( frame ) {
                long c16 = -static_cast<long>(frame) & 0xFFFF;
                I("subi", "r28", num(c16 & 0xFF));
                I("sbci", "r29", num((c16 >> 8) & 0xFF));
            }

            if(! bare ) {
                I("in", "r0", "0x3f");
                I("cli");
                I("out", "0x3e", "r29");
                I("out", "0x3f", "r0");
                I("out", "0x3d", "r28");
            }
            for( auto it = pushed_pairs.rbegin(); it != pushed_pairs.rend(); ++it ) { I("pop", rg(*it + 1)); I("pop", rg(*it)); }
            if(! bare ) {
                I("pop", "r29");
                I("pop", "r28");
            }
            I("ret");
        }

        into = false;
        emit(".size %s, .-%s\n\n", repeat2(id));

        func++;
    }

    void extern_op(extern_op_t op) override {
        externs.insert(op.name);

        bool old = into;
        into = false;
        emit(".extern %s\n", c(op.name));
        into = old;
    }

    // a declaration: calls made before the body know the sizes of the parameters. One with a type
    // the AVR doesn't have (a float) is left out: only its body, if it is used, is an error
    void unfold_op(unfold_op_t op) override {
        std::vector<std::size_t> wires;
        try {
            for( const auto& p : op.params ) wires.push_back(is_tuple(p) ? 2 : even(size_of(p)));
        } catch( const std::runtime_error& ) {
            return;
        }
        fn_sigs.emplace(op.name, std::move(wires));
    }

    void destroyer_op(destroyer_op_t op) override {
        for( std::size_t k = 0; k < op.args.size() && k < param_slots.size(); k++ )
            vars[op.args[k].name] = param_slots[k];
    }

    void alloc_op(alloc_op_t op) override {
        vars[op.dst] = make_result(op.type);
    }

    void ptr_to_op(ptr_to_op_t op) override {
        const Ty ptr = make_ty(morgana_type::mptr);

        if( op.function ) {
            std::string fn = resolve(op.target);
            Entry d = make_result(ptr);

            // word address: this is what `icall` expects
            I("ldi", "r24", "lo8(gs(" + fn + "))");
            I("ldi", "r25", "hi8(gs(" + fn + "))");
            store_slot_bytes(24, 2, d.off);
            vars[op.dst] = d;
            return;
        }

        Entry e = var(op.target);
        e.type = ptr;
        e.addr = true;
        vars[op.dst] = e;
    }

    void move_op(move_op_t op) override {
        auto it = vars.find(op.src);
        if( it != vars.end() ) { vars[op.dst] = it->second; return; }

        fn_alias[op.dst] = resolve(op.src);
    }

    void load_op(load_op_t op) override {
        Entry e = var(op.src);
        e.addr = false;
        vars[op.dst] = e;
    }

    void pack_op(pack_op_t op) override {
        Entry d = make_result(op.type);

        std::vector<std::size_t> offs;
        tuple_layout(op.type.tuple, nullptr, &offs);

        for( std::size_t k = 0; k < op.elements.size(); k++ ) {
            const auto& decl = op.type.tuple.elements[k];
            Ty el = make_ty(decl.first, decl.second);
            const Entry& s = var(op.elements[k]);
            long to = static_cast<long>(offs[k]);

            if( s.addr ) {
                addr_to_pair(24, s.off);
                store_slot_bytes(24, 2, d.off + to);
            } else {
                copy_slot_slot(s.off, d.off + to, size_of(el));
            }
        }

        vars[op.dst] = d;
    }

    void deref_op(deref_op_t op) override {
        const Entry& src = var(op.src);

        if( op.via_lea ) addr_to_pair(26, src.off);
        else             load_ptr_slot(26, src.off);

        Entry d = make_result(op.type);
        copy_ptrX_to_slot(d.off, d.slot_bytes);
        vars[op.dst] = d;
    }

    void store_op(store_op_t op) override {
        const Entry t = var(op.target);
        const std::size_t n = t.slot_bytes;
        const bool scalar = n == 1 || n == 2 || n == 4 || n == 8;

        if(! op.value.literal ) {
            const Entry& s = var(op.value.text);

            if( is_tuple(s.type) && ! s.addr ) {
                copy_slot_slot(s.off, t.off, std::min(n, size_of(s.type)));
                return;
            }
        }

        if(! scalar ) throw std::runtime_error("codegen: can't store a scalar into '" + op.target + "'");

        load_operand_bytes(18, n, op.value);
        store_slot_bytes(18, n, t.off);
    }

    void storep_op(storep_op_t op) override {
        const Entry& p = var(op.ptr);
        const std::size_t n = size_of(op.type);

        if( op.via_lea ) addr_to_pair(26, p.off);
        else             load_ptr_slot(26, p.off);

        if(! op.value.literal ) {
            const Entry& s = var(op.value.text);

            if( is_tuple(s.type) && ! s.addr ) {
                I("movw", "r30", "r26");
                copy_slot_to_ptrZ(s.off, n);
                return;
            }
        }

        load_operand_bytes(18, n, op.value);
        if( op.forced && n > 1 ) {                      // it can be a register: see loc_write
            I("adiw", "r26", num(static_cast<long long>(n)));
            for( std::size_t k = n; k-- > 0; ) I("st", "-X", rk(18, k));
            return;
        }
        for( std::size_t k = 0; k < n; k++ ) I("st", "X+", rk(18, k));
    }

    void str_op(str_op_t op) override {
        auto it = strings.find(op.bytes);

        if( it == strings.end() ) {
            it = strings.emplace(op.bytes, nstrings++).first;

            bool old = into;
            into = false;

            // SRAM: the entry function copies .data from flash at boot
            emit(".pushsection .data\n.LS%d:\n", it->second);

            if(! op.bytes.empty() ) {
                std::string line = ".byte ";
                for( std::size_t k = 0; k < op.bytes.size(); k++ ) {
                    if( k ) line += ",";
                    line += std::to_string(static_cast<unsigned>(static_cast<unsigned char>(op.bytes[k])));
                }
                emit("%s\n", line.c_str());
            }

            emit(".popsection\n");
            into = old;
        }

        Entry d = make_result(make_ty(morgana_type::mptr));
        const std::string s = ".LS" + std::to_string(it->second);

        I("ldi", "r24", "lo8(" + s + ")");
        I("ldi", "r25", "hi8(" + s + ")");
        store_slot_bytes(24, 2, d.off);
        vars[op.dst] = d;
    }

    void call_op(call_op_t op) override {
        call_common(op.dst, op.ret, op.args, op.types, op.sret, &op.callee, nullptr, false);
    }

    void call_indirect_op(call_indirect_op_t op) override {
        Entry t = var(op.target);
        call_common(op.dst, op.ret, op.args, op.types, op.sret, nullptr, &t, op.via_lea);
    }

    void ret_op(ret_op_t op) override {
        if( fn_sret ) {
            if( op.value.literal )
                throw std::runtime_error("codegen: a tuple function can't return a literal");

            const Entry& s = var(op.value.text);
            load_ptr_slot(30, sret_off);
            copy_slot_to_ptrZ(s.off, size_of(fn_ret));
        } else if(! is_void(fn_ret) ) {
            const std::size_t w = even(size_of(fn_ret));
            load_operand_bytes(26 - static_cast<int>(w), w, op.value);
        }

        I("jmp", ".LFE" + std::to_string(func));
    }

    // One bit of the first 32 registers, when nobody wants what was there: the hardware also changes them, and
    // only `sbi` and `cbi` can't be cut by it. A 1 written in PINx turns over the bit of PORTx, 2 further.
    bool one_instruction(const atomic_op_t& op) {
        if( ! op.dst.empty() || size_of(op.type) != 1 || op.args.size() != 2 || ! op.args[0].literal || ! op.args[1].literal ) return false;
        long long port = parse_lit(op.args[0].text) - 0x20;
        const unsigned v = static_cast<unsigned>(parse_lit(op.args[1].text)) & 0xFF, bits = op.op == "and" ? ~v & 0xFF : v;
        if( port < 0 || port > 0x1F || ! bits || (bits & (bits - 1)) ) return false;

        const char* mn = op.op == "or" ? "sbi" : op.op == "and" ? "cbi" : nullptr;
        if( op.op == "xor" && (port == 0x05 || port == 0x08 || port == 0x0B) ) { mn = "sbi"; port -= 2; }
        if(! mn ) return false;

        long long bit = 0;
        while( !(bits >> bit & 1) ) bit++;
        I(mn, num(port), num(bit));
        return true;
    }

    // There is one core, so it's enough that no interrupt comes in the middle. The address in X, the
    // values from r18 (and r22, in `cas`), SREG in r0; the old bytes take the place of the first value.
    void atomic_op(atomic_op_t op) override {
        if( op.op == "fence" ) return;
        if( op.op == "pause" ) { I("nop"); return; }

        const std::size_t n = size_of(op.type);
        if( one_instruction(op) ) return;
        if( op.op == "cas" && n > 4 )
            throw std::runtime_error("codegen: `atomic cas` of avr_atmega328p goes up to 32 bits");
        if( op.args.size() > 2 ) load_operand_bytes(22, n, op.args[2]);
        if( op.args.size() > 1 ) load_operand_bytes(18, n, op.args[1]);
        load_operand_bytes(26, 2, op.args[0]);

        const bool single = n == 1 && (op.op == "load" || op.op == "store");
        if(! single ) { I("in", "r0", "0x3F"); I("cli"); }
        if( op.op == "cas" ) {
            const std::string other = ".LAT" + std::to_string(func) + "_" + std::to_string(pc);
            for( std::size_t k = 0; k < n; k++ ) {
                I("ld", "r30", "X+");
                I(k ? "cpc" : "cp", "r30", rk(18, k));
                I("mov", rk(18, k), "r30");
            }
            I("brne", other);
            for( std::size_t k = n; k-- > 0; ) I("st", "-X", rk(22, k));
            into = false; emit("%s:\n", other.c_str()); into = true;
        } else {
            static const std::unordered_map<std::string, std::pair<const char*, const char*>> mn = {
                { "add", { "add", "adc" } }, { "sub", { "sub", "sbc" } }, { "and", { "and", "and" } },
                { "or", { "or", "or" } }, { "xor", { "eor", "eor" } },
            };
            for( std::size_t k = 0; k < n; k++ ) {
                if( op.op == "load" )  { I("ld", rk(18, k), "X+"); continue; }
                if( op.op == "store" ) { I("st", "X+", rk(18, k)); continue; }
                I("ld", "r30", "X");
                if( op.op == "swap" ) I("mov", "r31", rk(18, k));
                else {
                    I("mov", "r31", "r30");
                    I(k ? mn.at(op.op).second : mn.at(op.op).first, "r31", rk(18, k));
                }
                I("st", "X+", "r31");
                I("mov", rk(18, k), "r30");
            }
        }
        if(! single ) I("out", "0x3F", "r0");
        if( op.dst.empty() ) return;

        Entry d = make_result(op.type);
        store_slot_bytes(18, d.slot_bytes, d.off);
        vars[op.dst] = d;
    }

    static int asm_register(const std::string& n, bool operand) {
        if( ! operand && (n == "memory" || n == "flags" || n == "cc" || n == "sreg") ) return -1;
        const int r = reg_of(n);
        if( r == 28 || r == 29 ) throw std::runtime_error("codegen: asm: `" + n + "` belongs to the frame of the function");
        if( operand && r < 2 )   throw std::runtime_error("codegen: asm: `" + n + "` can't hold an operand");
        return r;
    }

    // What goes in and what comes out passes through the stack: to read a slot that is far, Z is needed.
    void asm_op(asm_op_t op) override {
        auto width = [](const Ty& t) { return static_cast<int>(size_of(t)); };
        for( const auto& p : op.parts ) if( p.reg == "vreg" ) throw std::runtime_error("codegen: asm: there is no vreg in avr_atmega328p");
        // the even ones first: `movw` and `adiw` want a pair
        const AsmRegisters regs = asm_registers(op, { 24, 22, 20, 18, 30, 26, 16, 14, 12, 10, 8, 6, 4, 2, 25, 23, 21, 19 }, {}, [](const std::string& n, bool operand) { return asm_register(n, operand); }, width);
        for( int r : regs.lost ) if( r > 31 || r == 28 || r == 29 ) throw std::runtime_error("codegen: asm: an operand doesn't fit in the registers from the one that was asked");

        std::vector<std::pair<int, long>> kept;
        for( int r : regs.lost ) if( r >= 2 && r <= 17 ) { kept.push_back({ r, alloca_bytes(1) }); store_slot_bytes(r, 1, kept.back().second); }

        std::vector<long> address(op.parts.size());
        for( std::size_t k = 0; k < op.parts.size(); k++ )
            if( const int at = op.parts[k].place; at >= 0 && ! var(op.args[at].text).addr ) {
                load_operand_bytes(18, 2, op.args[at]);
                store_slot_bytes(18, 2, address[k] = alloca_bytes(2));
            }

        auto push = [&](int r, int n) { for( int k = 0; k < n; k++ ) I("push", rg(r + k)); };
        auto pop  = [&](int r, int n) { for( int k = n; k-- > 0; )   I("pop", rg(r + k)); };
        for( const auto& p : op.parts ) if( p.value >= 0 ) { load_operand_bytes(18, size_of(p.type), op.args[p.value]); push(18, width(p.type)); }
        for( std::size_t k = op.parts.size(); k-- > 0; ) if( op.parts[k].value >= 0 ) pop(regs.at[k], width(op.parts[k].type));

        emit("%s", c(asm_text(op, [&](std::size_t k, const std::string& form) {
            const int n = form.empty() ? 0 : form.size() == 1 && form[0] >= '0' && form[0] <= '7' ? form[0] - '0' : 8;
            if( n >= width(op.parts[k].type) )
                throw std::runtime_error("codegen: asm: `{" + std::to_string(k) + ":" + form + "}`: the byte of an operand, from 0 to " + std::to_string(width(op.parts[k].type) - 1));
            return rg(regs.at[k] + n);
        })));

        const AsmPart* gives = nullptr;
        for( std::size_t k = 0; k < op.parts.size(); k++ )
            if( op.parts[k].place < 0 && op.parts[k].value < 0 ) { gives = &op.parts[k]; push(regs.at[k], width(gives->type)); }
        for( std::size_t k = 0; k < op.parts.size(); k++ ) if( op.parts[k].place >= 0 ) push(regs.at[k], width(op.parts[k].type));
        I("clr", "r1");
        for( std::size_t k = op.parts.size(); k-- > 0; ) {
            const int at = op.parts[k].place, n = width(op.parts[k].type);
            if( at < 0 ) continue;
            pop(18, n);
            if(! address[k] ) { store_slot_bytes(18, static_cast<std::size_t>(n), var(op.args[at].text).off); continue; }
            load_ptr_slot(26, address[k]);
            for( int b = 0; b < n; b++ ) I("st", "X+", rg(18 + b));
        }
        for( const auto& [r, off] : kept ) load_slot_bytes(r, 1, off);
        if(! gives ) return;

        pop(18, width(gives->type));
        Entry d = make_result(gives->type);
        store_slot_bytes(18, d.slot_bytes, d.off);
        vars[op.dst] = d;
    }

    void syscall_op(syscall_op_t) override {
        throw std::runtime_error("codegen: syscall doesn't exist on avr_atmega328p (bare metal); use the loc ops");
    }

    // ───────────── soft floats and 64-bit mul / div (see the header) ─────────────

    bool wrote_half = false;
    void need_half() {
        if( wrote_half ) return;
        wrote_half = true;
        bool old = into;
        into = false;
        emit(".pushsection .text.carla_half, \"ax\"\n%s.popsection\n", half_routines::avr);
        into = old;
    }

    // the pairs of values in r10..r17, which the 8-byte routines take as arguments
    std::vector<int> wide_keep() const {
        std::vector<int> keep;
        for( int r : plan.used_saved ) if( r >= 10 ) keep.push_back(r);
        return keep;
    }

    // r17:r10 <- 8 bytes (through r25:r18: ldi only reaches r16..r31)
    void load_b8(const Operand& o) {
        load_operand_bytes(18, 8, o);
        for( int k = 0; k < 8; k += 2 ) I("movw", rg(10 + k), rg(18 + k));
    }

    // A and B where an 8-byte routine wants them, then the call; the answer is in r25:r18. The
    // values kept in r10..r17 wait on the stack meanwhile (the operands, 8 bytes, are never there)
    void wide_routine(const std::string& fn, const Operand& a, const Operand& b) {
        const std::vector<int> keep = wide_keep();
        for( int r : keep ) { I("push", rg(r)); I("push", rg(r + 1)); }
        load_b8(b);
        load_operand_bytes(18, 8, a);
        I("call", fn);
        for( auto it = keep.rbegin(); it != keep.rend(); ++it ) { I("pop", rg(*it + 1)); I("pop", rg(*it)); }
    }

    // a f16 -> its f32 in r25:r22
    void half_to_f32(const Operand& o) {
        need_half();
        load_operand_bytes(24, 2, o);
        I("call", "__carla_h2f");
    }

    void float_op(const binary_op_t& op) {
        const Ty& t = op.operand;
        const std::size_t size = size_of(t);
        const std::string& o = op.op;
        Entry d = make_result(op.result);

        if( size == 8 ) {
            static const std::unordered_map<std::string, std::string> fn = {
                { "fadd", "__adddf3" }, { "fsub", "__subdf3" }, { "fmul", "__muldf3" }, { "fdiv", "__divdf3" },
                { "frem", "__fmod" },
                { "feq", "__eqdf2" }, { "fne", "__eqdf2" }, { "flt", "__ltdf2" }, { "fle", "__ledf2" },
                { "fgt", "__gtdf2" }, { "fge", "__gedf2" } };
            wide_routine(fn.at(o), op.a, op.b);
        } else {
            static const std::unordered_map<std::string, std::string> fn = {
                { "fadd", "__addsf3" }, { "fsub", "__subsf3" }, { "fmul", "__mulsf3" }, { "fdiv", "__divsf3" },
                { "frem", "fmodf" },
                { "feq", "__eqsf2" }, { "fne", "__nesf2" }, { "flt", "__ltsf2" }, { "fle", "__lesf2" },
                { "fgt", "__gtsf2" }, { "fge", "__gesf2" } };
            if( size == 2 ) {                       // both as f32: the first waits on the stack
                half_to_f32(op.a);
                for( int k = 22; k < 26; k++ ) I("push", rg(k));
                half_to_f32(op.b);
                for( int k = 0; k < 4; k++ ) I("mov", rg(18 + k), rg(22 + k));
                for( int k = 25; k >= 22; k-- ) I("pop", rg(k));
            } else {
                load_operand_bytes(18, 4, op.b);
                load_operand_bytes(22, 4, op.a);
            }
            I("call", fn.at(o));
            if( size == 2 && ! is_comparison_op(o) ) I("call", "__carla_f2h");
        }

        if( is_comparison_op(o) ) {
            // libm's (f32) answer r24 against 0, libgcc's (f64) is the truth itself (r24 != 0).
            // A NaN makes them all false, but fne
            const std::string t = new_label();
            I("ldi", "r18", "1");
            I("tst", "r24");
            if( size == 8 )       I(o == "fne" ? "breq" : "brne", t);     // fne = not eq
            else if( o == "feq" ) I("breq", t);
            else if( o == "fne" ) I("brne", t);
            else if( o == "flt" ) I("brmi", t);
            else if( o == "fge" ) I("brpl", t);
            else if( o == "fle" ) { I("breq", t); I("brmi", t); }
            else {                                                  // fgt: > 0
                const std::string no = new_label();
                I("breq", no);
                I("brpl", t);
                L(no);
            }
            I("ldi", "r18", "0");
            L(t);
            store_regs(d, 18, 1, false);
        } else {
            store_regs(d, size == 8 ? 18 : size == 4 ? 22 : 24, size, false);
        }
        vars[op.dst] = d;
    }

    void float_cast(const cast_op_t& op) {
        const Operand src{ op.src, false };
        Entry d = make_result(op.to);
        const std::size_t from = size_of(op.from), to = d.slot_bytes;
        int at = 0;                                          // where the answer is

        if( (is_float(op.from) && from == 2) || (is_float(op.to) && to == 2) ) need_half();

        if( op.from.kind == op.to.kind ) {
            load_operand_bytes(18, from, src);
            at = 18;
        } else if(! is_float(op.from) ) {                     // integer -> float
            const bool sg = is_signed_kind(op.from.kind), big = from == 8;
            // a f16 comes from the f64: one rounding (an integer that two would get wrong is
            // beyond the biggest f16 anyway)
            const bool dbl = to != 4;
            if( big ) load_operand_bytes(18, 8, src);
            else      load_operand_bytes(22, 4, src);        // extended by its own signedness
            I("call", std::string("__float") + (sg ? "" : "un") + (big ? "di" : "si") + (dbl ? "df" : "sf"));
            at = dbl ? 18 : 22;
            if( to == 2 ) { I("call", "__carla_d2h"); at = 24; }
        } else if(! is_float(op.to) ) {                       // float -> integer, towards zero
            const bool sg = is_signed_kind(op.to.kind), big = to == 8;
            if( from == 2 )      half_to_f32(src);
            else if( from == 8 ) load_operand_bytes(18, 8, src);
            else                 load_operand_bytes(22, 4, src);
            I("call", std::string("__fix") + (sg ? "" : "uns") + (from == 8 ? "df" : "sf") + (big ? "di" : "si"));
            at = big ? 18 : 22;
        } else if( from == 2 ) {                              // f16 -> f32 / f64: exact
            half_to_f32(src);
            at = 22;
            if( to == 8 ) { I("call", "__extendsfdf2"); at = 18; }
        } else if( to == 2 ) {                                // f32 / f64 -> f16: one rounding
            if( from == 8 ) { load_operand_bytes(18, 8, src); I("call", "__carla_d2h"); }
            else            { load_operand_bytes(22, 4, src); I("call", "__carla_f2h"); }
            at = 24;
        } else if( from == 4 ) {                              // f32 -> f64
            load_operand_bytes(22, 4, src);
            I("call", "__extendsfdf2");
            at = 18;
        } else {                                              // f64 -> f32
            load_operand_bytes(18, 8, src);
            I("call", "__truncdfsf2");
            at = 22;
        }
        store_regs(d, at, std::min<std::size_t>(to, at == 24 ? 2 : at == 22 ? 4 : 8), false);
        vars[op.dst] = d;
    }

    // r18.. shifted by a number that is known: the bytes first, and then the bits that are left
    void shift_by(std::size_t by, std::size_t N, const std::string& o) {
        const std::size_t bytes = by / 8, bits = by % 8;
        const bool left = o == "shl";
        if( bytes && o == "sar" ) { I("mov", "r26", rk(18, N - 1)); I("lsl", "r26"); I("sbc", "r26", "r26"); }
        if( bytes ) for( std::size_t k = 0; k < N; k++ ) {
            const std::size_t to = left ? N - 1 - k : k;
            const bool kept = left ? to >= bytes : to + bytes < N;
            if( kept )             I("mov", rk(18, to), rk(18, left ? to - bytes : to + bytes));
            else if( o == "sar" )  I("mov", rk(18, to), "r26");
            else                   I("ldi", rk(18, to), "0");
        }
        const std::size_t first = left ? bytes : 0, end = left ? N : N - bytes;     // the bytes with something in them
        auto once = [&] {
            if( left ) for( std::size_t k = first; k < end; k++ ) I(k == first ? "lsl" : "rol", rk(18, k));
            else       for( std::size_t k = end; k-- > first; )   I(k == end - 1 ? (o == "sar" ? "asr" : "lsr") : "ror", rk(18, k));
        };
        if( bits * (end - first) <= 14 ) { for( std::size_t k = 0; k < bits; k++ ) once(); return; }
        const std::string top = new_label();
        I("ldi", "r26", num(static_cast<long long>(bits)));
        L(top);
        once();
        I("dec", "r26");
        I("brne", top);
    }

    // r25:r24 = r25:r24 / d, with no sign: the high word of a product, 2^(16 + s) / d + 1 of 16 or 17 bits. It was
    // compared with the division for every d and every number. Changes r18..r23, r26
    void divide_by(unsigned d) {
        int s = 0;
        while( (2u << s) <= d ) s++;
        std::uint64_t p = 1ULL << (16 + s), m = p / d + 1;
        const bool longer = m * d - p > (1ULL << s);
        if( longer ) { s++; p <<= 1; m = p / d + 1; }
        I("ldi", "r22", num(static_cast<long long>(m & 0xFF)));
        I("ldi", "r23", num(static_cast<long long>(m >> 8 & 0xFF)));
        I("ldi", "r26", "0");
        I("mul", "r24", "r22");
        I("mov", "r19", "r1");
        I("mul", "r25", "r23");
        I("movw", "r20", "r0");
        for( const char* pair : { "r25 r22", "r24 r23" } ) {
            I("mul", std::string(pair, 3), std::string(pair + 4));
            I("add", "r19", "r0");
            I("adc", "r20", "r1");
            I("adc", "r21", "r26");
        }
        I("clr", "r1");
        int shift = s;
        if( longer ) {                                          // the bit 16: ((x - t) / 2 + t) >> (s - 1)
            I("sub", "r24", "r20"); I("sbc", "r25", "r21");
            I("lsr", "r25");        I("ror", "r24");
            I("add", "r24", "r20"); I("adc", "r25", "r21");
            shift = s - 1;
        }
        else I("movw", "r24", "r20");
        if( shift >= 8 ) { I("mov", "r24", "r25"); I("ldi", "r25", "0"); shift -= 8; }
        for( int k = 0; k < shift; k++ ) { I("lsr", "r25"); I("ror", "r24"); }
    }

    // x / d and x % d for an integer of 16 bits: with a sign, the number without it, that is put back
    void divide_known(const std::string& o, const Operand& x, unsigned d, const Entry& to, bool rsg) {
        const bool sign = o[0] == 's', rest = o[1] == 'r';
        load_operand_bytes(24, 2, x);
        const std::string plus = new_label(), done = new_label();
        if( sign ) {
            I("mov", "r27", "r25");                             // its highest bit is the sign
            I("sbrs", "r25", "7");
            I("rjmp", plus);
            I("com", "r25"); I("neg", "r24"); I("sbci", "r25", "0xFF");
            L(plus);
        }
        if( rest ) I("movw", "r30", "r24");
        divide_by(d);
        if( rest ) {                                            // r31:r30 - q * d
            I("ldi", "r22", num(static_cast<long long>(d & 0xFF)));
            I("ldi", "r23", num(static_cast<long long>(d >> 8)));
            I("mul", "r24", "r22"); I("sub", "r30", "r0"); I("sbc", "r31", "r1");
            I("mul", "r25", "r22"); I("sub", "r31", "r0");
            if( d >> 8 ) { I("mul", "r24", "r23"); I("sub", "r31", "r0"); }
            I("clr", "r1");
            I("movw", "r24", "r30");
        }
        if( sign ) {
            I("sbrs", "r27", "7");
            I("rjmp", done);
            I("com", "r25"); I("neg", "r24"); I("sbci", "r25", "0xFF");
            L(done);
        }
        store_regs(to, 24, 2, rsg);
    }

    void binary_op(binary_op_t op) override {
        if( is_float_op(op.op) ) { float_op(op); return; }
        const std::string& o = op.op;
        const std::size_t N = size_of(op.operand);

        if( N == 0 || N > 8 )
            throw std::runtime_error("codegen: unsupported operand size for '" + o + "'");

        Entry d = make_result(op.result);
        const bool rsg = is_signed_kind(op.result.kind);

        if( o == "shl" || o == "shr" || o == "sar" ) {
            load_operand_bytes(18, N, op.a);
            if( const long long by = op.b.literal ? parse_lit(op.b.text) : 0; by > 0 && by < static_cast<long long>(8 * N) ) {
                shift_by(static_cast<std::size_t>(by), N, o);
                store_regs(d, 18, N, rsg);
                vars[op.dst] = d;
                return;
            }
            load_operand_bytes(26, 1, op.b);                 // shift count

            const std::string top = new_label(), end = new_label();

            I("tst", "r26");
            I("breq", end);
            L(top);

            if( o == "shl" ) {
                I("lsl", "r18");
                for( std::size_t k = 1; k < N; k++ ) I("rol", rk(18, k));
            } else {
                I(o == "shr" ? "lsr" : "asr", rk(18, N - 1));
                for( std::size_t k = N - 1; k-- > 0; ) I("ror", rk(18, k));
            }

            I("dec", "r26");
            I("brne", top);
            L(end);

            store_regs(d, 18, N, rsg);
        }
        else if( o == "mul" || o == "sdiv" || o == "udiv" || o == "srem" || o == "urem" ) {
            // avr-libgcc: mul  A,B -> A      (A: r24 / r25:r24 / r25:r22,  B: r22 / r23:r22 / r21:r18)
            //             div  quotient and remainder come back in fixed registers
            const std::size_t M = N <= 1 ? 1 : N <= 2 ? 2 : N <= 4 ? 4 : 8;
            if( M == 8 ) {                          // A in r25:r18, B in r17:r10, the answer in r25:r18
                static const std::unordered_map<std::string, std::string> fn = {
                    { "mul", "__muldi3" }, { "sdiv", "__divdi3" }, { "udiv", "__udivdi3" },
                    { "srem", "__moddi3" }, { "urem", "__umoddi3" } };
                wide_routine(fn.at(o), op.a, op.b);
                store_regs(d, 18, 8, rsg);
                vars[op.dst] = d;
                return;
            }

            if( o != "mul" && N == 2 && op.b.literal && ! op.a.literal )
                if( const long long by = parse_lit(op.b.text); by > 2 && by < (o[0] == 's' ? 32768 : 65536) && (by & (by - 1)) ) {
                    divide_known(o, op.a, static_cast<unsigned>(by), d, rsg);
                    vars[op.dst] = d;
                    return;
                }

            const int ab = M == 4 ? 22 : 24;
            const int bb = M == 4 ? 18 : 22;

            load_operand_bytes(ab, M, op.a);
            load_operand_bytes(bb, M, op.b);

            if( o == "mul" && M == 1 ) {            // the ATmega328P has `mul` (r1:r0 = a * b):
                I("mul", "r24", "r22");               // avr5's libgcc has no __mulqi3 / __mulhi3
                I("mov", "r24", "r0");
                I("clr", "r1");
                store_regs(d, ab, M, rsg);
            } else if( o == "mul" && M == 2 ) {     // low 16 bits of (a1:a0) * (b1:b0)
                I("mul", "r24", "r22");
                I("movw", "r20", "r0");
                I("mul", "r24", "r23");
                I("add", "r21", "r0");
                I("mul", "r25", "r22");
                I("add", "r21", "r0");
                I("clr", "r1");
                I("movw", "r24", "r20");
                store_regs(d, ab, M, rsg);
            } else if( o == "mul" ) {
                I("call", "__mulsi3");
                store_regs(d, ab, M, rsg);
            } else {
                static const char* names[2][3] = {
                    { "__udivmodqi4", "__udivmodhi4", "__udivmodsi4" },
                    { "__divmodqi4",  "__divmodhi4",  "__divmodsi4"  },
                };

                const bool sgn  = o[0] == 's';
                const bool quot = o[1] == 'd';
                const int  idx  = M == 1 ? 0 : M == 2 ? 1 : 2;
                const int  qb   = M == 1 ? 24 : M == 2 ? 22 : 18;   // quotient
                const int  rb   = M == 1 ? 25 : M == 2 ? 24 : 22;   // remainder

                I("call", names[sgn ? 1 : 0][idx]);
                store_regs(d, quot ? qb : rb, M, rsg);
            }
        }
        else {
            static const std::unordered_set<std::string> cmp_ops = { "eq", "ne", "slt", "sle", "sgt", "sge", "ult", "ule", "ugt", "uge" };
            static const std::unordered_set<std::string> alu_ops = { "add", "sub", "and", "or", "xor" };

            const bool cmp = cmp_ops.count(o) > 0;
            if(! cmp && ! alu_ops.count(o) ) throw std::runtime_error("codegen: unknown binary operation '" + o + "'");

            // A in r18.. ; B is streamed byte by byte so the carry survives (ld/ldi/mov keep SREG)
            load_operand_bytes(18, N, op.a);

            enum { LIT, ADDR, NEAR, FAR, REG } kind = LIT;
            long long   lit  = 0;
            long        boff = 0;
            std::size_t m    = 0;
            bool        sg   = false;

            if( op.b.literal ) {
                kind = LIT;
                lit  = parse_lit(op.b.text);
            } else {
                const Entry& e = var(op.b.text);

                if( e.addr || is_tuple(e.type) ) {
                    kind = ADDR;
                    addr_to_pair(26, e.off);
                } else {
                    boff = e.off;
                    m    = std::min(e.slot_bytes, N);
                    sg   = is_signed_kind(e.type.kind);

                    if( N > m && sg && m > 0 ) {              // sign byte in r27
                        load_slot_bytes(27, 1, e.off + static_cast<long>(m) - 1);
                        I("lsl", "r27");
                        I("sbc", "r27", "r27");
                    }

                    if( in_reg(e.off) )        kind = REG;
                    else if( reach(e.off, m) ) kind = NEAR;
                    else { kind = FAR; addr_to_pair(30, e.off); }
                }
            }

            auto src = [&](std::size_t k) -> std::string {
                if( kind == LIT )  { I("ldi", "r26", num((lit >> (8 * k)) & 0xFF)); return "r26"; }
                if( kind == ADDR ) return k == 0 ? "r26" : k == 1 ? "r27" : "r1";
                if( k >= m )       return sg ? "r27" : "r1";
                if( kind == REG )  return rk(reg_at(boff), k);

                if( kind == NEAR ) I("ldd", "r0", ypl(boff, k));
                else               I("ld", "r0", "Z+");
                return "r0";
            };

            for( std::size_t k = 0; k < N; k++ ) {
                if( kind == LIT ) {                              // r18.. take a constant
                    const std::string a = rk(18, k);
                    const long long v = lit >> (8 * k) & 0xFF, minus = -static_cast<unsigned long long>(lit) >> (8 * k) & 0xFF;
                    if( o == "add" )      { I(k ? "sbci" : "subi", a, num(minus)); continue; }
                    else if( o == "sub" ) { I(k ? "sbci" : "subi", a, num(v)); continue; }
                    else if( o == "and" ) { if( v != 0xFF ) I("andi", a, num(v)); continue; }
                    else if( o == "or" )  { if( v ) I("ori", a, num(v)); continue; }
                    else if( o == "xor" && (v == 0 || v == 0xFF) ) { if( v ) I("com", a); continue; }
                    else if( cmp && k == 0 ) { I("cpi", a, num(v)); continue; }
                    else if( cmp && v == 0 ) { I("cpc", a, "r1"); continue; }
                }
                const std::string s = src(k);
                const std::string a = rk(18, k);

                if( o == "add" )      I(k ? "adc" : "add", a, s);
                else if( o == "sub" ) I(k ? "sbc" : "sub", a, s);
                else if( o == "and" ) I("and", a, s);
                else if( o == "or" )  I("or",  a, s);
                else if( o == "xor" ) I("eor", a, s);
                else                  I(k ? "cpc" : "cp", a, s);
            }

            // only the branch right after reads it: that branch is the comparison
            const auto* br = pc + 1 < prog->set.size() ? std::get_if<struct branch_op>(&prog->set[pc + 1]) : nullptr;
            if( cmp && fused(pc) && br && br->cond == op.dst ) {
                static const std::unordered_map<std::string, std::string> inverse = {
                    { "eq", "ne" }, { "ne", "eq" }, { "slt", "sge" }, { "sge", "slt" }, { "sgt", "sle" }, { "sle", "sgt" },
                    { "ult", "uge" }, { "uge", "ult" }, { "ugt", "ule" }, { "ule", "ugt" } };
                jump_if(br->nonzero ? o : inverse.at(o), label_of(br->target));
                branch_done = pc + 1;
                vars[op.dst] = d;
                return;
            }

            if( cmp ) {
                // flags are those of A - B (carry chain): ldi doesn't touch them
                const std::string t = new_label();

                if( o == "eq" )       { I("ldi", "r18", "1"); I("breq", t); I("ldi", "r18", "0"); }
                else if( o == "ne" )  { I("ldi", "r18", "1"); I("brne", t); I("ldi", "r18", "0"); }
                else if( o == "slt" ) { I("ldi", "r18", "1"); I("brlt", t); I("ldi", "r18", "0"); }
                else if( o == "sge" ) { I("ldi", "r18", "1"); I("brge", t); I("ldi", "r18", "0"); }
                else if( o == "ult" ) { I("ldi", "r18", "1"); I("brlo", t); I("ldi", "r18", "0"); }
                else if( o == "uge" ) { I("ldi", "r18", "1"); I("brsh", t); I("ldi", "r18", "0"); }
                else if( o == "sgt" ) { I("ldi", "r18", "0"); I("breq", t); I("brlt", t); I("ldi", "r18", "1"); }
                else if( o == "ugt" ) { I("ldi", "r18", "0"); I("breq", t); I("brlo", t); I("ldi", "r18", "1"); }
                else if( o == "sle" ) { I("ldi", "r18", "1"); I("breq", t); I("brlt", t); I("ldi", "r18", "0"); }
                else                  { I("ldi", "r18", "1"); I("breq", t); I("brlo", t); I("ldi", "r18", "0"); }   // ule

                L(t);
                store_regs(d, 18, 1, false);
            } else {
                store_regs(d, 18, N, rsg);
            }
        }

        vars[op.dst] = d;
    }

    void cast_op(cast_op_t op) override {
        if( is_float(op.from) || is_float(op.to) ) { float_cast(op); return; }
        Entry d = make_result(op.to);

        if( d.slot_bytes ) {
            load_operand_bytes(18, d.slot_bytes, Operand{ op.src, false });
            store_slot_bytes(18, d.slot_bytes, d.off);
        }

        vars[op.dst] = d;
    }

    void label_op(label_op_t op) override {
        bool old = into;
        into = false;
        emit("%s:\n", c(label_of(op.name)));
        into = old;
    }

    void br_op(br_op_t op) override {
        I("jmp", label_of(op.target));
    }

    void branch_op(branch_op_t op) override {
        if( branch_done == pc ) return;
        const Entry& e = var(op.cond);
        const std::size_t n = std::min<std::size_t>(e.addr || is_tuple(e.type) ? 2 : e.slot_bytes, 8);

        if( n == 0 ) throw std::runtime_error("codegen: branch on an empty value");

        load_operand_bytes(18, n, Operand{ op.cond, false });

        if( n == 1 ) I("tst", "r18");
        else         for( std::size_t k = 1; k < n; k++ ) I("or", "r18", rk(18, k));

        // jmp reaches everywhere, the conditional branches don't: skip over it
        const std::string skip = new_label();

        I(op.nonzero ? "breq" : "brne", skip);
        I("jmp", label_of(op.target));
        L(skip);
    }

    void loc_load_op(loc_load_op_t op) override {
        loc_read(op.loc);

        Entry d = make_result(unsigned_type(op.loc.bits));
        store_regs(d, 18, loc_bytes(op.loc), false);
        vars[op.dst] = d;
    }

    void loc_store_op(loc_store_op_t op) override {
        load_operand_bytes(18, loc_bytes(op.loc), op.value);
        loc_write(op.loc);
    }

    void loc_get_op(loc_get_op_t op) override {
        const std::size_t N = loc_bytes(op.loc);

        loc_read(op.loc);
        if( op.width == 1 ) {                           // the bit goes through T: the same for all of them
            I("bst", rk(18, op.lo / 8), num(static_cast<long long>(op.lo % 8)));
            for( std::size_t k = 0; k < N; k++ ) I("clr", rk(18, k));
            I("bld", "r18", "0");
        } else if( N == 1 && op.lo >= 4 ) {
            I("swap", "r18");
            I("andi", "r18", "15");
            acc_shr_const(N, static_cast<unsigned>(op.lo) - 4);
            acc_mask(N, op.width);
        } else {
            acc_shr_const(N, static_cast<unsigned>(op.lo));
            acc_mask(N, op.width);
        }

        Entry d = make_result(op.type);
        store_regs(d, 18, N, false);
        vars[op.dst] = d;
    }

    void loc_set_op(loc_set_op_t op) override {
        const std::size_t N = loc_bytes(op.loc);

        // a value known now is a mask: one bit of the first ports is `sbi` or `cbi`, 2 cycles that
        // an interrupt can't split
        if( op.value.literal && op.loc.space != Loc::Space::reg ) {
            const std::uint64_t field = width_mask(op.width) << op.lo;
            const std::uint64_t ones  = (static_cast<std::uint64_t>(parse_lit(op.value.text)) & width_mask(op.width)) << op.lo;
            // the ports are also memory, 0x20 further
            const std::uint64_t port  = op.loc.space == Loc::Space::io ? op.loc.addr
                                      : op.loc.space == Loc::Space::mem ? op.loc.addr - 0x20 : 0x40;
            if( N == 1 && op.width == 1 && port < 0x20 ) {
                I(ones ? "sbi" : "cbi", num(port), num(op.lo));
                return;
            }
            for( std::size_t k = 0; k < N; k++ ) {
                const std::uint64_t mask = field >> (8 * k) & 0xFF, bits = ones >> (8 * k) & 0xFF;
                if(! mask ) continue;
                if( mask != 0xFF ) loc_rd(26, op.loc, k);
                if( mask == 0xFF ) I("ldi", "r26", num(bits));
                else {
                    if( bits != mask ) I("andi", "r26", num(~mask & 0xFF));
                    if( bits )         I("ori", "r26", num(bits));
                }
                loc_wr(26, op.loc, k);
            }
            return;
        }

        // r18.. <- (value & width_mask) << lo
        load_operand_bytes(18, N, op.value);
        acc_mask(N, op.width);
        acc_shl_const(N, static_cast<unsigned>(op.lo));

        std::uint64_t field = width_mask(op.width) << op.lo;
        std::uint64_t keep  = ~field & width_mask(op.loc.bits);

        // read-modify-write, one byte at a time
        for( std::size_t k = 0; k < N; k++ ) {
            loc_rd(26, op.loc, k);
            I("andi", "r26", num((keep >> (8 * k)) & 0xFF));
            I("or", "r26", rk(18, k));
            loc_wr(26, op.loc, k);
        }
    }
};

inline std::size_t avr_atmega328p::size_of(const Ty& t) {
    if( is_tuple(t) ) return tuple_layout(t.tuple);
    if( is_void(t) )  return 0;
    if( is_float(t) && fixed_size(t.kind).value_or(16) > 8 )
        throw std::runtime_error("codegen: " + type_name(t) + " isn't supported by avr_atmega328p yet");
    if( auto s = fixed_size(t.kind) ) return *s;
    return 2;   // int, uint, ptr
}

inline std::size_t avr_atmega328p::align_of(const Ty&) {
    return 1;   // AVR has no alignment requirements
} 
#include "samar.hpp"
#include "src/codegen/interface.hpp"
#include "src/externs.hpp"

class avr_atmega328p_behaviour : public behaviour_interface_methods {
public:
    avr_atmega328p_behaviour() { index_sz = 2; }   // AVR: 16-bit int and pointers, as in its asmgen (size_of)

    void build(char *sake, std::filesystem::path path, std::string output, std::string extra="arduino") override {
        auto path_elf  = path / "avr.elf",
             path_hex  = path / "avr.hex",
             path_file = path / "asm.s";

        auto elf  = path_elf.string(),
             hex  = path_hex.string(),
             file = path_file.string();

        SamarState *samar = __samar_load(sake);
        auto runner_id = "avr_atmega328p::" + extra + "::" + runner(output);

        samar_path(samar, "elf", elf);
        samar_path(samar, "hex", hex);
        samar_path(samar, "file", file);
        __samar_call_runner(samar, (char*) runner_id.c_str());
    }
};  

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "src/codegen/interface.hpp"
#include "src/codegen/passes.hpp"
#include "src/codegen/regalloc.hpp"
#include "src/codegen/half/half.hpp"

/*
 * Xtensa LX7 (ESP32-S3) / GNU as backend, WINDOWED ABI (CALL8), the ABI of ESP-IDF: its ROM, its
 * libc and the task that calls app_main all use register windows, and so do the window spills
 * of every interrupt, which take a1 / a9 as stack pointers (CALL0 code in there gets its a1 / a9
 * clobbered and crashes on the first tick).
 *
 * The parser only hands over NAMES and TYPES. Everything physical lives here:
 *
 *   - sizes / alignment of every type (int, uint and ptr are 4 bytes: this is a 32-bit
 *     machine; tuples use natural alignment, fields in order, size rounded up to the
 *     biggest alignment). i64 / u64 are 8 bytes, 8-aligned;
 *   - 64-bit scalars live in REGISTER PAIRS (low word, high word):
 *         first operand  = (a2, a3)     second operand = (a4, a5)     result = (a2, a3)
 *         scratch for the 64-bit paths: a6, a7, a9
 *         a5, a6, a7: values too, in a function with nothing of 64 bits (see pools_of)
 *     add / sub / mul / and / or / xor / shifts / comparisons are open-coded; div / rem call
 *     libgcc (__divdi3, __udivdi3, __moddi3, __umoddi3) with call8. `mul` needs the MUL32H option (muluh), the LX7 of the ESP32-S3 has it.
 *     A 32-bit value used where a 64-bit one is expected is extended by ITS signedness;
 *     the other way around (64 -> 32) is only allowed through `cast` (it keeps the low word);
 *   - Xtensa loads/stores only take UNSIGNED immediate offsets (l32i: 0..1020, l16: 0..510,
 *     l8: 0..255), so there is no "negative rbp" frame. Instead a15 is the frame pointer and
 *     points to the LOW end of the frame (a15 = a1 outside of a call); every slot lives at
 *     a15 + off (off >= 0). The frame size is only known at the end of the function and `entry`
 *     wants a number, so the prologue is `entry a1, 32` (those 32 bytes, at the top of the
 *     frame, are the window save areas), then `movi a8, .LFRAME<n>` + `movsp` (movsp, not a
 *     plain write of a1: the alloca exception keeps the caller's spilled registers right), and
 *     the epilogue `.set`s it and returns with `retw`. Offsets out of the immediate range are
 *     materialised in a11 automatically.
 *   - CALL8 calling convention: the callee sees the arguments in a2..a7 (the caller puts them
 *     in a10..a15), the rest goes to the stack at sp+0, sp+4, ... at the call; the callee
 *     finds them above its frame and the 32 bytes of save areas. Return in a2 (a2:a3), seen
 *     by the caller in a10 (a10:a11). call8 keeps the caller's a0..a7 and destroys a8..a15,
 *     so a15 is set again after every call. A 64-bit argument takes two consecutive words and
 *     starts on an EVEN word (a2/a4/a6, or an 8-aligned stack offset); an argument that does
 *     not fit entirely in registers goes to the stack, and so does everything after it.
 *     A function that returns a tuple gets a hidden pointer in a2 (sret). A tuple ARGUMENT is
 *     passed by pointer (the callee copies it, so it still behaves like a value).
 *     The signature of a direct call comes from the `extern` / `unfold` / definition seen
 *     before it; for `call_indirect` it is inferred from the operands (a literal is 32 bits).
 *
 * Scratch registers (never live across a statement):
 *     a2  accumulator / result        a3  second operand (32-bit paths)
 *     a4  address                     a8  memory-to-memory copy
 *     a10 call target / loc_set value a11 address scratch used by the offset-range fixups
 *
 * Registers of values (src/codegen/regalloc.hpp): scalars of up to 4 bytes whose address is
 * never taken can live in a12, a13, a14 (lost in a call: call8 hands a8..a15 to the callee) or
 * in a0, which call8 keeps: the function keeps the return address in the frame meanwhile. A
 * register holds the value extended by the signedness of its type, as a slot loads it. A
 * comparison that only feeds the branch after it is that branch (blt, bgeu, ...).
 *
 * How a name is read:
 *   - a normal slot (alloc / call result / load / ...) is read as its CONTENTS, extended to
 *     32 (or 64) bits by the signedness of its type;
 *   - the result of `ptr_to` is read as the ADDRESS of the slot it points to;
 *   - deref / storep / call_indirect follow the parser's `via_lea` flag: true means "the
 *     pointer is the address of the slot", false means "the pointer is stored in the slot".
 *
 * Loc spaces:
 *   - reg / sreg: "a0".."a15" (plain mov / extui), "sr.<name>" (rsr/wsr, e.g. sr.ccount,
 *     sr.ps, sr.vecbase), "ur.<name>" (rur/wur). For `sreg` the "sr." prefix is optional.
 *     32 bits for special registers.
 *   - mem: absolute 32-bit address, fenced with `memw` (peripherals). Whole 64-bit
 *     mem_load / mem_store are two 32-bit accesses (low word first).
 *   - io : Xtensa has no port I/O, so io_* is the same as mem_* (the address is an absolute
 *          32-bit address, e.g. 0x60000000.. for the ESP32-S3 peripherals).
 *          vreg: no SIMD here, so it throws.
 *
 * Needs the 32-bit mul/div and sign-extend options, which the LX7 in the ESP32-S3 has.
 * Branches are relaxed by the assembler (bnez etc. have a short range), calls use call8 /
 * callx8 and so every function is aligned to 4 bytes.
 */
class xtensa_lx7 : public codegen_interface_methods {
public:
    const std::string entrypoint = "app_main";
private:
    std::size_t stack_sz = 0;
    std::string current;
    int func = 0;

    // ───────────── per-name bookkeeping ─────────────

    struct Entry {
        Ty          type;         // type of the value as seen by the expressions
        long        off  = 0;     // the slot starts at off(a15)
        bool        addr = false; // `ptr_to` result: reads as the address of the slot
        std::size_t slot_bytes = 0;
        int         reg  = -1;    // lives in a<reg> instead of the frame
    };

    std::unordered_map<std::string, Entry>            vars;      // reset at every function
    std::unordered_map<std::string, std::string>      fn_alias;  // `move g, f` where f is a function
    std::unordered_map<std::string, std::vector<Ty>>  sigs;      // function name -> parameter types
    std::unordered_set<std::string>                   externs;
    std::unordered_map<std::string, int>              strings;   // literal bytes -> .LS<n>
    int nstrings = 0;

    // current function
    Ty                 fn_ret;
    bool               fn_sret = false;
    long               sret_off = 0;
    std::vector<Entry> param_slots;

    const Ins*  prog = nullptr;
    std::size_t pc = 0;

    // registers of the current function (see src/codegen/regalloc.hpp)
    regalloc::Plan     plan;
    std::vector<Entry> by_slot;       // storage of every slot of the plan
    std::size_t        fn_first = 0;  // index of the prologue
    long               a0_at = -1;    // where a0 (the return address) waits when a0 holds a value
    long               a0v_at = -1;   // where that value waits while a movsp runs (see adj_sp)
    std::size_t        branch_done = static_cast<std::size_t>(-1);  // made by the comparison before it

    static const regalloc::Pools& pools() {
        static const regalloc::Pools p{ { 12, 13, 14 }, { 0 }, {}, {} };
        return p;
    }

    // a5, a6 and a7 are scratch only for the values of 64 bits, the f16 and the atomic operations: in a function without
    // them they can have values too, that a call doesn't lose. Not those where a parameter arrives.
    regalloc::Pools pools_of(const struct prologue& pro, std::size_t last) const {
        regalloc::Pools p = pools();
        auto other = [&](const Ty& t) { return ! is_tuple(t) && ! is_void(t) && (is_vec(t) || size_of(t) > 4 || (is_float(t) && size_of(t) < 4)); };
        bool plain = ! other(pro.ret);
        for( std::size_t k = fn_first; k < last && plain; k++ )
            std::visit([&](const auto& o) {
                using T = std::decay_t<decltype(o)>;
                if constexpr( std::is_same_v<T, struct atomic_op> || std::is_same_v<T, struct syscall_op> || std::is_same_v<T, struct thread_op> || std::is_same_v<T, struct asm_op>
                           || std::is_same_v<T, struct loc_load_op> || std::is_same_v<T, struct loc_store_op>
                           || std::is_same_v<T, struct loc_get_op> || std::is_same_v<T, struct loc_set_op> ) plain = false;
                if constexpr( requires { o.type; } )    plain &= ! other(o.type);
                if constexpr( requires { o.to; } )      plain &= ! other(o.to);
                if constexpr( std::is_same_v<T, struct cast_op> ) plain &= ! other(o.from);
                if constexpr( requires { o.ret; } )     plain &= ! other(o.ret);
                if constexpr( requires { o.operand; } ) plain &= ! other(o.operand) && ! other(o.result);
                if constexpr( requires { o.params; } )  for( const auto& t : o.params ) plain &= ! other(t);
                if constexpr( requires { o.types; } )   for( const auto& t : o.types ) plain &= ! other(t);
            }, prog->set[k]);
        std::size_t arrive = pro.params.size() + is_tuple(pro.ret);
        for( std::size_t k = fn_first; k < last && plain; k++ ) {       // a call puts what it passes there too, from a2 on
            if( auto* c = std::get_if<struct call_op>(&prog->set[k]) ) {
                arrive = std::max(arrive, c->args.size() + c->sret);
                if( auto it = sigs.find(resolve(c->callee)); it != sigs.end() ) for( const auto& t : it->second ) plain &= ! other(t);
            }
            if( auto* c = std::get_if<struct call_indirect_op>(&prog->set[k]) ) arrive = std::max(arrive, c->args.size() + c->sret);
        }
        if(! plain ) return p;
        std::vector<int> more;
        for( int r = 7; r >= 5; r-- ) if( static_cast<std::size_t>(r - 2) >= arrive ) more.push_back(r);
        p.saved.insert(p.saved.begin(), more.begin(), more.end());
        return p;
    }

    // instructions that call a routine (libgcc's 64-bit division, every float operation), which
    // loses a8..a15
    static bool calls_routine(const Instruction& in) {
        if( auto* c = std::get_if<struct cast_op>(&in) ) return is_float(c->from) || is_float(c->to);
        auto* b = std::get_if<struct binary_op>(&in);
        if(! b ) return false;
        if( is_float_op(b->op) ) return true;
        if( is_tuple(b->operand) || is_void(b->operand) || size_of(b->operand) != 8 ) return false;
        return b->op == "sdiv" || b->op == "udiv" || b->op == "srem" || b->op == "urem";
    }

    // ───────────── floats: libgcc's soft-float routines (and newlib's fmod) ─────────────
    //
    // A f32 is its 32 bits (a word), a f64 its 64 bits (a pair, like an i64). Every operation is
    // a call8 with the arguments in a10.. and the answer in a10 (a10:a11).

    // A f16 is computed as a f32 (one rounding at the end, as aarch64 does) through the routines
    // of src/codegen/half: put in the program the first time they are needed
    bool wrote_half = false;
    void need_half() {
        if( wrote_half ) return;
        wrote_half = true;
        bool old = into;
        into = false;
        emit(".pushsection .text.carla_half, \"ax\"\n%s.popsection\n", half_routines::xtensa);
        into = old;
    }

    // a f16 operand -> its f32 in a<r> (a call: only a0..a7 survive it, a2 / a3 are the routine's)
    void half_in(int r, const Operand& o) {
        need_half();
        load_operand(ACC, o);
        routine("__carla_h2f", 1);
        if( r != A2 ) I("mov", rn(static_cast<R>(r)), "a2");
    }

    // a routine whose `words` words of arguments are in a2..; its answer goes to a2 (a2:a3)
    void routine(const char* fn, int words) {
        for( int w = 0; w < words; w++ ) I("mov", rn(static_cast<R>(A10 + w)), rn(static_cast<R>(A2 + w)));
        I("call8", fn);
        I("mov", "a2", "a10");
        I("mov", "a3", "a11");
        after_call();
    }

    // the value -> a<r> (f32) or a<r>:a<r+1> (f64, and 64-bit integers)
    void fload(int r, const Operand& o, const Ty& t) {      // (an int: `R` is declared below)
        if( size_of(t) == 8 ) load_operand64(static_cast<R>(r), static_cast<R>(r + 1), o);
        else                  load_operand(static_cast<R>(r), o);
    }

    // a2 (a2:a3) -> the result
    void fstore(const Entry& d) {
        if( wide(d.type) ) st64(A2, A3, "a15", d.off);
        else               store_slot(ACC, d, d.slot_bytes);
    }

    void float_op(const binary_op_t& op) {
        const Ty& t = op.operand;
        const std::size_t size = size_of(t);
        if( size != 2 && size != 4 && size != 8 ) throw std::runtime_error("codegen: " + type_name(t) + " isn't supported by xtensa_lx7 yet");
        const bool dbl = size == 8, hlf = size == 2;
        const std::string& o = op.op;

        if( hlf ) {                         // both as f32: a6 keeps the first through the second call
            half_in(A6, op.a);
            half_in(A3, op.b);
            I("mov", "a2", "a6");
        } else {
            fload(A2, op.a, t);
            fload(dbl ? A4 : A3, op.b, t);
        }

        Entry d = make_result(op.result);
        if( is_comparison_op(o) ) {
            // libgcc's answer, compared with 0. A NaN makes them all false, but fne
            static const std::unordered_map<std::string, std::pair<const char*, const char*>> cmp = {
                { "feq", { "eq", "beqz" } }, { "fne", { "ne", "bnez" } }, { "flt", { "lt", "bltz" } },
                { "fle", { "le", "blez" } }, { "fgt", { "gt", "bgtz" } }, { "fge", { "ge", "bgez" } } };
            const auto& c = cmp.at(o);
            routine(("__" + std::string(c.first) + (dbl ? "df2" : "sf2")).c_str(), dbl ? 4 : 2);
            I("movi", "a4", "1");
            if( o == "fle" )      { I("blti", "a2", "1", "1f"); }      // a2 <= 0
            else if( o == "fgt" ) { I("bgei", "a2", "1", "1f"); }      // a2 > 0
            else                  I(c.second, "a2", "1f");
            I("movi", "a4", "0");
            local_label("1");
            I("mov", "a2", "a4");
            store_slot(ACC, d, d.slot_bytes);
        } else {
            static const std::unordered_map<std::string, const char*> fn = {
                { "fadd", "add" }, { "fsub", "sub" }, { "fmul", "mul" }, { "fdiv", "div" } };
            if( o == "frem" ) routine(dbl ? "fmod" : "fmodf", dbl ? 4 : 2);     // exact, as in C
            else              routine(("__" + std::string(fn.at(o)) + (dbl ? "df3" : "sf3")).c_str(), dbl ? 4 : 2);
            if( hlf ) routine("__carla_f2h", 1);
            fstore(d);
        }
        vars[op.dst] = d;
    }

    void float_cast(const cast_op_t& op) {
        const Operand src{ op.src, false };
        Entry d = make_result(op.to);
        const std::size_t from = size_of(op.from), to = d.slot_bytes;
        for( const Ty* t : { &op.from, &op.to } )
            if( is_float(*t) && size_of(*t) != 2 && size_of(*t) != 4 && size_of(*t) != 8 )
                throw std::runtime_error("codegen: " + type_name(*t) + " isn't supported by xtensa_lx7 yet");
        if( (is_float(op.from) && from == 2) || (is_float(op.to) && to == 2) ) need_half();

        if( op.from.kind == op.to.kind ) {
            fload(A2, src, op.from);
        } else if(! is_float(op.from) ) {                     // integer -> float
            const bool sg = is_signed_kind(op.from.kind), big = from == 8;
            if( big ) load_operand64(A2, A3, src);
            else      load_operand(ACC, src);                 // extended by its own signedness
            // a f16 comes from the f64: one rounding (an integer that two would get wrong is
            // beyond the biggest f16 anyway)
            const std::string fn = std::string("__float") + (sg ? "" : "un") + (big ? "di" : "si") + (to == 4 ? "sf" : "df");
            routine(fn.c_str(), big ? 2 : 1);
            if( to == 2 ) routine("__carla_d2h", 2);
        } else if(! is_float(op.to) ) {                       // float -> integer, towards zero
            const bool sg = is_signed_kind(op.to.kind), big = to == 8;
            if( from == 2 ) half_in(A2, src);
            else            fload(A2, src, op.from);
            const std::string fn = std::string("__fix") + (sg ? "" : "uns") + (from == 8 ? "df" : "sf") + (big ? "di" : "si");
            routine(fn.c_str(), from == 8 ? 2 : 1);
        } else if( from == 2 ) {                              // f16 -> f32 / f64: exact
            half_in(A2, src);
            if( to == 8 ) routine("__extendsfdf2", 1);
        } else if( to == 2 ) {                                // f32 / f64 -> f16: one rounding
            fload(A2, src, op.from);
            routine(from == 4 ? "__carla_f2h" : "__carla_d2h", from == 8 ? 2 : 1);
        } else {                                              // f32 <-> f64
            fload(A2, src, op.from);
            routine(from == 4 ? "__extendsfdf2" : "__truncdfsf2", from == 8 ? 2 : 1);
        }
        fstore(d);
        vars[op.dst] = d;
    }

    enum R { A0, A1, A2, A3, A4, A5, A6, A7, A8, A9, A10, A11, A12, A13, A14, A15 };

    static constexpr R ACC = A2;   // accumulator / return value
    static constexpr R SEC = A3;   // second operand
    static constexpr R ADR = A4;   // address
    static constexpr R TMP = A8;   // copy temporary
    static constexpr R TGT = A10;  // call target / loc_set value
    static constexpr R SCR = A11;  // offset-range scratch

    static constexpr long SAVE_AREA = 0;   // nothing: the window keeps a0, the frame is rebuilt from a1
    static constexpr long WIN_AREA  = 32;  // `entry a1, 32`: the base and extra save areas of the windows

    static std::size_t align_up(std::size_t v, std::size_t a) {
        return (v + a - 1) & ~(a - 1);
    }

    static std::size_t size_of(const Ty& t);
    static std::size_t align_of(const Ty& t);

    // an i64 / u64 scalar (lives in a register pair)
    static bool wide(const Ty& t) {
        return ! is_tuple(t) && ! is_void(t) && ! is_vec(t) && size_of(t) == 8;
    }

    static std::size_t tuple_layout(const morgana_tuple& t, std::size_t* align = nullptr,
                                    std::vector<std::size_t>* offsets = nullptr) {
        std::size_t off = 0, max_al = 1;

        for( const auto& el : t.elements ) {
            Ty e = make_ty(el.first, el.second);
            std::size_t a = align_of(e);

            off = align_up(off, a);
            if( offsets ) offsets->push_back(off);
            off += size_of(e);
            max_al = std::max(max_al, a);
        }

        if( align ) *align = max_al;
        return align_up(off, max_al);
    }

    static bool is_signed_kind(morgana_type k) {
        #define X(m, str, sgn, size) if( k == morgana_type::m ) return int(sgn) == 1;
        TYPE_SET(X)
        #undef X
        return false;
    }

    static std::string rn(R r) { return "a" + std::to_string(static_cast<int>(r)); }

    static std::string n(long long v) { return std::to_string(v); }

    static std::string strip(const std::string& s) {
        return (! s.empty() && (s[0] == '%' || s[0] == '$')) ? s.substr(1) : s;
    }

    static bool starts(const std::string& s, const char* p) { return s.rfind(p, 0) == 0; }

    static std::uint64_t width_mask(std::size_t bits) {
        return bits >= 64 ? ~0ULL : ((1ULL << bits) - 1);
    }

    static long long parse_lit(const std::string& s) {
        try { return std::stoll(s); }
        catch( ... ) { return static_cast<long long>(std::stoull(s)); }
    }

    // one instruction: `mnemonic a, b, c, d`
    void I(const std::string& mn, const std::string& a = "", const std::string& b = "",
           const std::string& c = "", const std::string& d = "") {
        std::string s = mn;
        const std::string* ops[4] = { &a, &b, &c, &d };
        bool first = true;

        for( const std::string* o : ops ) {
            if( o->empty() ) break;
            s += first ? " " : ", ";
            s += *o;
            first = false;
        }

        emit("%s\n", s.c_str());
    }

    std::string label_of(const std::string& name) const {
        return ".L" + std::to_string(func) + "_" + name;
    }

    std::size_t normalized_stacksz() {
        return (stack_sz + 15) & ~static_cast<std::size_t>(15);
    }

    long alloca_bytes(std::size_t size, std::size_t align) {
        if( align == 0 ) align = 1;
        stack_sz = align_up(stack_sz, align);
        long off = static_cast<long>(stack_sz);
        stack_sz += size;
        return off;
    }

    Entry make_slot(const Ty& t) {
        Entry e;
        e.type       = t;
        e.slot_bytes = size_of(t);
        e.off        = alloca_bytes(e.slot_bytes, align_of(t));
        return e;
    }

    // the storage of slot `id` of the plan: a register, or a new place in the frame
    Entry make_slot(const Ty& t, int id) {
        if( id < 0 || id >= static_cast<int>(plan.slots.size()) ) return make_slot(t);
        const auto& slot = plan.slots[id];
        if( slot.same_as >= 0 ) {
            const Entry& shared = by_slot[slot.same_as];
            if( shared.reg >= 0 || shared.slot_bytes ) return by_slot[id] = shared;
            return by_slot[id] = make_slot(t);      // not made yet: the store after it copies
        }
        Entry e;
        if( slot.reg >= 0 ) {
            e.type       = t;
            e.slot_bytes = size_of(t);
            e.reg        = slot.reg;
        } else e = make_slot(t);
        return by_slot[id] = e;
    }

    // the storage of the value that the current instruction makes
    Entry make_result(const Ty& t) {
        const std::size_t at = pc - fn_first;
        return make_slot(t, pc >= fn_first && at < plan.of_ins.size() ? plan.of_ins[at] : -1);
    }

    bool fused(std::size_t at) const {
        return at >= fn_first && at - fn_first < plan.fused.size() && plan.fused[at - fn_first];
    }

    const Entry& var(const std::string& name) const {
        auto it = vars.find(name);
        if( it == vars.end() )
            throw std::runtime_error("codegen: unknown name '" + name + "' in " + current);
        return it->second;
    }

    std::string resolve(std::string name) const {
        for( auto it = fn_alias.find(name); it != fn_alias.end(); it = fn_alias.find(name) )
            name = it->second;
        return name;
    }

    // ───────────── memory access (unsigned immediate offsets only) ─────────────

    void need_scalar(std::size_t size) const {
        if( size > 4 )
            throw std::runtime_error("codegen: a 64-bit value can't be used as a 32-bit one here "
                                     "(use `cast` to truncate it), in " + current);
    }

    // brings `off(base)` inside the instruction's immediate range, using a11 if needed
    void addr_fix(std::size_t size, std::string& base, long& off) {
        long limit = size == 1 ? 255 : size == 2 ? 510 : 1020;
        long sz    = static_cast<long>(size);

        if( off >= 0 && off <= limit && off % sz == 0 ) return;

        I("movi", rn(SCR), n(off));
        I("add",  rn(SCR), rn(SCR), base);
        base = rn(SCR);
        off  = 0;
    }

    void ld(R dst, std::size_t size, bool sg, std::string base, long off) {
        need_scalar(size);
        addr_fix(size, base, off);

        switch( size ) {
            case 1:
                I("l8ui", rn(dst), base, n(off));
                if( sg ) I("sext", rn(dst), rn(dst), "7");
                break;
            case 2:
                I(sg ? "l16si" : "l16ui", rn(dst), base, n(off));
                break;
            default:
                I("l32i", rn(dst), base, n(off));
                break;
        }
    }

    void st(R src, std::size_t size, std::string base, long off) {
        need_scalar(size);
        addr_fix(size, base, off);

        I(size == 1 ? "s8i" : size == 2 ? "s16i" : "s32i", rn(src), base, n(off));
    }

    // 64 bits = two words, low word first (little endian)
    void ld64(R lo, R hi, const std::string& base, long off) {
        ld(lo, 4, false, base, off);
        ld(hi, 4, false, base, off + 4);
    }

    void st64(R lo, R hi, const std::string& base, long off) {
        st(lo, 4, base, off);
        st(hi, 4, base, off + 4);
    }

    // A 64-bit slot read where 32 bits are wanted gives its low word (as the LLVM backend's coerce):
    // `ptr + u64` (Carla's pointer arithmetic, whose offsets are 64-bit) is a 32-bit address here.
    void load_slot(R r, const Entry& e) {
        if( e.reg >= 0 ) { if( r != e.reg ) I("mov", rn(r), rn(static_cast<R>(e.reg))); return; }
        std::size_t size = size_of(e.type);
        ld(r, size == 8 && !is_tuple(e.type) ? 4 : size, is_signed_kind(e.type.kind), "a15", e.off);
    }

    // a register keeps the value extended by its type, as load_slot would read it from memory
    void store_slot(R r, const Entry& e, std::size_t size) {
        if( e.reg >= 0 ) {
            const R d = static_cast<R>(e.reg);
            if( e.slot_bytes < 4 ) normalize(d, e.slot_bytes, is_signed_kind(e.type.kind), r);
            else if( r != d )      I("mov", rn(d), rn(r));
            return;
        }
        st(r, size, "a15", e.off);
    }

    // the 4 bytes kept in a name (a pointer, when `via_lea` is false)
    void load_word(R r, const Entry& e) {
        if( e.reg >= 0 && ! e.addr ) { if( r != e.reg ) I("mov", rn(r), rn(static_cast<R>(e.reg))); }
        else                         ld(r, 4, false, "a15", e.off);
    }

    // the register that holds the operand: its own, or `r` with it loaded
    R in(R r, const Operand& op) {
        if(! op.literal ) {
            const Entry& e = var(op.text);
            if( e.reg >= 0 && ! e.addr ) return static_cast<R>(e.reg);
        }
        load_operand(r, op);
        return r;
    }

    // r = a15 + off
    void lea(R r, long off) {
        if( off >= -128 && off <= 127 ) {
            I("addi", rn(r), "a15", n(off));
        } else {
            I("movi", rn(r), n(off));
            I("add",  rn(r), rn(r), "a15");
        }
    }

    // a1 only moves through movsp: if the caller's registers were spilled below the old sp, the
    // alloca exception moves them below the new one (the window spills read [a1 - 12]).
    // That exception reads the call size in the top bits of a0: when a0 holds a value, the return
    // address goes back into a0 for the movsp. a1 is the frame (a15 may be a callee's register
    // here) moved by `delta` around the call: it is below the frame by the area while it runs
    void adj_sp(long delta) {
        if( delta == 0 ) return;

        const long before = delta < 0 ? 0 : delta, after = delta < 0 ? -delta : 0;
        if( a0_at >= 0 ) {
            st(A0, 4, "a1", a0v_at + before);
            ld(A0, 4, false, "a1", a0_at + before);
        }
        if( delta >= -128 && delta <= 127 ) {
            I("addi", "a8", "a1", n(delta));
        } else {
            I("movi", "a8", n(delta));
            I("add",  "a8", "a1", "a8");
        }
        I("movsp", "a1", "a8");
        if( a0_at >= 0 ) ld(A0, 4, false, "a1", a0v_at + after);
    }

    // after a call8 (a8..a15 are the callee's old a0..a7)
    void after_call() { I("mov", "a15", "a1"); }

    void load_imm(R r, long long v) {
        if( v < INT32_MIN || v > 0xFFFFFFFFLL )
            throw std::runtime_error("codegen: literal doesn't fit in 32 bits on xtensa");

        I("movi", rn(r), n(static_cast<std::int32_t>(static_cast<std::uint32_t>(v))));
    }

    void load_operand(R r, const Operand& op) {
        if( op.literal ) { load_imm(r, parse_lit(op.text)); return; }

        const Entry& e = var(op.text);
        if( e.addr || is_tuple(e.type) ) lea(r, e.off);
        else                             load_slot(r, e);
    }

    // hi = the sign (or zero) extension of lo
    void extend_hi(R hi, R lo, bool sg) {
        if( sg ) I("srai", rn(hi), rn(lo), "31");
        else     I("movi", rn(hi), "0");
    }

    // (lo, hi) = a 64-bit value: a literal, a 64-bit slot, or a narrower one (extended by its type)
    void load_operand64(R lo, R hi, const Operand& op) {
        if( op.literal ) {
            std::uint64_t u = static_cast<std::uint64_t>(parse_lit(op.text));
            I("movi", rn(lo), n(static_cast<std::int32_t>(static_cast<std::uint32_t>(u))));
            I("movi", rn(hi), n(static_cast<std::int32_t>(static_cast<std::uint32_t>(u >> 32))));
            return;
        }

        const Entry& e = var(op.text);

        if( e.addr || is_tuple(e.type) ) {   // an address: 32 bits, zero extended
            lea(lo, e.off);
            I("movi", rn(hi), "0");
            return;
        }

        if( wide(e.type) ) { ld64(lo, hi, "a15", e.off); return; }

        load_slot(lo, e);
        extend_hi(hi, lo, is_signed_kind(e.type.kind));
    }

    void normalize(R r, std::size_t size, bool sgn) { normalize(r, size, sgn, r); }

    void normalize(R r, std::size_t size, bool sgn, R from) {
        if( size >= 4 ) return;

        if( sgn ) I("sext", rn(r), rn(from), size == 1 ? "7" : "15");
        else      I("extui", rn(r), rn(from), "0", size == 1 ? "8" : "16");
    }

    // memory -> memory through a8. `al` is the alignment of the data (never read more
    // than that at once: Xtensa faults on unaligned l32i/l16)
    void copy(const std::string& sb, long sd, const std::string& db, long dd,
              std::size_t nbytes, std::size_t al) {
        if( al == 0 || al > 4 ) al = 4;

        std::size_t done = 0;

        while( done < nbytes ) {
            std::size_t left  = nbytes - done;
            std::size_t chunk = (left >= 4 && al >= 4) ? 4 : (left >= 2 && al >= 2) ? 2 : 1;

            ld(TMP, chunk, false, sb, sd + static_cast<long>(done));
            st(TMP, chunk, db, dd + static_cast<long>(done));
            done += chunk;
        }
    }

    void local_label(const char* l) {
        bool old = into;
        into = false;
        emit("%s:\n", l);
        into = old;
    }

    // ───────────── calling convention ─────────────

    struct ArgLoc {
        bool reg  = true;    // in registers (first word is ARG[w]) or on the stack
        int  w    = 0;       // register word index (0 = a2)
        long soff = 0;       // stack offset (sp+soff at the call / frame+soff in the callee)
        bool wide = false;
    };

    static std::vector<ArgLoc> arg_layout(const std::vector<Ty>& types, bool sret) {
        std::vector<ArgLoc> out;
        int  w = sret ? 1 : 0;
        long so = 0;
        bool spill = false;

        for( const Ty& t : types ) {
            ArgLoc a;
            a.wide = wide(t);
            const int words = a.wide ? 2 : 1;

            if(! spill && a.wide ) w = (w + 1) & ~1;

            if(! spill && w + words <= 6 ) {
                a.reg = true;
                a.w   = w;
                w    += words;
            } else {
                spill = true;
                a.reg = false;
                if( a.wide ) so = static_cast<long>(align_up(static_cast<std::size_t>(so), 8));
                a.soff = so;
                so += 4 * words;
            }

            out.push_back(a);
        }

        return out;
    }

    Ty operand_ty(const Operand& op) const {
        if( op.literal ) return make_ty(morgana_type::mint);

        const Entry& e = var(op.text);
        if( e.addr || is_tuple(e.type) ) return make_ty(morgana_type::mptr);
        return e.type;
    }

    void call_common(const std::string& dst, const Ty& ret, const std::vector<Operand>& args,
                     const std::vector<Ty>& types,
                     bool sret, const std::string* direct, const Entry* target, bool target_lea) {
        static const R ARG[6] = { A2, A3, A4, A5, A6, A7 };

        // parameter types: the declared signature if it is a direct call, else the types the parser
        // gave the arguments, else the operands
        const std::vector<Ty>* sig = nullptr;
        if( direct ) {
            auto it = sigs.find(resolve(*direct));
            if( it != sigs.end() ) sig = &it->second;
        }

        std::vector<Ty> pt;
        for( std::size_t k = 0; k < args.size(); k++ )
            pt.push_back(sig && k < sig->size() ? (*sig)[k]
                       : k < types.size() && types[k].kind != morgana_type::unknown ? types[k] : operand_ty(args[k]));

        const std::vector<ArgLoc> locs = arg_layout(pt, sret);

        Entry d;
        const bool has_ret = ! is_void(ret);
        if( has_ret ) d = make_result(ret);

        long stack_bytes = 0;
        for( const ArgLoc& l : locs )
            if(! l.reg ) stack_bytes = std::max(stack_bytes, l.soff + (l.wide ? 8L : 4L));

        const long area = static_cast<long>(align_up(static_cast<std::size_t>(stack_bytes), 16));

        // stack arguments live at sp+0, sp+4, ... when the call is made
        adj_sp(-area);

        for( std::size_t k = 0; k < args.size(); k++ ) {
            if( locs[k].reg ) continue;

            if( locs[k].wide ) {
                load_operand64(A2, A3, args[k]);
                st64(A2, A3, "a1", locs[k].soff);
            } else {
                load_operand(ACC, args[k]);
                st(ACC, 4, "a1", locs[k].soff);
            }
        }

        // one or two: straight to where they go. (ld may use a11: the second one is the last to be loaded)
        bool few = ! sret && args.size() <= 2;
        for( const ArgLoc& l : locs ) few &= l.reg && ! l.wide;
        if( few ) {
            if( target ) { if( target_lea ) lea(A9, target->off); else load_word(A9, *target); }
            for( std::size_t k = 0; k < args.size(); k++ ) load_operand(static_cast<R>(A10 + locs[k].w), args[k]);
        }

        int words = sret ? 1 : 0;
        for( std::size_t k = 0; k < args.size() && ! few; k++ ) {
            if(! locs[k].reg ) continue;

            if( locs[k].wide ) load_operand64(ARG[locs[k].w], ARG[locs[k].w + 1], args[k]);
            else               load_operand(ARG[locs[k].w], args[k]);
            words = std::max(words, locs[k].w + (locs[k].wide ? 2 : 1));
        }

        if( sret ) lea(A2, d.off);

        // the target in a9 (not an argument register; ld may use a11, still free here), then the
        // arguments from a2.. to the callee's a2.. (our a10..)
        if( target && ! few ) {
            if( target_lea ) lea(A9, target->off);
            else             load_word(A9, *target);
        }
        for( int w = 0; w < words; w++ ) I("mov", rn(static_cast<R>(A10 + w)), rn(static_cast<R>(A2 + w)));

        if( direct ) I("call8", resolve(*direct));
        else         I("callx8", "a9");

        I("mov", "a2", "a10");
        I("mov", "a3", "a11");
        adj_sp(area);
        after_call();

        if( has_ret && ! is_tuple(ret) ) {
            if( wide(ret) ) st64(A2, A3, "a15", d.off);
            else            store_slot(ACC, d, size_of(ret));
        }
        if(! dst.empty() && has_ret ) vars[dst] = d;
    }

    // ───────────── 64-bit arithmetic: (a2,a3) op (a4,a5) -> (a2,a3) ─────────────

    void binary64(const binary_op_t& op) {
        const std::string& o = op.op;

        load_operand64(A2, A3, op.a);
        load_operand64(A4, A5, op.b);

        bool cmp = false;

        if( o == "add" ) {
            I("add", "a6", "a2", "a4");
            I("bgeu", "a6", "a4", "1f");        // no carry
            I("addi", "a3", "a3", "1");
            local_label("1");
            I("add", "a3", "a3", "a5");
            I("mov", "a2", "a6");
        }
        else if( o == "sub" ) {
            I("sub", "a6", "a2", "a4");
            I("bgeu", "a2", "a4", "1f");        // no borrow
            I("addi", "a3", "a3", "-1");
            local_label("1");
            I("sub", "a3", "a3", "a5");
            I("mov", "a2", "a6");
        }
        else if( o == "mul" ) {
            I("mull",  "a6", "a2", "a4");       // low word
            I("muluh", "a7", "a2", "a4");
            I("mull",  "a9", "a2", "a5");
            I("add",   "a7", "a7", "a9");
            I("mull",  "a9", "a3", "a4");
            I("add",   "a7", "a7", "a9");
            I("mov", "a2", "a6");
            I("mov", "a3", "a7");
        }
        else if( o == "and" || o == "or" || o == "xor" ) {
            I(o, "a2", "a2", "a4");
            I(o, "a3", "a3", "a5");
        }
        else if( o == "shl" ) {
            I("movi", "a6", "63");
            I("and", "a4", "a4", "a6");
            I("bgeui", "a4", "32", "1f");
            I("ssl", "a4");                     // SAR = 32 - n
            I("src", "a3", "a3", "a2");
            I("sll", "a2", "a2");
            I("j", "2f");
            local_label("1");
            I("addi", "a4", "a4", "-32");
            I("ssl", "a4");
            I("sll", "a3", "a2");
            I("movi", "a2", "0");
            local_label("2");
        }
        else if( o == "shr" || o == "sar" ) {
            const bool arith = o == "sar";
            I("movi", "a6", "63");
            I("and", "a4", "a4", "a6");
            I("bgeui", "a4", "32", "1f");
            I("ssr", "a4");                     // SAR = n
            I("src", "a2", "a3", "a2");
            I(arith ? "sra" : "srl", "a3", "a3");
            I("j", "2f");
            local_label("1");
            I("addi", "a4", "a4", "-32");
            I("ssr", "a4");
            I(arith ? "sra" : "srl", "a2", "a3");
            if( arith ) I("srai", "a3", "a3", "31");
            else        I("movi", "a3", "0");
            local_label("2");
        }
        else if( o == "sdiv" || o == "udiv" || o == "srem" || o == "urem" ) {
            // libgcc: (a2,a3) / (a4,a5) -> (a2,a3), through call8's a10..a13
            const char* fn = o == "sdiv" ? "__divdi3"  : o == "udiv" ? "__udivdi3"
                           : o == "srem" ? "__moddi3"  : "__umoddi3";
            I("mov", "a10", "a2"); I("mov", "a11", "a3");
            I("mov", "a12", "a4"); I("mov", "a13", "a5");
            I("call8", fn);
            I("mov", "a2", "a10"); I("mov", "a3", "a11");
            after_call();
        }
        else if( o == "eq" || o == "ne" ) {
            cmp = true;
            I("xor", "a6", "a2", "a4");
            I("xor", "a7", "a3", "a5");
            I("or",  "a6", "a6", "a7");
            I("movi", "a7", "1");
            I(o == "eq" ? "beqz" : "bnez", "a6", "1f");
            I("movi", "a7", "0");
            local_label("1");
            I("mov", "a6", "a7");
        }
        else if( o == "slt" || o == "sle" || o == "sgt" || o == "sge"
              || o == "ult" || o == "ule" || o == "ugt" || o == "uge" ) {
            cmp = true;

            // everything is `X < Y`, swapped for gt / le and negated for le / ge
            const bool sg   = o[0] == 's';
            const bool swap = o == "sgt" || o == "sle" || o == "ugt" || o == "ule";
            const bool neg  = o == "sle" || o == "sge" || o == "ule" || o == "uge";

            const std::string x0 = swap ? "a4" : "a2", x1 = swap ? "a5" : "a3";
            const std::string y0 = swap ? "a2" : "a4", y1 = swap ? "a3" : "a5";

            I("movi", "a6", "1");
            I("beq", x1, y1, "1f");
            I(sg ? "blt" : "bltu", x1, y1, "3f");     // the high words decide
            I("movi", "a6", "0");
            I("j", "3f");
            local_label("1");
            I("bltu", x0, y0, "3f");                  // equal high words: low words, unsigned
            I("movi", "a6", "0");
            local_label("3");

            if( neg ) {
                I("movi", "a7", "1");
                I("xor", "a6", "a6", "a7");
            }
        }
        else {
            throw std::runtime_error("codegen: unknown binary operation '" + o + "'");
        }

        Entry d = make_result(op.result);

        if( cmp ) store_slot(A6, d, d.slot_bytes);      // u8
        else      st64(A2, A3, "a15", d.off);

        vars[op.dst] = d;
    }

    // ───────────── locations (registers / memory / io) ─────────────

    void loc_read(const Loc& l) {
        if( l.space == Loc::Space::vreg )
            throw std::runtime_error("codegen: vector registers don't exist on xtensa lx7");

        if( l.bits > 32 )
            throw std::runtime_error("codegen: locations can't be 64 bits on xtensa "
                                     "(only a whole mem_load / mem_store)");

        const std::size_t bytes = l.bits / 8;

        switch( l.space ) {
            case Loc::Space::reg:
            case Loc::Space::sreg: {
                std::string nm = strip(l.name);
                const bool special = l.space == Loc::Space::sreg || starts(nm, "sr.") || starts(nm, "ur.");

                if( special ) {
                    if( starts(nm, "ur.") ) {
                        I("rur." + nm.substr(3), "a2");
                    } else {
                        if( starts(nm, "sr.") ) nm = nm.substr(3);
                        I("rsr." + nm, "a2");
                    }
                }
                else if( l.bits == 32 )      I("mov", "a2", nm);
                else                         I("extui", "a2", nm, "0", n(l.bits));
                break;
            }

            case Loc::Space::io:    // no port I/O on xtensa: io_* is memory-mapped, same as mem_*
            case Loc::Space::mem:
                if( l.addr > 0xFFFFFFFFULL )
                    throw std::runtime_error("codegen: address doesn't fit in 32 bits on xtensa");
                I("memw");
                load_imm(ADR, static_cast<long long>(l.addr));
                ld(ACC, bytes, false, "a4", 0);
                break;

            case Loc::Space::vreg:
                break;   // handled above
        }
    }

    void loc_write(const Loc& l) {
        if( l.space == Loc::Space::vreg )
            throw std::runtime_error("codegen: vector registers don't exist on xtensa lx7");

        if( l.bits > 32 )
            throw std::runtime_error("codegen: locations can't be 64 bits on xtensa "
                                     "(only a whole mem_load / mem_store)");

        const std::size_t bytes = l.bits / 8;

        switch( l.space ) {
            case Loc::Space::reg:
            case Loc::Space::sreg: {
                std::string nm = strip(l.name);
                const bool special = l.space == Loc::Space::sreg || starts(nm, "sr.") || starts(nm, "ur.");

                if( special ) {
                    if( starts(nm, "ur.") ) {
                        I("wur." + nm.substr(3), "a2");
                    } else {
                        if( starts(nm, "sr.") ) nm = nm.substr(3);
                        I("wsr." + nm, "a2");
                        I("isync");
                    }
                } else if( l.bits == 32 ) {
                    I("mov", nm, "a2");
                } else {
                    // partial write: keep the upper bits of the register
                    std::uint64_t mask = width_mask(l.bits);
                    load_imm(ADR, static_cast<long long>(~mask & 0xFFFFFFFFULL));
                    I("and", "a4", nm, "a4");
                    load_imm(SEC, static_cast<long long>(mask));
                    I("and", "a2", "a2", "a3");
                    I("or", nm, "a4", "a2");
                }
                break;
            }

            case Loc::Space::io:    // no port I/O on xtensa: io_* is memory-mapped, same as mem_*
            case Loc::Space::mem:
                if( l.addr > 0xFFFFFFFFULL )
                    throw std::runtime_error("codegen: address doesn't fit in 32 bits on xtensa");
                I("memw");
                load_imm(ADR, static_cast<long long>(l.addr));
                st(ACC, bytes, "a4", 0);
                I("memw");
                break;

            case Loc::Space::vreg:
                break;   // handled above
        }
    }

public:
    using codegen_interface_methods::codegen_interface_methods;

    // The passes of src/codegen/passes.hpp. No `vsum`: the LX7 has no vectors for it.
    // `select` is a conditional move (moveqz, in the core of the ISA).
    void program(Ins& ins) override {
        ir_passes::optimize_program(ins, entrypoint, [](const Ty& t) { return size_of(t); },
                                    ir_passes::Options{ .vector_sums = false, .selects = true, .counts = true, .answers = true, .powers = true, .word = 4, .unfold = 96, .recursion = 100 });
        prog = &ins;
    }

    void at(std::size_t i) override { pc = i; }

    // made by the optimizer: cond ? a : b. The test goes to a10 first, because the 64-bit paths
    // use a6, a7 and a9; the values follow and `moveqz` keeps `b` when the test is zero
    void select_op(select_op_t op) override {
        const Entry& c = var(op.cond);
        if( wide(c.type) && ! c.addr ) {
            ld64(A6, A7, "a15", c.off);
            I("or", rn(TGT), "a6", "a7");
        } else {
            load_operand(TGT, Operand{ op.cond, false });
        }

        Entry d = make_result(op.type);
        if( wide(op.type) ) {
            load_operand64(A2, A3, op.a);
            load_operand64(A4, A5, op.b);
            I("moveqz", "a2", "a4", rn(TGT));
            I("moveqz", "a3", "a5", rn(TGT));
            st64(A2, A3, "a15", d.off);
        } else {
            load_operand(ACC, op.a);
            load_operand(SEC, op.b);
            I("moveqz", rn(ACC), rn(SEC), rn(TGT));
            store_slot(ACC, d, d.slot_bytes);
        }
        vars[op.dst] = d;
    }

    // made by the optimizer: value + (a < b), with no sign
    void count_op(count_op_t op) override {
        load_operand(ACC, op.value);
        const R a = in(SEC, op.a), b = in(ADR, op.b);
        I("bgeu", rn(a), rn(b), "1f");
        I("addi", rn(ACC), rn(ACC), "1");
        local_label("1");
        Entry d = make_result(op.type);
        store_slot(ACC, d, d.slot_bytes);
        vars[op.dst] = d;
    }

    void prologue(prologue_t prologue) override {
        stack_sz = SAVE_AREA;
        current  = prologue.identifier;
        vars.clear();
        param_slots.clear();
        sigs[prologue.identifier] = prologue.params;

        std::size_t last = pc;
        while( ! std::holds_alternative<struct epilogue>(prog->set[last]) ) last++;
        fn_first = pc;
        const regalloc::Pools given = pools_of(prologue, last);
        plan = regalloc::Pass(prog->set, pc, last, given).run(
            [](const Ty& t) { return size_of(t); }, [](morgana_type k) { return is_signed_kind(k); },
            regalloc::Features{ .x86_folds = false, .float_registers = false, .half_in_gpr = true,
                                .a64_addresses = false, .max_size = 4 },
            calls_routine);
        by_slot.assign(plan.slots.size(), {});
        branch_done = static_cast<std::size_t>(-1);

        const char *id = c(current);
        const std::string frame = ".LFRAME" + std::to_string(func);

        // Only the entry is global: the ROM's linker scripts set the address of 2000 names (write, read,
        // memcpy, strlen...) and win over a global function, and the IDF has its own uart_flush and such.
        into = false;
        if( current == "app_main" ) emit(".globl %s\n", id);
        emit(".text\n"
             ".balign 4\n"
             ".type %s, @function\n"
             "%s:\n"
             ".LFP%d:\n",
             repeat2(id),
             func);

        into = true;

        // app_main too: the IDF calls it with callx8 on a 16-aligned stack
        I("entry", "a1", n(WIN_AREA));
        I("movi", "a8", frame);
        I("sub",  "a8", "a1", "a8");
        I("movsp", "a1", "a8");
        I("mov", "a15", "a1");

        a0_at = -1;
        if( std::count(plan.used_saved.begin(), plan.used_saved.end(), 0) ) {           // a0 holds a value: the return address waits here
            a0_at = alloca_bytes(4, 4);
            a0v_at = alloca_bytes(4, 4);
            st(A0, 4, "a15", a0_at);
        }

        static const R ARG[6] = { A2, A3, A4, A5, A6, A7 };

        fn_ret  = prologue.ret;
        fn_sret = is_tuple(fn_ret);

        if( fn_sret ) {
            sret_off = alloca_bytes(4, 4);
            st(A2, 4, "a15", sret_off);
        }

        const std::vector<ArgLoc> locs = arg_layout(prologue.params, fn_sret);

        for( std::size_t k = 0; k < prologue.params.size(); k++ ) {
            const Ty& p = prologue.params[k];
            const ArgLoc& l = locs[k];
            Entry e = make_slot(p, static_cast<int>(k));

            if( l.reg ) {
                if( l.wide )          st64(ARG[l.w], ARG[l.w + 1], "a15", e.off);
                else if( is_tuple(p) ) copy(rn(ARG[l.w]), 0, "a15", e.off, e.slot_bytes, align_of(p));
                else                   store_slot(ARG[l.w], e, e.slot_bytes);
            } else {
                // incoming stack arguments sit above this function's frame and the save areas
                I("movi", rn(TGT), frame + "+" + n(WIN_AREA));
                I("add",  rn(TGT), rn(TGT), "a15");

                if( l.wide ) {
                    ld64(A2, A3, rn(TGT), l.soff);
                    st64(A2, A3, "a15", e.off);
                } else {
                    ld(A2, 4, false, rn(TGT), l.soff);

                    if( is_tuple(p) ) copy("a2", 0, "a15", e.off, e.slot_bytes, align_of(p));
                    else              store_slot(A2, e, e.slot_bytes);
                }
            }

            param_slots.push_back(e);
        }
    }

    void epilogue(epilogue_t epilogue) override {
        const char *id = c(current);

        into = false;
        emit(".set .LFRAME%d, %zu\n", func, normalized_stacksz());
        emit(".LFE%d:\n", func);

        into = true;

        // app_main too: back to the IDF's main task, which deletes itself
        if( a0_at >= 0 ) ld(A0, 4, false, "a15", a0_at);
        I("retw");

        into = false;
        emit(".size %s, .-%s\n\n", repeat2(id));

        func++;
    }

    void extern_op(extern_op_t op) override {
        externs.insert(op.name);
        sigs[op.name] = op.params;

        bool old = into;
        into = false;
        emit(".extern %s\n", c(op.name));
        into = old;
    }

    void unfold_op(unfold_op_t op) override {
        sigs[op.name] = op.params;
    }

    void destroyer_op(destroyer_op_t op) override {
        for( std::size_t k = 0; k < op.args.size() && k < param_slots.size(); k++ )
            vars[op.args[k].name] = param_slots[k];
    }

    void alloc_op(alloc_op_t op) override {
        vars[op.dst] = make_result(op.type);
    }

    void ptr_to_op(ptr_to_op_t op) override {
        const Ty ptr = make_ty(morgana_type::mptr);

        if( op.function ) {
            std::string fn = resolve(op.target);
            Entry d = make_result(ptr);

            I("movi", "a2", fn);      // absolute address through the literal pool
            store_slot(ACC, d, 4);
            vars[op.dst] = d;
            return;
        }

        Entry e = var(op.target);
        e.type = ptr;
        e.addr = true;
        vars[op.dst] = e;
    }

    void move_op(move_op_t op) override {
        auto it = vars.find(op.src);
        if( it != vars.end() ) { vars[op.dst] = it->second; return; }

        fn_alias[op.dst] = resolve(op.src);
    }

    void load_op(load_op_t op) override {
        Entry e = var(op.src);
        e.addr = false;
        vars[op.dst] = e;
    }

    void pack_op(pack_op_t op) override {
        Entry d = make_result(op.type);

        std::vector<std::size_t> offs;
        tuple_layout(op.type.tuple, nullptr, &offs);

        for( std::size_t k = 0; k < op.elements.size(); k++ ) {
            const auto& decl = op.type.tuple.elements[k];
            Ty el = make_ty(decl.first, decl.second);
            const Entry& s = var(op.elements[k]);
            long to = static_cast<long>(offs[k]);

            if( s.addr ) {
                lea(ACC, s.off);
                st(ACC, 4, "a15", d.off + to);
            } else if( s.reg >= 0 ) {
                st(static_cast<R>(s.reg), size_of(el), "a15", d.off + to);
            } else {
                copy("a15", s.off, "a15", d.off + to, size_of(el), align_of(el));
            }
        }

        vars[op.dst] = d;
    }

    // <dst> = extract <type> <tuple>, <index>
    void extract_op(extract_op_t op) override {
        const Entry& s = var(op.src);

        std::vector<std::size_t> offs;
        tuple_layout(s.type.tuple, nullptr, &offs);

        Entry d = make_slot(op.type);
        copy("a15", s.off + static_cast<long>(offs[op.index]), "a15", d.off,
             d.slot_bytes, align_of(op.type));
        vars[op.dst] = d;
    }

    void deref_op(deref_op_t op) override {
        if( op.forced ) I("memw");              // it can be a register: what was written before is there already
        const Entry& src = var(op.src);

        std::string from = "a2";
        if( op.via_lea )                       lea(ACC, src.off);
        else if( src.reg >= 0 && ! src.addr )  from = rn(static_cast<R>(src.reg));
        else                                   load_word(ACC, src);

        Entry d = make_result(op.type);
        if( d.reg >= 0 ) ld(static_cast<R>(d.reg), d.slot_bytes, is_signed_kind(d.type.kind), from, 0);
        else             copy(from, 0, "a15", d.off, d.slot_bytes, align_of(op.type));
        vars[op.dst] = d;
    }

    void store_op(store_op_t op) override {
        const Entry t = var(op.target);
        const std::size_t nb = t.slot_bytes;
        const bool scalar = nb == 1 || nb == 2 || nb == 4;

        if(! op.value.literal ) {
            const Entry& s = var(op.value.text);

            if( is_tuple(s.type) && ! s.addr ) {
                copy("a15", s.off, "a15", t.off, std::min(nb, size_of(s.type)),
                     std::min(align_of(t.type), align_of(s.type)));
                return;
            }
        }

        if( nb == 8 && ! is_tuple(t.type) ) {    // i64 / u64 slot
            load_operand64(A2, A3, op.value);
            st64(A2, A3, "a15", t.off);
            return;
        }

        if(! scalar ) throw std::runtime_error("codegen: can't store a scalar into '" + op.target + "'");

        store_slot(in(t.reg >= 0 ? static_cast<R>(t.reg) : ACC, op.value), t, nb);
    }

    void storep_op(storep_op_t op) override {
        if( op.forced ) I("memw");              // it can be a register: what was written before is there already
        const Entry& p = var(op.ptr);

        if( wide(op.type) ) {
            load_operand64(A2, A3, op.value);

            if( op.via_lea ) lea(ADR, p.off);
            else             load_word(ADR, p);

            st64(A2, A3, "a4", 0);
            return;
        }

        if( ! op.value.literal && is_tuple(op.type) && ! var(op.value.text).addr ) {
            if( op.via_lea ) lea(ADR, p.off);
            else             load_word(ADR, p);
            copy("a15", var(op.value.text).off, "a4", 0, size_of(op.type), align_of(op.type));
            return;
        }

        const R v = in(ACC, op.value);

        if( op.via_lea ) { lea(ADR, p.off); st(v, size_of(op.type), "a4", 0); }
        else if( p.reg >= 0 && ! p.addr ) st(v, size_of(op.type), rn(static_cast<R>(p.reg)), 0);
        else { ld(ADR, 4, false, "a15", p.off); st(v, size_of(op.type), "a4", 0); }
    }

    void str_op(str_op_t op) override {
        auto it = strings.find(op.bytes);

        if( it == strings.end() ) {
            it = strings.emplace(op.bytes, nstrings++).first;

            bool old = into;
            into = false;

            emit(".pushsection .rodata\n.LS%d:\n", it->second);

            if(! op.bytes.empty() ) {
                std::string line = ".byte ";
                for( std::size_t k = 0; k < op.bytes.size(); k++ ) {
                    if( k ) line += ",";
                    line += std::to_string(static_cast<unsigned>(static_cast<unsigned char>(op.bytes[k])));
                }
                emit("%s\n", line.c_str());
            }

            emit(".popsection\n");
            into = old;
        }

        Entry d = make_result(make_ty(morgana_type::mptr));
        I("movi", "a2", ".LS" + std::to_string(it->second));
        store_slot(ACC, d, 4);
        vars[op.dst] = d;
    }

    void call_op(call_op_t op) override {
        call_common(op.dst, op.ret, op.args, op.types, op.sret, &op.callee, nullptr, false);
    }

    void call_indirect_op(call_indirect_op_t op) override {
        Entry t = var(op.target);
        call_common(op.dst, op.ret, op.args, op.types, op.sret, nullptr, &t, op.via_lea);
    }

    void ret_op(ret_op_t op) override {
        if( fn_sret ) {
            if( op.value.literal )
                throw std::runtime_error("codegen: a tuple function can't return a literal");

            const Entry& s = var(op.value.text);
            ld(ACC, 4, false, "a15", sret_off);
            copy("a15", s.off, "a2", 0, size_of(fn_ret), align_of(fn_ret));
        } else if( wide(fn_ret) ) {
            load_operand64(A2, A3, op.value);        // returned in a2:a3
        } else {
            load_operand(ACC, op.value);
        }

        I("j", ".LFE" + std::to_string(func));
    }

    // Linux/Xtensa convention: number in a2, arguments in a6, a3, a4, a5, a8, a9,
    // result in a2. (On bare metal the `syscall` instruction just raises the SYSCALL
    // exception, so a handler has to implement it.)
    void syscall_op(syscall_op_t op) override {
        static const R ARG[6] = { A6, A3, A4, A5, A8, A9 };

        if( op.args.size() > 6 )
            throw std::runtime_error("codegen: syscall takes at most 6 arguments");

        for( std::size_t k = op.args.size(); k > 0; ) {
            --k;
            load_operand(ARG[k], op.args[k]);
        }

        load_imm(A2, parse_lit(op.number));
        I("syscall");

        Entry d = make_result(make_ty(morgana_type::mptr));   // 32-bit result
        store_slot(ACC, d, 4);
        vars[op.dst] = d;
    }

    // s32c1i stores when the memory has what is in SCOMPARE1, and gives what it had: it only works on 32
    // bits, of the internal RAM. a2 is the address, a3 and a4 the values.
    void atomic_op(atomic_op_t op) override {
        if( op.op == "fence" ) { I("memw"); return; }
        if( op.op == "pause" ) { I("nop"); return; }
        if( size_of(op.type) != 4 )
            throw std::runtime_error("codegen: the atomic operations of xtensa_lx7 are of 32 bits, not of " + type_name(op.type));

        static const R ARG[3] = { A2, A3, A4 };
        for( std::size_t k = op.args.size(); k-- > 0; ) load_operand(ARG[k], op.args[k]);

        R out = A5;
        if( op.releases() ) I("memw");
        if( op.op == "load" )       I("l32i", "a5", "a2", "0");
        else if( op.op == "store" ) I("s32i", "a3", "a2", "0");
        else if( op.op == "cas" )   { I("wsr.scompare1", "a3"); I("s32c1i", "a4", "a2", "0"); out = A4; }
        else {
            const std::string label = ".LAT" + std::to_string(func) + "_" + std::to_string(pc);
            I("l32i", "a4", "a2", "0");
            into = false; emit("%s:\n", c(label)); into = true;
            I("mov", "a5", "a4");
            I("wsr.scompare1", "a5");
            if( op.op == "swap" ) I("mov", "a4", "a3");
            else                  I(op.op, "a4", "a5", "a3");
            I("s32c1i", "a4", "a2", "0");
            I("bne", "a4", "a5", label);
        }
        if( op.acquires() ) I("memw");
        if( op.dst.empty() ) return;

        Entry d = make_result(op.type);
        store_slot(out, d, d.slot_bytes);
        vars[op.dst] = d;
    }

    static int asm_register(const std::string& n, bool operand) {
        if( ! operand && (n == "memory" || n == "flags" || n == "cc" || n == "sar") ) return -1;
        const std::string number = n.size() > 1 ? n.substr(1) : "";
        const int k = n[0] == 'a' && ! number.empty() && number.size() < 3 && number.find_first_not_of("0123456789") == std::string::npos ? std::stoi(number) : 99;
        if( k > 15 ) throw std::runtime_error("codegen: asm: there is no register `" + n + "` in xtensa_lx7");
        if( k < 2 || (operand && (k == 11 || k == 15)) ) throw std::runtime_error("codegen: asm: `" + n + "` " + (k < 2 ? "belongs to the frame of the function" : "can't hold an operand"));
        return k;
    }

    // Nothing is kept in a2..a14 through it (see pools_of), so nothing has to be saved. a11 reaches the slots that are
    // far, and a15 all of them: they can be changed, but they aren't for operands.
    void asm_op(asm_op_t op) override {
        for( const auto& p : op.parts )
            if( p.reg == "vreg" || size_of(p.type) > 4 )
                throw std::runtime_error("codegen: asm: an operand of xtensa_lx7 is a reg of up to 32 bits, not a " + (p.reg == "vreg" ? p.reg : type_name(p.type)));
        const AsmRegisters regs = asm_registers(op, { 8, 9, 10, 2, 3, 4, 5, 6, 7, 12, 13, 14 }, {}, asm_register, [](const Ty&) { return 1; });

        std::vector<long> address(op.parts.size(), -1), early(op.parts.size(), -1);
        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            const auto& p = op.parts[k];
            auto wait = [&](const Operand& o) {
                const long off = alloca_bytes(4, 4);
                load_operand(ACC, o);
                st(ACC, 4, "a15", off);
                return off;
            };
            if( p.place >= 0 && ! var(op.args[p.place].text).addr ) address[k] = wait(op.args[p.place]);
            if( p.value < 0 || op.args[p.value].literal ) continue;
            const Entry& e = var(op.args[p.value].text);
            if( ! e.addr && e.reg >= 0 && e.reg != regs.at[k] && regs.loses(e.reg) ) early[k] = wait(op.args[p.value]);
        }
        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            if( op.parts[k].value < 0 ) continue;
            if( early[k] >= 0 ) ld(static_cast<R>(regs.at[k]), 4, false, "a15", early[k]);
            else                load_operand(static_cast<R>(regs.at[k]), op.args[op.parts[k].value]);
        }

        const std::string text = asm_text(op, [&](std::size_t k, const std::string& form) {
            if(! form.empty() ) throw std::runtime_error("codegen: asm: `{" + std::to_string(k) + ":" + form + "}`: the registers of xtensa_lx7 have only one size");
            return "a" + std::to_string(regs.at[k]);
        });
        emit("%s", c(text));
        if( regs.loses(15) || text.find("call") != std::string::npos ) after_call();

        long result = -1;
        Ty type;
        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            const auto& p = op.parts[k];
            const bool gives = p.place < 0 && p.value < 0;
            if( p.place < 0 && ! gives ) continue;
            st(static_cast<R>(regs.at[k]), 4, "a15", early[k] = alloca_bytes(4, 4));
            if( gives ) { result = early[k]; type = p.type; }
        }
        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            if( op.parts[k].place < 0 ) continue;
            const std::size_t n = size_of(op.parts[k].type);
            ld(ACC, 4, false, "a15", early[k]);
            if( address[k] >= 0 ) { ld(ADR, 4, false, "a15", address[k]); st(ACC, n, "a4", 0); }
            else                  st(ACC, n, "a15", var(op.args[op.parts[k].place].text).off);
        }
        if( op.dst.empty() ) return;

        ld(ACC, 4, false, "a15", result);
        Entry d = make_result(type);
        store_slot(ACC, d, d.slot_bytes);
        vars[op.dst] = d;
    }

    void binary_op(binary_op_t op) override {
        if( is_float_op(op.op) ) { float_op(op); return; }
        if( wide(op.operand) ) { binary64(op); return; }

        static const std::unordered_set<std::string> signed_ops   = { "sdiv", "srem", "slt", "sle", "sgt", "sge", "sar" };
        static const std::unordered_set<std::string> unsigned_ops = { "udiv", "urem", "ult", "ule", "ugt", "uge", "shr", "eq", "ne" };

        struct Cmp { const char* br; bool swap; };
        static const std::unordered_map<std::string, Cmp> cc = {
            { "eq",  { "beq",  false } }, { "ne",  { "bne",  false } },
            { "slt", { "blt",  false } }, { "sge", { "bge",  false } },
            { "sgt", { "blt",  true  } }, { "sle", { "bge",  true  } },
            { "ult", { "bltu", false } }, { "uge", { "bgeu", false } },
            { "ugt", { "bltu", true  } }, { "ule", { "bgeu", true  } },
        };

        const std::string& o = op.op;
        const std::size_t size = size_of(op.operand);
        const bool shift = o == "shl" || o == "shr" || o == "sar";

        // the operands where they are, unless the operation wants them cut to `size` first
        const bool sg = signed_ops.count(o) > 0, cuts = (sg || unsigned_ops.count(o)) && size < 4;
        auto cut = [&](R r, const Operand& x) {
            if(! cuts ) return in(r, x);
            if(! x.literal )                                    // a value of this type is always kept like that
                if( const Entry& e = var(x.text); ! e.addr && ! is_tuple(e.type) && size_of(e.type) == size && is_signed_kind(e.type.kind) == sg ) return in(r, x);
            load_operand(r, x);
            normalize(r, size, sg);
            return r;
        };
        const R ra = cut(ACC, op.a);

        const auto* next = pc + 1 < prog->set.size() ? std::get_if<struct branch_op>(&prog->set[pc + 1]) : nullptr;
        if( cc.count(o) ) {
            if( fused(pc) && next && next->cond == op.dst && jump_with_constant(o, next->nonzero, op.b, ra, size, label_of(next->target)) ) {
                branch_done = pc + 1;
                vars[op.dst] = make_result(op.result);
                return;
            }
        }
        else if( op.b.literal ) {
            Entry d = make_result(op.result);
            const R rd = d.reg >= 0 ? static_cast<R>(d.reg) : ACC;
            if( with_constant(op, ra, rd, size) ) {
                store_slot(rd, d, d.slot_bytes);
                vars[op.dst] = d;
                return;
            }
        }
        const R rb = shift ? in(SEC, op.b) : cut(SEC, op.b);
        const std::string a = rn(ra), b = rn(rb);

        auto it = cc.find(o);
        if( it != cc.end() ) {
            // only the branch right after reads it: that branch is the comparison
            const auto* br = next;
            if( fused(pc) && br && br->cond == op.dst ) {
                static const std::unordered_map<std::string, const char*> inverse = {
                    { "beq", "bne" }, { "bne", "beq" }, { "blt", "bge" }, { "bge", "blt" },
                    { "bltu", "bgeu" }, { "bgeu", "bltu" } };
                const char* mn = br->nonzero ? it->second.br : inverse.at(it->second.br);
                if( it->second.swap ) I(mn, b, a, label_of(br->target));
                else                  I(mn, a, b, label_of(br->target));
                branch_done = pc + 1;
                vars[op.dst] = make_result(op.result);
                return;
            }
        }

        Entry d = make_result(op.result);
        const R rd = d.reg >= 0 ? static_cast<R>(d.reg) : ACC;
        const std::string r = rn(rd);

        if( o == "add" )       I("add",  r, a, b);
        else if( o == "sub" )  I("sub",  r, a, b);
        else if( o == "mul" )  I("mull", r, a, b);
        else if( o == "and" )  I("and",  r, a, b);
        else if( o == "or" )   I("or",   r, a, b);
        else if( o == "xor" )  I("xor",  r, a, b);
        else if( o == "shl" )  { I("ssl", b); I("sll", r, a); }
        else if( o == "shr" )  { I("ssr", b); I("srl", r, a); }
        else if( o == "sar" )  { I("ssr", b); I("sra", r, a); }
        else if( o == "sdiv" ) I("quos", r, a, b);
        else if( o == "srem" ) I("rems", r, a, b);
        else if( o == "udiv" ) I("quou", r, a, b);
        else if( o == "urem" ) I("remu", r, a, b);
        else {
            if( it == cc.end() ) throw std::runtime_error("codegen: unknown binary operation '" + o + "'");

            // no setcc on Xtensa: a4 = 1, skip the `a4 = 0` when the condition holds
            I("movi", "a4", "1");
            if( it->second.swap ) I(it->second.br, b, a, "1f");
            else                  I(it->second.br, a, b, "1f");
            I("movi", "a4", "0");
            local_label("1");
            I("mov", r, "a4");
        }

        store_slot(rd, d, d.slot_bytes);
        vars[op.dst] = d;
    }

    void cast_op(cast_op_t op) override {
        if( is_float(op.from) || is_float(op.to) ) { float_cast(op); return; }
        Entry d = make_result(op.to);

        if( wide(op.to) ) {
            // anything -> 64 bits: extended by the signedness of the source
            load_operand64(A2, A3, Operand{ op.src, false });
            st64(A2, A3, "a15", d.off);
        } else if( wide(op.from) ) {
            // 64 bits -> narrower: keep the low word (stored with the size of the destination)
            const Entry& s = var(op.src);
            ld(ACC, 4, false, "a15", s.off);
            store_slot(ACC, d, d.slot_bytes);
        } else {
            store_slot(in(ACC, Operand{ op.src, false }), d, d.slot_bytes);
        }

        vars[op.dst] = d;
    }

    // the operations with a constant in the instruction. `ra` has the other operand already
    bool with_constant(const binary_op_t& op, R ra, R rd, std::size_t size) {
        if(! op.b.literal ) return false;
        const std::string& o = op.op;
        const long long v = size == 4 ? static_cast<std::int32_t>(static_cast<std::uint32_t>(parse_lit(op.b.text))) : parse_lit(op.b.text);
        const std::string r = rn(rd), a = rn(ra);
        if( (o == "add" && v >= -128 && v <= 127) || (o == "sub" && v >= -127 && v <= 128) ) { I("addi", r, a, n(o == "add" ? v : -v)); return true; }
        if( v < 1 ) return false;
        int bits = 0;
        while( bits < 31 && (1LL << bits) < v ) bits++;
        if( o == "mul" && (1LL << bits) == v && v > 1 )   { I("slli", r, a, n(bits)); return true; }
        if( o == "and" && (1LL << bits) == v + 1 && v < 65536 ) { I("extui", r, a, "0", n(bits)); return true; }
        if( o == "and" && v == 1 )                        { I("extui", r, a, "0", "1"); return true; }
        if( v > 31 ) return false;
        if( o == "shl" )  { I("slli", r, a, n(v)); return true; }
        if( o == "sar" )  { I("srai", r, a, n(v)); return true; }
        if( o == "shr" )  { if( v < 16 ) I("srli", r, a, n(v)); else I("extui", r, a, n(v), n(32 - v)); return true; }
        return false;
    }

    // the same for a comparison and its jump. Only some numbers fit
    bool jump_with_constant(const std::string& op, bool jumps, const Operand& b, R ra, std::size_t size, const std::string& target) {
        if(! b.literal || size != 4 ) return false;
        static const std::unordered_map<std::string, const char*> inverse = {
            { "eq", "ne" }, { "ne", "eq" }, { "slt", "sge" }, { "sge", "slt" }, { "sgt", "sle" }, { "sle", "sgt" },
            { "ult", "uge" }, { "uge", "ult" }, { "ugt", "ule" }, { "ule", "ugt" } };
        std::string o = jumps ? op : inverse.at(op);
        long long v = parse_lit(b.text);
        if( v < -1 || v > 65536 ) return false;
        if( o == "sgt" || o == "sle" || o == "ugt" || o == "ule" ) { v++; o = o == "sgt" ? "sge" : o == "sle" ? "slt" : o == "ugt" ? "uge" : "ult"; }
        const std::string a = rn(ra);
        if( v == 0 && (o == "eq" || o == "ne" || o == "slt" || o == "sge") ) {
            I(o == "eq" ? "beqz" : o == "ne" ? "bnez" : o == "slt" ? "bltz" : "bgez", a, target);
            return true;
        }
        const bool common = (v >= 2 && v <= 8) || v == 10 || v == 12 || v == 16 || v == 32 || v == 64 || v == 128 || v == 256;
        if( o[0] == 'u' ) {
            if( v == 1 ) { I(o == "ult" ? "beqz" : "bnez", a, target); return true; }
            if(! common && v != 32768 && v != 65536 ) return false;
            I(o == "ult" ? "bltui" : "bgeui", a, n(v), target);
            return true;
        }
        if(! common && v != -1 && v != 1 ) return false;
        I(o == "eq" ? "beqi" : o == "ne" ? "bnei" : o == "slt" ? "blti" : "bgei", a, n(v), target);
        return true;
    }

    void label_op(label_op_t op) override {
        bool old = into;
        into = false;
        emit("%s:\n", c(label_of(op.name)));
        into = old;
    }

    void br_op(br_op_t op) override {
        I("j", label_of(op.target));
    }

    void branch_op(branch_op_t op) override {
        if( branch_done == pc ) return;
        const Entry& e = var(op.cond);

        if( wide(e.type) && ! e.addr ) {         // nonzero when either word is
            ld64(A2, A3, "a15", e.off);
            I("or", "a2", "a2", "a3");
        } else {
            const R c = in(ACC, Operand{ op.cond, false });
            I(op.nonzero ? "bnez" : "beqz", rn(c), label_of(op.target));
            return;
        }

        I(op.nonzero ? "bnez" : "beqz", "a2", label_of(op.target));
    }

    void loc_load_op(loc_load_op_t op) override {
        if( op.loc.bits == 64 ) {
            if( op.loc.space != Loc::Space::mem && op.loc.space != Loc::Space::io )
                throw std::runtime_error("codegen: only mem_load / io_load can be 64 bits on xtensa");
            if( op.loc.addr > 0xFFFFFFFFULL )
                throw std::runtime_error("codegen: address doesn't fit in 32 bits on xtensa");

            I("memw");
            load_imm(ADR, static_cast<long long>(op.loc.addr));
            ld64(A2, A3, "a4", 0);

            Entry d = make_result(unsigned_type(64));
            st64(A2, A3, "a15", d.off);
            vars[op.dst] = d;
            return;
        }

        loc_read(op.loc);

        Entry d = make_result(unsigned_type(op.loc.bits));
        store_slot(ACC, d, d.slot_bytes);
        vars[op.dst] = d;
    }

    void loc_store_op(loc_store_op_t op) override {
        if( op.loc.bits == 64 ) {
            if( op.loc.space != Loc::Space::mem && op.loc.space != Loc::Space::io )
                throw std::runtime_error("codegen: only mem_store / io_store can be 64 bits on xtensa");
            if( op.loc.addr > 0xFFFFFFFFULL )
                throw std::runtime_error("codegen: address doesn't fit in 32 bits on xtensa");

            load_operand64(A2, A3, op.value);
            I("memw");
            load_imm(ADR, static_cast<long long>(op.loc.addr));
            st64(A2, A3, "a4", 0);
            I("memw");
            return;
        }

        load_operand(ACC, op.value);
        loc_write(op.loc);
    }

    void loc_get_op(loc_get_op_t op) override {
        loc_read(op.loc);

        if( op.width <= 16 && op.width > 0 ) {
            I("extui", "a2", "a2", n(op.lo), n(op.width));
        } else {
            if( op.lo ) {
                I("ssai", n(op.lo));
                I("srl", "a2", "a2");
            }
            if( op.width < 32 ) {
                load_imm(SEC, static_cast<long long>(width_mask(op.width)));
                I("and", "a2", "a2", "a3");
            }
        }

        Entry d = make_result(op.type);
        store_slot(ACC, d, d.slot_bytes);
        vars[op.dst] = d;
    }

    void loc_set_op(loc_set_op_t op) override {
        load_operand(TGT, op.value);

        if( op.width < 32 ) {
            load_imm(SEC, static_cast<long long>(width_mask(op.width)));
            I("and", "a10", "a10", "a3");
        }
        if( op.lo ) I("slli", "a10", "a10", n(op.lo));

        loc_read(op.loc);

        std::uint64_t field = (width_mask(op.width) << op.lo) & 0xFFFFFFFFULL;
        std::uint64_t keep  = ~field & width_mask(op.loc.bits) & 0xFFFFFFFFULL;

        load_imm(SEC, static_cast<long long>(keep));
        I("and", "a2", "a2", "a3");
        I("or",  "a2", "a2", "a10");

        loc_write(op.loc);
    }
};

inline std::size_t xtensa_lx7::size_of(const Ty& t) {
    if( is_tuple(t) ) return tuple_layout(t.tuple);
    if( is_vec(t) )   return t.bits / 8;
    if( is_void(t) )  return 0;
    if( is_float(t) && fixed_size(t.kind).value_or(16) > 8 )
        throw std::runtime_error("codegen: " + type_name(t) + " isn't supported by xtensa_lx7 yet");
    if( auto s = fixed_size(t.kind) ) return *s;
    return 4;   // int, uint, ptr (32-bit machine)
}

inline std::size_t xtensa_lx7::align_of(const Ty& t) {
    if( is_tuple(t) ) {
        std::size_t a = 1;
        tuple_layout(t.tuple, &a);
        return a;
    }
    std::size_t s = size_of(t);
    return s == 0 ? 1 : s;
} 
#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include "src/idf.hpp"
#include <filesystem>

#include "samar.hpp"

/*
 * The Xtensas of Espressif, with the ESP-IDF. The code is the same in the two cores (the windowed
 * ABI, and only instructions that both have): what changes is the chip, `-M` in Carla.
 *   xtensa_lx6   esp32
 *   xtensa_lx7   esp32s3 (and esp32: this was the only name when there was only one)
 */
class xtensa_behaviour : public behaviour_interface_methods {
public:
    explicit xtensa_behaviour(std::string name) : name(std::move(name)) { index_sz = 4; }   // 32-bit int and pointers, as in its asmgen (size_of)

    void build(char *sake, std::filesystem::path path, std::string output, std::string extra="esp32") override {
        if( extra.empty() ) extra = "esp32";   // no board in target.eva
        auto idf = path / "carla-idf";
        idf_project::write(idf, "carla-idf", "main.S");
        std::filesystem::copy_file(path / "asm.s", idf / "main" / "main.S", std::filesystem::copy_options::overwrite_existing);

        auto target     = path.string(), file = (path / "asm.s").string(), project = idf.string();
        auto identifier = name + "::" + extra + "::" + runner(output);

        SamarState *samar = __samar_load(sake);
        samar_path(samar, "target", target);
        samar_path(samar, "file", file);
        samar_path(samar, "idf", project);
        __samar_call_runner(samar, (char*) identifier.c_str());
    }

private:
    std::string name;
};

class xtensa_lx7_behaviour : public xtensa_behaviour { public: xtensa_lx7_behaviour() : xtensa_behaviour("xtensa_lx7") {} };  
// The core of the ESP32: its code is the one of xtensa_lx7 (see xtensa_lx7/behaviour.hpp) 
#ifndef MORGANA_XTENSA_LX6_BEHAVIOUR
#define MORGANA_XTENSA_LX6_BEHAVIOUR

// xtensa_behaviour: xtensa_lx7/behaviour.hpp, which exports.hpp includes before this file
class xtensa_lx6_behaviour : public xtensa_behaviour {
public:
    xtensa_lx6_behaviour() : xtensa_behaviour("xtensa_lx6") {}
};

#endif  

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "src/codegen/interface.hpp"
#include "src/codegen/passes.hpp"

/*
 * WebAssembly with a memory of 64 bits (memory64), for the browser and for Node. There is no assembler and no
 * linker: this file writes the bytes of the module.
 *
 *   - a scalar whose address nobody takes is a local of wasm; the rest is in a stack of ours, in the memory, that
 *     goes down from DATA. An overflow of it is an access under 0, that ends the program;
 *   - i8 and i16 are in an i32, always extended by the sign of their type. A f16 is the bits of it, in an i32;
 *   - wasm has no jumps to a label: `Shape` makes blocks and loops of them, from the dominators (as in "Beyond
 *     Relooper", Ramsey 2022). A graph that can't be made of them goes to a loop with a `br_table`;
 *   - wasm ends the program when a pointer to a function is called with other types. The other targets don't, and
 *     programs count on it (one more argument than the function has). So what is in the table are functions with only
 *     one type, that call the real ones: every argument and the result are an i64;
 *   - an `extern` is an import of the module `env`, except the ones of `builtins`, that are an instruction.
 */
class wasm64_web : public codegen_interface_methods {
    static constexpr std::uint64_t DATA = 4 << 20;      // the stack is under it

    enum VT : unsigned char { NONE = 0x40, I32 = 0x7F, I64 = 0x7E, F32 = 0x7D, F64 = 0x7C };
    using Bytes = std::string;

    // ---------------------------------------------------------------- bytes

    static void uleb(Bytes& to, std::uint64_t v) {
        do { unsigned char b = v & 0x7F; v >>= 7; to += static_cast<char>(v ? b | 0x80 : b); } while( v );
    }
    static void sleb(Bytes& to, std::int64_t v) {
        for( bool more = true; more; ) {
            unsigned char b = v & 0x7F;
            v >>= 7;
            more = ! ((v == 0 && !(b & 0x40)) || (v == -1 && (b & 0x40)));
            to += static_cast<char>(more ? b | 0x80 : b);
        }
    }
    static void text(Bytes& to, const std::string& s) { uleb(to, s.size()); to += s; }
    static Bytes i32c(std::int32_t v) { Bytes b("\x41"); sleb(b, v); return b; }
    static Bytes i64c(std::int64_t v) { Bytes b("\x42"); sleb(b, v); return b; }
    static Bytes f32c(std::uint32_t bits) { Bytes b("\x43"); b.append(reinterpret_cast<const char*>(&bits), 4); return b; }
    static Bytes f64c(std::uint64_t bits) { Bytes b("\x44"); b.append(reinterpret_cast<const char*>(&bits), 8); return b; }
    static Bytes local(unsigned char op, std::size_t i) { Bytes b(1, static_cast<char>(op)); uleb(b, i); return b; }
    static Bytes access(unsigned char op, std::size_t offset) {
        Bytes b(1, static_cast<char>(op));
        b += '\0';                                       // aligned to 1: only a hint
        uleb(b, offset);
        return b;
    }

    // ---------------------------------------------------------------- types

    static std::size_t align_up(std::size_t v, std::size_t a) { return (v + a - 1) & ~(a - 1); }
    static std::size_t layout(const morgana_tuple& t, std::size_t* align = nullptr, std::size_t upto = ~std::size_t(0)) {
        std::size_t off = 0, most = 1, k = 0;
        for( const auto& el : t.elements ) {
            const Ty e = make_ty(el.first, el.second);
            const std::size_t a = align_of(e);
            off = align_up(off, a);
            if( k++ == upto ) return off;
            off += size_of(e);
            most = std::max(most, a);
        }
        if( align ) *align = most;
        return align_up(off, most);
    }
    static std::size_t size_of(const Ty& t) {
        if( is_tuple(t) ) return layout(t.tuple);
        if( is_void(t) )  return 0;
        if( is_vec(t) )   return t.bits / 8;
        if( auto s = fixed_size(t.kind) ) return *s;
        return 8;
    }
    static std::size_t align_of(const Ty& t) {
        if( is_tuple(t) ) { std::size_t a = 1; layout(t.tuple, &a); return a; }
        const std::size_t s = size_of(t);
        return s == 0 ? 1 : std::min<std::size_t>(s, 8);
    }
    static bool is_signed(morgana_type k) {
        #define X(m, str, sgn, size) if( k == morgana_type::m ) return int(sgn) == 1;
        TYPE_SET(X)
        #undef X
        return false;
    }
    static VT vt(const Ty& t) {
        if( is_void(t) )                   return NONE;
        if( t.kind == morgana_type::mf32 ) return F32;
        if( t.kind == morgana_type::mf64 ) return F64;
        if( by_ref(t) || size_of(t) == 8 ) return I64;
        return I32;
    }
    static Ty int_of(std::size_t size, bool sign) {
        switch( size ) {
            case 1:  return make_ty(sign ? morgana_type::mi8  : morgana_type::mu8);
            case 2:  return make_ty(sign ? morgana_type::mi16 : morgana_type::mu16);
            case 4:  return make_ty(sign ? morgana_type::mi32 : morgana_type::mu32);
            default: return make_ty(sign ? morgana_type::mi64 : morgana_type::mu64);
        }
    }
    static unsigned char load_of(const Ty& t) {
        switch( vt(t) ) {
            case F32: return 0x2A;
            case F64: return 0x2B;
            case I64: return 0x29;
            default:  break;
        }
        const bool s = is_signed(t.kind);
        return size_of(t) == 1 ? (s ? 0x2C : 0x2D) : size_of(t) == 2 ? (s ? 0x2E : 0x2F) : 0x28;
    }
    static unsigned char store_of(const Ty& t) {
        switch( vt(t) ) {
            case F32: return 0x38;
            case F64: return 0x39;
            case I64: return 0x37;
            default:  return size_of(t) == 1 ? 0x3A : size_of(t) == 2 ? 0x3B : 0x36;
        }
    }
    static long long number(const std::string& s) {
        try { return std::stoll(s); }
        catch( ... ) { return static_cast<long long>(std::stoull(s)); }
    }

    // ---------------------------------------------------------------- a function, before its bytes

    struct Slot {
        Ty type;
        std::size_t size = 0, align = 1, at = 0;        // at: from the frame
        VT  kind = I64;
        bool memory = false;
        int gets = 0, sets = 0, local = -1;
    };
    struct Item {
        enum Kind { raw, get, set, address, frame, scratch_get, scratch_set, call, function, heap, label, jump, test, ret } kind;
        int slot = -1;
        Bytes bytes;                // raw: what it is. call, function, label, jump and test: the name
        unsigned char op = 0;       // get and set: of the memory
        VT type = NONE;             // scratch
        bool nonzero = true;        // test
    };
    struct Signature { std::vector<Ty> params; Ty ret; };
    struct Function {
        std::string name;
        std::vector<VT> params;
        VT result = NONE;
        std::vector<Slot> slots;
        std::vector<Item> items;
        Bytes ready;                // the ones written by hand: locals and code
        bool exported = false;
        std::vector<std::string> uses, tabled;
    };
    struct Entry { Ty type; int slot = 0; bool addr = false; };

    std::vector<Function> functions;
    std::unordered_map<std::string, std::size_t> known;
    std::unordered_map<std::string, Signature> signatures;
    std::unordered_map<std::string, std::string> alias;
    std::unordered_map<std::string, Entry> vars;
    std::vector<int> param_slots;
    std::unordered_map<std::string, std::uint64_t> strings;
    Bytes data;
    std::size_t arity = 1;          // of the functions of the table
    Function* f = nullptr;
    Signature own;
    bool sret = false;

    static bool scalar_slot(const Ty& t) { return ! by_ref(t) && ! is_vec(t) && size_of(t) > 0; }

    int make_slot(const Ty& t) {
        Slot s;
        s.type = t; s.size = size_of(t); s.align = align_of(t); s.kind = vt(t); s.memory = ! scalar_slot(t);
        f->slots.push_back(s);
        return static_cast<int>(f->slots.size()) - 1;
    }
    void define(const std::string& name, const Ty& t) { const int s = make_slot(t); set(s, t); if(! name.empty() ) vars[name] = Entry{ t, s }; }

    void put(const Bytes& b) {
        if(! f->items.empty() && f->items.back().kind == Item::raw ) { f->items.back().bytes += b; return; }
        Item i{ Item::raw };
        i.bytes = b;
        f->items.push_back(i);
    }
    void put(unsigned char op) { put(Bytes(1, static_cast<char>(op))); }
    void item(Item::Kind k, const std::string& name, bool nonzero = true) { Item i{ k }; i.bytes = name; i.nonzero = nonzero; f->items.push_back(i); }
    void call(const std::string& name) { f->uses.push_back(name); item(Item::call, name); }

    // a name can see a slot with another type than it was made with
    void same_shape(int s, const Ty& t) { if( vt(t) != f->slots[s].kind || size_of(t) != f->slots[s].size ) f->slots[s].memory = true; }
    void get(int s, const Ty& t) {
        same_shape(s, t);
        f->slots[s].gets++;
        Item i{ Item::get, s };
        i.op = load_of(t);
        f->items.push_back(i);
    }
    void set(int s, const Ty& t) {
        same_shape(s, t);
        f->slots[s].sets++;
        Item i{ Item::set, s };
        i.op = store_of(t); i.type = vt(t);
        f->items.push_back(i);
    }
    void address(int s) { f->slots[s].memory = true; f->items.push_back(Item{ Item::address, s }); }
    void hold(VT t, int which = 0) { Item i{ Item::scratch_set, which }; i.type = t; f->items.push_back(i); }
    void held(VT t, int which = 0) { Item i{ Item::scratch_get, which }; i.type = t; f->items.push_back(i); }

    const Entry& var(const std::string& n) const {
        auto it = vars.find(n);
        if( it == vars.end() ) throw std::runtime_error("codegen: unknown name '" + n + "' in " + f->name);
        return it->second;
    }
    std::string resolve(std::string name) const {
        for( auto it = alias.find(name); it != alias.end(); it = alias.find(name) ) name = it->second;
        return name;
    }

    // ---------------------------------------------------------------- values, on the stack of wasm

    // what is there has garbage over the bits of `t`
    void normal(const Ty& t) {
        const std::size_t n = size_of(t);
        if( vt(t) != I32 || n >= 4 ) return;
        if( is_signed(t.kind) ) put(n == 1 ? 0xC0 : 0xC1);
        else { put(i32c(n == 1 ? 0xFF : 0xFFFF)); put(0x71); }
    }
    // the same bits, or the same integer when the size is another one
    void coerce(Ty from, const Ty& to) {
        if( same_type(from, to) || is_void(to) ) return;
        if( is_void(from) ) { zero(to); return; }
        const VT b = vt(to);
        if( vt(from) == F32 ) { if( b == F32 ) return; put(0xBC); from = int_of(4, false); }
        if( vt(from) == F64 ) { if( b == F64 ) return; put(0xBD); from = int_of(8, false); }
        const std::size_t n = size_of(from), m = size_of(to);
        const bool wide = b == I64 || b == F64;
        if( vt(from) == I64 && ! wide )      { put(0xA7); if( m < 4 ) normal(to); }
        else if( vt(from) == I32 && wide )   put(is_signed(from.kind) ? 0xAC : 0xAD);
        else if( m < 4 && ! (n < m && ! is_signed(from.kind)) && ! (n == m && is_signed(from.kind) == is_signed(to.kind)) ) normal(to);
        if( b == F32 ) put(0xBE);
        if( b == F64 ) put(0xBF);
    }
    void zero(const Ty& t) {
        switch( vt(t) ) {
            case NONE: break;
            case I32:  put(i32c(0)); break;
            case I64:  put(i64c(0)); break;
            case F32:  put(f32c(0)); break;
            case F64:  put(f64c(0)); break;
        }
    }
    void push(const Operand& op, const Ty& t) {
        if( op.literal ) {
            const std::uint64_t v = static_cast<std::uint64_t>(number(op.text));
            switch( vt(t) ) {
                case F32: put(f32c(static_cast<std::uint32_t>(v))); return;
                case F64: put(f64c(v)); return;
                case I64: put(i64c(static_cast<std::int64_t>(v))); return;
                default:  break;
            }
            const std::size_t n = size_of(t);
            const bool s = is_signed(t.kind);
            put(i32c(n == 1 ? (s ? std::int32_t(std::int8_t(v)) : std::int32_t(std::uint8_t(v)))
                   : n == 2 ? (s ? std::int32_t(std::int16_t(v)) : std::int32_t(std::uint16_t(v))) : std::int32_t(v)));
            return;
        }
        const Entry e = var(op.text);
        if( e.addr || by_ref(e.type) ) { address(e.slot); coerce(make_ty(morgana_type::mptr), t); return; }
        get(e.slot, e.type);
        coerce(e.type, t);
    }
    void push(const std::string& name, const Ty& t) { push(Operand{ name, false }, t); }

    // from the address in the scratch 1 to the one in the scratch 0
    void copy(std::size_t bytes) {
        if( bytes == 0 ) return;
        if( bytes > 64 ) { held(I64, 0); held(I64, 1); put(i64c(bytes)); put(Bytes("\xFC\x0A\x00\x00", 4)); return; }
        for( std::size_t at = 0; at < bytes; ) {
            const std::size_t left = bytes - at, n = left >= 8 ? 8 : left >= 4 ? 4 : left >= 2 ? 2 : 1;
            const Ty t = int_of(n, false);
            held(I64, 0); held(I64, 1); put(access(load_of(t), at)); put(access(store_of(t), at));
            at += n;
        }
    }
    void pointer(const std::string& name, bool lea) {
        const Entry e = var(name);
        if( lea || e.addr || by_ref(e.type) ) address(e.slot); else get(e.slot, make_ty(morgana_type::mptr));
    }

    // ---------------------------------------------------------------- calls

    static std::vector<VT> kinds(const Signature& s) {
        std::vector<VT> r;
        if( by_ref(s.ret) ) r.push_back(I64);
        for( const auto& p : s.params ) r.push_back(vt(p));
        return r;
    }
    static VT result_of(const Signature& s) { return by_ref(s.ret) ? NONE : vt(s.ret); }

    // extern name -> the instructions of it, after its arguments
    static const std::unordered_map<std::string, Bytes>& builtins() {
        static const std::unordered_map<std::string, Bytes> b = {
            { "__wasm_memory_size", Bytes("\x3F\x00", 2) },          // in pages of 64 KiB
            { "__wasm_memory_grow", Bytes("\x40\x00", 2) },          // by so many; gives how many there were, or -1
            { "__wasm_copy",        Bytes("\xFC\x0A\x00\x00", 4) },  // to, from, bytes: they can be over each other
            { "__wasm_set",         Bytes("\xFC\x0B\x00", 3) },
            { "__wasm_fill",        Bytes("\xFC\x0B\x00", 3) },      // to, value (int32), bytes
            { "__wasm_sqrt",  "\x9F" }, { "__wasm_floor", "\x9C" }, { "__wasm_ceil", "\x9B" }, { "__wasm_trunc", "\x9D" },
            { "__wasm_nearest", "\x9E" }, { "__wasm_clz", "\x79" }, { "__wasm_ctz", "\x7A" }, { "__wasm_popcnt", "\x7B" },
        };
        return b;
    }

    Ty type_of_argument(const Operand& arg, const Ty& declared) const {
        if( arg.literal ) return is_void(declared) || declared.kind == morgana_type::unknown ? make_ty(morgana_type::mi64) : declared;
        const Entry& e = var(arg.text);
        return e.addr ? make_ty(morgana_type::mptr) : e.type;
    }

    void finish_call(const std::string& dst, const Ty& given, const Ty& wanted, int place) {
        if( by_ref(wanted) ) { if(! dst.empty() ) vars[dst] = Entry{ wanted, place }; return; }
        if( is_void(given) && is_void(wanted) ) return;
        if( is_void(wanted) || dst.empty() ) { if(! is_void(given) ) put(0x1A); return; }
        coerce(given, wanted);
        define(dst, wanted);
    }

public:
    using codegen_interface_methods::codegen_interface_methods;

    void program(Ins& ins) override {
        ir_passes::optimize_program(ins, entrypoint, [](const Ty& t) { return size_of(t); }, ir_passes::Options{});

        std::unordered_map<std::string, std::string> moved;
        std::vector<std::string> pointed;
        for( const auto& it : ins.set ) {
            if( auto* p = std::get_if<prologue_t>(&it) )            signatures[p->identifier] = { p->params, p->ret };
            else if( auto* e = std::get_if<extern_op_t>(&it) )      signatures.try_emplace(e->name, Signature{ e->params, e->ret });
            else if( auto* m = std::get_if<move_op_t>(&it) )        moved[m->dst] = m->src;
            else if( auto* a = std::get_if<ptr_to_op_t>(&it) )      { if( a->function ) pointed.push_back(a->target); }
            else if( auto* c = std::get_if<call_indirect_op_t>(&it) ) arity = std::max(arity, c->args.size() + c->sret);
        }
        for( std::string name : pointed ) {
            for( auto it = moved.find(name); it != moved.end() && ! signatures.count(name); it = moved.find(name) ) name = it->second;
            if( auto s = signatures.find(name); s != signatures.end() ) arity = std::max(arity, kinds(s->second).size());
        }
    }

    void prologue(prologue_t p) override {
        functions.emplace_back();
        f = &functions.back();
        known[p.identifier] = functions.size() - 1;
        f->name = p.identifier;
        f->exported = p.exported || p.identifier == entrypoint;
        own = { p.params, p.ret };
        sret = by_ref(p.ret);
        f->params = kinds(own);
        f->result = result_of(own);
        vars.clear();
        param_slots.clear();

        for( std::size_t k = 0; k < p.params.size(); k++ ) {
            const int s = make_slot(p.params[k]);
            param_slots.push_back(s);
            const std::size_t at = k + sret;
            // a tuple is of who called: this function has its own. A scalar is already in its local
            if( by_ref(p.params[k]) ) { address(s); hold(I64, 0); put(local(0x20, at)); hold(I64, 1); copy(size_of(p.params[k])); }
            else f->slots[s].local = static_cast<int>(at);
        }
    }

    void epilogue(epilogue_t) override {
        if(! is_void(own.ret) && ! sret ) zero(own.ret);
        item(Item::ret, "");
        f = nullptr;
    }

    void extern_op(extern_op_t) override {}
    void unfold_op(unfold_op_t) override {}

    void destroyer_op(destroyer_op_t op) override {
        for( std::size_t k = 0; k < op.args.size() && k < param_slots.size(); k++ )
            vars[op.args[k].name] = Entry{ own.params[k], param_slots[k] };
    }

    // ---------------------------------------------------------------- memory

    void alloc_op(alloc_op_t op) override { vars[op.dst] = Entry{ op.type, make_slot(op.type) }; }

    void ptr_to_op(ptr_to_op_t op) override {
        const Ty ptr = make_ty(morgana_type::mptr);
        if( op.function ) {
            const std::string name = resolve(op.target);
            f->tabled.push_back(name);
            item(Item::function, name);
            define(op.dst, ptr);
            return;
        }
        Entry e = var(op.target);
        f->slots[e.slot].memory = true;
        e.type = ptr;
        e.addr = true;
        vars[op.dst] = e;
    }

    void move_op(move_op_t op) override {
        auto it = vars.find(op.src);
        if( it != vars.end() ) { const Entry e = it->second; vars[op.dst] = e; return; }
        alias[op.dst] = resolve(op.src);
    }

    void load_op(load_op_t op) override {
        Entry e = var(op.src);
        e.addr = false;
        vars[op.dst] = e;
    }

    void pack_op(pack_op_t op) override {
        const int d = make_slot(op.type);
        for( std::size_t k = 0; k < op.elements.size(); k++ ) {
            const auto& decl = op.type.tuple.elements[k];
            const Ty el = make_ty(decl.first, decl.second);
            const std::size_t at = layout(op.type.tuple, nullptr, k);
            const Entry s = var(op.elements[k]);
            if( by_ref(el) && ! s.addr ) {
                address(d); put(i64c(at)); put(0x7C); hold(I64, 0);
                address(s.slot); hold(I64, 1);
                copy(size_of(el));
                continue;
            }
            address(d);
            push(op.elements[k], el);
            put(access(store_of(el), at));
        }
        vars[op.dst] = Entry{ op.type, d };
    }

    void deref_op(deref_op_t op) override {
        if( by_ref(op.type) ) {
            const int d = make_slot(op.type);
            pointer(op.src, op.via_lea); hold(I64, 1);
            address(d); hold(I64, 0);
            copy(size_of(op.type));
            vars[op.dst] = Entry{ op.type, d };
            return;
        }
        if( op.via_lea && scalar_slot(var(op.src).type) ) get(var(op.src).slot, op.type);
        else { pointer(op.src, op.via_lea); put(access(load_of(op.type), 0)); }
        define(op.dst, op.type);
    }

    void store_op(store_op_t op) override {
        const Entry t = var(op.target);
        if(! op.value.literal ) {
            const Entry s = var(op.value.text);
            if( by_ref(s.type) && ! s.addr ) {
                address(s.slot); hold(I64, 1);
                address(t.slot); hold(I64, 0);
                copy(std::min(f->slots[t.slot].size, size_of(s.type)));
                return;
            }
        }
        push(op.value, t.type);
        set(t.slot, t.type);
    }

    void storep_op(storep_op_t op) override {
        if( by_ref(op.type) && ! op.value.literal ) {
            address(var(op.value.text).slot); hold(I64, 1);
            pointer(op.ptr, op.via_lea); hold(I64, 0);
            copy(size_of(op.type));
            return;
        }
        if( op.via_lea && scalar_slot(var(op.ptr).type) ) { push(op.value, op.type); set(var(op.ptr).slot, op.type); return; }
        pointer(op.ptr, op.via_lea);
        push(op.value, op.type);
        put(access(store_of(op.type), 0));
    }

    void str_op(str_op_t op) override {
        auto it = strings.find(op.bytes);
        if( it == strings.end() ) {
            it = strings.emplace(op.bytes, DATA + data.size()).first;
            data += op.bytes;
        }
        put(i64c(it->second));
        define(op.dst, make_ty(morgana_type::mptr));
    }

    void extract_op(extract_op_t op) override {
        const Entry s = var(op.src);
        const std::size_t at = layout(s.type.tuple, nullptr, op.index);
        if( by_ref(op.type) ) {
            const int d = make_slot(op.type);
            address(s.slot); put(i64c(at)); put(0x7C); hold(I64, 1);
            address(d); hold(I64, 0);
            copy(size_of(op.type));
            vars[op.dst] = Entry{ op.type, d };
            return;
        }
        address(s.slot);
        put(access(load_of(op.type), at));
        define(op.dst, op.type);
    }

    // ---------------------------------------------------------------- calls

    void call_op(call_op_t op) override {
        const std::string name = resolve(op.callee);
        if( name == "__wasm_heap_base" ) { item(Item::heap, ""); finish_call(op.dst, make_ty(morgana_type::mu64), op.ret, -1); return; }
        const auto found = signatures.find(name);
        if( found == signatures.end() ) throw std::runtime_error("codegen: " + name + " isn't in the program, and isn't an extern");
        const Signature& s = found->second;

        const int place = by_ref(op.ret) ? make_slot(op.ret) : -1;
        if( by_ref(s.ret) ) address(place >= 0 ? place : make_slot(s.ret));
        for( std::size_t k = 0; k < s.params.size(); k++ ) {
            if( k >= op.args.size() ) zero(s.params[k]);
            else push(op.args[k], by_ref(s.params[k]) ? make_ty(morgana_type::mptr) : s.params[k]);
        }
        if( auto b = builtins().find(name); b != builtins().end() ) put(b->second); else call(name);
        finish_call(op.dst, by_ref(s.ret) ? make_ty(morgana_type::mvoid) : s.ret, op.ret, place);
    }

    void call_indirect_op(call_indirect_op_t op) override {
        const Ty word = make_ty(morgana_type::mu64);
        const int place = by_ref(op.ret) ? make_slot(op.ret) : -1;
        std::size_t given = op.args.size();
        if( place >= 0 ) { address(place); given++; }
        for( std::size_t k = 0; k < op.args.size(); k++ ) {
            const Ty t = type_of_argument(op.args[k], k < op.types.size() ? op.types[k] : word);
            if( by_ref(t) ) push(op.args[k], make_ty(morgana_type::mptr));
            else { push(op.args[k], t); coerce(t, word); }
        }
        for( ; given < arity; given++ ) put(i64c(0));
        get(var(op.target).slot, make_ty(morgana_type::mptr));
        put(0xA7);
        item(Item::call, "");                           // through the table
        finish_call(op.dst, word, op.ret, place);
        if( by_ref(op.ret) ) put(0x1A);
    }

    void ret_op(ret_op_t op) override {
        if( sret ) {
            if( op.value.literal ) throw std::runtime_error("codegen: a tuple function can't return a literal");
            address(var(op.value.text).slot); hold(I64, 1);
            put(local(0x20, 0)); hold(I64, 0);
            copy(size_of(own.ret));
        }
        else if(! is_void(own.ret) ) { if( op.value.text.empty() ) zero(own.ret); else push(op.value, own.ret); }
        item(Item::ret, "");
    }

    void syscall_op(syscall_op_t) override {
        throw std::runtime_error("codegen: there is no kernel in the web for a `syscall!` (in " + f->name + ")");
    }

    // The memory isn't shared: there is only one thread, and an operation is always whole
    void atomic_op(atomic_op_t op) override {
        if( op.op == "fence" || op.op == "pause" ) return;
        const Ty ptr = make_ty(morgana_type::mptr);
        if( op.op == "store" ) { push(op.args[0], ptr); push(op.args[1], op.type); put(access(store_of(op.type), 0)); return; }
        push(op.args[0], ptr);
        put(access(load_of(op.type), 0));
        const int old = make_slot(op.type);
        set(old, op.type);
        if( op.op != "load" ) {
            const bool wide = vt(op.type) == I64;
            const std::uint8_t more = wide ? 0x12 : 0;
            push(op.args[0], ptr);
            if( op.op == "swap" ) push(op.args[1], op.type);
            else if( op.op == "cas" ) {
                push(op.args[2], op.type); get(old, op.type);
                get(old, op.type); push(op.args[1], op.type); put(wide ? 0x51 : 0x46);
                put(0x1B);
            }
            else {
                static const std::unordered_map<std::string, unsigned char> ops = { { "add", 0x6A }, { "sub", 0x6B }, { "and", 0x71 }, { "or", 0x72 }, { "xor", 0x73 } };
                get(old, op.type); push(op.args[1], op.type); put(ops.at(op.op) + more);
            }
            put(access(store_of(op.type), 0));
        }
        if(! op.dst.empty() ) vars[op.dst] = Entry{ op.type, old };
    }

    // ---------------------------------------------------------------- arithmetic

    static Ty f64() { return make_ty(morgana_type::mf64); }
    static Ty f32() { return make_ty(morgana_type::mf32); }

    // a f16 is calculated as a f32, that has more than the double of its bits: it's the same result
    void push_float(const Operand& o, const Ty& t) { push(o, t); if( t.kind == morgana_type::mf16 ) helper("#half_to_float"); }

    void float_op(const binary_op_t& op) {
        const bool half = op.operand.kind == morgana_type::mf16, one = op.operand.kind != morgana_type::mf64;
        if( op.op == "frem" ) {
            for( const auto* o : { &op.a, &op.b } ) { push_float(*o, op.operand); if( one ) put(0xBB); }
            helper("#fmod");
            if( one ) put(0xB6);
        } else {
            push_float(op.a, op.operand);
            push_float(op.b, op.operand);
            static const std::unordered_map<std::string, unsigned char> ops = {
                { "feq", 0x5B }, { "fne", 0x5C }, { "flt", 0x5D }, { "fgt", 0x5E }, { "fle", 0x5F }, { "fge", 0x60 },
                { "fadd", 0x92 }, { "fsub", 0x93 }, { "fmul", 0x94 }, { "fdiv", 0x95 },
            };
            const unsigned char o = ops.at(op.op);
            put(o + (one ? 0 : o < 0x70 ? 6 : 14));
        }
        if( is_comparison_op(op.op) ) { coerce(int_of(4, false), op.result); define(op.dst, op.result); return; }
        if( half ) { put(0xBB); helper("#double_to_half"); }
        define(op.dst, op.operand);
    }

    void binary_op(binary_op_t op) override {
        if( is_float_op(op.op) ) { float_op(op); return; }
        struct Row { unsigned char code; int sign; bool test; };     // sign: 1 with it, 0 without, -1 any
        static const std::unordered_map<std::string, Row> rows = {
            { "add", { 0x6A, -1, false } }, { "sub", { 0x6B, -1, false } }, { "mul", { 0x6C, -1, false } },
            { "sdiv", { 0x6D, 1, false } }, { "udiv", { 0x6E, 0, false } }, { "srem", { 0x6F, 1, false } }, { "urem", { 0x70, 0, false } },
            { "and", { 0x71, -1, false } }, { "or", { 0x72, -1, false } }, { "xor", { 0x73, -1, false } },
            { "shl", { 0x74, -1, false } }, { "sar", { 0x75, 1, false } }, { "shr", { 0x76, 0, false } },
            { "eq", { 0x46, -1, true } }, { "ne", { 0x47, -1, true } },
            { "slt", { 0x48, 1, true } }, { "ult", { 0x49, 0, true } }, { "sgt", { 0x4A, 1, true } }, { "ugt", { 0x4B, 0, true } },
            { "sle", { 0x4C, 1, true } }, { "ule", { 0x4D, 0, true } }, { "sge", { 0x4E, 1, true } }, { "uge", { 0x4F, 0, true } },
        };
        const auto it = rows.find(op.op);
        if( it == rows.end() ) throw std::runtime_error("codegen: unknown binary operation '" + op.op + "'");
        const Row& row = it->second;
        const Ty t = is_ptr(op.operand) || is_float(op.operand) ? int_of(size_of(op.operand), false) : op.operand;
        const Ty view = row.sign < 0 ? t : int_of(size_of(t), row.sign == 1);
        const bool wide = vt(t) == I64;
        push(op.a, view);
        push(op.b, view);
        put(row.code + (! wide ? 0 : row.test ? 0x0B : 0x12));
        if( row.test ) coerce(int_of(4, false), op.result);
        else { normal(t); coerce(t, op.result); }
        define(op.dst, op.result);
    }

    // 1 or 0 over there
    void truth(const std::string& name) {
        const Entry e = var(name);
        const Ty t = e.addr ? make_ty(morgana_type::mptr) : e.type;
        const Ty i = int_of(size_of(t), false);
        push(name, i);
        if( vt(i) == I64 ) { put(i64c(0)); put(0x52); }
    }

    void select_op(select_op_t op) override {
        push(op.a, op.type);
        push(op.b, op.type);
        truth(op.cond);
        put(0x1B);
        define(op.dst, op.type);
    }

    void cast_op(cast_op_t op) override {
        const Entry s = var(op.src);
        Ty from = s.addr ? make_ty(morgana_type::mptr) : op.from;
        if( from.kind == morgana_type::unknown ) from = s.type;
        const bool a = is_float(from), b = is_float(op.to), half = op.to.kind == morgana_type::mf16;
        if(! a && ! b ) { push(op.src, from); coerce(from, op.to); define(op.dst, op.to); return; }

        push_float(Operand{ op.src, false }, from);
        const bool one = a && from.kind != morgana_type::mf64;      // a f32 is on the stack
        if( a && b ) {
            if( half ) { if( from.kind != morgana_type::mf16 || true ) { if( one ) put(0xBB); helper("#double_to_half"); } }
            else if( one && op.to.kind == morgana_type::mf64 ) put(0xBB);
            else if(! one && op.to.kind == morgana_type::mf32 ) put(0xB6);
        } else if( b ) {
            const bool wide = vt(from) == I64, sign = is_signed(from.kind), single = op.to.kind == morgana_type::mf32;
            put((single ? 0xB2 : 0xB7) + (wide ? 2 : 0) + (sign ? 0 : 1));
            if( half ) helper("#double_to_half");
        } else {
            const bool wide = vt(op.to) == I64, sign = is_signed(op.to.kind);
            Bytes how("\xFC");
            how += static_cast<char>((wide ? 4 : 0) + (one ? 0 : 2) + (sign ? 0 : 1));
            put(how);
            normal(op.to);
        }
        define(op.dst, op.to);
    }

    void label_op(label_op_t op) override { item(Item::label, op.name); }
    void br_op(br_op_t op) override { item(Item::jump, op.target); }
    void branch_op(branch_op_t op) override { truth(op.cond); item(Item::test, op.target, op.nonzero); }

    [[noreturn]] void no_hardware() const { throw std::runtime_error("codegen: there are no registers of the hardware in the web (in " + f->name + ")"); }
    void loc_load_op(loc_load_op_t) override { no_hardware(); }
    void loc_store_op(loc_store_op_t) override { no_hardware(); }
    void loc_get_op(loc_get_op_t) override { no_hardware(); }
    void loc_set_op(loc_set_op_t) override { no_hardware(); }

    // ---------------------------------------------------------------- the functions that aren't an instruction

private:
    std::unordered_set<std::string> helpers;
    void helper(const std::string& name) { helpers.insert(name); call(name); }

    // Written by hand: `g` and `s` are a local that is read and written
    static Function made(const std::string& name) {
        Function h;
        h.name = name;
        auto g = [](int i) { return local(0x20, i); };
        auto s = [](int i) { return local(0x21, i); };
        auto locals = [](std::initializer_list<std::pair<int, VT>> l) { Bytes b; uleb(b, l.size()); for( auto [n, t] : l ) { uleb(b, n); b += static_cast<char>(t); } return b; };
        const Bytes END("\x0B"), IF("\x04\x40"), LOOP("\x03\x40"), BLOCK("\x02\x40"), RETURN("\x0F");
        auto op = [](std::initializer_list<int> l) { Bytes b; for( int o : l ) b += static_cast<char>(o); return b; };

        if( name == "#fmod" ) {
            // 0 a, 1 b, 2 r, 3 y, 4 t. Every subtraction is exact: t <= r < 2t
            h.params = { F64, F64 }; h.result = F64;
            h.ready = locals({ { 3, F64 } })
                + g(0) + op({ 0x99 }) + s(2) + g(1) + op({ 0x99 }) + s(3)
                // not a number: a is infinite, b is 0, or one of them already isn't
                + g(2) + f64c(0x7FF0000000000000ULL) + op({ 0x63 }) + g(3) + f64c(0) + op({ 0x64, 0x71, 0x45 }) + IF + f64c(0x7FF8000000000000ULL) + RETURN + END
                + g(3) + s(4)
                + BLOCK + LOOP + g(4) + g(2) + f64c(0x3FE0000000000000ULL) + op({ 0xA2, 0x65, 0x45, 0x0D, 1 }) + g(4) + g(4) + op({ 0xA0 }) + s(4) + op({ 0x0C, 0 }) + END + END
                + LOOP + g(2) + g(4) + op({ 0x66 }) + IF + g(2) + g(4) + op({ 0xA1 }) + s(2) + END
                + g(4) + g(3) + op({ 0x64 }) + IF + g(4) + f64c(0x3FE0000000000000ULL) + op({ 0xA2 }) + s(4) + op({ 0x0C, 1 }) + END + END
                + g(2) + g(0) + op({ 0xA6 }) + END;                     // with the sign of a
        }
        else if( name == "#half_to_float" ) {
            h.params = { I32 }; h.result = F32;
            h.ready = locals({ { 1, I32 } })
                + g(0) + i32c(0x7FFF) + op({ 0x71 }) + i32c(13) + op({ 0x74, 0xBE }) + f32c(0x77800000) + op({ 0x94, 0xBC }) + s(1)
                + g(0) + i32c(0x7C00) + op({ 0x71 }) + i32c(0x7C00) + op({ 0x46 }) + IF + g(1) + i32c(0x7F800000) + op({ 0x72 }) + s(1) + END
                + g(1) + g(0) + i32c(0x8000) + op({ 0x71 }) + i32c(16) + op({ 0x74, 0x72, 0xBE }) + END;
        }
        else if( name == "#double_to_half" ) {
            // To a f32 that keeps in its last bit if something was lost (the second rounding is then the right one), and to
            // the half as in the FP16 library. 0 x, 1 w, 2 twice, 3 bias, 4 bits, 5 single
            h.params = { F64 }; h.result = I32;
            h.ready = locals({ { 4, I32 }, { 1, F32 } })
                + g(0) + op({ 0xB6 }) + s(5) + g(5) + op({ 0xBC }) + s(1)
                + g(5) + op({ 0xBB }) + g(0) + op({ 0x62 }) + g(0) + g(0) + op({ 0x61, 0x71 }) + g(1) + i32c(0x7FFFFFFF) + op({ 0x71 }) + i32c(0x7F800000) + op({ 0x47, 0x71 }) + IF
                +   g(5) + op({ 0xBB, 0x99 }) + g(0) + op({ 0x99, 0x64 }) + IF + g(1) + i32c(1) + op({ 0x6B }) + s(1) + END
                +   g(1) + i32c(1) + op({ 0x72 }) + s(1) + END
                + g(1) + g(1) + op({ 0x6A }) + s(2)
                + g(2) + i32c(static_cast<std::int32_t>(0xFF000000)) + op({ 0x71 }) + s(3)
                + g(3) + i32c(0x71000000) + op({ 0x49 }) + IF + i32c(0x71000000) + s(3) + END
                + g(3) + i32c(1) + op({ 0x76 }) + i32c(0x07800000) + op({ 0x6A, 0xBE })
                + g(1) + op({ 0xBE, 0x8B }) + f32c(0x77800000) + op({ 0x94 }) + f32c(0x08800000) + op({ 0x94, 0x92, 0xBC }) + s(4)
                + g(1) + i32c(16) + op({ 0x76 }) + i32c(0x8000) + op({ 0x71 })
                + i32c(0x7E00)
                + g(4) + i32c(13) + op({ 0x76 }) + i32c(0x7C00) + op({ 0x71 }) + g(4) + i32c(0x0FFF) + op({ 0x71, 0x6A })
                + g(2) + i32c(static_cast<std::int32_t>(0xFF000000)) + op({ 0x4B, 0x1B, 0x72 }) + END;
        }
        return h;
    }

    // ---------------------------------------------------------------- from jumps to blocks

    struct Shape {
        struct Node {
            Bytes code;
            enum End { leaves, goes, asks } end = leaves;
            int yes = -1, no = -1;
            std::vector<int> preds, children;
            int order = -1, dominator = -1, entries = 0;
            bool head = false;
        };
        std::vector<Node> nodes;
        std::vector<int> order;
        std::size_t place = 0;                                  // the local of the loop with a `br_table`
        struct Inside { int node; bool loop; };                 // node -1: an `if`
        std::vector<Inside> inside;
        Bytes out;

        void rank() {
            std::vector<std::pair<int, int>> stack{ { 0, 0 } };
            std::vector<char> seen(nodes.size(), 0);
            seen[0] = 1;
            while(! stack.empty() ) {
                auto& [n, k] = stack.back();
                const int next = k == 0 ? nodes[n].no : k == 1 ? nodes[n].yes : -2;
                if( next == -2 ) { order.push_back(n); stack.pop_back(); continue; }
                k++;
                if( next >= 0 && ! seen[next] ) { seen[next] = 1; stack.push_back({ next, 0 }); }
            }
            std::reverse(order.begin(), order.end());
            for( std::size_t i = 0; i < order.size(); i++ ) nodes[order[i]].order = static_cast<int>(i);
            for( int n : order ) for( int t : { nodes[n].yes, nodes[n].no } ) if( t >= 0 ) nodes[t].preds.push_back(n);
        }
        // Cooper, Harvey and Kennedy
        void dominate() {
            nodes[0].dominator = 0;
            for( bool changed = true; changed; ) {
                changed = false;
                for( int n : order ) {
                    if( n == 0 ) continue;
                    int best = -1;
                    for( int p : nodes[n].preds ) {
                        if( nodes[p].dominator < 0 ) continue;
                        if( best < 0 ) { best = p; continue; }
                        int a = p, b = best;
                        while( a != b ) {
                            while( nodes[a].order > nodes[b].order ) a = nodes[a].dominator;
                            while( nodes[b].order > nodes[a].order ) b = nodes[b].dominator;
                        }
                        best = a;
                    }
                    if( nodes[n].dominator != best ) { nodes[n].dominator = best; changed = true; }
                }
            }
        }
        bool dominates(int a, int b) const { while( nodes[b].order > nodes[a].order ) b = nodes[b].dominator; return a == b; }

        bool back(int from, int to) const { return nodes[to].order <= nodes[from].order; }

        Bytes run() {
            rank();
            dominate();
            for( int n : order ) for( int t : { nodes[n].yes, nodes[n].no } ) {
                if( t < 0 ) continue;
                if(! back(n, t) ) nodes[t].entries++;
                else if( dominates(t, n) ) nodes[t].head = true;
                else return table();
            }
            for( int n : order ) if( n != 0 ) nodes[nodes[n].dominator].children.push_back(n);      // in the order of the graph
            tree(0);
            return out;
        }

        int depth(int node, bool loop) const {
            for( std::size_t i = inside.size(); i-- > 0; ) if( inside[i].node == node && inside[i].loop == loop ) return static_cast<int>(inside.size() - 1 - i);
            throw std::runtime_error("codegen: wasm: a jump out of its place");
        }
        bool by_name(int from, int to) const { return back(from, to) || nodes[to].entries > 1; }
        void go(int from, int to) {
            if( by_name(from, to) ) { out += '\x0C'; uleb(out, depth(to, back(from, to))); }
            else tree(to);
        }
        void tree(int n) {
            std::vector<int> later;         // the ones with many ways in, that this one is before of: after a block
            for( int c : nodes[n].children ) if( nodes[c].entries > 1 ) later.push_back(c);
            if( nodes[n].head ) { out += "\x03\x40"; inside.push_back({ n, true }); }
            for( std::size_t i = later.size(); i-- > 0; ) { out += "\x02\x40"; inside.push_back({ later[i], false }); }
            body(n);
            for( int l : later ) { inside.pop_back(); out += '\x0B'; tree(l); }
            if( nodes[n].head ) { inside.pop_back(); out += '\x0B'; }
        }
        void body(int n) {
            out += nodes[n].code;
            if( nodes[n].end == Node::leaves ) return;
            if( nodes[n].end == Node::goes ) { go(n, nodes[n].yes); return; }
            const int yes = nodes[n].yes, no = nodes[n].no;
            if( yes == no )           { out += '\x1A'; go(n, yes); return; }
            if( by_name(n, yes) )     { out += '\x0D'; uleb(out, depth(yes, back(n, yes))); go(n, no); return; }
            if( by_name(n, no) )      { out += "\x45\x0D"; uleb(out, depth(no, back(n, no))); go(n, yes); return; }
            out += "\x04\x40";
            inside.push_back({ -1, false });
            tree(yes);
            out += '\x05';
            tree(no);
            inside.pop_back();
            out += "\x0B";
            out += '\0';
        }
        // A loop that somebody jumps to the middle of: all the nodes are in one loop, and a local says which is the next
        Bytes table() {
            const std::size_t n = order.size();
            Bytes r = "\x03\x40";
            for( std::size_t i = 0; i < n; i++ ) r += "\x02\x40";
            r += local(0x20, place) + "\x0E";
            uleb(r, n - 1);
            for( std::size_t i = 0; i < n; i++ ) uleb(r, i);
            for( std::size_t i = 0; i < n; i++ ) {
                const Node& a = nodes[order[i]];
                const std::uint64_t up = n - 1 - i;
                r += "\x0B" + a.code;
                if( a.end == Node::asks ) {
                    r += "\x04\x40" + i32c(nodes[a.yes].order) + local(0x21, place) + "\x05" + i32c(nodes[a.no].order) + local(0x21, place) + "\x0B";
                } else if( a.end == Node::goes ) r += i32c(nodes[a.yes].order) + local(0x21, place);
                if( a.end != Node::leaves ) { r += '\x0C'; uleb(r, up); }
            }
            return r + "\x0B";
        }
    };

    // ---------------------------------------------------------------- the module

    std::unordered_map<std::string, std::size_t> index, table_index;
    std::map<Bytes, std::size_t> types;
    std::vector<Bytes> type_list;
    std::uint64_t heap = 0;

    std::size_t type_index(const std::vector<VT>& params, VT result) {
        Bytes b("\x60");
        uleb(b, params.size());
        for( VT p : params ) b += static_cast<char>(p);
        uleb(b, result != NONE);
        if( result != NONE ) b += static_cast<char>(result);
        auto [it, fresh] = types.try_emplace(b, type_list.size());
        if( fresh ) type_list.push_back(b);
        return it->second;
    }

    Bytes encode(Function& fn) {
        if(! fn.ready.empty() ) return fn.ready;
        auto& slots = fn.slots;

        // what is only made to be used right after stays on the stack
        std::vector<Item> items;
        items.reserve(fn.items.size());
        for( auto& i : fn.items ) {
            if( i.kind == Item::get && ! items.empty() && items.back().kind == Item::set && items.back().slot == i.slot ) {
                const Slot& s = slots[i.slot];
                if(! s.memory && s.gets == 1 && s.sets == 1 && s.local < 0 ) { items.pop_back(); continue; }
            }
            items.push_back(i);
        }

        // the frame
        std::size_t frame = 0;
        std::vector<char> read(slots.size(), 0), used(slots.size(), 0);
        for( const auto& i : items ) if( i.slot >= 0 && (i.kind == Item::get || i.kind == Item::set || i.kind == Item::address) ) { used[i.slot] = 1; if( i.kind == Item::get ) read[i.slot] = 1; }
        for( std::size_t k = 0; k < slots.size(); k++ ) if( slots[k].memory && (used[k] || slots[k].local >= 0) ) { frame = align_up(frame, slots[k].align); slots[k].at = frame; frame += std::max<std::size_t>(slots[k].size, 1); }
        frame = align_up(frame, 16);

        // the locals: the arguments, and then the others by type
        std::map<int, std::vector<std::size_t>> by_type;
        for( std::size_t k = 0; k < slots.size(); k++ ) if(! slots[k].memory && slots[k].local < 0 && read[k] ) by_type[slots[k].kind].push_back(k);
        std::size_t next = fn.params.size();
        Bytes groups;
        std::size_t ngroups = 0;
        auto group = [&](std::size_t n, VT t) { uleb(groups, n); groups += static_cast<char>(t); ngroups++; };
        for( auto& [t, list] : by_type ) { for( std::size_t k : list ) slots[k].local = static_cast<int>(next++); group(list.size(), static_cast<VT>(t)); }
        const std::size_t scratch = next, base = scratch + 5, place = base + 1;
        group(2, I64); group(1, I32); group(1, F32); group(1, F64); group(1, I64); group(1, I32);
        auto scratch_of = [&](VT t, int which) { return scratch + (t == I64 ? which : t == I32 ? 2 : t == F32 ? 3 : 4); };

        Shape shape;
        shape.place = place;
        std::unordered_map<std::string, int> at;
        shape.nodes.emplace_back();
        Bytes* code = &shape.nodes.back().code;
        bool open = true;
        struct Jump { int node; bool yes; std::string to; };
        std::vector<Jump> jumps;
        auto fresh = [&] { shape.nodes.emplace_back(); code = &shape.nodes.back().code; open = true; return static_cast<int>(shape.nodes.size()) - 1; };
        auto last = [&] { return static_cast<int>(shape.nodes.size()) - 1; };

        if( frame ) *code += Bytes("\x23\x00", 2) + i64c(frame) + "\x7D" + local(0x22, base) + Bytes("\x24\x00", 2);
        for( const auto& s : slots )                                    // an argument that somebody takes the address of
            if( s.memory && s.local >= 0 ) *code += local(0x20, base) + local(0x20, s.local) + access(store_of(s.type), s.at);

        for( const auto& i : items ) {
            if(! open && i.kind != Item::label ) { fresh(); }           // nobody comes here: it goes away with the graph
            switch( i.kind ) {
                case Item::raw:         *code += i.bytes; break;
                case Item::get:
                    if( slots[i.slot].memory ) *code += local(0x20, base) + access(i.op, slots[i.slot].at);
                    else *code += local(0x20, slots[i.slot].local);
                    break;
                case Item::set:
                    if( slots[i.slot].memory ) *code += local(0x21, scratch_of(i.type, 0)) + local(0x20, base) + local(0x20, scratch_of(i.type, 0)) + access(i.op, slots[i.slot].at);
                    else if( slots[i.slot].local < 0 ) *code += '\x1A';
                    else *code += local(0x21, slots[i.slot].local);
                    break;
                case Item::address:     *code += local(0x20, base); if( slots[i.slot].at ) *code += i64c(slots[i.slot].at) + "\x7C"; break;
                case Item::frame:       break;
                case Item::scratch_get: *code += local(0x20, scratch_of(i.type, i.slot)); break;
                case Item::scratch_set: *code += local(0x21, scratch_of(i.type, i.slot)); break;
                case Item::heap:        *code += i64c(heap); break;
                case Item::function:    *code += i64c(table_index.at(i.bytes)); break;
                case Item::call:
                    if( i.bytes.empty() ) { *code += '\x11'; uleb(*code, type_index(std::vector<VT>(arity, I64), I64)); *code += '\0'; }
                    else { *code += '\x10'; uleb(*code, index.at(i.bytes)); }
                    break;
                case Item::label: {
                    const int from = last();
                    const bool falls = open;
                    const int n = fresh();
                    if( falls ) { shape.nodes[from].end = Shape::Node::goes; shape.nodes[from].yes = n; }
                    at[i.bytes] = n;
                    break;
                }
                case Item::jump:
                    shape.nodes.back().end = Shape::Node::goes;
                    jumps.push_back({ last(), true, i.bytes });
                    open = false;
                    break;
                case Item::test: {
                    const int from = last();
                    shape.nodes[from].end = Shape::Node::asks;
                    jumps.push_back({ from, i.nonzero, i.bytes });
                    const int n = fresh();
                    (i.nonzero ? shape.nodes[from].no : shape.nodes[from].yes) = n;
                    break;
                }
                case Item::ret:
                    if( frame ) *code += local(0x20, base) + i64c(frame) + "\x7C" + Bytes("\x24\x00", 2);
                    *code += '\x0F';
                    open = false;
                    break;
            }
        }
        for( const auto& j : jumps ) {
            const auto to = at.find(j.to);
            if( to == at.end() ) throw std::runtime_error("codegen: unknown label '" + j.to + "' in " + fn.name);
            (j.yes ? shape.nodes[j.node].yes : shape.nodes[j.node].no) = to->second;
        }

        Bytes body;
        uleb(body, ngroups);
        return body + groups + shape.run() + Bytes("\x00\x0B", 2);
    }

    // The one of the table for `name`: every argument is an i64, and what it gives too
    Function thunk(const std::string& name) {
        const Signature& s = signatures.at(name);
        Function t;
        t.name = name + " (table)";
        t.params.assign(arity, I64);
        t.result = I64;
        const Ty word = int_of(8, false);
        f = &t;
        std::size_t k = 0;
        if( by_ref(s.ret) ) put(local(0x20, k++));
        for( const auto& p : s.params ) { put(local(0x20, k++)); if(! by_ref(p) ) coerce(word, p); }
        if( auto b = builtins().find(name); b != builtins().end() ) put(b->second); else call(name);
        if( by_ref(s.ret) || is_void(s.ret) ) put(i64c(0)); else coerce(s.ret, word);
        item(Item::ret, "");
        f = nullptr;
        return t;
    }

    static void section(Bytes& to, unsigned char id, const Bytes& content) { to += static_cast<char>(id); uleb(to, content.size()); to += content; }

public:
    void finish() override {
        // what is used, from the entry and the exported ones
        std::vector<std::string> imports, defined, tabled, waiting;
        std::unordered_set<std::string> seen;
        for( const auto& fn : functions ) if( fn.exported ) waiting.push_back(fn.name);
        auto need = [&](const std::string& n) { if( seen.insert(n).second ) waiting.push_back(n); };
        for( const auto& n : waiting ) seen.insert(n);
        while(! waiting.empty() ) {
            const std::string n = waiting.back();
            waiting.pop_back();
            if( n[0] == '#' && ! known.count(n) ) { known[n] = functions.size(); functions.push_back(made(n)); }
            const auto it = known.find(n);
            if( it == known.end() ) {
                if(! signatures.count(n) ) throw std::runtime_error("codegen: " + n + " isn't in the program, and isn't an extern");
                imports.push_back(n);
                continue;
            }
            defined.push_back(n);
            for( const auto& u : functions[it->second].uses ) need(u);
            for( const auto& u : functions[it->second].tabled ) {
                if( table_index.count(u) ) continue;
                if(! signatures.count(u) ) throw std::runtime_error("codegen: " + u + " isn't in the program, and isn't an extern");
                tabled.push_back(u);
                table_index[u] = tabled.size();                         // 0 is a null pointer
                if(! builtins().count(u) ) need(u);
            }
        }
        // the order of the program, so that the same program gives the same bytes
        std::sort(imports.begin(), imports.end());
        std::sort(defined.begin(), defined.end(), [&](const auto& a, const auto& b) { return known[a] < known[b]; });
        std::vector<Function> thunks;
        for( const auto& n : tabled ) thunks.push_back(thunk(n));

        for( const auto& n : imports ) { const std::size_t i = index.size(); index[n] = i; }
        for( const auto& n : defined ) { const std::size_t i = index.size(); index[n] = i; }
        const std::size_t first_thunk = index.size();
        heap = align_up(DATA + data.size(), 16);

        Bytes imported, declared, code, exported, elements, names;
        uleb(imported, imports.size());
        for( const auto& n : imports ) {
            const Signature& s = signatures.at(n);
            text(imported, "env"); text(imported, n);
            imported += '\0';
            uleb(imported, type_index(kinds(s), result_of(s)));
        }
        std::vector<Function*> all;
        for( const auto& n : defined ) all.push_back(&functions[known[n]]);
        for( auto& t : thunks ) all.push_back(&t);
        uleb(declared, all.size());
        uleb(code, all.size());
        for( auto* fn : all ) {
            uleb(declared, type_index(fn->params, fn->result));
            const Bytes body = encode(*fn);
            uleb(code, body.size());
            code += body;
        }

        std::vector<std::string> given;
        for( const auto& n : defined ) if( functions[known[n]].exported ) given.push_back(n);
        uleb(exported, given.size() + 2);
        text(exported, "memory"); exported += '\x02'; uleb(exported, 0);
        text(exported, "table");  exported += '\x01'; uleb(exported, 0);
        for( const auto& n : given ) { text(exported, n); exported += '\0'; uleb(exported, index[n]); }

        uleb(elements, 1); uleb(elements, 0); elements += i32c(1) + "\x0B";
        uleb(elements, thunks.size());
        for( std::size_t k = 0; k < thunks.size(); k++ ) uleb(elements, first_thunk + k);

        Bytes module("\0asm\1\0\0\0", 8), part;
        uleb(part, type_list.size());
        for( const auto& t : type_list ) part += t;
        section(module, 1, part);
        if(! imports.empty() ) section(module, 2, imported);
        section(module, 3, declared);
        part = Bytes("\x01\x70\x00", 3); uleb(part, thunks.size() + 1);
        section(module, 4, part);
        part = Bytes("\x01\x04", 2); uleb(part, heap / 65536 + 16);      // 0x04: addresses of 64 bits
        section(module, 5, part);
        part = Bytes("\x01\x7E\x01", 3) + i64c(DATA) + "\x0B";           // the top of the stack
        section(module, 6, part);
        section(module, 7, exported);
        if(! thunks.empty() ) section(module, 9, elements);
        section(module, 10, code);
        if(! data.empty() ) {
            part = Bytes("\x01\x00", 2) + i64c(DATA) + "\x0B";
            text(part, data);
            section(module, 11, part);
        }
        // the names of the functions, for the errors and the tools of the browser
        uleb(names, index.size() + thunks.size());
        std::vector<std::string> ordered(index.size());
        for( const auto& [n, i] : index ) ordered[i] = n;
        for( const auto& t : thunks ) ordered.push_back(t.name);
        for( std::size_t i = 0; i < ordered.size(); i++ ) { uleb(names, i); text(names, ordered[i]); }
        part.clear();
        text(part, "name");
        section(part, 1, names);
        section(module, 0, part);

        std::fwrite(module.data(), 1, module.size(), output);
    }
}; 

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>

#include "src/codegen/interface.hpp"
#include "libs.hpp"
#include "samar.hpp"
#include "wasm64-web/runtime.hpp"

/*
 * asmgen.hpp already wrote the module, so there is nothing to assemble or to link. What is here:
 *
 *   program.wasm   the module
 *   carla.js       what it imports from the machine: the console, the time, the files (runtime.hpp)
 *   index.html     all of it in one file, that opens with two clicks: a page can't read another file without a server
 *
 * `libs: "shared:name"` is ./libs/name.js, or ~/.carla/shared/name.js: JavaScript that gives the `extern`s of the
 * program, with `carla.give({ name(...) { ... } })`. A ./web/index.html of the project takes the place of ours:
 * `<!-- carla -->` is where the program goes.
 */
class wasm64_web_behaviour : public behaviour_interface_methods {
public:
    bool supports_libs() const override { return true; }

    void build(char*, std::filesystem::path path, std::string output, std::string) override {
        if( output != "native-bin" ) build_fail("wasm64-web only makes native-bin: the page of a program");
        namespace fs = std::filesystem;
        const std::string module = read(path / "asm.s");
        write(path / "program.wasm", module);
        fs::remove(path / "asm.s");

        std::string script = WASM64_WEB_RUNTIME;
        for( const auto& lib : libs ) script += "\n// " + lib.name + "\n" + read(library(lib.name)) + "\n";
        write(path / "carla.js", script);

        std::string page = WASM64_WEB_PAGE;
        const fs::path own = fs::current_path() / "web" / "index.html";
        if( fs::is_regular_file(own) ) page = read(own);
        const std::string mark = "<!-- carla -->";
        const auto at = page.find(mark);
        if( at == std::string::npos ) build_fail(own.string() + " doesn't have the line `" + mark + "`, where the program goes");
        page.replace(at, mark.size(), "<script>\n" + closed(script) + "</script>\n<script>carla.start(carla.bytes(\"" + base64(module) + "\"));</script>");
        write(path / "index.html", page);
    }

private:
    static std::string read(const std::filesystem::path& p) {
        std::ifstream f(p, std::ios::binary);
        if(! f ) throw std::runtime_error("can't read " + p.string());
        return { std::istreambuf_iterator<char>(f), {} };
    }
    static void write(const std::filesystem::path& p, const std::string& s) {
        std::ofstream f(p, std::ios::binary);
        f.write(s.data(), static_cast<std::streamsize>(s.size()));
        if(! f ) throw std::runtime_error("can't write " + p.string());
    }

    std::filesystem::path library(const std::string& name) const {
        namespace fs = std::filesystem;
        const fs::path here = fs::current_path() / "libs" / (name + ".js");
        if( fs::is_regular_file(here) ) return here;
        if( const char* home = std::getenv("HOME") ) {
            const fs::path shared = fs::path(home) / ".carla" / "shared" / (name + ".js");
            if( fs::is_regular_file(shared) ) return shared;
        }
        throw std::runtime_error("the library `" + name + "` has no " + here.string() + ": in the web, a library is a file of JavaScript");
    }

    // A `</script>` in a text of the script would end it
    static std::string closed(std::string s) {
        for( std::size_t at = 0; (at = s.find("</script", at)) != std::string::npos; at += 9 ) s.replace(at, 2, "<\\/");
        return s;
    }

    static std::string base64(const std::string& s) {
        static const char* digits = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        std::string r;
        r.reserve(s.size() * 4 / 3 + 4);
        for( std::size_t i = 0; i < s.size(); i += 3 ) {
            const std::size_t left = s.size() - i;
            auto byte = [&](std::size_t k) { return k < left ? static_cast<unsigned>(static_cast<unsigned char>(s[i + k])) : 0u; };
            const unsigned v = byte(0) << 16 | byte(1) << 8 | byte(2);
            r += digits[v >> 18];
            r += digits[v >> 12 & 63];
            r += left > 1 ? digits[v >> 6 & 63] : '=';
            r += left > 2 ? digits[v & 63] : '=';
        }
        return r;
    }
};  

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <optional>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "src/codegen/interface.hpp"
#include "src/codegen/passes.hpp"
#include "llvm/boards.hpp"

/*
 * Emits textual LLVM IR (opaque pointers `ptr`) compatible with LLVM 15+ (`llc`).
 * The machine is the `--larch` of the build (`<arch>-<os>`, see `larch_t`), the host when there is none.
 * Data layout of Morgana's side (the same on every 64-bit larch):
 *   - int, uint, and ptr are 64-bit (i64 / ptr);
 *   - tuples map to LLVM struct types `{ ... }` with natural alignment;
 *   - tuple return values use `sret(<tuple_ty>)` in the first parameter;
 *   - tuple arguments are passed by pointer (`ptr`) and copied by the callee;
 *   - integers of more than 64 bits are an iN of LLVM, passed and returned like a tuple. Inside a
 *     tuple they are an array of words: LLVM would align an i128 to 16 bytes, and Morgana to 8;
 *   - floats are kept as the integer with their bits (f64: i64) and only are a `double`, `float` or
 *     `half` in signatures and operations.
 */
// fmod(x, y) of C, exact, by the bits of the doubles: musl's algorithm, as IR (clang -O2 of it),
// so `frem` needs no libm on the larches without x87. Tested against glibc's fmod (2M pairs).
inline constexpr const char* FMOD_IR = R"IR(
define internal double @__carla_fmod(double %0, double %1) {
  %3 = bitcast double %0 to i64
  %4 = lshr i64 %3, 52
  %5 = trunc nuw nsw i64 %4 to i32
  %6 = and i32 %5, 2047
  %7 = bitcast double %1 to i64
  %8 = lshr i64 %7, 52
  %9 = trunc nuw nsw i64 %8 to i32
  %10 = and i32 %9, 2047
  %11 = and i64 %3, -9223372036854775808
  %12 = shl i64 %7, 1
  %13 = icmp eq i64 %12, 0
  br i1 %13, label %20, label %14

14:                                               ; preds = %2
  %15 = tail call double @llvm.fabs.f64(double %1)
  %16 = bitcast double %15 to i64
  %17 = icmp samesign ugt i64 %16, 9218868437227405312
  %18 = icmp eq i32 %6, 2047
  %19 = select i1 %17, i1 true, i1 %18
  br i1 %19, label %20, label %23

20:                                               ; preds = %14, %2
  %21 = fmul double %0, %1
  %22 = fdiv double %21, %21
  br label %123

23:                                               ; preds = %14
  %24 = shl i64 %3, 1
  %25 = icmp ugt i64 %24, %12
  br i1 %25, label %30, label %26

26:                                               ; preds = %23
  %27 = icmp eq i64 %24, %12
  %28 = fmul double %0, 0.000000e+00
  %29 = select i1 %27, double %28, double %0
  br label %123

30:                                               ; preds = %23
  %31 = icmp eq i32 %6, 0
  br i1 %31, label %32, label %46

32:                                               ; preds = %30
  %33 = shl i64 %3, 12
  %34 = icmp sgt i64 %33, -1
  br i1 %34, label %35, label %41

35:                                               ; preds = %32, %35
  %36 = phi i64 [ %39, %35 ], [ %33, %32 ]
  %37 = phi i32 [ %38, %35 ], [ 0, %32 ]
  %38 = add nsw i32 %37, -1
  %39 = shl nuw i64 %36, 1
  %40 = icmp sgt i64 %39, -1
  br i1 %40, label %35, label %41

41:                                               ; preds = %35, %32
  %42 = phi i32 [ 0, %32 ], [ %38, %35 ]
  %43 = sub i32 1, %42
  %44 = zext nneg i32 %43 to i64
  %45 = shl i64 %3, %44
  br label %49

46:                                               ; preds = %30
  %47 = and i64 %3, 4503599627370495
  %48 = or disjoint i64 %47, 4503599627370496
  br label %49

49:                                               ; preds = %46, %41
  %50 = phi i32 [ %6, %46 ], [ %42, %41 ]
  %51 = phi i64 [ %48, %46 ], [ %45, %41 ]
  %52 = icmp eq i32 %10, 0
  br i1 %52, label %53, label %67

53:                                               ; preds = %49
  %54 = shl i64 %7, 12
  %55 = icmp sgt i64 %54, -1
  br i1 %55, label %56, label %62

56:                                               ; preds = %53, %56
  %57 = phi i64 [ %60, %56 ], [ %54, %53 ]
  %58 = phi i32 [ %59, %56 ], [ 0, %53 ]
  %59 = add nsw i32 %58, -1
  %60 = shl nuw i64 %57, 1
  %61 = icmp sgt i64 %60, -1
  br i1 %61, label %56, label %62

62:                                               ; preds = %56, %53
  %63 = phi i32 [ 0, %53 ], [ %59, %56 ]
  %64 = sub i32 1, %63
  %65 = zext nneg i32 %64 to i64
  %66 = shl i64 %7, %65
  br label %70

67:                                               ; preds = %49
  %68 = and i64 %7, 4503599627370495
  %69 = or disjoint i64 %68, 4503599627370496
  br label %70

70:                                               ; preds = %67, %62
  %71 = phi i64 [ %69, %67 ], [ %66, %62 ]
  %72 = phi i32 [ %10, %67 ], [ %63, %62 ]
  %73 = icmp sgt i32 %50, %72
  br i1 %73, label %74, label %88

74:                                               ; preds = %70, %83
  %75 = phi i64 [ %85, %83 ], [ %51, %70 ]
  %76 = phi i32 [ %86, %83 ], [ %50, %70 ]
  %77 = sub i64 %75, %71
  %78 = icmp sgt i64 %77, -1
  br i1 %78, label %79, label %83

79:                                               ; preds = %74
  %80 = icmp eq i64 %77, 0
  br i1 %80, label %81, label %83

81:                                               ; preds = %79
  %82 = fmul double %0, 0.000000e+00
  br label %123

83:                                               ; preds = %79, %74
  %84 = phi i64 [ %75, %74 ], [ %77, %79 ]
  %85 = shl i64 %84, 1
  %86 = add nsw i32 %76, -1
  %87 = icmp sgt i32 %86, %72
  br i1 %87, label %74, label %88

88:                                               ; preds = %83, %70
  %89 = phi i32 [ %50, %70 ], [ %72, %83 ]
  %90 = phi i64 [ %51, %70 ], [ %85, %83 ]
  %91 = sub i64 %90, %71
  %92 = icmp sgt i64 %91, -1
  br i1 %92, label %93, label %97

93:                                               ; preds = %88
  %94 = icmp eq i64 %91, 0
  br i1 %94, label %95, label %97

95:                                               ; preds = %93
  %96 = fmul double %0, 0.000000e+00
  br label %123

97:                                               ; preds = %93, %88
  %98 = phi i64 [ %90, %88 ], [ %91, %93 ]
  %99 = icmp ult i64 %98, 4503599627370496
  br i1 %99, label %100, label %106

100:                                              ; preds = %97, %100
  %101 = phi i64 [ %103, %100 ], [ %98, %97 ]
  %102 = phi i32 [ %104, %100 ], [ %89, %97 ]
  %103 = shl nuw nsw i64 %101, 1
  %104 = add nsw i32 %102, -1
  %105 = icmp samesign ult i64 %101, 2251799813685248
  br i1 %105, label %100, label %106

106:                                              ; preds = %100, %97
  %107 = phi i32 [ %89, %97 ], [ %104, %100 ]
  %108 = phi i64 [ %98, %97 ], [ %103, %100 ]
  %109 = icmp sgt i32 %107, 0
  br i1 %109, label %110, label %115

110:                                              ; preds = %106
  %111 = add i64 %108, -4503599627370496
  %112 = zext nneg i32 %107 to i64
  %113 = shl i64 %112, 52
  %114 = or i64 %111, %113
  br label %119

115:                                              ; preds = %106
  %116 = sub i32 1, %107
  %117 = zext nneg i32 %116 to i64
  %118 = lshr i64 %108, %117
  br label %119

119:                                              ; preds = %115, %110
  %120 = phi i64 [ %114, %110 ], [ %118, %115 ]
  %121 = or i64 %120, %11
  %122 = bitcast i64 %121 to double
  br label %123

123:                                              ; preds = %26, %119, %95, %81, %20
  %124 = phi double [ %22, %20 ], [ %29, %26 ], [ %122, %119 ], [ %82, %81 ], [ %96, %95 ]
  ret double %124
}

)IR";

// float16 <-> float/double by the bits (clang -O2 of C, round to nearest even). Where the machine
// has no instruction for halfs (x86_64 without F16C, riscv64 without Zfh) llc calls these routines
// of libgcc/compiler-rt, which a cross build rarely has: so no larch needs them. `weak`: they don't
// clash with a libgcc that is linked too (its archive member isn't even pulled).
// Tested against the conversions of clang on x86 (every float, 30M doubles, every half).
inline constexpr const char* F16_IR = R"IR(
define weak half @__truncsfhf2(float %0) {
  %2 = bitcast float %0 to i32
  %3 = lshr i32 %2, 16
  %4 = and i32 %3, 32768
  %5 = tail call float @llvm.fabs.f32(float %0)
  %6 = bitcast float %5 to i32
  %7 = icmp samesign ugt i32 %6, 2139095040
  br i1 %7, label %8, label %14

8:                                                ; preds = %1
  %9 = lshr i32 %2, 13
  %10 = and i32 %9, 511
  %11 = or disjoint i32 %4, %10
  %12 = trunc nuw i32 %11 to i16
  %13 = or disjoint i16 %12, 32256
  br label %65

14:                                               ; preds = %1
  %15 = icmp samesign ugt i32 %6, 1199570943
  br i1 %15, label %16, label %19

16:                                               ; preds = %14
  %17 = trunc nuw i32 %4 to i16
  %18 = or disjoint i16 %17, 31744
  br label %65

19:                                               ; preds = %14
  %20 = icmp samesign ugt i32 %6, 947912703
  br i1 %20, label %21, label %34

21:                                               ; preds = %19
  %22 = add nsw i32 %6, -939524096
  %23 = zext nneg i32 %22 to i64
  %24 = lshr i32 %22, 13
  %25 = and i64 %23, 8191
  %26 = icmp samesign ugt i64 %25, 4096
  %27 = and i64 %23, 16383
  %28 = icmp eq i64 %27, 12288
  %29 = or i1 %26, %28
  %30 = zext i1 %29 to i32
  %31 = add nuw nsw i32 %24, %30
  %32 = or i32 %31, %4
  %33 = trunc nuw i32 %32 to i16
  br label %65

34:                                               ; preds = %19
  %35 = icmp samesign ult i32 %6, 855638016
  br i1 %35, label %36, label %38

36:                                               ; preds = %34
  %37 = trunc nuw i32 %4 to i16
  br label %65

38:                                               ; preds = %34
  %39 = lshr i32 %6, 23
  %40 = and i32 %2, 8388607
  %41 = or disjoint i32 %40, 8388608
  %42 = zext nneg i32 %41 to i64
  %43 = sub nuw nsw i32 126, %39
  %44 = zext nneg i32 %43 to i64
  %45 = lshr i64 %42, %44
  %46 = shl nsw i64 -1, %44
  %47 = xor i64 %46, -1
  %48 = and i64 %47, %42
  %49 = sub nuw nsw i32 125, %39
  %50 = zext nneg i32 %49 to i64
  %51 = shl nuw nsw i64 1, %50
  %52 = icmp samesign ugt i64 %48, %51
  br i1 %52, label %58, label %53

53:                                               ; preds = %38
  %54 = icmp ne i64 %48, %51
  %55 = and i64 %45, 1
  %56 = icmp eq i64 %55, 0
  %57 = select i1 %54, i1 true, i1 %56
  br i1 %57, label %60, label %58

58:                                               ; preds = %53, %38
  %59 = add nuw nsw i64 %45, 1
  br label %60

60:                                               ; preds = %53, %58
  %61 = phi i64 [ %59, %58 ], [ %45, %53 ]
  %62 = trunc nuw nsw i64 %61 to i16
  %63 = trunc nuw i32 %4 to i16
  %64 = or i16 %62, %63
  br label %65

65:                                               ; preds = %60, %36, %21, %16, %8
  %66 = phi i16 [ %13, %8 ], [ %18, %16 ], [ %33, %21 ], [ %37, %36 ], [ %64, %60 ]
  %67 = bitcast i16 %66 to half
  ret half %67
}
define weak half @__truncdfhf2(double %0) {
  %2 = bitcast double %0 to i64
  %3 = tail call double @llvm.fabs.f64(double %0)
  %4 = bitcast double %3 to i64
  %5 = lshr i64 %2, 48
  %6 = trunc nuw i64 %5 to i16
  %7 = and i16 %6, -32768
  %8 = icmp samesign ugt i64 %4, 9218868437227405312
  br i1 %8, label %9, label %15

9:                                                ; preds = %1
  %10 = lshr i64 %2, 42
  %11 = trunc i64 %10 to i16
  %12 = and i16 %11, 511
  %13 = or disjoint i16 %7, %12
  %14 = or disjoint i16 %13, 32256
  br label %58

15:                                               ; preds = %1
  %16 = icmp samesign ugt i64 %4, 4679240012837945343
  br i1 %16, label %17, label %19

17:                                               ; preds = %15
  %18 = or disjoint i16 %7, 31744
  br label %58

19:                                               ; preds = %15
  %20 = icmp samesign ugt i64 %4, 4544132024016830463
  br i1 %20, label %21, label %33

21:                                               ; preds = %19
  %22 = add nuw nsw i64 %4, 72057594037927936
  %23 = lshr i64 %22, 42
  %24 = and i64 %4, 4398046511103
  %25 = icmp samesign ugt i64 %24, 2199023255552
  %26 = and i64 %4, 8796093022207
  %27 = icmp eq i64 %26, 6597069766656
  %28 = or i1 %25, %27
  %29 = zext i1 %28 to i64
  %30 = add nuw nsw i64 %23, %29
  %31 = trunc i64 %30 to i16
  %32 = or i16 %7, %31
  br label %58

33:                                               ; preds = %19
  %34 = icmp samesign ult i64 %4, 4494592428115755008
  br i1 %34, label %58, label %35

35:                                               ; preds = %33
  %36 = lshr i64 %4, 52
  %37 = and i64 %2, 4503599627370495
  %38 = or disjoint i64 %37, 4503599627370496
  %39 = sub nuw nsw i64 1051, %36
  %40 = lshr i64 %38, %39
  %41 = shl nsw i64 -1, %39
  %42 = xor i64 %41, -1
  %43 = and i64 %38, %42
  %44 = sub nuw nsw i64 1050, %36
  %45 = shl nuw nsw i64 1, %44
  %46 = icmp samesign ugt i64 %43, %45
  br i1 %46, label %52, label %47

47:                                               ; preds = %35
  %48 = icmp ne i64 %43, %45
  %49 = and i64 %40, 1
  %50 = icmp eq i64 %49, 0
  %51 = select i1 %48, i1 true, i1 %50
  br i1 %51, label %54, label %52

52:                                               ; preds = %47, %35
  %53 = add nuw nsw i64 %40, 1
  br label %54

54:                                               ; preds = %47, %52
  %55 = phi i64 [ %53, %52 ], [ %40, %47 ]
  %56 = trunc nuw nsw i64 %55 to i16
  %57 = or i16 %7, %56
  br label %58

58:                                               ; preds = %33, %54, %21, %17, %9
  %59 = phi i16 [ %14, %9 ], [ %18, %17 ], [ %32, %21 ], [ %57, %54 ], [ %7, %33 ]
  %60 = bitcast i16 %59 to half
  ret half %60
}
define weak float @__extendhfsf2(half %0) {
  %2 = bitcast half %0 to i16
  %3 = zext i16 %2 to i32
  %4 = sext i16 %2 to i32
  %5 = and i32 %4, -2147483648
  %6 = lshr i32 %3, 10
  %7 = and i32 %6, 31
  %8 = and i32 %3, 1023
  switch i32 %7, label %13 [
    i32 31, label %9
    i32 0, label %19
  ]

9:                                                ; preds = %1
  %10 = shl nuw nsw i32 %3, 13
  %11 = or disjoint i32 %5, %10
  %12 = or i32 %11, 2139095040
  br label %34

13:                                               ; preds = %1
  %14 = shl nuw nsw i32 %7, 23
  %15 = add nuw nsw i32 %14, 939524096
  %16 = shl nuw nsw i32 %8, 13
  %17 = or disjoint i32 %15, %16
  %18 = or disjoint i32 %17, %5
  br label %34

19:                                               ; preds = %1
  %20 = icmp eq i32 %8, 0
  br i1 %20, label %34, label %21

21:                                               ; preds = %19, %21
  %22 = phi i32 [ %24, %21 ], [ %8, %19 ]
  %23 = phi i32 [ %25, %21 ], [ 113, %19 ]
  %24 = shl i32 %22, 1
  %25 = add i32 %23, -1
  %26 = and i32 %22, 512
  %27 = icmp eq i32 %26, 0
  br i1 %27, label %21, label %28

28:                                               ; preds = %21
  %29 = shl i32 %25, 23
  %30 = shl i32 %22, 14
  %31 = and i32 %30, 8372224
  %32 = or disjoint i32 %31, %29
  %33 = or i32 %32, %5
  br label %34

34:                                               ; preds = %19, %28, %13, %9
  %35 = phi i32 [ %12, %9 ], [ %18, %13 ], [ %33, %28 ], [ %5, %19 ]
  %36 = bitcast i32 %35 to float
  ret float %36
}

)IR";

// The names that llc gives to the same routines on ARM (EABI). GCC's libgcc has none of them (only
// its own __gnu_d2h_ieee & co.; compiler-rt has them). The EABI passes the arguments in the integer
// registers even with hard float: arm_aapcscc.
inline constexpr const char* F16_ARM_IR = R"IR(
define weak arm_aapcscc i32 @__aeabi_d2h(double %0) {
  %2 = call half @__truncdfhf2(double %0)
  %3 = bitcast half %2 to i16
  %4 = zext i16 %3 to i32
  ret i32 %4
}
define weak arm_aapcscc i32 @__aeabi_f2h(float %0) {
  %2 = call half @__truncsfhf2(float %0)
  %3 = bitcast half %2 to i16
  %4 = zext i16 %3 to i32
  ret i32 %4
}
define weak arm_aapcscc float @__aeabi_h2f(i32 %0) {
  %2 = trunc i32 %0 to i16
  %3 = bitcast i16 %2 to half
  %4 = call float @__extendhfsf2(half %3)
  ret float %4
}

)IR";

// A bare-metal core of `llvm@<core>`: `<arch>[+<ext>...]`, as `armv7em+fp` or `riscv32imc`. It is
// all that the code needs (triple, llc's flags, the runtime's multilib), and it is the same for every
// vendor: an NXP, a TI or an ST Cortex-M4F are `armv7em+fp`. No os (`no_os`); int, uint and ptr
// have 4 bytes. The board (memories, boot, UART) is a chip's (`chip_t`), never the core's.
//   ARM:    armv6m (M0/M0+/M1), armv7m (M3), armv7em (M4/M7, DSP), armv8m.base (M23),
//           armv8m.main (M33/M35P/M52/M55...); +fp: single precision FPU, hard float (FPv4-SP on
//           v7E-M, FPv5-SP on v8-M Main), +fpdp: double precision too (FPv5-D16: M7, M55...),
//           +dsp: the DSP extension of v8-M Main (v7E-M always has it).
//   RISC-V: riscv32 + the letters of the ISA after i (or e): m, a, f, d, c (riscv32imc, riscv32imafc).
//           With f or d the ABI is ilp32f/ilp32d (floats in registers).
struct core_t {
    std::string name;       // as written, e.g. armv7em+fp
    std::string arch;       // Carla's name (constexpr.lua): armv6m, armv7m, armv7em, armv8m, riscv32, riscv32e
    std::string triple;
    std::string llc;        // what llc needs for the core
    std::string gcc;        // gcc's flags of the core, to find its libgcc among the multilibs
    bool arm = false;

    // nothing when `spec` isn't a core; an error when it is one with something wrong
    static std::optional<core_t> parse(const std::string& spec) {
        std::string base = spec.substr(0, spec.find('+'));
        std::vector<std::string> exts;
        for( std::size_t at = spec.find('+'); at != std::string::npos; ) {
            std::size_t next = spec.find('+', at + 1);
            exts.push_back(spec.substr(at + 1, next == std::string::npos ? std::string::npos : next - at - 1));
            at = next;
        }
        if( base.rfind("riscv32", 0) == 0 ) return riscv(spec, base.substr(7), exts);
        static const char* bases[] = { "armv6m", "armv7m", "armv7em", "armv8m.base", "armv8m.main" };
        if( std::find_if(std::begin(bases), std::end(bases), [&](const char* b) { return base == b; }) == std::end(bases) )
            return std::nullopt;
        return arm_core(spec, base, exts);
    }

    static std::string supported() {
        return "armv6m, armv7m, armv7em[+fp|+fpdp], armv8m.base, armv8m.main[+dsp][+fp|+fpdp], "
               "riscv32<letters> (e.g. riscv32imc, riscv32imafc)";
    }

private:
    [[noreturn]] static void bad(const std::string& spec, const std::string& why) {
        throw std::runtime_error("llvm: the core `" + spec + "` " + why + ". Cores: " + supported());
    }

    static core_t arm_core(const std::string& spec, const std::string& base, const std::vector<std::string>& exts) {
        bool fp = false, fpdp = false, dsp = false;
        for( const auto& e : exts ) {
            if( e == "fp" ) fp = true;
            else if( e == "fpdp" ) fpdp = true;
            else if( e == "dsp" ) dsp = true;
            else bad(spec, "has an unknown extension `+" + e + "`");
        }
        const bool v8main = base == "armv8m.main";
        if( (fp || fpdp) && base != "armv7em" && !v8main ) bad(spec, "has no FPU (only armv7em and armv8m.main have one)");
        if( fp && fpdp ) bad(spec, "has +fp and +fpdp: +fpdp already has single precision");
        if( dsp && !v8main ) bad(spec, base == "armv7em" ? "always has the DSP extension: leave +dsp out"
                                                         : "has no DSP extension (only armv8m.main)");

        core_t c;
        c.name = spec; c.arm = true;
        c.arch = base.rfind("armv8m", 0) == 0 ? "armv8m" : base;
        const bool hard = fp || fpdp;
        c.triple = "thumb" + std::string(base.substr(3)) + (hard ? "-none-eabihf" : "-none-eabi");
        // The cpus of LLVM have an FPU (and v8-M's the DSP) by default: what the core hasn't is taken out.
        std::string cpu, attrs, gcc_cpu, gcc_fpu;
        if( base == "armv6m" )      { cpu = "cortex-m0plus"; gcc_cpu = "cortex-m0plus"; }
        if( base == "armv7m" )      { cpu = "cortex-m3";     gcc_cpu = "cortex-m3"; }
        if( base == "armv8m.base" ) { cpu = "cortex-m23";    gcc_cpu = "cortex-m23"; }
        if( base == "armv7em" ) {
            cpu = fpdp ? "cortex-m7" : "cortex-m4";
            attrs = fp ? "+vfp4d16sp" : fpdp ? "" : "-fpregs";
            gcc_cpu = cpu; gcc_fpu = fp ? "fpv4-sp-d16" : fpdp ? "fpv5-d16" : "";
        }
        if( v8main ) {
            cpu = "cortex-m33";
            attrs = std::string(hard ? (fpdp ? "+fp-armv8d16" : "") : "-fpregs") + (dsp ? "" : ",-dsp");
            if( !attrs.empty() && attrs[0] == ',' ) attrs.erase(0, 1);
            gcc_cpu = dsp ? "cortex-m33" : "cortex-m33+nodsp";
            gcc_fpu = fp ? "fpv5-sp-d16" : fpdp ? "fpv5-d16" : "";
        }
        c.llc = "-mcpu=" + cpu + (attrs.empty() ? "" : " -mattr=" + attrs) + (hard ? " -float-abi=hard" : "");
        c.gcc = "-mthumb -mcpu=" + gcc_cpu + (hard ? " -mfloat-abi=hard -mfpu=" + gcc_fpu : " -mfloat-abi=soft");
        return c;
    }

    static core_t riscv(const std::string& spec, const std::string& letters, const std::vector<std::string>& exts) {
        if( !exts.empty() ) bad(spec, "takes its extensions as letters (riscv32imafc), not +");
        if( letters.empty() || (letters[0] != 'i' && letters[0] != 'e') )
            bad(spec, "needs its base after riscv32: i (or e), then the extensions");
        const std::string order = "macfd";   // any order is taken; the canonical one is m a f d c
        std::string attrs;
        for( std::size_t k = 1; k < letters.size(); k++ ) {
            char l = letters[k];
            if( order.find(l) == std::string::npos ) bad(spec, std::string("has an unknown extension `") + l + "`");
            if( letters.find(l, k + 1) != std::string::npos ) bad(spec, std::string("has `") + l + "` twice");
            attrs += std::string(attrs.empty() ? "+" : ",+") + l;
        }
        const bool e = letters[0] == 'e', f = letters.find('f') != std::string::npos, d = letters.find('d') != std::string::npos;
        if( d && !f ) bad(spec, "has d without f");
        if( e && (f || d) ) bad(spec, "is rv32e, which has no floating point ABI here");
        if( e ) attrs = "+e" + std::string(attrs.empty() ? "" : "," + attrs);

        core_t c;
        c.name = spec;
        c.arch = e ? "riscv32e" : "riscv32";
        c.triple = "riscv32-unknown-none-elf";
        const std::string abi = e ? "ilp32e" : d ? "ilp32d" : f ? "ilp32f" : "ilp32";
        c.llc = (attrs.empty() ? "" : "-mattr=" + attrs + " ") + "-target-abi=" + abi;
        // gcc's -march wants the canonical order (i/e, m, a, f, d, c)
        std::string march = "rv32" + std::string(1, letters[0]);
        for( char l : std::string("mafdc") ) if( letters.find(l, 1) != std::string::npos ) march += l;
        c.gcc = "-march=" + march + " -mabi=" + abi;
        return c;
    }
};

// A microcontroller of `llvm@<chip>`: a core and its board. The board support (boot, the UART of
// write(), alloc()) is IR from llvm/boards (boards.hpp, board_ir); the linker script is made by the
// behaviour from the memories here. `idf`: an ESP-IDF component instead (the IDF boots the chip).
struct chip_t {
    const char* name;
    const char* core;       // core_t's name
    std::uint32_t flash, flash_len, ram, ram_len;
    const char* idf;        // ESP-IDF's target, or nullptr
};

inline const chip_t* find_chip(const std::string& name) {
    static const chip_t chips[] = {
        { "stm32f103", "armv7m",     0x08000000, 64 << 10,   0x20000000, 20 << 10,  nullptr },
        { "stm32f205", "armv7m",     0x08000000, 128 << 10,  0x20000000, 64 << 10,  nullptr },
        { "stm32f405", "armv7em+fp", 0x08000000, 1024 << 10, 0x20000000, 128 << 10, nullptr },
        { "esp32c3",   "riscv32imc", 0, 0, 0, 0, "esp32c3" },
    };
    for( const auto& c : chips ) if( name == c.name ) return &c;
    return nullptr;
}

// The machine LLVM compiles to: `--larch` of Carla, `<arch>-<os>`, a core or a chip. It changes the
// triple, the size of int/uint/ptr (`word`), the syscalls (Linux), how the entry ends, `frem` and,
// on a chip, the board support; the rest of the IR is the same.
struct larch_t {
    std::string arch, os;
    std::optional<core_t> core;     // bare metal (a core, or a chip's): os `no_os`
    const chip_t* chip = nullptr;

    static larch_t host() {
#if defined(__aarch64__) || defined(_M_ARM64)
        std::string arch = "aarch64";
#elif defined(__riscv) && __riscv_xlen == 64
        std::string arch = "riscv64";
#else
        std::string arch = "x86_64";
#endif
#if defined(_WIN32)
        return { arch, "windows" };
#else
        return { arch, "linux" };
#endif
    }

    // `stm32f405`, `armv7em+fp` (or `armv7em+fp-none`), `aarch64-linux`, `aarch64` (os of the host)
    // or "" (host)
    static larch_t parse(const std::string& spec) {
        larch_t h = host();
        if( spec.empty() ) return h;
        if( const chip_t* c = find_chip(spec) ) {
            larch_t l{ "", "no_os", core_t::parse(c->core), c };
            l.arch = l.core->arch;
            return l;
        }
        std::string bare = spec;
        for( const char* os : { "-none", "-no_os" } )
            if( bare.size() > std::strlen(os) && bare.compare(bare.size() - std::strlen(os), std::string::npos, os) == 0 )
                bare.erase(bare.size() - std::strlen(os));
        if( auto core = core_t::parse(bare) ) return { core->arch, "no_os", core };
        larch_t l = spec.find('-') == std::string::npos ? larch_t{ spec, h.os } : larch_t{
            spec.substr(0, spec.find('-')), spec.substr(spec.find('-') + 1) };
        if( l.arch == "arm64" ) l.arch = "aarch64";
        if( l.arch == "amd64" ) l.arch = "x86_64";
        if( l.triple().empty() )
            throw std::runtime_error("llvm: the larch `" + spec + "` isn't supported. Supported: "
                                     + supported());
        return l;
    }

    static std::string supported() {
        return "x86_64-linux, aarch64-linux, riscv64-linux, x86_64-windows, aarch64-windows, "
               "the bare-metal cores " + core_t::supported() + ", "
               "and the chips stm32f103, stm32f205, stm32f405, esp32c3";
    }

    std::string name() const { return chip ? chip->name : core ? core->name : arch + "-" + os; }

    std::string triple() const {
        if( core ) return core->triple;
        static const std::unordered_map<std::string, std::string> triples = {
            { "x86_64-linux",    "x86_64-pc-linux-gnu" },
            { "aarch64-linux",   "aarch64-unknown-linux-gnu" },
            { "riscv64-linux",   "riscv64-unknown-linux-gnu" },
            { "x86_64-windows",  "x86_64-w64-windows-gnu" },
            { "aarch64-windows", "aarch64-w64-windows-gnu" },
        };
        auto it = triples.find(arch + "-" + os);
        return it == triples.end() ? "" : it->second;
    }

    // bytes of int, uint and ptr
    std::size_t word() const { return core ? 4 : 8; }

    std::string llc_flags() const {
        if( core ) return core->llc;
        if( arch == "riscv64" ) return "-mattr=+m,+a,+f,+d,+c -target-abi=lp64d";
        return "";
    }

    bool linux_os() const { return os == "linux"; }
};

// `libc=off` among the `;`-separated keys that Carla passes as the build's extra
inline std::string extra_key(const std::string& extra, const std::string& key) {
    std::size_t at = 0;
    while( at <= extra.size() ) {
        std::size_t end = extra.find(';', at);
        if( end == std::string::npos ) end = extra.size();
        std::string item = extra.substr(at, end - at);
        if( item.rfind(key + "=", 0) == 0 ) return item.substr(key.size() + 1);
        at = end + 1;
    }
    return "";
}

class llvm_ir : public codegen_interface_methods {
private:
    larch_t larch = larch_t::host();
    static inline std::size_t word = 8;     // bytes of int, uint and ptr (larch_t::word)
    bool fmod_used = false, fmod_emitted = false;

    bool header_emitted = false;
    std::string current;
    int func = 0;
    int tmp_id = 0;
    int fall_id = 0;
    bool block_terminated = false;

    std::string fn_header;
    std::string fn_allocas;
    std::string fn_body;

    struct Entry {
        Ty          type;
        std::string ptr;          // LLVM pointer register (%...) holding the stack slot
        bool        addr = false; // `ptr_to` result: evaluates to `ptr` itself
        std::size_t slot_bytes = 0;
    };

    std::unordered_map<std::string, Entry>       vars;
    std::unordered_map<std::string, std::string> fn_alias;
    std::unordered_set<std::string>              externs;
    std::unordered_map<std::string, int>         strings;
    int nstrings = 0;

    Ty                 fn_ret;
    bool               fn_sret = false;
    std::string        sret_ptr;
    std::string        exit_code_ptr;
    std::vector<Entry> param_slots;

    static std::size_t align_up(std::size_t v, std::size_t a) {
        return (v + a - 1) & ~(a - 1);
    }

    static std::size_t size_of(const Ty& t);
    static std::size_t align_of(const Ty& t);

    static std::size_t tuple_layout(const morgana_tuple& t, std::size_t* align = nullptr) {
        std::size_t off = 0, max_al = 1;
        for( const auto& el : t.elements ) {
            Ty e = make_ty(el.first, el.second);
            std::size_t a = align_of(e);
            off = align_up(off, a);
            off += size_of(e);
            max_al = std::max(max_al, a);
        }
        if( align ) *align = max_al;
        return align_up(off, max_al);
    }

    static bool is_signed_kind(morgana_type k) {
        #define X(m, str, sgn, size) if( k == morgana_type::m ) return int(sgn) == 1;
        TYPE_SET(X)
        #undef X
        return false;
    }

    static long long parse_lit(const std::string& s) {
        try { return std::stoll(s); }
        catch( ... ) { return static_cast<long long>(std::stoull(s)); }
    }

    static std::uint64_t width_mask(std::size_t bits) {
        return bits >= 64 ? ~0ULL : ((1ULL << bits) - 1);
    }

    static std::string llvm_ty(const Ty& t) {
        if( is_void(t) ) return "void";
        if( is_ptr(t) )  return "ptr";
        if( is_vec(t) )  return "<" + std::to_string(t.bits / 8) + " x i8>";
        if( is_tuple(t) ) {
            if( t.tuple.elements.empty() ) return "{}";
            std::string s = "{ ";
            for( std::size_t i = 0; i < t.tuple.elements.size(); i++ ) {
                if( i ) s += ", ";
                const Ty e = make_ty(t.tuple.elements[i].first, t.tuple.elements[i].second);
                s += is_wide(e) ? "[" + std::to_string(size_of(e) / 8) + " x i64]" : llvm_ty(e);
            }
            return s + " }";
        }
        return "i" + std::to_string(size_of(t) * 8);
    }

    // the type in signatures and in float operations
    static std::string abi_ty(const Ty& t) {
        switch( t.kind ) {
            case morgana_type::mf16: return "half";
            case morgana_type::mf32: return "float";
            case morgana_type::mf64: return "double";
            default:                 return llvm_ty(t);
        }
    }

    // Without `align`, LLVM takes the pointer of an sret(T) as aligned like T in its own ABI: 16 for an
    // i128 (a float128), so it writes there with movaps. Our slots have align_of(T) (8).
    std::string sret_param(const Ty& t) const {
        return "ptr sret(" + llvm_ty(t) + ") align " + std::to_string(align_of(t));
    }

    std::string from_bits(const std::string& v, const Ty& t) {
        if(! is_float(t) ) return v;
        std::string r = next_tmp();
        emit_inst(r + " = bitcast " + llvm_ty(t) + " " + v + " to " + abi_ty(t));
        return r;
    }

    std::string to_bits(const std::string& v, const Ty& t) {
        if(! is_float(t) ) return v;
        std::string r = next_tmp();
        emit_inst(r + " = bitcast " + abi_ty(t) + " " + v + " to " + llvm_ty(t));
        return r;
    }

    void save(const std::string& dst, const Ty& t, const std::string& bits) {
        Entry d = make_slot(t);
        emit_inst("store " + llvm_ty(t) + " " + bits + ", ptr " + d.ptr + ", align " + std::to_string(align_of(t)));
        vars[dst] = d;
    }

    static std::string llvm_ident(const std::string& name) {
        bool simple = !name.empty();
        for( unsigned char ch : name ) {
            if( !(std::isalnum(ch) || ch == '_' || ch == '.' || ch == '$') ) {
                simple = false;
                break;
            }
        }
        if( simple && !std::isdigit(static_cast<unsigned char>(name[0])) )
            return name;
        std::string q = "\"";
        for( unsigned char ch : name ) {
            if( ch == '"' || ch == '\\' ) {
                char buf[4];
                std::snprintf(buf, sizeof(buf), "\\%02X", ch);
                q += buf;
            } else {
                q += static_cast<char>(ch);
            }
        }
        return q + "\"";
    }

    void ensure_header() {
        if( header_emitted ) return;
        header_emitted = true;
        emit("target triple = \"%s\"\n"
             "declare void @llvm.memcpy.p0.p0.i64(ptr noalias writeonly, ptr noalias readonly, i64, i1 immarg)\n\n",
             larch.triple().c_str());
        emit("%s", F16_IR);
        if( larch.core && larch.core->triple.rfind("thumb", 0) == 0 ) emit("%s", F16_ARM_IR);
        // MinGW: llc calls __main (static constructors, from libgcc's crt) at the start of `main`.
        // Carla has none and starts at __carla_start without that crt.
        if( larch.os == "windows" ) emit("define weak void @__main() {\n\tret void\n}\n\n");
        if( larch.chip ) {
            const std::string ir = board_ir(larch.chip->name);
            emit("%s\n", ir.c_str());
            // what the board defines or declares is no `extern` of the program (no second `declare`)
            const std::string scan = "\n" + ir;
            for( const char* kw : { "\ndefine ", "\ndeclare " } )
                for( std::size_t at = scan.find(kw); at != std::string::npos; at = scan.find(kw, at + 1) ) {
                    std::size_t name = scan.find('@', at), end = scan.find('(', name);
                    if( name != std::string::npos && end != std::string::npos ) externs.insert(scan.substr(name + 1, end - name - 1));
                }
        }
    }

    std::string next_tmp() {
        return "%_t" + std::to_string(tmp_id++);
    }

    std::string label_name(const std::string& name) const {
        return "L_" + std::to_string(func) + "_" + name;
    }

    void ensure_open_block() {
        if( block_terminated ) {
            fn_body += "L_dead_" + std::to_string(fall_id++) + ":\n";
            block_terminated = false;
        }
    }

    void emit_inst(const std::string& line) {
        ensure_open_block();
        fn_body += "\t" + line + "\n";
    }

    Entry make_slot(const Ty& t) {
        Entry e;
        e.type = t;
        e.slot_bytes = size_of(t);
        std::size_t al = align_of(t);
        if( e.slot_bytes == 0 ) {
            // Zero-sized slot fallback
            e.ptr = next_tmp();
            fn_allocas += "\t" + e.ptr + " = alloca i8, align 1\n";
            return e;
        }
        e.ptr = next_tmp();
        fn_allocas += "\t" + e.ptr + " = alloca " + llvm_ty(t) + ", align " + std::to_string(al) + "\n";
        return e;
    }

    const Entry& var(const std::string& n) const {
        auto it = vars.find(n);
        if( it == vars.end() )
            throw std::runtime_error("codegen: unknown name '" + n + "' in " + current);
        return it->second;
    }

    std::string resolve(std::string name) const {
        for( auto it = fn_alias.find(name); it != fn_alias.end(); it = fn_alias.find(name) )
            name = it->second;
        return name;
    }

    std::string coerce(const std::string& val, const Ty& from, const Ty& to) {
        if( same_type(from, to) ) return val;

        std::string fty = llvm_ty(from);
        std::string tty = llvm_ty(to);
        if( fty == tty ) return val;

        if( is_ptr(from) && !is_ptr(to) ) {
            std::string r = next_tmp();
            emit_inst(r + " = ptrtoint ptr " + val + " to " + tty);
            return r;
        }
        if( !is_ptr(from) && is_ptr(to) ) {
            std::string r = next_tmp();
            emit_inst(r + " = inttoptr " + fty + " " + val + " to ptr");
            return r;
        }

        std::size_t fb = size_of(from) * 8;
        std::size_t tb = size_of(to) * 8;
        if( fb == tb ) return val;

        std::string r = next_tmp();
        if( fb > tb ) {
            emit_inst(r + " = trunc " + fty + " " + val + " to " + tty);
        } else {
            const char* op = is_signed_kind(from.kind) ? "sext" : "zext";
            emit_inst(r + " = " + std::string(op) + " " + fty + " " + val + " to " + tty);
        }
        return r;
    }

    std::string eval_operand(const Operand& op, const Ty& target_ty) {
        if( op.literal ) {
            if( is_wide(target_ty) ) return op.text;
            long long v = parse_lit(op.text);
            if( is_ptr(target_ty) ) {
                if( v == 0 ) return "null";
                std::string r = next_tmp();
                emit_inst(r + " = inttoptr i64 " + std::to_string(v) + " to ptr");
                return r;
            }
            return std::to_string(v);
        }

        const Entry& e = var(op.text);
        if( e.addr || is_tuple(e.type) ) {
            return coerce(e.ptr, make_ty(morgana_type::mptr), target_ty);
        }

        std::string r = next_tmp();
        emit_inst(r + " = load " + llvm_ty(e.type) + ", ptr " + e.ptr + ", align " + std::to_string(align_of(e.type)));
        return coerce(r, e.type, target_ty);
    }

    void emit_memcpy(const std::string& dst_ptr, const std::string& src_ptr, std::size_t bytes, bool forced = false) {
        if( bytes == 0 ) return;
        emit_inst("call void @llvm.memcpy.p0.p0.i64(ptr " + dst_ptr + ", ptr " + src_ptr
                  + ", i64 " + std::to_string(bytes) + (forced ? ", i1 true)" : ", i1 false)"));
    }

    void call_common(const std::string& dst, const Ty& ret, const std::vector<Operand>& args,
                     const std::vector<Ty>& types, bool sret, const std::string* direct, const Entry* target, bool target_lea) {
        Entry d;
        const bool has_ret = !is_void(ret);
        if( has_ret ) d = make_slot(ret);

        std::string callee_expr;
        if( direct ) {
            callee_expr = "@" + llvm_ident(resolve(*direct));
        } else {
            if( target_lea ) {
                callee_expr = target->ptr;
            } else {
                callee_expr = next_tmp();
                emit_inst(callee_expr + " = load ptr, ptr " + target->ptr + ", align " + std::to_string(word));
            }
        }

        std::vector<std::string> call_args;
        if( sret ) {
            call_args.push_back(sret_param(ret) + " " + d.ptr);
        }

        for( std::size_t k = 0; k < args.size(); k++ ) {
            const Operand& arg = args[k];
            if( is_float(types[k]) ) {
                call_args.push_back(abi_ty(types[k]) + " " + from_bits(eval_operand(arg, types[k]), types[k]));
            } else if( arg.literal && is_wide(types[k]) ) {
                save("#arg", types[k], arg.text);
                call_args.push_back("ptr " + var("#arg").ptr);
            } else if( !arg.literal ) {
                const Entry& ae = var(arg.text);
                if( by_ref(ae.type) && !ae.addr ) {
                    call_args.push_back("ptr " + ae.ptr);
                } else {
                    Ty aty = ae.addr ? make_ty(morgana_type::mptr) : ae.type;
                    std::string aval = eval_operand(arg, aty);
                    call_args.push_back(llvm_ty(aty) + " " + aval);
                }
            } else if( k < types.size() && (is_ptr(types[k]) || (is_integer(types[k].kind) && !is_wide(types[k]))) ) {
                // a literal takes the parameter's type: i32 for an `int` on a 32-bit larch
                call_args.push_back(llvm_ty(types[k]) + " " + eval_operand(arg, types[k]));
            } else {
                call_args.push_back("i64 " + std::to_string(parse_lit(arg.text)));
            }
        }

        std::string arg_str;
        for( std::size_t i = 0; i < call_args.size(); i++ ) {
            if( i ) arg_str += ", ";
            arg_str += call_args[i];
        }

        std::string ret_str = (has_ret && !sret) ? abi_ty(ret) : "void";
        if( has_ret && !sret ) {
            std::string res = next_tmp();
            emit_inst(res + " = call " + ret_str + " " + callee_expr + "(" + arg_str + ")");
            emit_inst("store " + ret_str + " " + res + ", ptr " + d.ptr + ", align " + std::to_string(align_of(ret)));
        } else {
            emit_inst("call void " + callee_expr + "(" + arg_str + ")");
        }

        if( !dst.empty() && has_ret ) vars[dst] = d;
    }

    static std::string reg_constraint(const std::string& name) {
        std::string n = name;
        if( !n.empty() && n[0] == '%' ) n.erase(0, 1);
        for( auto& ch : n ) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        return n;
    }

    std::string loc_read(const Loc& l) {
        Ty rty = unsigned_type(l.bits);
        std::string lty = llvm_ty(rty);

        switch( l.space ) {
            case Loc::Space::mem: {
                std::string p = next_tmp();
                std::string v = next_tmp();
                emit_inst(p + " = inttoptr i64 " + std::to_string(l.addr) + " to ptr");
                emit_inst(v + " = load volatile " + lty + ", ptr " + p + ", align " + std::to_string(l.bits / 8));
                return coerce(v, rty, make_ty(morgana_type::mu64));
            }
            case Loc::Space::reg: {
                std::string r = next_tmp();
                std::string reg = reg_constraint(l.name);
                emit_inst(r + " = call " + lty + " asm sideeffect \"\", \"={" + reg + "}\"()");
                return coerce(r, rty, make_ty(morgana_type::mu64));
            }
            case Loc::Space::io: {
                if( l.bits == 64 ) throw std::runtime_error("codegen: io_* can't be 64 bits on x86");
                std::string r = next_tmp();
                std::string mn = l.bits == 8 ? "inb %dx, %al" : l.bits == 16 ? "inw %dx, %ax" : "inl %dx, %eax";
                emit_inst(r + " = call " + lty + " asm sideeffect \"" + mn + "\", \"={ax},{dx}\"(i16 "
                          + std::to_string(l.addr) + ")");
                return coerce(r, rty, make_ty(morgana_type::mu64));
            }
            case Loc::Space::sreg:
            case Loc::Space::vreg:
                throw std::runtime_error("codegen: sreg/vreg loc_read not supported in llvm yet");
        }
        return "0";
    }

    void loc_write(const Loc& l, const std::string& val_i64) {
        Ty wty = unsigned_type(l.bits);
        std::string lty = llvm_ty(wty);
        std::string wval = coerce(val_i64, make_ty(morgana_type::mu64), wty);

        switch( l.space ) {
            case Loc::Space::mem: {
                std::string p = next_tmp();
                emit_inst(p + " = inttoptr i64 " + std::to_string(l.addr) + " to ptr");
                emit_inst("store volatile " + lty + " " + wval + ", ptr " + p + ", align " + std::to_string(l.bits / 8));
                break;
            }
            case Loc::Space::reg: {
                std::string reg = reg_constraint(l.name);
                emit_inst("call void asm sideeffect \"\", \"{" + reg + "}\"("+ lty + " " + wval + ")");
                break;
            }
            case Loc::Space::io: {
                if( l.bits == 64 ) throw std::runtime_error("codegen: io_* can't be 64 bits on x86");
                std::string mn = l.bits == 8 ? "outb %al, %dx" : l.bits == 16 ? "outw %ax, %dx" : "outl %eax, %dx";
                emit_inst("call void asm sideeffect \"" + mn + "\", \"{ax},{dx}\"("+ lty + " " + wval
                          + ", i16 " + std::to_string(l.addr) + ")");
                break;
            }
            case Loc::Space::sreg:
            case Loc::Space::vreg:
                throw std::runtime_error("codegen: sreg/vreg loc_write not supported in llvm yet");
        }
    }

public:
    using codegen_interface_methods::codegen_interface_methods;

    void configure(const std::string& spec) override {
        larch = larch_t::parse(spec);
        word = larch.word();
    }

    // The passes of src/codegen/passes.hpp. No `vsum`: LLVM makes its own vectors.
    void program(Ins& ins) override {
        // With glibc, crt1 calls `main` from outside: it stays, even when copied into the entry.
        for( auto& it : ins.set )
            if( auto* p = std::get_if<prologue_t>(&it); p && p->identifier == "main" ) p->exported = true;
        ir_passes::optimize_program(ins, entrypoint, [](const Ty& t) { return size_of(t); },
                                    ir_passes::Options{ .vector_sums = false, .selects = true });
    }

    void prologue(prologue_t prologue) override {
        ensure_header();

        current = prologue.identifier;
        vars.clear();
        param_slots.clear();
        fn_allocas.clear();
        fn_body.clear();
        tmp_id = 0;
        fall_id = 0;
        block_terminated = false;

        fn_ret = prologue.ret;
        fn_sret = by_ref(fn_ret);

        std::vector<std::string> sig_params;
        if( fn_sret ) {
            sret_ptr = "%__sret";
            sig_params.push_back(sret_param(fn_ret) + " " + sret_ptr);
        }

        for( std::size_t k = 0; k < prologue.params.size(); k++ ) {
            const auto& p = prologue.params[k];
            std::string arg_name = "%__arg" + std::to_string(k);
            sig_params.push_back((by_ref(p) ? "ptr " : abi_ty(p) + " ") + arg_name);

            Entry e = make_slot(p);
            if( by_ref(p) ) {
                emit_memcpy(e.ptr, arg_name, e.slot_bytes);
            } else {
                emit_inst("store " + abi_ty(p) + " " + arg_name + ", ptr " + e.ptr
                          + ", align " + std::to_string(align_of(p)));
            }
            param_slots.push_back(e);
        }

        if( current == entrypoint ) {
            exit_code_ptr = "%__exit_code";
            fn_allocas += "\t" + exit_code_ptr + " = alloca i64, align 8\n";
            emit_inst("store i64 0, ptr " + exit_code_ptr + ", align 8");
        }

        std::string pstr;
        for( std::size_t i = 0; i < sig_params.size(); i++ ) {
            if( i ) pstr += ", ";
            pstr += sig_params[i];
        }

        std::string ret_str = (is_void(fn_ret) || fn_sret) ? "void" : abi_ty(fn_ret);
        // Without a libc the entry is where the kernel jumps, with %rsp aligned to 16 and not as
        // after a `call` (16 + 8): realign it, or the first movaps on the stack faults.
        // nobuiltin: a function of the program named `labs` or `puts` isn't the C one that opt knows.
        const std::string attrs = std::string(" nobuiltin")
                                + (current == entrypoint && larch.arch == "x86_64" ? " alignstack(16)" : "");
        fn_header = "define " + ret_str + " @" + llvm_ident(current) + "(" + pstr + ")" + attrs + " {\nentry:\n";
    }

    void epilogue(epilogue_t) override {
        if( current == entrypoint ) {
            if( !block_terminated ) {
                emit_inst("br label %__epilogue");
            }
            fn_body += "__epilogue:\n";
            std::string ec = next_tmp();
            fn_body += "\t" + ec + " = load i64, ptr " + exit_code_ptr + ", align 8\n";
            if( larch.linux_os() ) {
                // Without a libc this is the process' entry (`ld -e`), there is nobody to return to:
                // exit_group(code). With glibc, crt1 calls `main` and this function is never called.
                fn_body += "\tcall " + syscall_asm(larch.arch == "x86_64" ? 231 : 94, { ec }, false) + "\n";
                fn_body += "\tunreachable\n";
            } else if( is_void(fn_ret) || fn_sret ) {
                fn_body += "\tret void\n";   // Windows: returning from the entry ends the process
            } else {
                block_terminated = false;
                std::string r = coerce(ec, make_ty(morgana_type::mi64), fn_ret);
                fn_body += "\tret " + abi_ty(fn_ret) + " " + r + "\n";
            }
        } else if( !block_terminated ) {
            if( is_void(fn_ret) || fn_sret ) {
                emit_inst("ret void");
            } else {
                std::string rty = abi_ty(fn_ret);
                emit_inst("ret " + rty + (is_ptr(fn_ret) ? " null" : is_float(fn_ret) ? " 0.0" : " 0"));
            }
        }

        into = false;
        emit("%s%s%s}\n\n", fn_header.c_str(), fn_allocas.c_str(), fn_body.c_str());
        func++;

        if( fmod_used && !fmod_emitted ) {
            fmod_emitted = true;
            emit("%s", FMOD_IR);
        }
    }

    void extern_op(extern_op_t op) override {
        ensure_header();
        if( !externs.insert(op.name).second ) return;

        bool sret = by_ref(op.ret);
        std::vector<std::string> params;
        if( sret ) params.push_back(sret_param(op.ret));
        for( const auto& p : op.params ) {
            params.push_back(by_ref(p) ? "ptr" : abi_ty(p));
        }

        std::string pstr;
        for( std::size_t i = 0; i < params.size(); i++ ) {
            if( i ) pstr += ", ";
            pstr += params[i];
        }

        std::string ret_str = (is_void(op.ret) || sret) ? "void" : abi_ty(op.ret);
        emit("declare %s @%s(%s)\n", ret_str.c_str(), llvm_ident(op.name).c_str(), pstr.c_str());
    }

    void unfold_op(unfold_op_t) override {}

    void destroyer_op(destroyer_op_t op) override {
        for( std::size_t k = 0; k < op.args.size() && k < param_slots.size(); k++ )
            vars[op.args[k].name] = param_slots[k];
    }

    void alloc_op(alloc_op_t op) override {
        vars[op.dst] = make_slot(op.type);
    }

    void ptr_to_op(ptr_to_op_t op) override {
        const Ty ptr = make_ty(morgana_type::mptr);

        if( op.function ) {
            std::string fn = resolve(op.target);
            Entry d = make_slot(ptr);
            emit_inst("store ptr @" + llvm_ident(fn) + ", ptr " + d.ptr + ", align " + std::to_string(word));
            vars[op.dst] = d;
            return;
        }

        Entry e = var(op.target);
        e.type = ptr;
        e.addr = true;
        vars[op.dst] = e;
    }

    void move_op(move_op_t op) override {
        auto it = vars.find(op.src);
        if( it != vars.end() ) { vars[op.dst] = it->second; return; }
        fn_alias[op.dst] = resolve(op.src);
    }

    // `load` doesn't copy: the name reads the same slot, as in the other backends (the optimizer
    // in src/codegen/passes.hpp counts on it)
    void load_op(load_op_t op) override {
        Entry e = var(op.src);
        e.addr = false;
        vars[op.dst] = e;
    }

    void pack_op(pack_op_t op) override {
        Entry d = make_slot(op.type);
        std::string tty = llvm_ty(op.type);

        for( std::size_t k = 0; k < op.elements.size(); k++ ) {
            const auto& decl = op.type.tuple.elements[k];
            Ty el = make_ty(decl.first, decl.second);
            const Entry& s = var(op.elements[k]);

            std::string gep = next_tmp();
            emit_inst(gep + " = getelementptr inbounds " + tty + ", ptr " + d.ptr
                      + ", i32 0, i32 " + std::to_string(k));

            if( s.addr ) {
                emit_inst("store ptr " + s.ptr + ", ptr " + gep + ", align " + std::to_string(word));
            } else if( is_tuple(el) ) {
                emit_memcpy(gep, s.ptr, size_of(el));
            } else {
                std::string el_ty = llvm_ty(el);
                std::string v = next_tmp();
                emit_inst(v + " = load " + el_ty + ", ptr " + s.ptr + ", align " + std::to_string(align_of(el)));
                emit_inst("store " + el_ty + " " + v + ", ptr " + gep + ", align " + std::to_string(align_of(el)));
            }
        }

        vars[op.dst] = d;
    }

    void deref_op(deref_op_t op) override {
        const Entry& src = var(op.src);
        std::string p;
        if( op.via_lea ) {
            p = src.ptr;
        } else {
            p = next_tmp();
            emit_inst(p + " = load ptr, ptr " + src.ptr + ", align " + std::to_string(word));
        }

        Entry d = make_slot(op.type);
        if( is_tuple(op.type) ) {
            emit_memcpy(d.ptr, p, d.slot_bytes, op.forced);
        } else {
            std::string lty = llvm_ty(op.type);
            std::string v = next_tmp();
            emit_inst(v + (op.forced ? " = load volatile " : " = load ") + lty + ", ptr " + p + ", align " + std::to_string(align_of(op.type)));
            emit_inst("store " + lty + " " + v + ", ptr " + d.ptr + ", align " + std::to_string(align_of(op.type)));
        }
        vars[op.dst] = d;
    }

    void store_op(store_op_t op) override {
        const Entry t = var(op.target);

        if( !op.value.literal ) {
            const Entry& s = var(op.value.text);
            if( is_tuple(s.type) && !s.addr ) {
                emit_memcpy(t.ptr, s.ptr, std::min(t.slot_bytes, size_of(s.type)));
                return;
            }
        }

        std::string v = eval_operand(op.value, t.type);
        emit_inst("store " + llvm_ty(t.type) + " " + v + ", ptr " + t.ptr
                  + ", align " + std::to_string(align_of(t.type)));
    }

    void storep_op(storep_op_t op) override {
        const Entry& p = var(op.ptr);
        std::string dst_p;
        if( op.via_lea ) {
            dst_p = p.ptr;
        } else {
            dst_p = next_tmp();
            emit_inst(dst_p + " = load ptr, ptr " + p.ptr + ", align " + std::to_string(word));
        }

        if( is_tuple(op.type) && !op.value.literal ) {
            const Entry& s = var(op.value.text);
            emit_memcpy(dst_p, s.ptr, size_of(op.type), op.forced);
            return;
        }

        std::string v = eval_operand(op.value, op.type);
        emit_inst((op.forced ? "store volatile " : "store ") + llvm_ty(op.type) + " " + v + ", ptr " + dst_p
                  + ", align " + std::to_string(align_of(op.type)));
    }

    void str_op(str_op_t op) override {
        ensure_header();
        auto it = strings.find(op.bytes);
        if( it == strings.end() ) {
            it = strings.emplace(op.bytes, nstrings++).first;

            std::string escaped;
            for( unsigned char ch : op.bytes ) {
                if( ch >= 32 && ch < 127 && ch != '"' && ch != '\\' ) {
                    escaped += static_cast<char>(ch);
                } else {
                    char buf[4];
                    std::snprintf(buf, sizeof(buf), "\\%02X", ch);
                    escaped += buf;
                }
            }

            std::size_t len = op.bytes.size();
            if( len == 0 ) {
                emit("@.LS%d = private unnamed_addr constant [0 x i8] zeroinitializer, align 1\n", it->second);
            } else {
                emit("@.LS%d = private unnamed_addr constant [%zu x i8] c\"%s\", align 1\n",
                     it->second, len, escaped.c_str());
            }
        }

        Entry d = make_slot(make_ty(morgana_type::mptr));
        emit_inst("store ptr @.LS" + std::to_string(it->second) + ", ptr " + d.ptr + ", align " + std::to_string(word));
        vars[op.dst] = d;
    }

    void call_op(call_op_t op) override {
        call_common(op.dst, op.ret, op.args, op.types, op.sret, &op.callee, nullptr, false);
    }

    void call_indirect_op(call_indirect_op_t op) override {
        Entry t = var(op.target);
        call_common(op.dst, op.ret, op.args, op.types, op.sret, nullptr, &t, op.via_lea);
    }

    void ret_op(ret_op_t op) override {
        if( current == entrypoint ) {
            if( !is_void(fn_ret) && !fn_sret && (!op.value.literal || !op.value.text.empty()) ) {
                std::string ec = eval_operand(op.value, make_ty(morgana_type::mi64));
                emit_inst("store i64 " + ec + ", ptr " + exit_code_ptr + ", align 8");
            }
            emit_inst("br label %__epilogue");
            block_terminated = true;
            return;
        }

        if( is_wide(fn_ret) ) {
            emit_inst("store " + llvm_ty(fn_ret) + " " + eval_operand(op.value, fn_ret) + ", ptr " + sret_ptr + ", align 8");
            emit_inst("ret void");
        } else if( fn_sret ) {
            if( op.value.literal )
                throw std::runtime_error("codegen: a tuple function can't return a literal");
            const Entry& s = var(op.value.text);
            emit_memcpy(sret_ptr, s.ptr, size_of(fn_ret));
            emit_inst("ret void");
        } else if( is_void(fn_ret) ) {
            emit_inst("ret void");
        } else {
            std::string v = from_bits(eval_operand(op.value, fn_ret), fn_ret);
            emit_inst("ret " + abi_ty(fn_ret) + " " + v);
        }
        block_terminated = true;
    }

    // `asm sideeffect` that does a Linux syscall on the larch: the number, then up to 6 args (i64).
    std::string syscall_asm(long number, const std::vector<std::string>& args, bool result) const {
        struct abi_t { const char* insn; const char* ret; const char* num; const char* regs[6]; const char* clob; };
        static const abi_t x86_64  { "syscall", "rax", "rax", { "rdi", "rsi", "rdx", "r10", "r8", "r9" }, ",~{rcx},~{r11}" };
        static const abi_t aarch64 { "svc #0", "x0", "x8", { "x0", "x1", "x2", "x3", "x4", "x5" }, "" };
        static const abi_t riscv64 { "ecall", "x10", "x17", { "x10", "x11", "x12", "x13", "x14", "x15" }, "" };
        if( !larch.linux_os() )
            throw std::runtime_error("codegen: syscall! has no meaning for the larch " + larch.arch + "-" + larch.os
                                     + " (only Linux)");
        const abi_t& a = larch.arch == "aarch64" ? aarch64 : larch.arch == "riscv64" ? riscv64 : x86_64;

        // The result shares its register with the 1st argument on aarch64/riscv64: tie them (`0`).
        std::string cons = result ? std::string("={") + a.ret + "}," : "";
        std::string list = "i64 " + std::to_string(number);
        cons += std::string("{") + a.num + "}";
        for( std::size_t k = 0; k < args.size() && k < 6; k++ ) {
            bool tied = result && std::string(a.regs[k]) == a.ret;
            cons += tied ? ",0" : std::string(",{") + a.regs[k] + "}";
            list += ", i64 " + args[k];
        }
        cons += std::string(a.clob) + ",~{memory}";
        return std::string(result ? "i64" : "void") + " asm sideeffect \"" + a.insn + "\", \"" + cons + "\"(" + list + ")";
    }

    void atomic_op(atomic_op_t op) override {
        if( op.op == "fence" ) { emit_inst("fence " + op.order); return; }
        if( op.op == "pause" ) {
            const char* hint = larch.arch == "x86_64" ? "pause" : larch.arch == "aarch64" ? "yield" : "nop";
            emit_inst(std::string("call void asm sideeffect \"") + hint + "\", \"\"()");
            return;
        }
        const std::size_t n = size_of(op.type);
        if( n > static_cast<std::size_t>(word) && larch.core && ! larch.linux_os() )
            throw std::runtime_error("codegen: this core has no atomic operations of more than 32 bits");

        const Ty type = make_ty(n == 1 ? morgana_type::mi8 : n == 2 ? morgana_type::mi16 : n == 4 ? morgana_type::mi32 : morgana_type::mi64);
        const std::string it = "i" + std::to_string(n * 8), align = ", align " + std::to_string(n);
        const std::string at = eval_operand(op.args[0], make_ty(morgana_type::mptr));
        std::vector<std::string> v;
        for( std::size_t k = 1; k < op.args.size(); k++ ) v.push_back(eval_operand(op.args[k], type));

        if( op.op == "store" ) { emit_inst("store atomic " + it + " " + v[0] + ", ptr " + at + " " + op.order + align); return; }

        std::string res = next_tmp();
        if( op.op == "load" ) emit_inst(res + " = load atomic " + it + ", ptr " + at + " " + op.order + align);
        else if( op.op == "cas" ) {
            const std::string fails = op.order == "release" ? "monotonic" : op.order == "acq_rel" ? "acquire" : op.order;
            emit_inst(res + " = cmpxchg ptr " + at + ", " + it + " " + v[0] + ", " + it + " " + v[1] + " " + op.order + " " + fails + align);
            const std::string old = next_tmp();
            emit_inst(old + " = extractvalue { " + it + ", i1 } " + res + ", 0");
            res = old;
        }
        else emit_inst(res + " = atomicrmw " + (op.op == "swap" ? "xchg" : op.op) + " ptr " + at + ", " + it + " " + v[0] + " " + op.order + align);

        if( op.dst.empty() ) return;
        Entry d = make_slot(op.type);
        emit_inst("store " + it + " " + res + ", ptr " + d.ptr + align);
        vars[op.dst] = d;
    }

    // LLVM chooses the registers. The ones that come out are first in its list, so they have other numbers there.
    void asm_op(asm_op_t op) override {
        const bool x86 = larch.arch == "x86_64", a64 = larch.arch == "aarch64", risc = larch.arch.rfind("riscv", 0) == 0;
        std::vector<std::size_t> number(op.parts.size()), outs;
        std::string cons, list, types;
        auto lty = [&](const AsmPart& p) { return p.reg == "reg" ? llvm_ty(p.type) : abi_ty(p.type); };
        auto where = [&](const AsmPart& p) -> std::string {
            if( p.reg == "reg" )  return "r";
            if( p.reg == "vreg" ) return x86 ? "x" : risc ? "f" : "w";
            return "{" + reg_constraint(p.reg) + "}";
        };
        auto comes_out = [](const AsmPart& p) { return p.place >= 0 || p.value < 0; };

        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            if(! comes_out(op.parts[k]) ) continue;
            cons  += (outs.empty() ? "=&" : ",=&") + where(op.parts[k]);
            types += (outs.empty() ? "" : ", ") + lty(op.parts[k]);
            number[k] = outs.size();
            outs.push_back(k);
        }
        std::size_t count = outs.size();
        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            const auto& p = op.parts[k];
            if( p.value < 0 ) continue;
            const std::string v = eval_operand(op.args[p.value], p.type);
            list += (list.empty() ? "" : ", ") + lty(p) + " " + (p.reg == "reg" ? v : from_bits(v, p.type));
            cons += (cons.empty() ? "" : ",") + (comes_out(p) ? std::to_string(number[k]) : where(p));
            if(! comes_out(p) ) number[k] = count;
            count++;
        }
        std::vector<std::string> lost{ "memory" };
        if( x86 ) lost.insert(lost.end(), { "dirflag", "fpsr", "flags" });
        else if(! risc ) lost.push_back("cc");
        for( const auto& r : op.clobbers ) if( const auto n = reg_constraint(r); n != "memory" && n != "flags" && n != "cc" ) lost.push_back(n);
        for( const auto& r : lost ) cons += (cons.empty() ? "~{" : ",~{") + r + "}";

        // a name of an operand gets in with a mark, because a `$` of the text is written twice
        const std::string text = asm_text(op, [&](std::size_t k, const std::string& form) {
            const auto& p = op.parts[k];
            const bool vector = is_float(p.type) ? p.reg != "reg" : p.reg == "vreg" || (x86 && p.reg.rfind("xmm", 0) == 0);
            const std::string bits = form.empty() ? std::to_string(8 * size_of(p.type)) : form;
            static const std::unordered_map<std::string, const char*> general{ { "8", "b" }, { "16", "w" }, { "32", "k" }, { "64", "q" } };
            static const std::unordered_map<std::string, const char*> arm{ { "32", "s" }, { "64", "d" }, { "128", "q" }, { "v", "v" } };
            std::string how;
            if( x86 && vector )       how = form.empty() || form == "128" ? "x" : form == "256" ? "t" : "?";
            else if( x86 )            how = general.count(bits) ? general.at(bits) : "?";
            else if( a64 && vector )  how = arm.count(bits) ? arm.at(bits) : "?";
            else if( a64 )            how = bits == "64" ? "x" : bits == "32" || form.empty() ? "w" : "?";
            else if(! form.empty() )  how = "?";
            if( how == "?" ) throw std::runtime_error("codegen: asm: `{" + std::to_string(k) + ":" + form + "}` isn't a form of an operand of " + larch.arch);
            return "\x01{" + std::to_string(number[k]) + (how.empty() ? "" : ":" + how) + "}";
        });
        std::string body;
        for( const char ch : text ) {
            const unsigned char u = static_cast<unsigned char>(ch);
            char hex[4];
            if( u == 1 )                                             body += "$";
            else if( u == '$' )                                      body += "$$";
            else if( u < 32 || u > 126 || u == '"' || u == '\\' )     { std::snprintf(hex, sizeof hex, "\\%02X", u); body += hex; }
            else                                                     body += ch;
        }

        const std::string ret = outs.empty() ? "void" : outs.size() == 1 ? types : "{ " + types + " }";
        const std::string all = outs.empty() ? "" : next_tmp();
        std::vector<std::string> to(op.parts.size());
        for( std::size_t k : outs ) if( op.parts[k].place >= 0 ) to[k] = eval_operand(op.args[op.parts[k].place], make_ty(morgana_type::mptr));
        emit_inst((outs.empty() ? "" : all + " = ") + "call " + ret + " asm sideeffect " + (x86 ? "inteldialect " : "") + "\"" + body + "\", \"" + cons + "\"(" + list + ")");
        for( std::size_t n = 0; n < outs.size(); n++ ) {
            const auto& p = op.parts[outs[n]];
            std::string v = all;
            if( outs.size() > 1 ) { v = next_tmp(); emit_inst(v + " = extractvalue " + ret + " " + all + ", " + std::to_string(n)); }
            if( p.reg != "reg" ) v = to_bits(v, p.type);
            if( p.place >= 0 ) emit_inst("store " + llvm_ty(p.type) + " " + v + ", ptr " + to[outs[n]] + ", align 1");
            else               save(op.dst, p.type, v);
        }
    }

    // clone and exit, as in x86_64-linux and aarch64-linux
    void thread_op(thread_op_t op) override {
        const bool x86 = larch.arch == "x86_64";
        if(! larch.linux_os() || (! x86 && larch.arch != "aarch64") ) { codegen_interface_methods::thread_op(op); return; }

        std::string list;
        for( std::size_t k = 0; k < op.args.size(); k++ )
            list += (k ? ", i64 " : "i64 ") + eval_operand(op.args[k], make_ty(morgana_type::mi64));

        if(! x86 && op.op == "start" ) list += ", i64 " + eval_operand(op.args[4], make_ty(morgana_type::mi64));

        // an `asm` leaves the registers of its inputs as they were
        if( op.op == "end" ) {
            emit_inst(std::string("call void asm sideeffect \"") + (x86
                ? "movl $$11, %eax\\0Asyscall\\0Axorl %edi, %edi\\0Amovl $$60, %eax\\0Asyscall\\0Aud2\", \"{rdi},{rsi},~{rax},~{rcx},~{r11},~{memory}"
                : "mov x8, #215\\0Asvc #0\\0Amov x0, xzr\\0Amov x8, #93\\0Asvc #0\", \"{x0},{x1},~{x8},~{memory}") + "\"(" + list + ")");
            return;
        }
        const std::string res = next_tmp();
        emit_inst(res + " = call i64 asm sideeffect \"" + (x86
            ? "movq %r8, -16(%rsi)\\0Amovq %r9, -8(%rsi)\\0Asubq $$16, %rsi\\0Amovq %rdx, %r10\\0A"
              "movl $$56, %eax\\0Asyscall\\0Atestq %rax, %rax\\0Ajnz 1f\\0Axorl %ebp, %ebp\\0Apopq %rax\\0Apopq %rdi\\0A"
              "call *%rax\\0Axorl %edi, %edi\\0Amovl $$60, %eax\\0Asyscall\\0A1: addq $$16, %rsi\", "
              "\"={rax},{r8},{r9},{rsi},{rdi},{rdx},~{rcx},~{r10},~{r11},~{memory}"
            : "stp x3, x5, [x1, #-16]!\\0Amov x8, #220\\0Asvc #0\\0Acbnz x0, 1f\\0A"
              "mov x29, xzr\\0Amov x30, xzr\\0Aldp x1, x0, [sp], #16\\0Ablr x1\\0Amov x0, xzr\\0Amov x8, #93\\0Asvc #0\\0A1: add x1, x1, #16\", "
              "\"={x0},{x3},{x5},{x1},0,{x2},{x4},~{x8},~{memory}") + "\"(" + list + ")");

        Entry d = make_slot(make_ty(morgana_type::mi64));
        emit_inst("store i64 " + res + ", ptr " + d.ptr + ", align 8");
        vars[op.dst] = d;
    }

    void syscall_op(syscall_op_t op) override {
        Ty i64_ty = make_ty(morgana_type::mi64);

        std::vector<std::string> args;
        for( std::size_t k = 0; k < op.args.size() && k < 6; k++ )
            args.push_back(eval_operand(op.args[k], i64_ty));

        std::string res = next_tmp();
        emit_inst(res + " = call " + syscall_asm(parse_lit(op.number), args, true));

        Entry d = make_slot(i64_ty);
        emit_inst("store i64 " + res + ", ptr " + d.ptr + ", align 8");
        vars[op.dst] = d;
    }

    // `frem` exact, like fmod in C, and without libm (the program has no libc): LLVM would call
    // fmod/fmodf. The x87 `fprem` loop, as in x86_64-linux. In double: the remainder of two halfs
    // or floats is exact, so it fits back in their own format.
    std::string exact_frem(const std::string& a, const std::string& b, const std::string& ft) {
        const Ty f64 = make_ty(morgana_type::mf64);
        auto widen = [&](const std::string& v) {
            if( ft == "double" ) return v;
            std::string r = next_tmp();
            emit_inst(r + " = fpext " + ft + " " + v + " to double");
            return r;
        };
        if( larch.arch != "x86_64" ) {
            // No x87 here: fmod by integers (FMOD_IR), defined once in this module.
            fmod_used = true;
            std::string r = next_tmp();
            emit_inst(r + " = call double @__carla_fmod(double " + widen(a) + ", double " + widen(b) + ")");
            if( ft == "double" ) return r;
            std::string n = next_tmp();
            emit_inst(n + " = fptrunc double " + r + " to " + ft);
            return n;
        }
        Entry x = make_slot(f64), y = make_slot(f64);
        emit_inst("store double " + widen(a) + ", ptr " + x.ptr + ", align 8");
        emit_inst("store double " + widen(b) + ", ptr " + y.ptr + ", align 8");
        emit_inst("call void asm sideeffect \"fldl ($1)\\0Afldl ($0)\\0A1:\\0Afprem\\0Afnstsw %ax\\0A"
                  "testb $$4, %ah\\0Ajnz 1b\\0Afstp %st(1)\\0Afstpl ($0)\", "
                  "\"r,r,~{ax},~{st},~{st(1)},~{fpsr},~{flags},~{memory}\"(ptr " + x.ptr + ", ptr " + y.ptr + ")");
        std::string r = next_tmp();
        emit_inst(r + " = load double, ptr " + x.ptr + ", align 8");
        if( ft == "double" ) return r;
        std::string n = next_tmp();
        emit_inst(n + " = fptrunc double " + r + " to " + ft);
        return n;
    }

    void float_op(const binary_op_t& op) {
        static const std::unordered_map<std::string, std::string> ops = {
            { "fadd", "fadd" }, { "fsub", "fsub" }, { "fmul", "fmul" }, { "fdiv", "fdiv" }, { "frem", "frem" },
            { "feq", "fcmp oeq" }, { "fne", "fcmp une" }, { "flt", "fcmp olt" },
            { "fle", "fcmp ole" }, { "fgt", "fcmp ogt" }, { "fge", "fcmp oge" },
        };
        const Ty& t = op.operand;
        std::string a = from_bits(eval_operand(op.a, t), t);
        std::string b = from_bits(eval_operand(op.b, t), t);
        if( op.op == "frem" ) { save(op.dst, t, to_bits(exact_frem(a, b, abi_ty(t)), t)); return; }
        std::string res = next_tmp();
        emit_inst(res + " = " + ops.at(op.op) + " " + abi_ty(t) + " " + a + ", " + b);

        if(! is_comparison_op(op.op) ) { save(op.dst, t, to_bits(res, t)); return; }
        std::string z = next_tmp();
        emit_inst(z + " = zext i1 " + res + " to " + llvm_ty(op.result));
        save(op.dst, op.result, z);
    }

    void float_cast(const cast_op_t& op) {
        std::string v = from_bits(eval_operand(Operand{ op.src, false }, op.from), op.from);
        const std::size_t from = size_of(op.from), to = size_of(op.to);
        std::string how;
        if( is_float(op.from) && is_float(op.to) ) how = from == to ? "bitcast" : from < to ? "fpext" : "fptrunc";
        else if( is_float(op.to) )                 how = is_signed_kind(op.from.kind) ? "sitofp" : "uitofp";
        else                                       how = is_signed_kind(op.to.kind)   ? "fptosi" : "fptoui";
        std::string r = next_tmp();
        emit_inst(r + " = " + how + " " + abi_ty(op.from) + " " + v + " to " + abi_ty(op.to));
        save(op.dst, op.to, to_bits(r, op.to));
    }

    void binary_op(binary_op_t op) override {
        if( is_float_op(op.op) ) { float_op(op); return; }

        Ty op_ty = is_ptr(op.operand) ? make_ty(morgana_type::mu64) : op.operand;
        std::string lty = llvm_ty(op_ty);

        std::string a = eval_operand(op.a, op_ty);
        std::string b = eval_operand(op.b, op_ty);
        const std::string& o = op.op;
        if( is_wide(op_ty) && (o == "shl" || o == "shr" || o == "sar") ) {      // like the processor does
            std::string amount = next_tmp();
            emit_inst(amount + " = and " + lty + " " + b + ", " + std::to_string(size_of(op_ty) * 8 - 1));
            b = amount;
        }
        std::string res = next_tmp();

        if( o == "add" || o == "sub" || o == "mul" || o == "and" || o == "or" || o == "xor"
            || o == "shl" || o == "sdiv" || o == "udiv" || o == "srem" || o == "urem" ) {
            emit_inst(res + " = " + o + " " + lty + " " + a + ", " + b);
        } else if( o == "shr" ) {
            emit_inst(res + " = lshr " + lty + " " + a + ", " + b);
        } else if( o == "sar" ) {
            emit_inst(res + " = ashr " + lty + " " + a + ", " + b);
        } else {
            static const std::unordered_map<std::string, std::string> cc = {
                { "eq",  "eq"  }, { "ne",  "ne"  },
                { "slt", "slt" }, { "sle", "sle" }, { "sgt", "sgt" }, { "sge", "sge" },
                { "ult", "ult" }, { "ule", "ule" }, { "ugt", "ugt" }, { "uge", "uge" },
            };
            auto it = cc.find(o);
            if( it == cc.end() )
                throw std::runtime_error("codegen: unknown binary operation '" + o + "'");

            std::string cmp = next_tmp();
            emit_inst(cmp + " = icmp " + it->second + " " + lty + " " + a + ", " + b);
            Ty rty = is_ptr(op.result) ? make_ty(morgana_type::mu64) : op.result;
            std::string r_lty = llvm_ty(rty);
            if( r_lty == "i1" ) {
                res = cmp;
            } else {
                emit_inst(res + " = zext i1 " + cmp + " to " + r_lty);
            }
            op_ty = rty;
        }

        std::string final_val = coerce(res, op_ty, op.result);
        Entry d = make_slot(op.result);
        emit_inst("store " + llvm_ty(op.result) + " " + final_val + ", ptr " + d.ptr
                  + ", align " + std::to_string(align_of(op.result)));
        vars[op.dst] = d;
    }

    // made by the optimizer: cond ? a : b, with no jump
    void select_op(select_op_t op) override {
        const Entry& c = var(op.cond);
        Ty cty = c.addr ? make_ty(morgana_type::mptr) : c.type;
        std::string cv = eval_operand(Operand{ op.cond, false }, cty);
        std::string test = next_tmp();
        emit_inst(test + " = icmp ne " + llvm_ty(cty) + " " + cv + ", " + (is_ptr(cty) ? "null" : "0"));
        std::string a = eval_operand(op.a, op.type);
        std::string b = eval_operand(op.b, op.type);
        std::string r = next_tmp(), lty = llvm_ty(op.type);
        emit_inst(r + " = select i1 " + test + ", " + lty + " " + a + ", " + lty + " " + b);
        Entry d = make_slot(op.type);
        emit_inst("store " + lty + " " + r + ", ptr " + d.ptr + ", align " + std::to_string(align_of(op.type)));
        vars[op.dst] = d;
    }

    void cast_op(cast_op_t op) override {
        if( is_float(op.from) || is_float(op.to) ) { float_cast(op); return; }

        const Entry& s = var(op.src);
        Ty src_ty = s.addr ? make_ty(morgana_type::mptr) : op.from;
        if( src_ty.kind == morgana_type::unknown ) src_ty = s.type;

        std::string val = eval_operand(Operand{ op.src, false }, src_ty);
        std::string casted = coerce(val, src_ty, op.to);

        Entry d = make_slot(op.to);
        emit_inst("store " + llvm_ty(op.to) + " " + casted + ", ptr " + d.ptr
                  + ", align " + std::to_string(align_of(op.to)));
        vars[op.dst] = d;
    }

    void label_op(label_op_t op) override {
        std::string lbl = label_name(op.name);
        if( !block_terminated ) {
            emit_inst("br label %" + lbl);
        }
        fn_body += lbl + ":\n";
        block_terminated = false;
    }

    void br_op(br_op_t op) override {
        if( !block_terminated ) {
            emit_inst("br label %" + label_name(op.target));
            block_terminated = true;
        }
    }

    void branch_op(branch_op_t op) override {
        const Entry& c = var(op.cond);
        Ty cty = c.addr ? make_ty(morgana_type::mptr) : c.type;
        std::string val = eval_operand(Operand{ op.cond, false }, cty);
        std::string cmp = next_tmp();
        std::string zero = is_ptr(cty) ? "null" : "0";
        emit_inst(cmp + " = icmp " + std::string(op.nonzero ? "ne " : "eq ") + llvm_ty(cty) + " " + val + ", " + zero);

        std::string fall = "L_fall_" + std::to_string(fall_id++);
        emit_inst("br i1 " + cmp + ", label %" + label_name(op.target) + ", label %" + fall);
        fn_body += fall + ":\n";
        block_terminated = false;
    }

    void loc_load_op(loc_load_op_t op) override {
        std::string v64 = loc_read(op.loc);
        Ty rty = unsigned_type(op.loc.bits);
        std::string val = coerce(v64, make_ty(morgana_type::mu64), rty);

        Entry d = make_slot(rty);
        emit_inst("store " + llvm_ty(rty) + " " + val + ", ptr " + d.ptr
                  + ", align " + std::to_string(align_of(rty)));
        vars[op.dst] = d;
    }

    void loc_store_op(loc_store_op_t op) override {
        std::string v64 = eval_operand(op.value, make_ty(morgana_type::mu64));
        loc_write(op.loc, v64);
    }

    void loc_get_op(loc_get_op_t op) override {
        std::string v64 = loc_read(op.loc);
        std::string cur = v64;

        if( op.lo ) {
            std::string sh = next_tmp();
            emit_inst(sh + " = lshr i64 " + cur + ", " + std::to_string(op.lo));
            cur = sh;
        }
        if( op.width < 64 ) {
            std::string mk = next_tmp();
            emit_inst(mk + " = and i64 " + cur + ", " + std::to_string(width_mask(op.width)));
            cur = mk;
        }

        std::string final_val = coerce(cur, make_ty(morgana_type::mu64), op.type);
        Entry d = make_slot(op.type);
        emit_inst("store " + llvm_ty(op.type) + " " + final_val + ", ptr " + d.ptr
                  + ", align " + std::to_string(align_of(op.type)));
        vars[op.dst] = d;
    }

    void loc_set_op(loc_set_op_t op) override {
        std::string v64 = eval_operand(op.value, make_ty(morgana_type::mu64));
        if( op.width < 64 ) {
            std::string mk = next_tmp();
            emit_inst(mk + " = and i64 " + v64 + ", " + std::to_string(width_mask(op.width)));
            v64 = mk;
        }
        if( op.lo ) {
            std::string sh = next_tmp();
            emit_inst(sh + " = shl i64 " + v64 + ", " + std::to_string(op.lo));
            v64 = sh;
        }

        std::string cur = loc_read(op.loc);
        std::uint64_t field = width_mask(op.width) << op.lo;
        std::uint64_t keep  = ~field & width_mask(op.loc.bits);

        std::string masked = next_tmp();
        emit_inst(masked + " = and i64 " + cur + ", " + std::to_string(keep));
        std::string merged = next_tmp();
        emit_inst(merged + " = or i64 " + masked + ", " + v64);

        loc_write(op.loc, merged);
    }

    void extract_op(extract_op_t op) override {
        const Entry& s = var(op.src);
        std::string gep = next_tmp();
        emit_inst(gep + " = getelementptr inbounds " + llvm_ty(s.type) + ", ptr " + s.ptr
                  + ", i32 0, i32 " + std::to_string(op.index));

        Entry d = make_slot(op.type);
        if( is_tuple(op.type) ) {
            emit_memcpy(d.ptr, gep, d.slot_bytes);
        } else {
            std::string lty = llvm_ty(op.type);
            std::string v = next_tmp();
            emit_inst(v + " = load " + lty + ", ptr " + gep + ", align " + std::to_string(align_of(op.type)));
            emit_inst("store " + lty + " " + v + ", ptr " + d.ptr + ", align " + std::to_string(align_of(op.type)));
        }
        vars[op.dst] = d;
    }
};

inline std::size_t llvm_ir::size_of(const Ty& t) {
    if( is_tuple(t) ) return tuple_layout(t.tuple);
    if( is_void(t) )  return 0;
    if( is_vec(t) )   return t.bits / 8;
    if( auto s = fixed_size(t.kind) ) return *s;
    return word; // int, uint, ptr: 8, or 4 on a 32-bit larch
}

inline std::size_t llvm_ir::align_of(const Ty& t) {
    if( is_tuple(t) ) {
        std::size_t a = 1;
        tuple_layout(t.tuple, &a);
        return a;
    }
    if( is_vec(t) ) return std::min<std::size_t>(t.bits / 8, 16);
    std::size_t s = size_of(t);
    return s == 0 ? 1 : std::min<std::size_t>(s, 8);
} 

#include "src/codegen/interface.hpp"
#include "src/externs.hpp"
#include "src/idf.hpp"
#include "libs.hpp"
#include "samar.hpp"
// larch_t and extra_key: llvm/asmgen.hpp, which exports.hpp includes before this file

#include <array>
#include <fstream>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

/*
 * Builds the IR of `llvm` for its larch (`--larch:<arch>-<os>` of Carla, the host if none), with
 * the runners of `llvm::<os>` in the Sake. What the Sake receives besides the usual paths:
 *   {triple} {larch} {larch_arch}  the machine;
 *   {cross}       "yes" when the larch isn't the machine that builds (ld.lld links it);
 *   {llc_flags}   what llc needs for the larch (e.g. rv64gc);
 *   {glibc}       Linux only: "yes" (found for the larch: linked), "no" (not found: freestanding)
 *                 or "off" (the `--nolibc` trick). Optional: Carla's programs need no libc;
 *   {crt_begin} {crt_end}  the glibc startup files, -lc and the dynamic loader ("" without it);
 *   {rtlib}       libgcc (or compiler-rt) of the larch when there is one ("" if not): a safety net
 *                 for routines llc may call; the float16 ones are in the IR (F16_IR).
 */
class llvm_ir_behaviour : public behaviour_interface_methods {
public:
    llvm_ir_behaviour() { max_int = 2048; }

    bool supports_libs() const override { return true; }

    // `llvm@<larch>`: int, uint and ptr have the larch's size (4 bytes on the chips)
    void configure(const std::string& spec) override {
        larch    = larch_t::parse(spec);
        index_sz = larch.word();
    }

    void build(char *sake, std::filesystem::path path, std::string output, std::string extra) override {
        if( larch.chip ) return build_chip(sake, path, output);
        if( larch.core ) return build_core(sake, path, output);

        const larch_t host  = larch_t::host();
        const bool windows  = larch.os == "windows";
        const bool cross    = larch.arch != host.arch || larch.os != host.os;

        auto _asm    = (path / "asm.s").string();
        auto obj     = (path / (windows ? "m.obj" : "m.o")).string();
        auto bin     = (path / (windows ? "bin.exe" : "bin")).string();
        auto archive = (path / "archive.a").string();
        auto shared  = (path / (windows ? "shared.dll" : "shared.so")).string();

        std::string glibc = "no", crt_begin, crt_end;
        if( larch.linux_os() ) {
            if( extra_key(extra, "libc") == "off" ) glibc = "off";
            else if( auto g = find_glibc(larch, cross) ) {
                glibc = "yes";
                if( output == "native-bin" )
                    crt_begin = sh_quote(g->crt1) + " " + sh_quote(g->crti);
                crt_end = "-L " + sh_quote(g->dir) + " -lc";
                if( output == "native-bin" )
                    crt_end += " " + sh_quote(g->crtn) + " -dynamic-linker " + loader(larch);
            }
        }

        std::string link_flags = windows ? windows_flags(output) : linux_flags(output);
        std::string llc_flags  = larch.llc_flags();
        std::string rtlib      = windows ? "" : rt_library(larch, cross).value_or("");
        std::string spec       = larch.name();

        SamarState *samar = __samar_load(sake);
        auto push = [&](const char* k, const std::string& v) { __samar_push_arg(samar, (char*) k, (char*) v.c_str()); };
        push("asm", shell_path(_asm));       push("obj", shell_path(obj));         push("bin", shell_path(bin));
        push("archive", shell_path(archive)); push("shared", shell_path(shared));  push("libs", link_flags);
        push("triple", larch.triple()); push("larch", spec); push("larch_arch", larch.arch);
        push("cross", cross ? "yes" : "no");
        push("llc_flags", llc_flags);
        push("glibc", glibc);    push("crt_begin", crt_begin); push("crt_end", crt_end);
        push("rtlib", rtlib.empty() ? "" : sh_quote(rtlib));

        __samar_call_runner(samar, (char*) ("llvm::" + larch.os + "::" + runner(output)).c_str());
    }

private:
    larch_t larch = larch_t::host();

    struct glibc_t { std::string dir, crt1, crti, crtn; };

    // ---------------------------------------------------------
    // A bare core (`llvm@armv7em+fp`): Carla's code for any chip with that core, as a static
    // library (`llvm::no_os::static_archive`). The rest is the user's (startup, linker script,
    // vendor HAL): it calls `__carla_start` and gives `__carla_board_write`, `__carla_board_alloc`
    // and `__carla_board_free`; memcpy & co. and the runtime routines (__aeabi_*) come from its
    // toolchain (newlib, libgcc).
    // ---------------------------------------------------------

    void build_core(char *sake, const std::filesystem::path& path, const std::string& output) {
        const core_t& c = *larch.core;
        if( output != "static-archive" )
            throw std::runtime_error("llvm@" + c.name + " is a bare core, with no board to make a " + output
                + " for: use the static-archive output and link it with the startup and linker script of "
                  "your chip, or a chip (e.g. --larch:stm32f405)");

        auto p = [&](const char* f) { return (path / f).string(); };
        SamarState *samar = __samar_load(sake);
        auto push = [&](const char* k, const std::string& v) { __samar_push_arg(samar, (char*) k, (char*) v.c_str()); };
        push("asm", shell_path(p("asm.s"))); push("obj", shell_path(p("m.o"))); push("archive", shell_path(p("archive.a")));
        push("larch", c.name);   push("triple", c.triple); push("board", "no");
        push("llc_flags", "-mtriple=" + c.triple + " " + c.llc);
        push("rtlib", "");
        __samar_call_runner(samar, (char*) "llvm::no_os::static_archive");
    }

    // ---------------------------------------------------------
    // A chip (`llvm@stm32f405`): its core and its board. Runners of `llvm::no_os` (bare metal: the
    // linker script made here) or `llvm::esp_idf` (an ESP-IDF project made here, with the program
    // as a library).
    // ---------------------------------------------------------

    void build_chip(char *sake, const std::filesystem::path& path, const std::string& output) {
        const chip_t& c = *larch.chip;
        const core_t& core = *larch.core;
        if( output != "native-bin" )
            throw std::runtime_error(std::string("llvm@") + c.name + " only makes native-bin (a firmware); "
                "for a library of its core use --larch:" + core.name + " with static-archive");

        // -mtriple: with the triple only in the module, llc calls __truncdfsf2 & co. on the eabihf
        // core with the floats in VFP registers, which no libgcc or compiler-rt takes there; with
        // it, the EABI's __aeabi_d2f & co., always with the floats in core registers.
        auto p = [&](const char* f) { return (path / f).string(); };
        std::string rtlib = core_rtlib(core).value_or("");

        SamarState *samar = __samar_load(sake);
        auto push = [&](const char* k, const std::string& v) { __samar_push_arg(samar, (char*) k, (char*) v.c_str()); };
        push("asm", shell_path(p("asm.s"))); push("obj", shell_path(p("m.o")));
        push("larch", c.name);   push("triple", core.triple); push("board", "yes");
        push("llc_flags", "-mtriple=" + core.triple + " " + core.llc);
        push("rtlib", rtlib.empty() ? "" : sh_quote(rtlib));

        if( c.idf ) {
            auto idf = path / "carla-idf";
            write_idf_project(idf);
            push("idf", shell_path(idf.string())); push("idf_target", c.idf);
            push("lib", shell_path((idf / "main" / "libcarla.a").string()));
            push("bin", shell_path(p("flash.bin")));
            __samar_call_runner(samar, (char*) "llvm::esp_idf::native_bin");
            return;
        }

        write_linker_script(c, path / "board.ld");
        push("ld_script", shell_path(p("board.ld")));
        push("elf", shell_path(p("firmware.elf"))); push("bin", shell_path(p("firmware.bin"))); push("hex", shell_path(p("firmware.hex")));
        push("cpu_flags", core.gcc);
        __samar_call_runner(samar, (char*) "llvm::no_os::native_bin");
    }

    static std::string hex(std::uint32_t v) {
        char b[16];
        std::snprintf(b, sizeof b, "0x%08X", v);
        return b;
    }

    // Flash: the vector table first (the core reads the stack and reset there), code, constants, and
    // the first values of .data, which the reset (boards/stm32.c) copies to RAM. 1 KiB of RAM is kept
    // for the stack, which starts at the end of RAM; alloc() takes from the end of .bss to there.
    static void write_linker_script(const chip_t& c, const std::filesystem::path& f) {
        idf_project::write_file(f,
            "/* Made by Morgana (llvm/behaviour.hpp) for " + std::string(c.name) + " */\n"
            "ENTRY(__carla_reset)\n"
            "MEMORY {\n"
            "    FLASH (rx) : ORIGIN = " + hex(c.flash) + ", LENGTH = " + hex(c.flash_len) + "\n"
            "    RAM (rwx)  : ORIGIN = " + hex(c.ram) + ", LENGTH = " + hex(c.ram_len) + "\n"
            "}\n"
            "_estack = ORIGIN(RAM) + LENGTH(RAM);\n"
            "_heap_end = _estack - 0x400;\n"
            "SECTIONS {\n"
            "    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH\n"
            "    .text : { *(.text .text.*) } > FLASH\n"
            "    .rodata : { *(.rodata .rodata.*) . = ALIGN(4); } > FLASH\n"
            "    .ARM.exidx : { *(.ARM.exidx*) } > FLASH\n"
            "    _sidata = LOADADDR(.data);\n"
            "    .data : { . = ALIGN(4); _sdata = .; *(.data .data.*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH\n"
            "    .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.bss .bss.* COMMON) . = ALIGN(4); _ebss = .; } > RAM\n"
            "    /DISCARD/ : { *(.ARM.attributes) *(.comment) }\n"
            "}\n");
    }

    // An IDF project whose `main` component is the program (libcarla.a, with app_main).
    static void write_idf_project(const std::filesystem::path& idf) {
        idf_project::write(idf, "carla", "carla.c",
            // each one uses the other (the program calls carla_*.c, and the IDF calls app_main): CMake finds the order
            "add_library(carla_program STATIC IMPORTED GLOBAL)\n"
            "set_target_properties(carla_program PROPERTIES IMPORTED_LOCATION \"${CMAKE_CURRENT_SOURCE_DIR}/libcarla.a\"\n"
            "    INTERFACE_LINK_LIBRARIES ${COMPONENT_LIB})\n"
            "target_link_libraries(${COMPONENT_LIB} INTERFACE carla_program)\n"
            "target_link_libraries(${COMPONENT_LIB} INTERFACE \"-u app_main\")\n");
        idf_project::write_file(idf / "main" / "carla.c", "/* app_main is in libcarla.a */\n");
    }

    // The runtime of the core (__aeabi_dadd and the other float and 64-bit routines that llc calls):
    // MORGANA_RTLIB when set, the libgcc of a gcc for it, or clang's compiler-rt.
    static std::optional<std::string> core_rtlib(const core_t& c) {
        if( const char* env = std::getenv("MORGANA_RTLIB"); env && *env ) return std::string(env);
        std::vector<std::string> cmds;
        if( c.arm ) cmds.push_back("arm-none-eabi-gcc " + c.gcc + " -print-libgcc-file-name");
        else {
            cmds.push_back("riscv32-esp-elf-gcc " + c.gcc + " -print-libgcc-file-name");
            cmds.push_back("riscv64-unknown-elf-gcc " + c.gcc + " -print-libgcc-file-name");
        }
        cmds.push_back("clang --target=" + c.triple + " --rtlib=compiler-rt -print-libgcc-file-name");
        for( const auto& cmd : cmds )
            if( auto r = command_output(cmd); r && is_file(*r) ) return *r;
        return std::nullopt;
    }

    static std::string sh_quote(const std::string &s) {
        std::string r = "'";
        for( char c : s ) {
            if( c == '\'' ) r += "'\\''";
            else            r += c;
        }
        return r + "'";
    }

    // stdout of a command, trimmed; nothing when it fails or says nothing
    static std::optional<std::string> command_output(const std::string &command) {
        FILE *pipe = popen((command + " 2>/dev/null").c_str(), "r");
        if( !pipe ) return std::nullopt;

        std::string result;
        std::array<char, 4096> buffer{};
        while( fgets(buffer.data(), buffer.size(), pipe) ) result += buffer.data();

        if( pclose(pipe) != 0 ) return std::nullopt;
        while( !result.empty() && (result.back() == '\n' || result.back() == '\r' || result.back() == ' ') )
            result.pop_back();
        if( result.empty() ) return std::nullopt;
        return result;
    }

    static bool is_file(const std::filesystem::path& p) {
        std::error_code ec;
        return std::filesystem::is_regular_file(p, ec) && !ec;
    }

    // `<cc> -print-file-name=x` answers x itself when it doesn't have it
    static std::optional<std::string> gcc_file(const std::string& cc, const std::string& name) {
        auto r = command_output(cc + " -print-file-name=" + name);
        if( !r || *r == name || !is_file(*r) ) return std::nullopt;
        return std::filesystem::path(*r).lexically_normal().string();
    }

    // The glibc of the larch: the host's (its gcc knows where), or one for cross compiling
    // (its gcc, `<arch>-linux-gnu-gcc`, or its sysroot, e.g. pacman's aarch64-linux-gnu-glibc).
    static std::optional<glibc_t> find_glibc(const larch_t& larch, bool cross) {
        const std::string gnu = larch.arch + "-linux-gnu";
        std::vector<std::string> ccs;
        if( !cross ) ccs.push_back("gcc");
        ccs.push_back(gnu + "-gcc");

        for( const auto& cc : ccs ) {
            auto crt1 = gcc_file(cc, "crt1.o"), crti = gcc_file(cc, "crti.o"), crtn = gcc_file(cc, "crtn.o");
            if( crt1 && crti && crtn )
                return glibc_t{ std::filesystem::path(*crt1).parent_path().string(), *crt1, *crti, *crtn };
        }

        if( !cross ) return std::nullopt;
        for( const std::string dir : { "/usr/" + gnu + "/lib", "/usr/" + gnu + "/usr/lib", "/usr/" + gnu + "/libc/usr/lib" } ) {
            auto f = [&](const char* n) { return (std::filesystem::path(dir) / n).string(); };
            if( is_file(f("crt1.o")) && is_file(f("crti.o")) && is_file(f("crtn.o")) )
                return glibc_t{ dir, f("crt1.o"), f("crti.o"), f("crtn.o") };
        }
        return std::nullopt;
    }

    // Where the loader is on the larch (a path of the machine that runs it, not of this one).
    static std::string loader(const larch_t& larch) {
        if( larch.arch == "aarch64" ) return "/lib/ld-linux-aarch64.so.1";
        if( larch.arch == "riscv64" ) return "/lib/ld-linux-riscv64-lp64d.so.1";
        return "/lib64/ld-linux-x86-64.so.2";
    }

    // libgcc of the larch; for a cross build without its gcc, clang's compiler-rt (when installed).
    static std::optional<std::string> rt_library(const larch_t& larch, bool cross) {
        std::vector<std::string> cmds;
        if( !cross ) cmds.push_back("gcc -print-libgcc-file-name");
        cmds.push_back(larch.arch + "-linux-gnu-gcc -print-libgcc-file-name");
        cmds.push_back("clang --target=" + larch.triple() + " --rtlib=compiler-rt -print-libgcc-file-name");
        for( const auto& c : cmds )
            if( auto r = command_output(c); r && is_file(*r) ) return *r;
        return std::nullopt;
    }

    std::string user_libs(bool rpath) const {
        auto lib_dir = (std::filesystem::current_path() / "libs").string();
        const char *home = std::getenv("HOME");
        auto home_lib = home ? (std::filesystem::path(home) / ".carla" / "shared").string() : std::string{};

        std::string flags = " -L " + sh_quote(lib_dir);
        if( !home_lib.empty() ) flags += " -L " + sh_quote(home_lib);

        bool has_shared = false;
        for( const auto &lib : libs ) {
            switch( lib.kind ) {
                case lib_kind::shared:  flags += " -l" + lib.name; has_shared = true; break;
                case lib_kind::static_: flags += " -Bstatic -l" + lib.name + " -Bdynamic"; break;
            }
        }

        if( rpath && has_shared ) {
            flags += " -rpath " + sh_quote(lib_dir);
            if( !home_lib.empty() ) flags += " -rpath " + sh_quote(home_lib);
        }
        return flags;
    }

    std::string linux_flags(const std::string &output) const {
        if( output == "static-archive" ) return "";
        return user_libs(true);
    }

    // The entry returns to Windows; kernel32 has what the stdlib calls (WriteFile, VirtualAlloc).
    std::string windows_flags(const std::string &output) const {
        if( output == "static-archive" ) return "";
        return user_libs(false) + " -lmsvcrt -lkernel32";
    }
};
