#pragma once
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
