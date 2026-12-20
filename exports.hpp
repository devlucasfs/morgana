#pragma once


#define EXTENSORS(E) \
E("x86_64-linux", x86_64_linux, x86_64_linux_behaviour, "_start")       \
E("x86_64-windows", x86_64_windows, x86_64_windows_behaviour, "_start") \
E("avr_atmega328p", avr_atmega328p, avr_atmega328p_behaviour, "_start") \
E("xtensa_lx7", xtensa_lx7, xtensa_lx7_behaviour, "app_main")           \
E("llvm-gnu", llvm_gnu, llvm_gnu_behaviour, "__carla_unreachable") 
// exports.hpp has a pasted copy of this file: `pragma once` alone can't see that it's the same one
#ifndef MORGANA_X86_64_LINUX_ASMGEN
#define MORGANA_X86_64_LINUX_ASMGEN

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
#include "x86_64-linux/optimize.hpp"
#include "x86_64-linux/regalloc.hpp"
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
 *     the F16C instructions. A float literal is the bits of the number;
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

    enum R { RAX, RCX, RDX, RSI, RDI, R8, R9, R10, R11, RBX, R12, R13, R14, R15 };

    static constexpr int XMM = 16;

    static int gpr_of(const Entry& e) { return e.reg < XMM ? e.reg : -1; }
    static int xmm_of(const Entry& e) { return e.reg >= XMM ? e.reg - XMM : -1; }

    struct Abi {
        std::vector<R>      args;           // registers of the first arguments
        x86_regalloc::Pools pools;
        std::size_t         home;           // bytes the caller reserves for the callee below the stack arguments
        R                   early;          // scratch of early_return: not one of the first three arguments
        int                 vsum_temps;     // how many of xmm4.. can be lost
        std::size_t         fargs;          // floats are passed in xmm0..
        bool                positional;     // argument k is in register k of its kind, counting both kinds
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
            0, RCX, 4, 8, false,
        };
        return sysv;
    }

    std::size_t out_area = 0;         // with `home`: bottom of the frame, where calls leave their arguments

    const Ins*          prog = nullptr;
    std::size_t         pc = 0, fn_first = 0;
    x86_regalloc::Plan  plan;         // of the current function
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
        };
        return t[r][size == 1 ? 0 : size == 2 ? 1 : size == 4 ? 2 : 3];
    }

    static std::string sfx(std::size_t size) {
        return size == 1 ? "b" : size == 2 ? "w" : size == 4 ? "l" : "q";
    }

    static std::string imm(long long v) { return "$" + std::to_string(v); }

    static std::string mem(long off, long delta = 0) {
        return std::to_string(-off + delta) + "(%rbp)";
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
        if( size_of(t) == 2 ) I("vcvtph2ps", xn(x), xn(x));
        return x;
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
        if( d.slot_bytes == 2 ) { I("vcvtps2ph", "$0, " + xn(x), xn(0)); x = 0; }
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

        Operand a = op.a, b = op.b;
        auto reg = [&](const Operand& x) { return x.literal ? -1 : xmm_of(var(x.text)); };
        Entry d = make_result(op.result);
        int w = work_xmm(d);
        if( xmm_of(d) >= 0 && reg(b) == w && reg(a) != w ) {        // must not destroy `b`
            if( o == "fadd" || o == "fmul" ) std::swap(a, b);
            else                             w = 0;
        }
        const int x = fvalue(a, t, w);
        if( x != w ) I("movaps", xn(x), xn(w));
        I(o.substr(1) + s, fsource(b, t, 1), xn(w));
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
                I("jmp", done);
                put_label(big);                              // half of it, keeping the bit that decides the rounding
                I("movq", "%rax", "%rcx");
                I("shrq", "$1", "%rcx");
                I("andl", "$1", "%eax");
                I("orq", "%rax", "%rcx");
                I(cvt, "%rcx", xn(w));
                I(std::string("add") + fs(size), xn(w), xn(w));
                put_label(done);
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

    virtual void open_symbol(const std::string& name) {
        const char* id = c(name);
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

    // the entrypoint isn't called by a function: it has its own start and end
    virtual void open_entry() {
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
             "movl $60, %%eax\n"
             "syscall\n");
    }

    void call_common(const std::string& dst, const Ty& ret, std::vector<Operand> args, const std::vector<Ty>& types,
                     bool sret, const std::string* direct, const Entry* target, bool target_lea) {
        for( std::size_t k = 0; k < args.size(); k++ ) {             // these go by pointer
            if(! args[k].literal || ! is_wide(types[k]) ) continue;
            const std::string name = "#" + args[k].text + ":" + std::to_string(size_of(types[k]));
            if(! vars.count(name) ) vars[name] = make_slot(types[k]);
            wide_copy(wide_words(args[k], size_of(types[k]) / 8), words_at("%rbp", -vars[name].off), size_of(types[k]) / 8);
            args[k] = Operand{ name, false };
        }

        const std::vector<R>& ARG = abi().args;
        const std::size_t home = abi().home;

        Entry d;
        const bool has_ret = ! is_void(ret);
        if( has_ret ) d = make_result(ret);

        std::size_t nstack = 0;
        const std::vector<Place> place = places(types, sret, nstack);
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

        if( has_ret && is_float(ret) )        fput(0, d);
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
            return words_at("%rbp", -e.off);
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
        const Words buffer = words_at("%rbp", -alloca_bytes(n * 16, 8)), count = wide_words(amount, n);
        const Words other = words_at("%rbp", buffer.disp + static_cast<long>(n) * 8);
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

    bool uses_multiply = false, uses_divide = false;        // the routines that this object needs
    bool wrote_multiply = false, wrote_divide = false;

    void wide_routines() {
        if( uses_multiply && ! wrote_multiply ) { emit(".text%s\n", x86_wide::multiply); wrote_multiply = true; }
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
        const Words d = words_at("%rbp", -e.off);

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

        const Words d = words_at("%rbp", -e.off);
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
        using namespace x86_optimize;

        auto each = [&](auto change) {              // every function, prologue to epilogue
            Code out, body;
            bool open = false;
            for( auto& it : ins.set ) {
                open |= std::holds_alternative<struct prologue>(it);
                const bool end = open && std::holds_alternative<struct epilogue>(it);
                (open ? body : out).push_back(std::move(it));
                if(! end ) continue;
                for( auto& r : change(std::move(body)) ) out.push_back(std::move(r));
                body = {};
                open = false;
            }
            for( auto& it : body ) out.push_back(std::move(it));
            ins.set = std::move(out);
        };

        // `a > b` is `b < a`: a chain of `sbb` only answers `<` and `>=`
        for( auto& it : ins.set ) {
            auto* b = std::get_if<struct binary_op>(&it);
            if(! b || ! is_wide(b->operand) || b->op.size() != 3 ) continue;
            const std::string order = b->op.substr(1);
            if( order != "gt" && order != "le" ) continue;
            b->op = b->op[0] + std::string(order == "gt" ? "lt" : "ge");
            std::swap(b->a, b->b);
        }

        each([](Code c) { unique_names(c); return c; });
        ins.set = inline_calls(std::move(ins.set), entrypoint);
        each([&](Code c) {
            return optimize_function(std::move(c), entrypoint, [](const Ty& t) { return size_of(t); });
        });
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

        x86_optimize::Code body;
        for( std::size_t i = fn_first; ; i++ ) {
            body.push_back(prog->set[i]);
            if( std::holds_alternative<struct epilogue>(prog->set[i]) ) break;
        }
        x86_optimize::Shape s(body, false);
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

    void prologue(prologue_t prologue) override {
        std::size_t last = pc;
        while( ! std::holds_alternative<struct epilogue>(prog->set[last]) ) last++;

        fn_first = pc;
        plan = x86_regalloc::Pass(prog->set, pc, last, abi().pools).run(
            [](const Ty& t) { return size_of(t); }, [](morgana_type k) { return is_signed_kind(k); });
        by_slot.assign(plan.slots.size(), {});
        saved_at.clear();
        answered = { 1, 0 };
        known_calls.clear();

        stack_sz = 0, vscratch = 0, out_area = 0;
        current  = prologue.identifier;
        vars.clear();
        param_slots.clear();

        into = false;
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

        if( current != entrypoint )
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
            if( by_ref(p) )       copy(rn(arg, 8), 0, "%rbp", -e.off, e.slot_bytes);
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
            if( by_ref(e.type) )   copy("%rax", 0, "%rbp", -e.off, e.slot_bytes);
            else                   put(RAX, e);
        }
    }

    // Writes the function around its body, with the cheapest prologue that works.
    void finish_frame() {
        const std::string body = close_body();

        const auto& saved = plan.used_saved;
        const bool frame = body.find("%rbp") != std::string::npos;
        const bool calls = body.find("\tcall ") != std::string::npos;
        const std::size_t pad = frame || ! calls ? 0
                              : out_area + (saved.size() % 2 == 0 ? 8 : 0);  // rsp is a multiple of 16 in a call
        auto reg = [&](std::size_t k) { return rn(static_cast<R>(saved[k]), 8); };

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

        // without a frame, returning from the middle is as short as jumping to the end
        std::string leave;
        if(! frame && saved.size() <= 3 ) {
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
                copy("%rbp", -s.off, "%rbp", -d.off + to, size_of(el));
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
            copy_value(op.type, rn(base, 8), 0, "%rbp", -d.off);
        vars[op.dst] = d;
    }

    void store_op(store_op_t op) override {
        const Entry t = var(op.target);
        const std::size_t n = t.slot_bytes;
        const bool scalar = n == 1 || n == 2 || n == 4 || n == 8;

        if( is_wide(t.type) ) { wide_copy(wide_words(op.value, n / 8), words_at("%rbp", -t.off), n / 8); return; }

        if(! op.value.literal ) {
            const Entry& s = var(op.value.text);

            if( is_tuple(s.type) && ! s.addr ) {
                copy("%rbp", -s.off, "%rbp", -t.off, std::min(n, size_of(s.type)));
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
            copy("%rbp", -s.off, "%rdx", 0, size_of(op.type));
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
            copy("%rbp", -s.off, "%rax", 0, size_of(fn_ret));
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

        if( is_float_op(o) ) { float_op(op); return; }
        if( is_wide(op.operand) ) { wide_op(op); return; }

        if( o == "sdiv" || o == "srem" || o == "udiv" || o == "urem" ) { divide(op, size); return; }

        if( o == "shl" || o == "shr" || o == "sar" ) {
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

    void vsum_op(vsum_op_t op) override {
        const std::string l = ".LV" + std::to_string(func) + "_" + std::to_string(pc);
        load_operand(RDX, op.ptr);
        load_operand(RCX, op.count);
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
        store_reg(RAX, mem(d.off), d.slot_bytes);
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
                copy("%rbp", -s + at, "%rbp", -d.off, n);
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
        store_reg(RAX, mem(d.off), d.slot_bytes);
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
                copy("%rbp", -var(op.value.text).off, "%rbp", -s + at, n);
            }

            vec_fill(op.loc, mem(s));
            return;
        }

        load_operand(R11, op.value);

        if( op.width < 64 ) {
            load_imm(RCX, static_cast<long long>(width_mask(op.width)));
            I("andq", "%rcx", "%r11");
        }
        if( op.lo ) I("shlq", imm(static_cast<long long>(op.lo)), "%r11");

        loc_read(op.loc);

        std::uint64_t field = width_mask(op.width) << op.lo;
        std::uint64_t keep  = ~field & width_mask(op.loc.bits);

        load_imm(RCX, static_cast<long long>(keep));
        I("andq", "%rcx", "%rax");
        I("orq",  "%r11", "%rax");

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
        __samar_push_arg   (samar, (char*) "asm",     (char*) _asm.c_str());
        __samar_push_arg   (samar, (char*) "obj",     (char*) obj.c_str());
        __samar_push_arg   (samar, (char*) "bin",     (char*) bin.c_str());
        __samar_push_arg   (samar, (char*) "archive", (char*) archive.c_str());
        __samar_push_arg   (samar, (char*) "shared",  (char*) shared.c_str());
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
 *   - rsi, rdi and xmm6..xmm15 belong to the caller. The last ones are never used;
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

protected:
    const Abi& abi() const override {
        static const Abi win64 = {
            { RCX, RDX, R8, R9 },
            {
                { R8, R9, R11 },
                { RBX, RSI, RDI, R12, R13, R14, R15 },
                { RCX, RDX, R8, R9 },
                { XMM + 4, XMM + 5 },
            },
            32, R10, 2, 4, true,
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
        if(! rdata.empty() ) emit(".section .rdata,\"dr\"\n%s", c(rdata));
        rdata.clear();
        emit("\n");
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
        const std::string body = close_body();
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
        __samar_push_arg   (samar, (char*) "asm",     (char*) _asm.c_str());
        __samar_push_arg   (samar, (char*) "obj",     (char*) obj.c_str());
        __samar_push_arg   (samar, (char*) "bin",     (char*) bin.c_str());
        __samar_push_arg   (samar, (char*) "archive", (char*) archive.c_str());
        __samar_push_arg   (samar, (char*) "shared",  (char*) shared.c_str());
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
 *       * the callee only keeps Y (r29:r28) and r1 (always zero). Everything else is scratch:
 *         r0, r18..r27, r30, r31. r2..r17 are NEVER touched.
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
 *   - mul / div / rem (8, 16 and 32 bits) call avr-libgcc. 64-bit mul/div/rem is not supported;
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
    std::unordered_map<std::string, int>                      strings;   // literal bytes -> .LS<n>
    std::unordered_map<std::string, std::vector<std::size_t>> fn_sigs;   // parameter sizes on the wire
    int nstrings = 0;

    // current function
    Ty                 fn_ret;
    bool               fn_sret = false;
    long               sret_off = 0;
    std::vector<Entry> param_slots;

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
        I("movw", rg(lo), "r28");
        if( disp ) {
            long c16 = (-disp) & 0xFFFF;
            I("subi", rg(lo),     num(c16 & 0xFF));
            I("sbci", rg(lo + 1), num((c16 >> 8) & 0xFF));
        }
    }

    // regs base.. <- n bytes of the slot at Y+off (far slots go through Z)
    void load_slot_bytes(int base, std::size_t n, long off) {
        if( reach(off, n) ) {
            for( std::size_t k = 0; k < n; k++ ) I("ldd", rk(base, k), ypl(off, k));
        } else {
            addr_to_pair(30, off);
            for( std::size_t k = 0; k < n; k++ ) I("ld", rk(base, k), "Z+");
        }
    }

    // n bytes of the slot at Y+off <- regs base..
    void store_slot_bytes(int base, std::size_t n, long off) {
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
        if( n <= 8 && reach(doff, n) ) {
            for( std::size_t k = 0; k < n; k++ ) { I("ld", "r0", "X+"); I("std", ypl(doff, k), "r0"); }
            return;
        }
        addr_to_pair(30, doff);
        block_copy(n);
    }

    // destination pointer already in Z
    void copy_slot_to_ptrZ(long soff, std::size_t n) {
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
                     bool sret, const std::string* direct, const Entry* target, bool target_lea) {
        Entry d;
        const bool has_ret = ! is_void(ret);
        if( has_ret ) d = make_slot(ret);

        std::string fn;
        const std::vector<std::size_t>* sig = nullptr;

        if( direct ) {
            fn = resolve(*direct);
            auto it = fn_sigs.find(fn);
            if( it != fn_sigs.end() ) sig = &it->second;
        }

        std::vector<std::size_t> wires;
        if( sret ) wires.push_back(2);
        for( std::size_t k = 0; k < args.size(); k++ )
            wires.push_back(sig && k < sig->size() ? (*sig)[k] : arg_wire(args[k]));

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

        if( l.space == Loc::Space::reg && reg_of(l.name) > 18 ) {
            for( std::size_t k = N; k-- > 0; ) loc_wr(18 + static_cast<int>(k), l, k);   // may overlap r18..
        } else {
            for( std::size_t k = 0; k < N; k++ ) loc_wr(18 + static_cast<int>(k), l, k);
        }
    }

    void emit_vectors(const char* entry_id) {
        bool old = into;
        into = false;

        emit(".section .vectors,\"ax\",@progbits\n"
             ".global __vectors\n"
             "__vectors:\n"
             "jmp %s\n"
             ".rept 25\n"
             "jmp __bad_interrupt\n"
             ".endr\n"
             ".weak __bad_interrupt\n\n",
             entry_id);

        into = old;
    }

public:
    using codegen_interface_methods::codegen_interface_methods;

    void prologue(prologue_t prologue) override {
        stack_sz = 0;
        current  = prologue.identifier;
        vars.clear();
        param_slots.clear();

        const char *id = c(current);
        const std::string f = std::to_string(func);
        const bool is_entry = current == entrypoint;

        if( is_entry ) emit_vectors(id);

        into = false;
        emit(".text\n"
             ".globl %s\n"
             ".type %s, @function\n"
             "%s:\n"
             ".LFP%d:\n",
             repeat3(id),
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
            I("push", "r28");
            I("push", "r29");
        }

        // Y = SP; Y -= frame; SP = Y   (slots live at Y+1 .. Y+frame)
        I("in", "r28", "0x3d");
        I("in", "r29", "0x3e");
        I("subi", "r28", "lo8(.LFRAME" + f + ")");
        I("sbci", "r29", "hi8(.LFRAME" + f + ")");
        I("in", "r0", "0x3f");
        I("cli");
        I("out", "0x3e", "r29");
        I("out", "0x3f", "r0");
        I("out", "0x3d", "r28");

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

        for( const auto& p : prologue.params ) param_slots.push_back(make_slot(p));

        // parameters that arrive in registers
        bool any_stack = false;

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

        // parameters that arrive on the stack: they start at (frame top) + 5
        // (return address 2 + saved Y 2 + the free byte SP points to). r22:r23 is the cursor.
        if( any_stack ) {
            I("movw", "r26", "r28");
            I("ldi", "r24", "lo8(.LFRAME" + f + "+5)");
            I("ldi", "r25", "hi8(.LFRAME" + f + "+5)");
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

            I("in", "r0", "0x3f");
            I("cli");
            I("out", "0x3e", "r29");
            I("out", "0x3f", "r0");
            I("out", "0x3d", "r28");
            I("pop", "r29");
            I("pop", "r28");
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
        Entry d = make_slot(op.type);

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

        Entry d = make_slot(op.type);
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

        Entry d = make_slot(make_ty(morgana_type::mptr));
        const std::string s = ".LS" + std::to_string(it->second);

        I("ldi", "r24", "lo8(" + s + ")");
        I("ldi", "r25", "hi8(" + s + ")");
        store_slot_bytes(24, 2, d.off);
        vars[op.dst] = d;
    }

    void call_op(call_op_t op) override {
        call_common(op.dst, op.ret, op.args, op.sret, &op.callee, nullptr, false);
    }

    void call_indirect_op(call_indirect_op_t op) override {
        Entry t = var(op.target);
        call_common(op.dst, op.ret, op.args, op.sret, nullptr, &t, op.via_lea);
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

    void syscall_op(syscall_op_t) override {
        throw std::runtime_error("codegen: syscall doesn't exist on avr_atmega328p (bare metal); use the loc ops");
    }

    void binary_op(binary_op_t op) override {
        const std::string& o = op.op;
        const std::size_t N = size_of(op.operand);

        if( N == 0 || N > 8 )
            throw std::runtime_error("codegen: unsupported operand size for '" + o + "'");

        Entry d = make_slot(op.result);
        const bool rsg = is_signed_kind(op.result.kind);

        if( o == "shl" || o == "shr" || o == "sar" ) {
            load_operand_bytes(18, N, op.a);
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
            const std::size_t M = N <= 1 ? 1 : N <= 2 ? 2 : N <= 4 ? 4 : 0;
            if(! M ) throw std::runtime_error("codegen: 64-bit mul/div/rem isn't supported on AVR");

            const int ab = M == 4 ? 22 : 24;
            const int bb = M == 4 ? 18 : 22;

            load_operand_bytes(ab, M, op.a);
            load_operand_bytes(bb, M, op.b);

            if( o == "mul" ) {
                I("call", M == 1 ? "__mulqi3" : M == 2 ? "__mulhi3" : "__mulsi3");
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

            enum { LIT, ADDR, NEAR, FAR } kind = LIT;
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

                    if( reach(e.off, m) ) kind = NEAR;
                    else { kind = FAR; addr_to_pair(30, e.off); }
                }
            }

            auto src = [&](std::size_t k) -> std::string {
                if( kind == LIT )  { I("ldi", "r26", num((lit >> (8 * k)) & 0xFF)); return "r26"; }
                if( kind == ADDR ) return k == 0 ? "r26" : k == 1 ? "r27" : "r1";
                if( k >= m )       return sg ? "r27" : "r1";

                if( kind == NEAR ) I("ldd", "r0", ypl(boff, k));
                else               I("ld", "r0", "Z+");
                return "r0";
            };

            for( std::size_t k = 0; k < N; k++ ) {
                const std::string s = src(k);
                const std::string a = rk(18, k);

                if( o == "add" )      I(k ? "adc" : "add", a, s);
                else if( o == "sub" ) I(k ? "sbc" : "sub", a, s);
                else if( o == "and" ) I("and", a, s);
                else if( o == "or" )  I("or",  a, s);
                else if( o == "xor" ) I("eor", a, s);
                else                  I(k ? "cpc" : "cp", a, s);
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
        Entry d = make_slot(op.to);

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

        Entry d = make_slot(unsigned_type(op.loc.bits));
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
        acc_shr_const(N, static_cast<unsigned>(op.lo));
        acc_mask(N, op.width);

        Entry d = make_slot(op.type);
        store_regs(d, 18, N, false);
        vars[op.dst] = d;
    }

    void loc_set_op(loc_set_op_t op) override {
        const std::size_t N = loc_bytes(op.loc);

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
    if( is_float(t) ) throw std::runtime_error("codegen: " + type_name(t) + " isn't supported by avr_atmega328p yet");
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
    using behaviour_interface_methods::behaviour_interface_methods;

    void build(char *sake, std::filesystem::path path, std::string output, std::string extra="arduino") override {
        auto path_elf  = path / "avr.elf",
             path_hex  = path / "avr.hex",
             path_file = path / "asm.s";

        auto elf  = path_elf.string(),
             hex  = path_hex.string(),
             file = path_file.string();

        SamarState *samar = __samar_load(sake);
        auto runner_id = "avr_atmega328p::" + extra + "::" + runner(output);

        __samar_push_arg   (samar, (char*) "elf",  (char*) elf.c_str());
        __samar_push_arg   (samar, (char*) "hex",  (char*) hex.c_str());
        __samar_push_arg   (samar, (char*) "file", (char*) file.c_str());
        __samar_call_runner(samar, (char*) runner_id.c_str());
    }

    void upload(char *sake, std::filesystem::path path, std::string baudrate, std::string device, std::string mcu="arduino") override {
        auto path_hex = path / "avr.hex";
        auto hex = path_hex.string();

        baudrate = (baudrate.empty()) ? "115200" : baudrate;
        device = (device.empty()) ? "/dev/ttyUSB0" : device;

        SamarState *samar = __samar_load(sake);
        auto runner = "avr_atmega328p::" + mcu + "::upload";

        __samar_push_arg   (samar, (char*) "device",   (char*) device.c_str());
        __samar_push_arg   (samar, (char*) "baudrate", (char*) baudrate.c_str());
        __samar_push_arg   (samar, (char*) "hex",      (char*) hex.c_str());
        __samar_call_runner(samar, (char*) runner.c_str());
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

/*
 * Xtensa LX7 (ESP32-S3) / GNU as backend, CALL0 ABI (no register windows).
 *
 * The parser only hands over NAMES and TYPES. Everything physical lives here:
 *
 *   - sizes / alignment of every type (int, uint and ptr are 4 bytes: this is a 32-bit
 *     machine; tuples use natural alignment, fields in order, size rounded up to the
 *     biggest alignment). i64 / u64 are 8 bytes, 8-aligned;
 *   - 64-bit scalars live in REGISTER PAIRS (low word, high word):
 *         first operand  = (a2, a3)     second operand = (a4, a5)     result = (a2, a3)
 *         scratch for the 64-bit paths: a6, a7, a9
 *     add / sub / mul / and / or / xor / shifts / comparisons are open-coded; div / rem call
 *     libgcc (__divdi3, __udivdi3, __moddi3, __umoddi3), which take and return (a2,a3) /
 *     (a4,a5) in CALL0. `mul` needs the MUL32H option (muluh), the LX7 of the ESP32-S3 has it.
 *     A 32-bit value used where a 64-bit one is expected is extended by ITS signedness;
 *     the other way around (64 -> 32) is only allowed through `cast` (it keeps the low word);
 *   - Xtensa loads/stores only take UNSIGNED immediate offsets (l32i: 0..1020, l16: 0..510,
 *     l8: 0..255), so there is no "negative rbp" frame. Instead a15 is the frame pointer and
 *     points to the LOW end of the frame; every slot lives at a15 + off (off > 0).
 *         a15+0  : saved a0 (return address)
 *         a15+4  : saved caller's a15
 *         a15+8… : slots
 *     The frame size is only known at the end of the function, so the prologue uses
 *     `movi a8, .LFRAME<n>` and the epilogue `.set`s it. Offsets out of the immediate
 *     range are materialised in a11 automatically.
 *   - CALL0 calling convention: a2..a7 carry the arguments, the rest goes to the stack at
 *     sp+0, sp+4, ... at the call. Return in a2 (a2:a3 for 64 bits). a0 = return address,
 *     a1 = sp, a12..a15 are callee-saved. A 64-bit argument takes two consecutive words and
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
 * Branches are relaxed by the assembler (bnez etc. have a short range), calls use call0 /
 * callx0 and so every function is aligned to 4 bytes.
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

    enum R { A0, A1, A2, A3, A4, A5, A6, A7, A8, A9, A10, A11, A12, A13, A14, A15 };

    static constexpr R ACC = A2;   // accumulator / return value
    static constexpr R SEC = A3;   // second operand
    static constexpr R ADR = A4;   // address
    static constexpr R TMP = A8;   // copy temporary
    static constexpr R TGT = A10;  // call target / loc_set value
    static constexpr R SCR = A11;  // offset-range scratch

    static constexpr long SAVE_AREA = 8;   // saved a0 + saved a15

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

    static void need_scalar(std::size_t size) {
        if( size > 4 )
            throw std::runtime_error("codegen: a 64-bit value can't be used as a 32-bit one here "
                                     "(use `cast` to truncate it)");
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

    void load_slot(R r, const Entry& e) {
        ld(r, size_of(e.type), is_signed_kind(e.type.kind), "a15", e.off);
    }

    void store_slot(R r, const Entry& e, std::size_t size) {
        st(r, size, "a15", e.off);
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

    void adj_sp(long delta) {
        if( delta == 0 ) return;

        if( delta >= -128 && delta <= 127 ) {
            I("addi", "a1", "a1", n(delta));
        } else {
            I("movi", rn(SCR), n(delta));
            I("add",  "a1", "a1", rn(SCR));
        }
    }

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

    void normalize(R r, std::size_t size, bool sgn) {
        if( size >= 4 ) return;

        if( sgn ) I("sext", rn(r), rn(r), size == 1 ? "7" : "15");
        else      I("extui", rn(r), rn(r), "0", size == 1 ? "8" : "16");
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
                     bool sret, const std::string* direct, const Entry* target, bool target_lea) {
        static const R ARG[6] = { A2, A3, A4, A5, A6, A7 };

        // parameter types: the declared signature if it is a direct call, the operands otherwise
        const std::vector<Ty>* sig = nullptr;
        if( direct ) {
            auto it = sigs.find(resolve(*direct));
            if( it != sigs.end() ) sig = &it->second;
        }

        std::vector<Ty> pt;
        for( std::size_t k = 0; k < args.size(); k++ )
            pt.push_back(sig && k < sig->size() ? (*sig)[k] : operand_ty(args[k]));

        const std::vector<ArgLoc> locs = arg_layout(pt, sret);

        Entry d;
        const bool has_ret = ! is_void(ret);
        if( has_ret ) d = make_slot(ret);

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

        if( target ) {
            if( target_lea ) lea(TGT, target->off);
            else             ld(TGT, 4, false, "a15", target->off);
        }

        for( std::size_t k = 0; k < args.size(); k++ ) {
            if(! locs[k].reg ) continue;

            if( locs[k].wide ) load_operand64(ARG[locs[k].w], ARG[locs[k].w + 1], args[k]);
            else               load_operand(ARG[locs[k].w], args[k]);
        }

        if( sret ) lea(A2, d.off);

        if( direct ) I("call0", resolve(*direct));
        else         I("callx0", rn(TGT));

        adj_sp(area);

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
            // libgcc: (a2,a3) / (a4,a5) -> (a2,a3), exactly where we already have them
            const char* fn = o == "sdiv" ? "__divdi3"  : o == "udiv" ? "__udivdi3"
                           : o == "srem" ? "__moddi3"  : "__umoddi3";
            I("call0", fn);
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

        Entry d = make_slot(op.result);

        if( cmp ) st(A6, d.slot_bytes, "a15", d.off);   // u8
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

    void prologue(prologue_t prologue) override {
        stack_sz = SAVE_AREA;
        current  = prologue.identifier;
        vars.clear();
        param_slots.clear();
        sigs[prologue.identifier] = prologue.params;

        const char *id = c(current);
        const std::string frame = ".LFRAME" + std::to_string(func);

        into = false;
        emit(".text\n"
             ".balign 4\n"
             ".globl %s\n"
             ".type %s, @function\n"
             "%s:\n"
             ".LFP%d:\n",
             repeat3(id),
             func);

        into = true;

        const bool entry = current == entrypoint;

        if( entry ) {
            I("movi", "a8", "-16");
            I("and",  "a1", "a1", "a8");
        }

        I("movi", "a8", frame);
        I("sub",  "a1", "a1", "a8");

        if(! entry ) {
            I("s32i", "a0",  "a1", "0");
            I("s32i", "a15", "a1", "4");
        }

        I("mov", "a15", "a1");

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
            Entry e = make_slot(p);

            if( l.reg ) {
                if( l.wide )          st64(ARG[l.w], ARG[l.w + 1], "a15", e.off);
                else if( is_tuple(p) ) copy(rn(ARG[l.w]), 0, "a15", e.off, e.slot_bytes, align_of(p));
                else                   store_slot(ARG[l.w], e, e.slot_bytes);
            } else {
                // incoming stack arguments sit just above this function's frame
                I("movi", rn(TGT), frame);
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

        if( current == entrypoint ) {
            // nothing to return to on bare metal: park the core
            into = false;
            emit(".LHALT%d:\n", func);
            into = true;
            I("j", ".LHALT" + std::to_string(func));
        } else {
            I("movi", "a8", ".LFRAME" + std::to_string(func));
            I("add",  "a8", "a15", "a8");          // a8 = caller's sp
            I("l32i", "a0",  "a15", "0");
            I("l32i", "a15", "a15", "4");
            I("mov",  "a1",  "a8");
            I("ret");
        }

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
        vars[op.dst] = make_slot(op.type);
    }

    void ptr_to_op(ptr_to_op_t op) override {
        const Ty ptr = make_ty(morgana_type::mptr);

        if( op.function ) {
            std::string fn = resolve(op.target);
            Entry d = make_slot(ptr);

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
        Entry d = make_slot(op.type);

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
        const Entry& src = var(op.src);

        if( op.via_lea ) lea(ACC, src.off);
        else             ld(ACC, 4, false, "a15", src.off);

        Entry d = make_slot(op.type);
        copy("a2", 0, "a15", d.off, d.slot_bytes, align_of(op.type));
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

        load_operand(ACC, op.value);
        store_slot(ACC, t, nb);
    }

    void storep_op(storep_op_t op) override {
        const Entry& p = var(op.ptr);

        if( wide(op.type) ) {
            load_operand64(A2, A3, op.value);

            if( op.via_lea ) lea(ADR, p.off);
            else             ld(ADR, 4, false, "a15", p.off);

            st64(A2, A3, "a4", 0);
            return;
        }

        load_operand(ACC, op.value);

        if( op.via_lea ) lea(ADR, p.off);
        else             ld(ADR, 4, false, "a15", p.off);

        st(ACC, size_of(op.type), "a4", 0);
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

        Entry d = make_slot(make_ty(morgana_type::mptr));
        I("movi", "a2", ".LS" + std::to_string(it->second));
        store_slot(ACC, d, 4);
        vars[op.dst] = d;
    }

    void call_op(call_op_t op) override {
        call_common(op.dst, op.ret, op.args, op.sret, &op.callee, nullptr, false);
    }

    void call_indirect_op(call_indirect_op_t op) override {
        Entry t = var(op.target);
        call_common(op.dst, op.ret, op.args, op.sret, nullptr, &t, op.via_lea);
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

        Entry d = make_slot(make_ty(morgana_type::mptr));   // 32-bit result
        store_slot(ACC, d, 4);
        vars[op.dst] = d;
    }

    void binary_op(binary_op_t op) override {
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

        load_operand(ACC, op.a);
        load_operand(SEC, op.b);

        if( signed_ops.count(o) || unsigned_ops.count(o) ) {
            bool sg = signed_ops.count(o) > 0;
            normalize(ACC, size, sg);
            if(! shift ) normalize(SEC, size, sg);
        }

        if( o == "add" )       I("add",  "a2", "a2", "a3");
        else if( o == "sub" )  I("sub",  "a2", "a2", "a3");
        else if( o == "mul" )  I("mull", "a2", "a2", "a3");
        else if( o == "and" )  I("and",  "a2", "a2", "a3");
        else if( o == "or" )   I("or",   "a2", "a2", "a3");
        else if( o == "xor" )  I("xor",  "a2", "a2", "a3");
        else if( o == "shl" )  { I("ssl", "a3"); I("sll", "a2", "a2"); }
        else if( o == "shr" )  { I("ssr", "a3"); I("srl", "a2", "a2"); }
        else if( o == "sar" )  { I("ssr", "a3"); I("sra", "a2", "a2"); }
        else if( o == "sdiv" ) I("quos", "a2", "a2", "a3");
        else if( o == "srem" ) I("rems", "a2", "a2", "a3");
        else if( o == "udiv" ) I("quou", "a2", "a2", "a3");
        else if( o == "urem" ) I("remu", "a2", "a2", "a3");
        else {
            auto it = cc.find(o);
            if( it == cc.end() ) throw std::runtime_error("codegen: unknown binary operation '" + o + "'");

            // no setcc on Xtensa: a4 = 1, skip the `a4 = 0` when the condition holds
            I("movi", "a4", "1");
            if( it->second.swap ) I(it->second.br, "a3", "a2", "1f");
            else                  I(it->second.br, "a2", "a3", "1f");
            I("movi", "a4", "0");
            local_label("1");
            I("mov", "a2", "a4");
        }

        Entry d = make_slot(op.result);
        store_slot(ACC, d, d.slot_bytes);
        vars[op.dst] = d;
    }

    void cast_op(cast_op_t op) override {
        Entry d = make_slot(op.to);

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
            load_operand(ACC, Operand{ op.src, false });
            store_slot(ACC, d, d.slot_bytes);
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
        I("j", label_of(op.target));
    }

    void branch_op(branch_op_t op) override {
        const Entry& e = var(op.cond);

        if( wide(e.type) && ! e.addr ) {         // nonzero when either word is
            ld64(A2, A3, "a15", e.off);
            I("or", "a2", "a2", "a3");
        } else {
            load_operand(ACC, Operand{ op.cond, false });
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

            Entry d = make_slot(unsigned_type(64));
            st64(A2, A3, "a15", d.off);
            vars[op.dst] = d;
            return;
        }

        loc_read(op.loc);

        Entry d = make_slot(unsigned_type(op.loc.bits));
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

        Entry d = make_slot(op.type);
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
    if( is_float(t) ) throw std::runtime_error("codegen: " + type_name(t) + " isn't supported by xtensa_lx7 yet");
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
#include <filesystem>

#include "samar.hpp"

class xtensa_lx7_behaviour : public behaviour_interface_methods {
    using behaviour_interface_methods::behaviour_interface_methods;

    void build(char *sake, std::filesystem::path path, std::string output, std::string extra="esp32") override {
        auto path_file = path / "asm.s";
        auto file = path_file.string();

        SamarState *samar = __samar_load(sake);
        auto identifier = ("xtensa_lx7::" + extra + "::" + runner(output));

        __samar_push_arg   (samar, (char*) "target", (char*) path.string().c_str());
        __samar_push_arg   (samar, (char*) "file",   (char*) file.c_str());
        __samar_call_runner(samar, (char*) identifier.c_str());
    }

    void upload(char *sake, std::filesystem::path path, std::string baudrate, std::string device, std::string mcu="esp32") override {
        auto path_idf = path / "carla-idf";
        auto idf = path_idf.string();

        baudrate = (baudrate.empty()) ? "115200" : baudrate;
        device = (device.empty()) ? "/dev/ttyUSB0" : device;

        SamarState *samar = __samar_load(sake);
        auto runner = "xtensa_lx7::" + mcu + "::upload";

        __samar_push_arg   (samar, (char*) "folder",   (char*) idf.c_str());
        __samar_push_arg   (samar, (char*) "device",   (char*) device.c_str());
        __samar_push_arg   (samar, (char*) "baudrate", (char*) baudrate.c_str());
        __samar_call_runner(samar, (char*) runner.c_str());
    }
};  

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "src/codegen/interface.hpp"

/*
 * Emits textual LLVM IR (opaque pointers `ptr`) compatible with LLVM 15+ (`llc`).
 * Matches the x86_64-linux ABI:
 *   - int, uint, and ptr are 64-bit (i64 / ptr);
 *   - tuples map to LLVM struct types `{ ... }` with natural alignment;
 *   - tuple return values use `sret(<tuple_ty>)` in the first parameter;
 *   - tuple arguments are passed by pointer (`ptr`) and copied by the callee;
 *   - integers of more than 64 bits are an iN of LLVM, passed and returned like a tuple. Inside a
 *     tuple they are an array of words: LLVM would align an i128 to 16 bytes, and Morgana to 8;
 *   - floats are kept as the integer with their bits (f64: i64) and only are a `double`, `float` or
 *     `half` in signatures and operations.
 */
class llvm_gnu : public codegen_interface_methods {
public:
    const std::string entrypoint = "_start";

private:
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
        emit("target triple = \"x86_64-pc-linux-gnu\"\n"
             "declare void @llvm.memcpy.p0.p0.i64(ptr noalias writeonly, ptr noalias readonly, i64, i1 immarg)\n\n");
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

    void emit_memcpy(const std::string& dst_ptr, const std::string& src_ptr, std::size_t bytes) {
        if( bytes == 0 ) return;
        emit_inst("call void @llvm.memcpy.p0.p0.i64(ptr " + dst_ptr + ", ptr " + src_ptr
                  + ", i64 " + std::to_string(bytes) + ", i1 false)");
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
                emit_inst(callee_expr + " = load ptr, ptr " + target->ptr + ", align 8");
            }
        }

        std::vector<std::string> call_args;
        if( sret ) {
            call_args.push_back("ptr sret(" + llvm_ty(ret) + ") " + d.ptr);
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
                throw std::runtime_error("codegen: sreg/vreg loc_read not supported in llvm_gnu-linux yet");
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
                throw std::runtime_error("codegen: sreg/vreg loc_write not supported in llvm_gnu-linux yet");
        }
    }

public:
    using codegen_interface_methods::codegen_interface_methods;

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
            sig_params.push_back("ptr sret(" + llvm_ty(fn_ret) + ") " + sret_ptr);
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
        fn_header = "define " + ret_str + " @" + llvm_ident(current) + "(" + pstr + ") {\nentry:\n";
    }

    void epilogue(epilogue_t) override {
        if( current == entrypoint ) {
            if( !block_terminated ) {
                emit_inst("br label %__epilogue");
            }
            fn_body += "__epilogue:\n";
            std::string ec = next_tmp();
            fn_body += "\t" + ec + " = load i64, ptr " + exit_code_ptr + ", align 8\n";
            fn_body += "\tcall void asm sideeffect \"syscall\", \"{rax},{rdi},~{rcx},~{r11},~{memory}\"(i64 60, i64 " + ec + ")\n";
            fn_body += "\tunreachable\n";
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
    }

    void extern_op(extern_op_t op) override {
        ensure_header();
        if( !externs.insert(op.name).second ) return;

        bool sret = by_ref(op.ret);
        std::vector<std::string> params;
        if( sret ) params.push_back("ptr sret(" + llvm_ty(op.ret) + ")");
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
            emit_inst("store ptr @" + llvm_ident(fn) + ", ptr " + d.ptr + ", align 8");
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
        const Entry& s = var(op.src);
        Entry d = make_slot(s.type);
        if( is_tuple(s.type) ) {
            emit_memcpy(d.ptr, s.ptr, s.slot_bytes);
        } else {
            std::string lty = llvm_ty(s.type);
            std::string al  = std::to_string(align_of(s.type));
            std::string v   = next_tmp();
            emit_inst(v + " = load " + lty + ", ptr " + s.ptr + ", align " + al);
            emit_inst("store " + lty + " " + v + ", ptr " + d.ptr + ", align " + al);
        }
        vars[op.dst] = d;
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
                emit_inst("store ptr " + s.ptr + ", ptr " + gep + ", align 8");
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
            emit_inst(p + " = load ptr, ptr " + src.ptr + ", align 8");
        }

        Entry d = make_slot(op.type);
        if( is_tuple(op.type) ) {
            emit_memcpy(d.ptr, p, d.slot_bytes);
        } else {
            std::string lty = llvm_ty(op.type);
            std::string v = next_tmp();
            emit_inst(v + " = load " + lty + ", ptr " + p + ", align " + std::to_string(align_of(op.type)));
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
            emit_inst(dst_p + " = load ptr, ptr " + p.ptr + ", align 8");
        }

        if( is_tuple(op.type) && !op.value.literal ) {
            const Entry& s = var(op.value.text);
            emit_memcpy(dst_p, s.ptr, size_of(op.type));
            return;
        }

        std::string v = eval_operand(op.value, op.type);
        emit_inst("store " + llvm_ty(op.type) + " " + v + ", ptr " + dst_p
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
        emit_inst("store ptr @.LS" + std::to_string(it->second) + ", ptr " + d.ptr + ", align 8");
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

    void syscall_op(syscall_op_t op) override {
        static const char* REGS[6] = { "{rdi}", "{rsi}", "{rdx}", "{r10}", "{r8}", "{r9}" };
        Ty i64_ty = make_ty(morgana_type::mi64);

        std::string constraints = "={rax},{rax}";
        std::string arg_list = "i64 " + std::to_string(parse_lit(op.number));

        for( std::size_t k = 0; k < op.args.size() && k < 6; k++ ) {
            constraints += std::string(",") + REGS[k];
            std::string av = eval_operand(op.args[k], i64_ty);
            arg_list += ", i64 " + av;
        }
        constraints += ",~{rcx},~{r11},~{memory}";

        std::string res = next_tmp();
        emit_inst(res + " = call i64 asm sideeffect \"syscall\", \"" + constraints + "\"(" + arg_list + ")");

        Entry d = make_slot(i64_ty);
        emit_inst("store i64 " + res + ", ptr " + d.ptr + ", align 8");
        vars[op.dst] = d;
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

inline std::size_t llvm_gnu::size_of(const Ty& t) {
    if( is_tuple(t) ) return tuple_layout(t.tuple);
    if( is_void(t) )  return 0;
    if( is_vec(t) )   return t.bits / 8;
    if( auto s = fixed_size(t.kind) ) return *s;
    return 8; // int, uint, ptr
}

inline std::size_t llvm_gnu::align_of(const Ty& t) {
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
#include "libs.hpp"
#include "samar.hpp"

#include <filesystem>
#include <string>
#include <cstdlib>
#include <cstdio>
#include <optional>
#include <array>
#include <sstream>

#if defined(_WIN32)
    #include <windows.h>
#endif

class llvm_gnu_behaviour : public behaviour_interface_methods {
public:
    llvm_gnu_behaviour() { max_int = 2048; }

    bool supports_libs() const override {
        return true;
    }

    void build(
        char *sake,
        std::filesystem::path path,
        std::string output,
        std::string extra
    ) override {
        auto _asm     = path / "asm.s";
        auto obj      = path / "m.o";
        auto bin      = path / "bin";
        auto archive  = path / "archive.a";
        auto shared   = path / "shared.so";

        std::string link_flags = linker_flags(output);

        SamarState *samar = __samar_load(sake);

        __samar_push_arg(samar, (char*) "asm",     (char*) _asm.c_str());
        __samar_push_arg(samar, (char*) "obj",     (char*) obj.c_str());
        __samar_push_arg(samar, (char*) "bin",     (char*) bin.c_str());
        __samar_push_arg(samar, (char*) "archive", (char*) archive.c_str());
        __samar_push_arg(samar, (char*) "shared",  (char*) shared.c_str());
        __samar_push_arg(samar, (char*) "libs",    (char*) link_flags.c_str());

        __samar_call_runner(
            samar,
            (char*) ("llvm::gnu::" + runner(output)).c_str()
        );
    }

private:

    static std::string sh_quote(const std::string &s) {
        std::string r = "'";

        for (char c : s) {
            if (c == '\'')
                r += "'\\''";
            else
                r += c;
        }

        return r + "'";
    }

    // ---------------------------------------------------------
    // Execute a command and capture stdout.
    // ---------------------------------------------------------

    static std::optional<std::string> command_output(
        const std::string &command
    ) {
        FILE *pipe = popen(command.c_str(), "r");

        if (!pipe)
            return std::nullopt;

        std::string result;
        std::array<char, 4096> buffer{};

        while (fgets(buffer.data(), buffer.size(), pipe))
            result += buffer.data();

        int status = pclose(pipe);

        if (status != 0)
            return std::nullopt;

        while (!result.empty() &&
               (result.back() == '\n' ||
                result.back() == '\r' ||
                result.back() == ' ')) {
            result.pop_back();
        }

        if (result.empty())
            return std::nullopt;

        return result;
    }

    // ---------------------------------------------------------
    // Discover the glibc dynamic loader.
    // ---------------------------------------------------------

    static std::optional<std::filesystem::path>
    system_dynamic_loader() {

#if defined(__linux__)

        std::string soname;

        #if defined(__x86_64__)
            soname = "ld-linux-x86-64.so.2";
        #elif defined(__aarch64__)
            soname = "ld-linux-aarch64.so.1";
        #elif defined(__i386__)
            soname = "ld-linux.so.2";
        #elif defined(__arm__)
            soname = "ld-linux-armhf.so.3";
        #else
            return std::nullopt;
        #endif

        auto output = command_output("ldconfig -p 2>/dev/null");

        if (!output)
            return std::nullopt;

        std::istringstream stream(*output);
        std::string line;

        while (std::getline(stream, line)) {
            if (line.find(soname) == std::string::npos)
                continue;

            auto pos = line.find("=>");

            if (pos == std::string::npos)
                continue;

            std::string candidate = line.substr(pos + 2);

            auto first = candidate.find_first_not_of(" \t");

            if (first == std::string::npos)
                continue;

            candidate = candidate.substr(first);

            std::filesystem::path loader(candidate);

            std::error_code ec;

            if (std::filesystem::is_regular_file(loader, ec) && !ec) {
                auto canonical = std::filesystem::canonical(loader, ec);

                if (!ec)
                    return canonical;

                return loader;
            }
        }

        return std::nullopt;

#elif defined(_WIN32)

        // Windows uses PE/COFF, not ELF.
        return std::nullopt;

#elif defined(__APPLE__)

        // macOS uses Mach-O and dyld.
        return std::nullopt;

#else

        return std::nullopt;

#endif
    }

    // ---------------------------------------------------------
    // Discover glibc startup objects.
    // ---------------------------------------------------------

    static std::optional<std::filesystem::path>
    gcc_file(const std::string &filename) {

#if defined(__linux__)

        auto result = command_output(
            "gcc -print-file-name=" + filename + " 2>/dev/null"
        );

        if (!result)
            return std::nullopt;

        std::filesystem::path path(*result);

        // GCC returns the filename itself when not found.
        if (path == filename)
            return std::nullopt;

        std::error_code ec;

        if (!std::filesystem::exists(path, ec) || ec)
            return std::nullopt;

        return path;

#else

        return std::nullopt;

#endif
    }

    // ---------------------------------------------------------
    // Build linker flags.
    // ---------------------------------------------------------

    std::string linker_flags(const std::string &output) const {

        if (output == "static-archive")
            return "";

        auto lib_dir =
            (std::filesystem::current_path() / "libs").string();

        const char *home = std::getenv("HOME");

        auto home_lib = home
            ? (std::filesystem::path(home) /
               ".carla" / "shared").string()
            : std::string{};

        std::string flags;

        flags += " -L " + sh_quote(lib_dir);

        if (!home_lib.empty())
            flags += " -L " + sh_quote(home_lib);

        bool has_shared = false;

        for (const auto &lib : libs) {
            switch (lib.kind) {

                case lib_kind::shared:
                    flags += " -l" + lib.name;
                    has_shared = true;
                    break;

                case lib_kind::static_:
                    flags += " -Bstatic -l" + lib.name + " -Bdynamic";
                    break;
            }
        }

        // =====================================================
        // Linux / glibc
        // =====================================================

#if defined(__linux__)

        auto crt1 = gcc_file("crt1.o");
        auto crti = gcc_file("crti.o");
        auto crtn = gcc_file("crtn.o");

        auto loader = system_dynamic_loader();

        // glibc
        flags += " -lc";

        if (output == "native-bin") {

            if (loader) {
                flags += " -dynamic-linker ";
                flags += sh_quote(loader->string());
            }

            // Startup objects.
            if (crt1)
                flags = " " + sh_quote(crt1->string()) + flags;

            if (crti)
                flags = " " + sh_quote(crti->string()) + flags;

            if (crtn)
                flags += " " + sh_quote(crtn->string());
        }

        if (output == "shared-object") {
            flags += " -shared";
        }

        if (has_shared) {
            flags += " -rpath " + sh_quote(lib_dir);

            if (!home_lib.empty())
                flags += " -rpath " + sh_quote(home_lib);
        }

        // =====================================================
        // Windows
        // =====================================================

#elif defined(_WIN32)

        // Windows PE/COFF does not use glibc or ELF loaders.
        // Windows libraries should be provided through the
        // platform-specific linker configuration.

        if (output == "shared-object")
            flags += " -shared";

        (void)has_shared;

        // =====================================================
        // macOS
        // =====================================================

#elif defined(__APPLE__)

        // Mach-O uses dyld.
        // No ELF dynamic linker or glibc.

        if (has_shared) {
            flags += " -rpath " + sh_quote(lib_dir);

            if (!home_lib.empty())
                flags += " -rpath " + sh_quote(home_lib);
        }

        (void)output;

#endif

        return flags;
    }
};
