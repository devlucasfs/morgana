#pragma once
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
