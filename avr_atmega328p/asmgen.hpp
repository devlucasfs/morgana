#pragma once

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
