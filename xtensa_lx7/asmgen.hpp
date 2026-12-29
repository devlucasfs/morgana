#pragma once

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
