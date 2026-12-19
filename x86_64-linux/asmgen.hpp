#pragma once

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
 *   - System V calling convention: rdi, rsi, rdx, rcx, r8, r9, then the stack. Return in rax.
 *     A function that returns a tuple gets a hidden pointer in rdi (sret). A tuple ARGUMENT
 *     is passed by pointer (the callee copies it, so it still behaves like a value).
 *
 * How a name is read:
 *   - a normal slot (alloc / call result / load / ...) is read as its CONTENTS, extended to
 *     64 bits by the signedness of its type;
 *   - the result of `ptr_to` is read as the ADDRESS of the slot it points to;
 *   - deref / storep / call_indirect follow the parser's `via_lea` flag: true means "the
 *     pointer is the address of the slot", false means "the pointer is stored in the slot".
 */
class x86_64_linux : public codegen_interface_methods {
public:
    const std::string entrypoint = "_start";
private:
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
        int         reg  = -1;    // lives in this register instead of the stack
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

    const Ins*          prog = nullptr;
    std::size_t         pc = 0, fn_first = 0;
    x86_regalloc::Plan  plan;         // of the current function
    std::vector<Entry>  by_slot;      // storage of every slot of the plan
    std::vector<long>   saved_at;     // where the callee-saved registers were saved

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
            if( e.reg >= 0 ) return rn(static_cast<R>(e.reg), 8);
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
        if( e.reg >= 0 ) movq(static_cast<R>(e.reg), r);
        else             load_mem(r, mem(e.off), size_of(e.type), is_signed_kind(e.type.kind));
    }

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
        if(! extended ) normalize(r, d.slot_bytes, is_signed_kind(d.type.kind));
        movq(r, static_cast<R>(d.reg));
    }

    // where to compute a result that ends in `d`
    static R work_reg(const Entry& d) { return d.reg >= 0 ? static_cast<R>(d.reg) : RAX; }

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
        if(! e.addr && ! is_tuple(e.type) && extended(e, size, sg) ) {
            if( e.reg >= 0 ) return rn(static_cast<R>(e.reg), 8);
            if( allow_mem && size_of(e.type) == 8 ) return mem(e.off);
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
        return Move{ dst, e && ! e->addr ? e->reg : -1, o, 0 };
    }

    void load_operand(R r, const Operand& op) {
        if( op.literal ) { load_imm(r, parse_lit(op.text)); return; }

        const Entry& e = var(op.text);
        if( e.addr || is_tuple(e.type) ) I("leaq", mem(e.off), rn(r, 8));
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

    void call_common(const std::string& dst, const Ty& ret, const std::vector<Operand>& args,
                     bool sret, const std::string* direct, const Entry* target, bool target_lea) {
        static const R ARG[6] = { RDI, RSI, RDX, RCX, R8, R9 };

        Entry d;
        const bool has_ret = ! is_void(ret);
        if( has_ret ) d = make_result(ret);

        const std::size_t shift = sret ? 1 : 0;
        const std::size_t nregs = 6 - shift;
        const std::size_t nstack = args.size() > nregs ? args.size() - nregs : 0;
        const std::size_t pad = (nstack & 1) ? 8 : 0;

        if( pad ) I("subq", "$8", "%rsp");

        for( std::size_t k = args.size(); k > nregs; ) {
            --k;
            load_operand(RAX, args[k]);
            I("pushq", "%rax");
        }

        if( target ) {
            if( target_lea ) I("leaq", mem(target->off), "%r10");
            else             load_slot(R10, *target);
        }

        std::vector<Move> moves;
        if( sret ) moves.push_back({ RDI, -1, {}, d.off });
        for( std::size_t k = 0; k < args.size() && k < nregs; k++ )
            moves.push_back(move_of(ARG[k + shift], args[k]));
        move_all(std::move(moves));

        if( direct ) {
            std::string fn = resolve(*direct);
            // al: number of vector registers used, only read by C variadic functions
            if( externs.count(fn) ) { I("xorl", "%eax", "%eax"); fn += "@PLT"; }
            I("call", known_calls.count(pc) ? ".LFR" + std::to_string(func) : fn);
        } else {
            I("xorl", "%eax", "%eax");
            I("call", "*%r10");
        }

        if( nstack + pad ) I("addq", imm(static_cast<long long>(nstack * 8 + pad)), "%rsp");

        if( has_ret && ! is_tuple(ret) ) put(RAX, d);
        if(! dst.empty() && has_ret ) vars[dst] = d;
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
        static const R ARG[3] = { RDI, RSI, RDX };     // compare() needs rax and rcx

        if( current == entrypoint || is_tuple(pro.ret) || pro.params.empty() || pro.params.size() > 3 ) return;
        for( const auto& p : pro.params )
            if( is_tuple(p) || is_vec(p) || size_of(p) > 8 ) return;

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
        compare(*cmp, size_of(cmp->operand));
        I("j" + (branch.nonzero ? cc : std::string(inverse(cc))), frame);
        load_operand(RAX, sum ? sum->a : ret->value);
        if( sum ) {
            I(simple.at(sum->op), source(sum->b, RCX, 8, false), "%rax");
        }
        emit("ret\n");
        into = false;
        emit("%s:\n", c(frame));
        into = true;
        vars.clear();
    }

    void prologue(prologue_t prologue) override {
        static const x86_regalloc::Pools pools = {
            { RSI, RDI, R8, R9, R11 },
            { RBX, R12, R13, R14, R15 },
            { RDI, RSI, RDX, RCX, R8, R9 },
        };

        std::size_t last = pc;
        while( ! std::holds_alternative<struct epilogue>(prog->set[last]) ) last++;

        fn_first = pc;
        plan = x86_regalloc::Pass(prog->set, pc, last, pools).run(
            [](const Ty& t) { return size_of(t); }, [](morgana_type k) { return is_signed_kind(k); });
        by_slot.assign(plan.slots.size(), {});
        saved_at.clear();
        answered = { 1, 0 };
        known_calls.clear();

        stack_sz = 0, vscratch = 0;
        current  = prologue.identifier;
        vars.clear();
        param_slots.clear();

        const char *id = c(current);

        into = false;
        emit(".text\n"
             ".p2align 4\n"
             ".globl %s\n"
             ".type %s, @function\n"
             "%s:\n"
             ".LFP%d:\n",
             repeat3(id),
             func);

        into = true;
        early_return(prologue);

        if( current == entrypoint ) {
            emit("xorl %%ebp, %%ebp\n"
                 "andq $-16, %%rsp\n"
                 "movq %%rsp, %%rbp\n");
            emit("subq $.LFRAME%d, %%rsp\n", func);
        } else {
            out_file = output;
            output   = open_memstream(&body_text, &body_size);
            if(! output ) throw std::runtime_error("codegen: out of memory");
        }

        static const R ARG[6] = { RDI, RSI, RDX, RCX, R8, R9 };

        fn_ret  = prologue.ret;
        fn_sret = is_tuple(fn_ret);

        std::size_t rp = 0;

        if( fn_sret ) {
            sret_off = alloca_bytes(8, 8);
            I("movq", "%rdi", mem(sret_off));
            rp = 1;
        }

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
            if( rp + k >= 6 ) continue;

            R arg = ARG[rp + k];
            if( is_tuple(p) )     copy(rn(arg, 8), 0, "%rbp", -e.off, e.slot_bytes);
            else if( e.reg >= 0 ) moves.push_back({ static_cast<R>(e.reg), arg, {}, 0 });
            else                  store_reg(arg, mem(e.off), e.slot_bytes);
        }

        move_all(std::move(moves));

        for( std::size_t k = 0; k < nparams; k++ ) {
            const Entry& e = param_slots[k];
            const std::size_t at = rp + k;

            if( at < 6 ) {
                if( e.reg >= 0 ) normalize(static_cast<R>(e.reg), e.slot_bytes, is_signed_kind(e.type.kind));
                continue;
            }

            I("movq", std::to_string(16 + 8 * static_cast<long>(at - 6)) + "(%rbp)", "%rax");
            if( is_tuple(e.type) ) copy("%rax", 0, "%rbp", -e.off, e.slot_bytes);
            else                   put(RAX, e);
        }
    }

    // Writes the function around its body, with the cheapest prologue that works.
    void finish_frame() {
        std::fclose(output);
        output = out_file;
        const std::string body(body_text, body_size);
        std::free(body_text);
        body_text = nullptr;

        const auto& saved = plan.used_saved;
        const bool frame = body.find("%rbp") != std::string::npos;
        const bool calls = body.find("\tcall ") != std::string::npos;
        const bool pad   = ! frame && calls && saved.size() % 2 == 0;       // rsp is a multiple of 16 in a call
        auto reg = [&](std::size_t k) { return rn(static_cast<R>(saved[k]), 8); };

        into = true;
        if( frame ) {
            emit("pushq %%rbp\n"
                 "movq %%rsp, %%rbp\n");
            if( std::size_t n = normalized_stacksz() ) emit("subq $%zu, %%rsp\n", n);
            for( std::size_t k = 0; k < saved.size(); k++ ) I("movq", reg(k), mem(saved_at[k]));
        } else {
            for( std::size_t k = 0; k < saved.size(); k++ ) I("pushq", reg(k));
            if( pad ) I("subq", "$8", "%rsp");
        }

        // without a frame, returning from the middle is as short as jumping to the end
        std::string leave;
        if(! frame && saved.size() <= 3 ) {
            if( pad ) leave += "\taddq $8, %rsp\n";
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
            if( pad ) I("addq", "$8", "%rsp");
            for( std::size_t k = saved.size(); k-- > 0; ) I("popq", reg(k));
        }
        emit("ret\n");
    }

    void epilogue(epilogue_t epilogue) override {
        const char *id = c(current);

        if( current == entrypoint ) {
            into = false;
            emit(".set .LFRAME%d, %zu\n", func,  normalized_stacksz());
            emit(".LFE%d:\n", func);
            into = true;
            emit("movq %%rax, %%rdi\n"
                 "movl $60, %%eax\n"
                 "syscall\n");
        } else finish_frame();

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
        vars[op.dst] = make_result(op.type);
    }

    void ptr_to_op(ptr_to_op_t op) override {
        const Ty ptr = make_ty(morgana_type::mptr);

        if( op.function ) {
            std::string fn = resolve(op.target);
            Entry d = make_result(ptr);
            R w = work_reg(d);

            if( externs.count(fn) ) I("movq", fn + "@GOTPCREL(%rip)", rn(w, 8));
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
            if( d.reg >= 0 ) load_mem(static_cast<R>(d.reg), m, d.slot_bytes, is_signed_kind(op.type.kind));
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
        if( d.reg >= 0 )
            load_mem(static_cast<R>(d.reg), "(" + rn(base, 8) + ")", d.slot_bytes, is_signed_kind(op.type.kind));
        else
            copy(rn(base, 8), 0, "%rbp", -d.off, d.slot_bytes);
        vars[op.dst] = d;
    }

    void store_op(store_op_t op) override {
        const Entry t = var(op.target);
        const std::size_t n = t.slot_bytes;
        const bool scalar = n == 1 || n == 2 || n == 4 || n == 8;

        if(! op.value.literal ) {
            const Entry& s = var(op.value.text);

            if( is_tuple(s.type) && ! s.addr ) {
                copy("%rbp", -s.off, "%rbp", -t.off, std::min(n, size_of(s.type)));
                return;
            }
        }

        if(! scalar ) throw std::runtime_error("codegen: can't store a scalar into '" + op.target + "'");

        const bool sg = is_signed_kind(t.type.kind);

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
        if( s.reg >= 0 && ! s.addr ) { store_reg(static_cast<R>(s.reg), mem(t.off), n); return; }
        load_operand(RAX, op.value);
        store_reg(RAX, mem(t.off), n);
    }

    void storep_op(storep_op_t op) override {
        std::string address;
        const bool ready = folded(address);
        const Entry p = ready ? Entry{} : var(op.ptr);

        if( is_tuple(op.type) ) {
            const Entry& s = var(op.value.text);
            if( op.via_lea ) I("leaq", mem(p.off), "%rdx");
            else             load_slot(RDX, p);
            copy("%rbp", -s.off, "%rdx", 0, size_of(op.type));
            return;
        }

        const std::size_t n = size_of(op.type);
        const Entry* v = entry(op.value);
        std::string value;

        if( op.value.literal && fits_imm(wrap(parse_lit(op.value.text), n, true)) )
            value = imm(wrap(parse_lit(op.value.text), n, true));
        else if( v && ! v->addr && v->reg >= 0 )
            value = rn(static_cast<R>(v->reg), n);
        else { load_operand(RAX, op.value); value = rn(RAX, n); }

        if( ready ) { I("mov" + sfx(n), value, address); return; }

        R base = RDX;
        if( op.via_lea )                 I("leaq", mem(p.off), "%rdx");
        else if( p.reg >= 0 && ! p.addr ) base = static_cast<R>(p.reg);
        else                             I("movq", mem(p.off), "%rdx");
        I("mov" + sfx(n), value, "(" + rn(base, 8) + ")");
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
        R w = work_reg(d);
        I("leaq", ".LS" + std::to_string(it->second) + "(%rip)", rn(w, 8));
        put(w, d);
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
        if( skipped() ) return;
        if( fn_sret ) {
            if( op.value.literal )
                throw std::runtime_error("codegen: a tuple function can't return a literal");

            const Entry& s = var(op.value.text);
            I("movq", mem(sret_off), "%rax");
            copy("%rbp", -s.off, "%rax", 0, size_of(fn_ret));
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

    void compare(const binary_op_t& op, std::size_t size) {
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

        std::string b = source(op.b, RCX, size, sg);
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
            I("movdqu", std::to_string(16 * k) + "(%rdx)", "%xmm" + std::to_string(4 + k));
            I("paddq", "%xmm" + std::to_string(4 + k), "%xmm" + std::to_string(k));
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
        if( a && ! a->addr && a->reg >= 0 ) from = static_cast<R>(a->reg);
        else                                load(RCX, op.a);
        if( from != w ) I("cmov" + cc, rn(from, 8), rn(w, 8));
        put(w, d, ready(op.a) && ready(op.b));
        vars[op.dst] = d;
    }

    void cast_op(cast_op_t op) override {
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
    return s == 0 ? 1 : s;
}
