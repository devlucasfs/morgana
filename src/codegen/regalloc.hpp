#pragma once

#include <algorithm>
#include <cstddef>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#include "src/recognize/parser.hpp"

/*
 * What a backend knows about a function before it generates it: which values live in which
 * register. Made for x86_64; aarch64 uses it too, with `Features` turning off what only x86 has
 * (memory operands, lea, test, an accumulator).
 *
 * The codegen gives a SLOT to every parameter and to every instruction that produces a value;
 * names are only views of a slot (`load` and `move` make a new name for the same one). This pass
 * walks the function in the same order, so a slot is identified by who creates it: parameter k,
 * or the instruction at index i.
 *
 *   1. slots that can live in a register: scalars whose address is never taken;
 *   2. liveness of those slots, over the control flow graph;
 *   3. registers, handed out by priority (uses, weighted by loop depth). A slot that is live
 *      across a call only gets a callee-saved one. f32 and f64 have their own registers, all of
 *      them lost in a call; a f16 is only moved around, like an integer of two bytes.
 *
 * Anything it doesn't handle (code that names physical registers) is left in memory.
 */
namespace regalloc {

using Range = std::pair<std::size_t, std::size_t>;   // [first, last], in points

struct Slot {
    std::size_t size = 0;
    bool   sgn       = false;
    bool   flt       = false;  // wants a vector register
    bool   candidate = false;
    int    same_as   = -1;     // shares the storage of this slot (see `merge_stores`)
    int    reg       = -1;     // result: index given by the caller in `pools`
    int    uses      = 0;
    int    defs      = 0;
    double weight    = 0;
    int    hint      = -1;
    std::vector<Range> live;
};

// registers the pass can give away, in order of preference
struct Pools {
    std::vector<int> volatile_;   // lost in a call
    std::vector<int> saved;       // the function has to restore them
    std::vector<int> args;        // where call arguments go (only used as a hint)
    std::vector<int> floats;      // vector registers: lost in a call, and not where arguments go
    std::vector<int> saved_floats = {};     // vector registers the function has to restore
};

// What the backend's instructions can do. The defaults are x86_64's.
struct Features {
    bool x86_folds       = true;    // addresses, masks, memory operands, lea, values passed in rax
    bool float_registers = true;    // floats can live in registers (`floats` / `saved_floats`)
    bool half_in_gpr     = true;    // a f16 is moved around like an integer of two bytes
    // only the addresses of aarch64 (no x86 folds): [base, #disp] or [base, index, lsl #log2(size)]
    bool a64_addresses   = false;
    // the biggest scalar a register holds (4 on xtensa, whose 64-bit values are pairs)
    std::size_t max_size = 8;
    // an `asm` with at most this many operands, all of them in any register, only uses scratch ones
    std::size_t asm_scratch = 0;
};

// base + index * scale + disp, read by the instruction that uses the memory
struct Address {
    int  base = -1, index = -1, scale = 1;     // slots
    long disp = 0;
};

struct Plan {
    std::vector<Slot> slots;                        // parameters first
    std::vector<int>  of_ins;                       // instruction -> slot, or -1
    std::vector<bool> fused;                        // comparison used only by the branch or select after it
    std::vector<bool> skip;                         // done by a later instruction
    std::unordered_map<std::size_t, Address> address;   // memory accesses with a folded address
    std::unordered_map<std::size_t, long long> mask;    // `(a & mask) ==/!= 0`, done by the comparison
    std::unordered_map<std::size_t, std::size_t> memory;    // binary -> the `deref` of its second operand
    std::unordered_map<std::size_t, std::size_t> update;    // storep -> the binary it does in the memory itself: `add $1, (p)`
    std::unordered_map<std::size_t, std::pair<int, int>> triple;    // `a * 3 + c`: slot of a, and 3 - 1
    std::vector<int>  used_saved;                   // callee-saved registers in use
    std::vector<int>  used_saved_floats;            // the same, of `saved_floats`

    const Slot* at(int id) const { return id < 0 ? nullptr : &slots[id]; }
};

// literals the instruction selection looks at: plain decimals
inline bool small_literal(const Operand& o, long long& v) {
    if(! o.literal || o.text.empty() || o.text.size() > 9 ) return false;
    v = 0;
    for( char c : o.text ) {
        if( c < '0' || c > '9' ) return false;
        v = v * 10 + (c - '0');
    }
    return true;
}

inline bool is_compare(const std::string& o) {
    return o == "eq" || o == "ne" || o == "slt" || o == "sle" || o == "sgt" || o == "sge"
        || o == "ult" || o == "ule" || o == "ugt" || o == "uge"
        || o == "flt" || o == "fle" || o == "fgt" || o == "fge";    // feq and fne need two flags
}

// ─────────────────────────────────────────────────────────────

// `mem` and `io` are places of the hardware, that the backends reach with their scratch registers
inline bool names_register(const Loc& l) { return l.space != Loc::Space::mem && l.space != Loc::Space::io; }

class Pass {
    const std::vector<Instruction>& ins;
    std::size_t first, last;                // prologue and epilogue
    const Pools& pools;
    Plan plan;

    struct Name { int slot; bool addr; };
    std::unordered_map<std::string, Name> names;
    std::vector<std::vector<int>> use, def; // by instruction, relative to `first`
    std::vector<bool> is_call;
    std::vector<int> op_a, op_b;            // slot of the operands of a binary, -1 if it isn't one
    std::vector<std::size_t> made_at;       // slot -> the instruction that makes it
    std::vector<std::vector<int>> wish;     // slots that would rather share a register

    int root(int s) const {
        while( plan.slots[s].same_as >= 0 ) s = plan.slots[s].same_as;
        return s;
    }

    Features features;

    template<class Size, class Signed>
    int new_slot(const Ty& t, Size size_of, Signed is_signed) {
        Slot s;
        s.size = size_of(t);
        s.sgn  = is_signed(t.kind);
        s.flt  = is_float(t) && s.size >= 4;
        s.candidate = ! by_ref(t) && ! is_vec(t) && ! is_void(t)
                   && (s.size == 1 || s.size == 2 || s.size == 4 || s.size == 8) && s.size <= features.max_size
                   && (features.float_registers || ! is_float(t))
                   && (features.half_in_gpr || ! is_float(t) || s.size >= 4);
        plan.slots.push_back(std::move(s));
        return static_cast<int>(plan.slots.size()) - 1;
    }

    void read(std::size_t i, const std::string& n) {
        auto it = names.find(n);
        if( it != names.end() && ! it->second.addr ) use[i].push_back(it->second.slot);
    }
    int slot_of(const Operand& o) const {
        if( o.literal ) return -1;
        auto it = names.find(o.text);
        return it == names.end() || it->second.addr ? -1 : it->second.slot;
    }
    void read(std::size_t i, const Operand& o) { if(! o.literal ) read(i, o.text); }

    // the slot is reached through its address
    void expose(const std::string& n) {
        auto it = names.find(n);
        if( it != names.end() ) plan.slots[it->second.slot].candidate = false;
    }

public:
    Pass(const std::vector<Instruction>& ins, std::size_t first, std::size_t last, const Pools& pools)
        : ins(ins), first(first), last(last), pools(pools) {}

    // `calls`: instructions that the backend makes with a call of its own (a routine), which
    // loses the registers a call loses
    template<class Size, class Signed>
    Plan run(Size size_of, Signed is_signed) {
        return run(size_of, is_signed, Features{ .asm_scratch = 2 }, [](const Instruction&) { return false; });
    }

    template<class Size, class Signed, class Calls>
    Plan run(Size size_of, Signed is_signed, const Features& f, Calls calls) {
        features = f;
        const std::size_t n = last - first + 1;
        use.resize(n); def.resize(n); is_call.resize(n);
        plan.of_ins.assign(n, -1);
        plan.fused.assign(n, false);
        plan.skip.assign(n, false);
        op_a.assign(n, -1); op_b.assign(n, -1);

        const auto& pro = std::get<prologue>(ins[first]);
        for( const auto& p : pro.params ) def[0].push_back(new_slot(p, size_of, is_signed));
        const std::size_t nparams = pro.params.size();

        bool physical = false;

        for( std::size_t i = 1; i < n; i++ ) {
            const Instruction& it = ins[first + i];

            auto result = [&](const std::string& dst, const Ty& t) {
                int s = new_slot(t, size_of, is_signed);
                plan.of_ins[i] = s;
                def[i].push_back(s);
                if(! dst.empty() ) names[dst] = { s, false };
            };
            const Ty ptr = make_ty(morgana_type::mptr), i64 = make_ty(morgana_type::mi64);

            if( auto* o = std::get_if<destroyer_op>(&it) ) {
                for( std::size_t k = 0; k < o->args.size() && k < nparams; k++ )
                    names[o->args[k].name] = { static_cast<int>(k), false };
            }
            else if( auto* o = std::get_if<alloc_op>(&it) ) {
                result(o->dst, o->type);
                def[i].clear();                     // nothing is written yet
            }
            else if( auto* o = std::get_if<ptr_to_op>(&it) ) {
                if( o->function ) { result(o->dst, ptr); continue; }
                expose(o->target);
                auto t = names.find(o->target);
                if( t != names.end() ) { int s = t->second.slot; names[o->dst] = { s, true }; }
            }
            else if( auto* o = std::get_if<move_op>(&it) ) {
                auto t = names.find(o->src);
                if( t != names.end() ) { Name v = t->second; names[o->dst] = v; }
            }
            else if( auto* o = std::get_if<load_op>(&it) ) {
                auto t = names.find(o->src);
                if( t != names.end() ) { int s = t->second.slot; names[o->dst] = { s, false }; }
            }
            else if( auto* o = std::get_if<pack_op>(&it) ) {
                for( const auto& e : o->elements ) read(i, e);
                result(o->dst, o->type);
            }
            else if( auto* o = std::get_if<call_op>(&it) ) {
                for( const auto& a : o->args ) read(i, a);
                is_call[i] = true;
                if(! is_void(o->ret) ) result(o->dst, o->ret);
            }
            else if( auto* o = std::get_if<call_indirect_op>(&it) ) {
                for( const auto& a : o->args ) read(i, a);
                if( o->via_lea ) expose(o->target); else read(i, o->target);
                is_call[i] = true;
                if(! is_void(o->ret) ) result(o->dst, o->ret);
            }
            else if( auto* o = std::get_if<syscall_op>(&it) ) {
                for( const auto& a : o->args ) read(i, a);
                is_call[i] = true;
                result(o->dst, i64);
            }
            else if( auto* o = std::get_if<atomic_op>(&it) ) {       // the registers of a call are the backend's
                for( const auto& a : o->args ) read(i, a);
                is_call[i] = true;
                if(! o->dst.empty() ) result(o->dst, o->type);
            }
            else if( auto* o = std::get_if<asm_op>(&it) ) {          // the same: it can have any of them
                for( const auto& a : o->args ) read(i, a);
                bool light = o->clobbers.empty() && o->parts.size() <= features.asm_scratch && o->text.find("call") == std::string::npos;
                for( const auto& p : o->parts ) light &= p.reg == "reg";
                is_call[i] = ! light;
                for( const auto& p : o->parts ) if( p.value < 0 && p.place < 0 ) result(o->dst, p.type);
            }
            else if( auto* o = std::get_if<thread_op>(&it) ) {
                for( const auto& a : o->args ) read(i, a);
                is_call[i] = true;
                if(! o->dst.empty() ) result(o->dst, i64);
            }
            else if( auto* o = std::get_if<deref_op>(&it) ) {
                if( o->via_lea ) expose(o->src); else read(i, o->src);
                result(o->dst, o->type);
            }
            else if( auto* o = std::get_if<store_op>(&it) ) {
                read(i, o->value);
                auto t = names.find(o->target);
                if( t != names.end() ) def[i].push_back(t->second.slot);
            }
            else if( auto* o = std::get_if<storep_op>(&it) ) {
                read(i, o->value);
                if( o->via_lea ) expose(o->ptr); else read(i, o->ptr);
            }
            else if( auto* o = std::get_if<ret_op>(&it) )    read(i, o->value);
            else if( auto* o = std::get_if<branch_op>(&it) ) read(i, o->cond);
            else if( auto* o = std::get_if<binary_op>(&it) ) {
                read(i, o->a); read(i, o->b);
                op_a[i] = slot_of(o->a); op_b[i] = slot_of(o->b);
                result(o->dst, o->result);
            }
            else if( auto* o = std::get_if<count_op>(&it) ) { read(i, o->value); read(i, o->a); read(i, o->b); result(o->dst, o->type); }
            else if( auto* o = std::get_if<vsum_op>(&it) ) { read(i, o->ptr); read(i, o->count); result(o->dst, o->type); }
            else if( auto* o = std::get_if<vscan_op>(&it) ) {
                for( const auto& a : o->pointers ) read(i, a);
                if( o->bounded ) read(i, o->limit);
                result(o->dst, o->type);
            }
            else if( auto* o = std::get_if<vdiv_op>(&it) ) { for( auto* x : { &o->a, &o->b, &o->c, &o->d } ) read(i, *x); result(o->dst, o->type); }
            else if( auto* o = std::get_if<vhigh_op>(&it) ) result(o->dst, o->type);
            else if( auto* o = std::get_if<vtotal_op>(&it) ) result(o->dst, o->type);
            else if( auto* o = std::get_if<prefetch_op>(&it) ) read(i, o->src);
            else if( auto* o = std::get_if<vreverse_op>(&it) ) { read(i, o->low); read(i, o->high); result(o->dst, o->type); }
            else if( auto* o = std::get_if<vshift_op>(&it) ) { read(i, o->from); read(i, o->count); read(i, o->limit); result(o->dst, o->type); }
            else if( auto* o = std::get_if<vlanes_op>(&it) ) {
                read(i, o->index); read(i, o->limit);
                if( o->writes ) read(i, o->base);
                for( const auto& p : o->pool )   if( p.fixed ) read(i, p.value);
                for( const auto& t : o->totals ) if( t.extreme ) read(i, t.start);
                is_call[i] = true;
                result(o->dst, o->type);
            }
            else if( auto* o = std::get_if<vmap_op>(&it) ) {         // the registers of a call are the backend's
                read(i, o->index); read(i, o->limit);
                if( o->extreme ) read(i, o->start);
                for( const auto& a : o->bases )   read(i, a);
                for( const auto& a : o->scalars ) read(i, a);
                is_call[i] = true;
                result(o->dst, o->type);
            }
            else if( auto* o = std::get_if<select_op>(&it) ) {
                read(i, o->cond); read(i, o->a); read(i, o->b);
                result(o->dst, o->type);
            }
            else if( auto* o = std::get_if<cast_op>(&it) ) { read(i, o->src); result(o->dst, o->to); }
            else if( auto* o = std::get_if<str_op>(&it) )  result(o->dst, ptr);
            else if( auto* o = std::get_if<loc_load_op>(&it) ) {
                physical |= names_register(o->loc);
                result(o->dst, o->loc.space == Loc::Space::vreg ? make_vec(o->loc.bits) : unsigned_type(o->loc.bits));
            }
            else if( auto* o = std::get_if<loc_get_op>(&it) )   { physical |= names_register(o->loc); result(o->dst, o->type); }
            else if( auto* o = std::get_if<loc_store_op>(&it) ) { physical |= names_register(o->loc); read(i, o->value); }
            else if( auto* o = std::get_if<loc_set_op>(&it) )   { physical |= names_register(o->loc); read(i, o->value); }
            if( calls(it) ) is_call[i] = true;
        }

        for( std::size_t i = 0; i < n; i++ ) {
            for( int s : use[i] ) plan.slots[s].uses++;
            for( int s : def[i] ) plan.slots[s].defs++;
        }

        fuse_branches(n);

        if( physical ) {
            for( auto& s : plan.slots ) s.candidate = false;
            return std::move(plan);
        }

        made_at.assign(plan.slots.size(), 0);
        for( std::size_t i = 1; i < n; i++ ) if( plan.of_ins[i] >= 0 ) made_at[plan.of_ins[i]] = i;
        if( features.a64_addresses && ! features.x86_folds ) fold_addresses(n, size_of);
        if( features.x86_folds ) {
            fold_addresses(n, size_of);
            fold_masks(n);
            fold_updates(n, size_of);
            fold_loads(n, size_of);
            fold_triples(n, size_of);
        }
        merge_stores(n);
        weigh(n);
        find_ranges(n);
        assign(n);
        return std::move(plan);
    }

private:
    void fuse_branches(std::size_t n) {
        for( std::size_t i = 1; i + 1 < n; i++ ) {
            auto* b = std::get_if<binary_op>(&ins[first + i]);
            if(! b || ! is_compare(b->op) 
                || (! std::holds_alternative<branch_op>(ins[first + i + 1]) && ! std::holds_alternative<select_op>(ins[first + i + 1])) ) continue;
            int s = plan.of_ins[i];
            const Slot& slot = plan.slots[s];
            if( slot.candidate && slot.uses == 1 && slot.defs == 1 && ! use[i + 1].empty() && use[i + 1][0] == s ) {
                plan.fused[i] = true;
                use[i + 1].erase(use[i + 1].begin());
                def[i].clear();
            }
        }
    }

    bool temporary(int s) const {
        return s >= 0 && plan.slots[s].candidate && plan.slots[s].uses == 1 && plan.slots[s].defs == 1;
    }

    // Can instruction `to` read `slot` in the place of `from`?
    bool same_value(int slot, std::size_t from, std::size_t to) const {
        if( slot < 0 || ! plan.slots[slot].candidate ) return false;
        for( std::size_t k = from; k < to; k++ )
            for( int s : def[k] ) if( s == slot ) return false;
        return true;
    }

    // The binary that makes the temporary `s`, when it is in the same block as `i`.
    const binary_op* maker(int s, std::size_t i, std::size_t& at) const {
        if(! temporary(s) ) return nullptr;
        for( std::size_t k = i; k-- > 1; ) {
            const Instruction& it = ins[first + k];
            if( std::holds_alternative<label_op>(it) || std::holds_alternative<ret_op>(it) || target_of(k) || is_call[k] )
                return nullptr;
            if( plan.of_ins[k] != s ) continue;
            at = k;
            return plan.skip[k] || plan.fused[k] ? nullptr : std::get_if<binary_op>(&it);
        }
        return nullptr;
    }

    void drop(std::size_t i) {
        plan.skip[i] = true;
        use[i].clear();
        def[i].clear();
    }

    // Like `maker`, for a value that can have other uses too.
    const binary_op* source_of(int s, std::size_t i, std::size_t& at) const {
        if( s < 0 || ! plan.slots[s].candidate || plan.slots[s].defs != 1 ) return nullptr;
        for( std::size_t k = i; k-- > 1; ) {
            const Instruction& it = ins[first + k];
            if( std::holds_alternative<label_op>(it) || std::holds_alternative<ret_op>(it)
                || std::holds_alternative<br_op>(it) || is_call[k] )
                return nullptr;
            if( plan.of_ins[k] != s ) continue;
            at = k;
            return plan.fused[k] ? nullptr : std::get_if<binary_op>(&it);
        }
        return nullptr;
    }

    // One use less. A binary that nobody uses anymore isn't generated.
    void release(int s) {
        Slot& slot = plan.slots[s];
        if( --slot.uses > 0 || slot.defs != 1 || ! slot.candidate ) return;
        std::size_t at = made_at[s];
        if( at == 0 || plan.skip[at] || plan.fused[at] || ! std::holds_alternative<binary_op>(ins[first + at]) ) return;
        const std::vector<int> reads = use[at];
        drop(at);
        for( int r : reads ) release(r);
    }

    template<class Size>
    void fold_addresses(std::size_t n, Size size_of) {
        auto wide = [&](const binary_op* b) { return b && size_of(b->operand) == 8 && size_of(b->result) == 8; };

        for( std::size_t i = 1; i < n; i++ ) {
            const std::string* ptr = nullptr;
            long access = 0;
            if( auto* o = std::get_if<deref_op>(&ins[first + i]); o && ! o->via_lea && ! by_ref(o->type) ) { ptr = &o->src; access = static_cast<long>(size_of(o->type)); }
            if( auto* o = std::get_if<storep_op>(&ins[first + i]); o && ! o->via_lea && ! by_ref(o->type) ) { ptr = &o->ptr; access = static_cast<long>(size_of(o->type)); }
            if( auto* o = std::get_if<prefetch_op>(&ins[first + i]) ) { ptr = &o->src; access = 1; }
            if(! ptr ) continue;
            const bool a64 = features.a64_addresses && ! features.x86_folds;

            const int p = slot_of(Operand{ *ptr, false });
            std::size_t at = 0, at2 = 0;
            auto* add = source_of(p, i, at);
            if(! wide(add) || add->op != "add" ) continue;

            Address address;
            long long v = 0;
            const int a = op_a[at], b = op_b[at];
            if( small_literal(add->b, v) ) {
                if(! same_value(a, at, i) ) continue;
                address.base = a;
                address.disp = static_cast<long>(v);
            } else {
                if(! same_value(a, at, i) || ! same_value(b, at, i) ) continue;
                address.base = a;
                address.index = b;
                for( auto [x, other] : { std::pair{ b, a }, std::pair{ a, b } } ) {
                    auto* mul = source_of(x, at, at2);
                    if(! wide(mul) || mul->op != "mul" || ! small_literal(mul->b, v) || (v != 1 && v != 2 && v != 4 && v != 8) ) continue;
                    if( a64 && v != 1 && v != access ) continue;          // the index is shifted by the size
                    if(! same_value(op_a[at2], at2, i) ) continue;
                    address = { other, op_a[at2], static_cast<int>(v), 0 };
                    break;
                }
            }

            // a[i - 1], a[i + 1]: the constant goes into the address (aarch64: only without an index)
            for( int part = 0; part < 2 && ! (a64 && address.index >= 0); part++ ) {
                int& slot = part ? address.index : address.base;
                const long scale = part ? address.scale : 1;
                for( int depth = 0; depth < 4; depth++ ) {
                    auto* o = source_of(slot, i, at2);
                    if(! wide(o) || (o->op != "add" && o->op != "sub") || ! small_literal(o->b, v) || v > 1000000 ) break;
                    if(! same_value(op_a[at2], at2, i) ) break;
                    address.disp += (o->op == "add" ? v : -v) * scale;
                    slot = op_a[at2];
                }
            }
            if( address.disp > 1000000000 || address.disp < -1000000000 ) continue;

            plan.address[i] = address;
            auto& u = use[i];
            u.erase(std::find(u.begin(), u.end(), p));
            for( int x : { address.base, address.index } )
                if( x >= 0 ) { u.push_back(x); plan.slots[x].uses++; }
            release(p);
        }
    }

    void fold_masks(std::size_t n) {
        for( std::size_t i = 2; i < n; i++ ) {
            if(! plan.fused[i] || plan.skip[i - 1] || plan.fused[i - 1] ) continue;
            auto* c = std::get_if<binary_op>(&ins[first + i]);
            auto* m = std::get_if<binary_op>(&ins[first + i - 1]);
            int t = op_a[i];
            long long zero = 1, v = 0;
            if(! m || (c->op != "eq" && c->op != "ne") || ! small_literal(c->b, zero) || zero ) continue;
            if(! temporary(t) || plan.of_ins[i - 1] != t || op_a[i - 1] < 0 || ! small_literal(m->b, v) || v < 1 ) continue;
            if( m->op == "urem" ) { if( v & (v - 1) ) continue; v--; }
            else if( m->op != "and" ) continue;
            if( v < 1 || (plan.slots[t].size < 8 && v >> (8 * plan.slots[t].size - 1)) ) continue;

            plan.mask[i] = v;
            use[i] = use[i - 1];
            plan.slots[t].uses = 0;
            drop(i - 1);
        }
    }

    // `t = deref p; r = t + a; storep p, r`: one instruction on the memory.
    template<class Size>
    void fold_updates(std::size_t n, Size size_of) {
        for( std::size_t k = 3; k < n; k++ ) {
            auto* st = std::get_if<storep_op>(&ins[first + k]);
            if(! st || st->via_lea || st->forced || st->value.literal || is_float(st->type) || ! plan.address.count(k) ) continue;
            const int r = slot_of(st->value);
            std::size_t j = 0;
            auto* b = maker(r, k, j);
            if(! b || plan.mask.count(j) || (b->op != "add" && b->op != "sub" && b->op != "and" && b->op != "or" && b->op != "xor") ) continue;
            const std::size_t size = size_of(st->type);
            if( size_of(b->operand) != size || size_of(b->result) != size || is_float(b->operand) || size < 4 ) continue;
            const int t = op_a[j], a = op_b[j];
            long long v = 0;
            if(! temporary(t) || (a < 0 && ! small_literal(b->b, v)) || a == t ) continue;
            std::size_t i = 0;                                  // where it is read
            bool clear = true;
            for( std::size_t q = k; q-- > 1 && clear; ) {
                const Instruction& it = ins[first + q];
                if( plan.of_ins[q] == t ) { i = q; break; }
                clear = std::holds_alternative<binary_op>(it) || std::holds_alternative<load_op>(it) || std::holds_alternative<cast_op>(it)
                     || std::holds_alternative<deref_op>(it) || std::holds_alternative<alloc_op>(it);
            }
            auto* d = i && clear ? std::get_if<deref_op>(&ins[first + i]) : nullptr;
            if(! d || d->forced || plan.skip[i] || ! plan.address.count(i) || size_of(d->type) != size ) continue;
            const Address &from = plan.address.at(i), &to = plan.address.at(k);
            if( from.base != to.base || from.index != to.index || from.scale != to.scale || from.disp != to.disp ) continue;
            bool same = same_value(from.base, i, k) && (from.index < 0 || same_value(from.index, i, k)) && (a < 0 || same_value(a, j, k));
            // the other operand has the size of the operation, in a register
            if(! same || (a >= 0 && plan.slots[a].size != size) ) continue;

            auto& u = use[k];
            u.erase(std::find(u.begin(), u.end(), r));
            if( a >= 0 ) u.push_back(a);
            plan.update[k] = j;
            plan.slots[r].uses = plan.slots[t].uses = 0;
            drop(i);
            drop(j);
        }
    }

    // The same with floats. What makes the other operand can be in the middle.
    void fold_float(std::size_t i, int t, std::size_t n) {
        std::size_t k = i + 1;
        for( ; k < n && k < i + 12; k++ ) {
            const Instruction& it = ins[first + k];
            if( auto* b = std::get_if<binary_op>(&it) ) {
                if( op_a[k] == t || op_b[k] == t ) break;
                if( is_compare(b->op) || plan.fused[k] ) return;
            }
            else if(! std::holds_alternative<load_op>(it) && ! std::holds_alternative<deref_op>(it) && ! std::holds_alternative<cast_op>(it)
                 && ! std::holds_alternative<alloc_op>(it) ) return;
        }
        auto* b = k < n ? std::get_if<binary_op>(&ins[first + k]) : nullptr;
        if(! b || (op_a[k] != t && op_b[k] != t) ) return;          // too far
        if( plan.skip[k] || plan.memory.count(k) || op_a[k] == op_b[k] || ! is_float(b->operand) || plan.slots[t].size < 4 ) return;
        const bool either = b->op == "fadd" || b->op == "fmul";
        if(! either && ((b->op != "fsub" && b->op != "fdiv") || op_b[k] != t) ) return;
        const Address& a = plan.address[i];
        for( int x : { a.base, a.index } ) if( x >= 0 && ! same_value(x, i, k) ) return;

        auto& u = use[k];
        u.erase(std::find(u.begin(), u.end(), t));
        u.insert(u.end(), use[i].begin(), use[i].end());
        plan.memory[k] = i;
        plan.slots[t].uses = 0;
        (op_b[k] == t ? op_b[k] : op_a[k]) = -1;
        drop(i);
    }

    // `t = deref p; r = a + t`: the sum reads the memory itself.
    template<class Size>
    void fold_loads(std::size_t n, Size size_of) {
        for( std::size_t i = 1; i + 1 < n; i++ ) {
            auto* load = std::get_if<deref_op>(&ins[first + i]);
            const int t = plan.of_ins[i];
            if(! load || load->forced || ! plan.address.count(i) || ! temporary(t) || (plan.slots[t].size != 8 && ! plan.slots[t].flt) ) continue;

            if( plan.slots[t].flt ) { fold_float(i, t, n); continue; }
            std::size_t k = i + 1;
            while( k < n && (std::holds_alternative<load_op>(ins[first + k]) || std::holds_alternative<move_op>(ins[first + k])) ) k++;
            auto* b = k < n ? std::get_if<binary_op>(&ins[first + k]) : nullptr;
            if(! b || plan.skip[k] || plan.mask.count(k) || op_b[k] != t || op_a[k] == t || size_of(b->operand) != 8 || is_float(b->operand) ) continue;
            if(! is_compare(b->op) && (size_of(b->result) != 8 || (b->op != "add" && b->op != "sub" && b->op != "mul"
                && b->op != "and" && b->op != "or" && b->op != "xor")) ) continue;

            auto& u = use[k];
            u.erase(std::find(u.begin(), u.end(), t));
            u.insert(u.end(), use[i].begin(), use[i].end());
            plan.memory[k] = i;
            plan.slots[t].uses = 0;
            op_b[k] = -1;
            drop(i);
        }
    }

    // `a * 3 + 1` is a single lea
    template<class Size>
    void fold_triples(std::size_t n, Size size_of) {
        for( std::size_t i = 2; i < n; i++ ) {
            auto* add = std::get_if<binary_op>(&ins[first + i]);
            long long c = 0, v = 0;
            std::size_t at = 0;
            if(! add || plan.skip[i] || (add->op != "add" && add->op != "sub") || ! small_literal(add->b, c)
                || size_of(add->operand) != 8 || size_of(add->result) != 8 ) continue;
            const int t = op_a[i];
            auto* mul = maker(t, i, at);
            if(! mul || mul->op != "mul" || ! small_literal(mul->b, v) || (v != 3 && v != 5 && v != 9)
                || size_of(mul->operand) != 8 || size_of(mul->result) != 8 || ! same_value(op_a[at], at, i) ) continue;

            const int a = op_a[at];
            plan.triple[i] = { a, static_cast<int>(v) - 1 };
            plan.slots[t].uses = 0;
            use[i] = { a };
            op_a[i] = a;
            drop(at);
        }
    }

    // `t = a + b; store x, t` with no other use of `t`: the result goes straight to `x`.
    void merge_stores(std::size_t n) {
        for( std::size_t i = 1; i + 1 < n; i++ ) {
            int t = plan.of_ins[i];
            if( t < 0 || plan.fused[i] ) continue;
            const Instruction& it = ins[first + i];
            if( std::holds_alternative<alloc_op>(it) || std::holds_alternative<pack_op>(it) ) continue;
            if(! std::holds_alternative<store_op>(ins[first + i + 1]) ) continue;
            if( use[i + 1].size() != 1 || use[i + 1][0] != t || def[i + 1].size() != 1 ) continue;

            int x = def[i + 1][0];
            Slot& ts = plan.slots[t];
            const Slot& xs = plan.slots[x];
            if( x == t || ! ts.candidate || ts.uses != 1 || ts.defs != 1 ) continue;
            if( ts.size != xs.size || ts.sgn != xs.sgn || ts.flt != xs.flt || ! xs.candidate ) continue;
            ts.same_as = x;
        }
        for( auto* sets : { &use, &def } )
            for( auto& set : *sets )
                for( int& s : set ) s = root(s);
    }

    void weigh(std::size_t n) {
        std::unordered_map<std::string, std::size_t> labels;
        for( std::size_t i = 0; i < n; i++ )
            if( auto* l = std::get_if<label_op>(&ins[first + i]) ) labels[l->name] = i;

        std::vector<int> delta(n + 1, 0);
        for( std::size_t i = 0; i < n; i++ ) {
            const std::string* t = target_of(i);
            if(! t ) continue;
            auto l = labels.find(*t);
            if( l != labels.end() && l->second < i ) { delta[l->second]++; delta[i + 1]--; }
        }

        int depth = 0;
        for( std::size_t i = 0; i < n; i++ ) {
            depth += delta[i];
            double w = 1;
            for( int d = 0; d < std::min(depth, 8); d++ ) w *= 8;
            for( int s : use[i] ) plan.slots[s].weight += w;
            for( int s : def[i] ) plan.slots[s].weight += w;
        }
    }

    const std::string* target_of(std::size_t i) const {
        if( auto* b = std::get_if<br_op>(&ins[first + i]) )     return &b->target;
        if( auto* b = std::get_if<branch_op>(&ins[first + i]) ) return &b->target;
        return nullptr;
    }

    // Instruction i reads at point 2i and writes at point 2i + 1.
    void find_ranges(std::size_t n) {
        std::vector<std::size_t> start;
        std::vector<int> block(n);
        for( std::size_t i = 0; i < n; i++ ) {
            bool leader = i == 0 || std::holds_alternative<label_op>(ins[first + i]) || target_of(i - 1)
                       || std::holds_alternative<ret_op>(ins[first + i - 1]);
            if( leader ) start.push_back(i);
            block[i] = static_cast<int>(start.size()) - 1;
        }
        const std::size_t nb = start.size();
        auto end_of = [&](std::size_t b) { return b + 1 < nb ? start[b + 1] : n; };

        std::unordered_map<std::string, int> labels;
        for( std::size_t i = 0; i < n; i++ )
            if( auto* l = std::get_if<label_op>(&ins[first + i]) ) labels[l->name] = block[i];

        std::vector<std::vector<int>> next(nb);
        for( std::size_t b = 0; b < nb; b++ ) {
            std::size_t e = end_of(b) - 1;
            if( auto* t = target_of(e) )
                if( auto l = labels.find(*t); l != labels.end() ) next[b].push_back(l->second);
            bool falls = ! std::holds_alternative<br_op>(ins[first + e])
                      && ! std::holds_alternative<ret_op>(ins[first + e]);
            if( falls && b + 1 < nb ) next[b].push_back(static_cast<int>(b) + 1);
        }

        // live-in / live-out of every block
        using Set = std::unordered_set<int>;
        std::vector<Set> gen(nb), kill(nb), in(nb), out(nb);
        for( std::size_t b = 0; b < nb; b++ )
            for( std::size_t i = start[b]; i < end_of(b); i++ ) {
                for( int s : use[i] ) if( plan.slots[s].candidate && ! kill[b].count(s) ) gen[b].insert(s);
                for( int s : def[i] ) if( plan.slots[s].candidate ) kill[b].insert(s);
            }

        for( bool changed = true; changed; ) {
            changed = false;
            for( std::size_t b = nb; b-- > 0; ) {
                for( int s : next[b] )
                    for( int v : in[s] ) out[b].insert(v);
                std::size_t before = in[b].size();
                in[b].insert(gen[b].begin(), gen[b].end());
                for( int v : out[b] ) if(! kill[b].count(v) ) in[b].insert(v);
                changed |= in[b].size() != before;
            }
        }

        for( std::size_t b = 0; b < nb; b++ ) {
            std::unordered_map<int, std::size_t> until;       // live slot -> its last point here
            for( int v : out[b] ) until[v] = 2 * end_of(b) - 1;

            for( std::size_t i = end_of(b); i-- > start[b]; ) {
                for( int s : def[i] ) {
                    if(! plan.slots[s].candidate ) continue;
                    auto u = until.find(s);
                    plan.slots[s].live.push_back({ 2 * i + 1, u == until.end() ? 2 * i + 1 : u->second });
                    if( u != until.end() ) until.erase(u);
                }
                for( int s : use[i] )
                    if( plan.slots[s].candidate ) until.emplace(s, 2 * i);
            }
            for( auto& [s, e] : until ) plan.slots[s].live.push_back({ 2 * start[b], e });
        }

        for( auto& s : plan.slots ) {
            std::sort(s.live.begin(), s.live.end());
            std::vector<Range> m;
            for( auto& r : s.live ) {
                if(! m.empty() && r.first <= m.back().second + 1 ) m.back().second = std::max(m.back().second, r.second);
                else m.push_back(r);
            }
            s.live = std::move(m);
        }
    }

    static bool overlap(const std::vector<Range>& a, const std::vector<Range>& b) {
        for( std::size_t i = 0, j = 0; i < a.size() && j < b.size(); ) {
            if( a[i].second < b[j].first )      i++;
            else if( b[j].second < a[i].first ) j++;
            else return true;
        }
        return false;
    }

    // A value used only by the next instruction can stay in rax (register 0), when that
    // instruction reads it before it needs rax for something else.
    void pass_in_rax(std::size_t n) {
        std::vector<bool> shared(plan.slots.size());
        for( const auto& s : plan.slots ) if( s.same_as >= 0 ) shared[s.same_as] = true;

        for( std::size_t i = 1; i + 1 < n; i++ ) {
            int t = plan.of_ins[i];
            if(! temporary(t) || plan.slots[t].flt || shared[t] || plan.slots[t].same_as >= 0 || def[i].size() != 1 ) continue;
            if( std::count(use[i + 1].begin(), use[i + 1].end(), t) != 1 ) continue;
            const Instruction& it = ins[first + i + 1];
            // a copy is better made in its final place, if the value isn't already in rax
            bool ok = std::holds_alternative<ret_op>(it)
                   || (is_call[i] && (std::holds_alternative<cast_op>(it) || std::holds_alternative<store_op>(it)));
            if( auto* b = std::get_if<binary_op>(&it) ) {
                const bool commutes = b->op == "add" || b->op == "mul" || b->op == "and" || b->op == "or" || b->op == "xor";
                ok = commutes || ((b->op == "sub" || is_compare(b->op)) && op_a[i + 1] == t);
            }
            if( std::holds_alternative<cast_op>(ins[first + i]) && ! std::holds_alternative<ret_op>(it) ) ok = false;
            if( ok ) plan.slots[t].reg = 0;
        }
    }

    // What waits in rax for the next instruction is made in the register of its result, if that is free:
    // `(x >> 12) & 63` is one copy and not two
    void skip_rax(std::size_t n, std::unordered_map<int, std::vector<int>>& taken) {
        for( std::size_t i = 1; i + 1 < n; i++ ) {
            const int t = plan.of_ins[i];
            if( t < 0 || plan.slots[t].reg != 0 || plan.slots[t].flt || is_call[i] || is_call[i + 1] || def[i + 1].size() != 1 ) continue;
            auto* made = std::get_if<binary_op>(&ins[first + i]);
            auto* b = std::get_if<binary_op>(&ins[first + i + 1]);
            if( ! made || ! b || is_compare(made->op) || op_a[i + 1] != t ) continue;
            if( made->op == "sdiv" || made->op == "udiv" || made->op == "srem" || made->op == "urem" ) continue;      // these end in rax
            if( b->op != "add" && b->op != "sub" && b->op != "mul" && b->op != "and" && b->op != "or" && b->op != "xor" ) continue;
            const Slot& to = plan.slots[root(def[i + 1][0])];
            if( to.flt || to.reg <= 0 ) continue;
            bool free = true;
            for( int o : taken[to.reg] ) free &= ! overlap(plan.slots[t].live, plan.slots[o].live);
            if(! free ) continue;
            plan.slots[t].reg = to.reg;
            taken[to.reg].push_back(t);
        }
    }

    void find_wishes(std::size_t n) {
        wish.resize(plan.slots.size());
        auto wanted = [&](int a, int b) { wish[a].push_back(b); wish[b].push_back(a); };
        for( std::size_t i = 1; i < n; i++ ) {
            if( def[i].size() != 1 ) continue;
            const Instruction& it = ins[first + i];
            if( std::holds_alternative<store_op>(it) || std::holds_alternative<cast_op>(it) || std::holds_alternative<select_op>(it) )
                for( int u : use[i] ) wanted(def[i][0], u);
            else if( std::holds_alternative<binary_op>(it) && op_a[i] >= 0 )
                wanted(def[i][0], root(op_a[i]));
        }
    }

    void assign(std::size_t n) {
        if( features.x86_folds ) pass_in_rax(n);
        find_wishes(n);

        // an argument that ends in a call would rather be where the call wants it
        for( std::size_t i = 0; i < n; i++ ) {
            auto* c = std::get_if<call_op>(&ins[first + i]);
            if(! c ) continue;
            std::size_t shift = c->sret ? 1 : 0, u = 0;
            for( std::size_t k = 0; k < c->args.size() && k + shift < pools.args.size(); k++ ) {
                if( c->args[k].literal || u >= use[i].size() ) continue;
                if( auto it = names.find(c->args[k].text); it != names.end() && it->second.addr ) continue;
                plan.slots[use[i][u++]].hint = pools.args[k + shift];
            }
        }

        const auto& pro = std::get<prologue>(ins[first]);
        for( std::size_t k = 0, at = by_ref(pro.ret); k < pro.params.size() && at < pools.args.size(); k++, at++ )
            if( plan.slots[k].hint < 0 ) plan.slots[k].hint = pools.args[at];

        std::vector<int> order;
        for( std::size_t s = 0; s < plan.slots.size(); s++ )
            if( plan.slots[s].candidate && plan.slots[s].same_as < 0 && plan.slots[s].reg < 0
                && ! plan.slots[s].live.empty() )
                order.push_back(static_cast<int>(s));
        std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
            return plan.slots[a].weight > plan.slots[b].weight;
        });

        std::unordered_map<int, std::vector<int>> taken;       // register -> slots
        std::unordered_set<int> saved_used, saved_floats_used;
        auto fits = [&](int s, int r) {
            for( int o : taken[r] ) if( overlap(plan.slots[s].live, plan.slots[o].live) ) return false;
            return true;
        };

        for( int s : order ) {
            Slot& slot = plan.slots[s];
            bool crosses = false;
            for( const auto& r : slot.live )
                for( std::size_t i = r.first / 2; i <= r.second / 2 && i < n && ! crosses; i++ )
                    crosses = (is_call[i] || (slot.flt && (std::holds_alternative<vsum_op>(ins[first + i]) || std::holds_alternative<vshift_op>(ins[first + i]))))
                           && r.first <= 2 * i && r.second > 2 * i;

            if( slot.flt ) {
                std::vector<int> options;
                for( int other : wish[s] ) if( plan.slots[other].flt && plan.slots[other].reg >= 0 ) options.push_back(plan.slots[other].reg);
                options.insert(options.end(), pools.floats.begin(), pools.floats.end());
                options.insert(options.end(), pools.saved_floats.begin(), pools.saved_floats.end());
                for( int r : options ) {
                    const bool saved = std::count(pools.saved_floats.begin(), pools.saved_floats.end(), r);
                    if( (! saved && crosses) || ! fits(s, r) ) continue;
                    slot.reg = r;
                    taken[r].push_back(s);
                    if( saved ) saved_floats_used.insert(r);
                    break;
                }
                continue;
            }

            std::vector<int> options;
            if( slot.hint >= 0 ) options.push_back(slot.hint);
            for( int other : wish[s] )
                if( plan.slots[other].reg > 0 && ! plan.slots[other].flt ) options.push_back(plan.slots[other].reg);
            if(! crosses ) {
                options.insert(options.end(), pools.volatile_.begin(), pools.volatile_.end());
            }
            for( int r : pools.saved )
                if( saved_used.count(r) || slot.weight > 2 ) options.push_back(r);  // pays for its save

            for( int r : options ) {
                bool allowed = std::count(pools.saved.begin(), pools.saved.end(), r)
                    || (! crosses && std::count(pools.volatile_.begin(), pools.volatile_.end(), r));
                if(! allowed || ! fits(s, r) ) continue;
                slot.reg = r;
                taken[r].push_back(s);
                if( std::count(pools.saved.begin(), pools.saved.end(), r) ) saved_used.insert(r);
                break;
            }
        }

        if( features.x86_folds ) skip_rax(n, taken);
        for( int r : pools.saved ) if( saved_used.count(r) ) plan.used_saved.push_back(r);
        for( int r : pools.saved_floats ) if( saved_floats_used.count(r) ) plan.used_saved_floats.push_back(r);
    }
};

}  // namespace regalloc
