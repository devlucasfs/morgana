#pragma once

#include <algorithm>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <cstring>
#include <map>
#include <set>
#include <optional>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#include "src/recognize/parser.hpp"
#include "src/codegen/names.hpp"
#include "src/codegen/hands.hpp"

/*
 * Rewrites of the program before registers are assigned, in this order:
 *
 *   unique_names      every definition gets its own name (the others count on it)
 *   inline_calls      small functions are copied into their callers
 *   direct_variables  a method gets the address of its value: inside of the caller, it's the variable itself
 *   tail_recursion    `return x + f(...)`, inside f, becomes a loop
 *   unfold_recursion  a function that calls itself has copies of itself inside
 *   unfold_loops      a loop of a few turns, always the same, isn't a loop anymore
 *   simplify          copies, constants, `&&` and `||`, dead code
 *   share_values      the same operation isn't done twice
 *   hoist_products    products that don't change in a loop are done before it
 *   reduce_products   `i * n`, when the loop does `i += c`, becomes a sum
 *   unroll_loops      a short loop does four turns for each test
 *   split_addresses   the fixed part of an address is done before the loop
 *   hoist_reads       what a loop reads again in every turn is read before it
 *   sum_vectors       the sum of an array uses SSE2
 *   map_vectors       and so does a loop that makes an array from others
 *   scan_vectors      and one that looks for where two arrays differ, or for a number
 *   carry_rows        what the turn before wrote isn't read from memory, and a sorted array makes room with SSE
 *   quick_divisions   `x % d == 0` doesn't have to wait for the one before
 *   halve_ranges      a binary search has no jumps to guess
 *   select_values     a short if/else that only picks a value has no branches
 *   delay_work        slow loops go one after the other, and the work that waits for them later
 *   rotate_loops      one jump per turn instead of two
 *   turn_loops        an `if` at the end of a loop's body jumps straight to the next turn
 *   sink_returns      the blocks that return don't stay in the way
 *   pair_divisions    two divisions of floats are done in one
 *
 * `load` and `move` don't copy: they make another name for the same slot. `root` follows them.
 *
 * Nothing here depends on the target: `size_of` comes from the backend, and `Options` turns off
 * what makes an instruction the backend doesn't have (`vsum`, `vmap`, `select`). Every backend calls
 * `optimize_program` from its `program()`.
 */
namespace ir_passes {

using Code = std::vector<Instruction>;

struct Options {
    bool casts       = false;   // drop_casts: registers have 64 bits, always extended
    bool unrolls     = false;   // unroll_loops
    bool vector_sums = false;   // sum_vectors: the backend has `vsum_op`
    bool vector_scans = false;  // scan_vectors: the backend has `vscan_op`
    bool pairs       = false;   // pair_divisions and quick_divisions: `vdiv_op`, `vhigh_op` and `pipelined`
    bool selects     = true;    // select_values: the backend has `select_op`
    bool counts      = false;   // count_tests: the backend has `count_op`
    bool lanes       = false;   // turn_lanes: the backend has `vlanes_op`
    bool answers     = false;   // answered_tests
    bool powers      = false;   // shift_divisions: the backend divides by 8 as by any other number
    std::size_t word        = 8;    // bytes of a register: count_tests and unfold_loops look for loops over these
    std::size_t unfold      = 0;    // unfold_loops: instructions that a loop of a few turns can become
    std::size_t recursion   = 0;    // unfold_recursion: instructions it can add to a function
    std::size_t vector_maps = 0;    // map_vectors: the backend has `vmap_op`, with this many registers to lose
};

// The place of the hardware that it reads or writes.
inline const Loc* location(const Instruction& i) {
    if( auto* o = std::get_if<loc_load_op>(&i) )  return &o->loc;
    if( auto* o = std::get_if<loc_store_op>(&i) ) return &o->loc;
    if( auto* o = std::get_if<loc_get_op>(&i) )   return &o->loc;
    if( auto* o = std::get_if<loc_set_op>(&i) )   return &o->loc;
    return nullptr;
}

// Runs code that isn't seen here, or shares the memory with the ones that do: nothing that was read
// before is still known after it, and no loop with one inside is changed.
inline bool opaque(const Instruction& i) {
    if( auto* o = std::get_if<deref_op>(&i) )  return o->forced;
    if( auto* o = std::get_if<storep_op>(&i) ) return o->forced;
    if( location(i) ) return true;          // a register of the hardware: each access is done, and in its place
    return std::holds_alternative<call_op>(i) || std::holds_alternative<call_indirect_op>(i) || std::holds_alternative<syscall_op>(i)
        || std::holds_alternative<atomic_op>(i) || std::holds_alternative<thread_op>(i) || std::holds_alternative<asm_op>(i);
}

// A function that lives as long as the call it's given to. The two below go through all the kinds of instruction:
// with a template there would be a copy of that for each place that uses them, and minutes of compilation.
template<class T>
class Callback {
    void* object;
    void (*call)(void*, T&);
public:
    template<class F>
    Callback(F&& f) : object(const_cast<void*>(static_cast<const void*>(&f))),
        call([](void* o, T& x) { (*static_cast<std::remove_reference_t<F>*>(o))(x); }) {}
    void operator()(T& x) const { call(object, x); }
};

// Calls `use` on every name an instruction reads (or stores to) and then `def` on those it makes.
inline void each_name(Instruction& ins, Callback<std::string> def, Callback<std::string> use) {
    auto operand = [&](Operand& o) { if(! o.literal ) use(o.text); };
    std::visit([&](auto& o) {
        using T = std::decay_t<decltype(o)>;
        if constexpr( std::is_same_v<T, destroyer_op> ) { for( auto& a : o.args ) def(a.name); }
        else if constexpr( std::is_same_v<T, ptr_to_op> ) { if(! o.function ) use(o.target); }
        else if constexpr( std::is_same_v<T, pack_op> )   { for( auto& e : o.elements ) use(e); }
        else if constexpr( std::is_same_v<T, store_op> )  { operand(o.value); use(o.target); }
        else if constexpr( std::is_same_v<T, storep_op> ) { operand(o.value); use(o.ptr); }
        else if constexpr( std::is_same_v<T, branch_op> ) use(o.cond);
        else if constexpr( std::is_same_v<T, binary_op> ) { operand(o.a); operand(o.b); }
        else if constexpr( std::is_same_v<T, vsum_op> )   { operand(o.ptr); operand(o.count); }
        else if constexpr( std::is_same_v<T, vscan_op> )  { for( auto& x : o.pointers ) operand(x); if( o.bounded ) operand(o.limit); }
        else if constexpr( std::is_same_v<T, vshift_op> ) { operand(o.from); operand(o.count); operand(o.limit); }
        else if constexpr( std::is_same_v<T, vreverse_op> ) { operand(o.low); operand(o.high); }
        else if constexpr( std::is_same_v<T, vdiv_op> )   { operand(o.a); operand(o.b); operand(o.c); operand(o.d); }
        else if constexpr( std::is_same_v<T, vmap_op> ) {
            operand(o.index); operand(o.limit);
            if( o.extreme ) operand(o.start);
            for( auto& b : o.bases )   operand(b);
            for( auto& x : o.scalars ) operand(x);
        }
        else if constexpr( std::is_same_v<T, vlanes_op> ) {
            operand(o.index); operand(o.limit);
            if( o.writes ) operand(o.base);
            for( auto& p : o.pool )   if( p.fixed ) operand(p.value);
            for( auto& t : o.totals ) if( t.extreme ) operand(t.start);
        }
        else if constexpr( std::is_same_v<T, count_op> ) { operand(o.value); operand(o.a); operand(o.b); }
        else if constexpr( std::is_same_v<T, select_op> ) { use(o.cond); operand(o.a); operand(o.b); }
        else {
            if constexpr( std::is_same_v<T, call_indirect_op> ) use(o.target);
            if constexpr( requires { o.src; } )   use(o.src);
            if constexpr( requires { o.value; } ) operand(o.value);
            if constexpr( std::is_same_v<T, call_op> || std::is_same_v<T, call_indirect_op> || std::is_same_v<T, syscall_op>
                       || std::is_same_v<T, atomic_op> || std::is_same_v<T, thread_op> || std::is_same_v<T, asm_op> )
                for( auto& a : o.args ) operand(a);
        }
        if constexpr( requires { o.dst; } ) if(! o.dst.empty() ) def(o.dst);
    }, ins);
}

inline std::string* label_in(Instruction& ins) {
    if( auto* o = std::get_if<label_op>(&ins) )  return &o->name;
    if( auto* o = std::get_if<br_op>(&ins) )     return &o->target;
    if( auto* o = std::get_if<branch_op>(&ins) ) return &o->target;
    return nullptr;
}

// Names a register of the processor: only the program knows what it has there, so nothing around it is changed.
inline bool physical(const Instruction& i) {
    auto* l = location(i);
    return l && l->space != Loc::Space::mem && l->space != Loc::Space::io;
}

inline bool scalar(const Ty& t) { return ! by_ref(t) && ! is_vec(t) && ! is_void(t); }

inline bool decimal(const Operand& o, long long& v) {
    if(! o.literal || o.text.empty() || o.text.size() > 9 ) return false;
    v = 0;
    for( char c : o.text ) {
        if( c < '0' || c > '9' ) return false;
        v = v * 10 + (c - '0');
    }
    return true;
}

// ─────────────────────────────────────────────────────────────

// Every name of a function is another one, and has a point in the end. The passes make names too, and add to the ones
// they copy: `at` + `_n0_1` can be a variable of the program or the index of a turn, `at.` + `_n0_1` can't.
inline void unique_names(Code& code) {
    std::unordered_map<std::string, std::string> now;
    std::unordered_map<std::string, int> times;
    for( auto& ins : code ) {
        // `g = move f`, f a function: calls look for `g` by that name
        if( auto* m = std::get_if<move_op>(&ins); m && ! now.count(m->src) ) continue;
        each_name(ins,
            [&](std::string& n) {
                const std::string old = n;
                if( int k = times[old]++ ) n += "_u" + std::to_string(k);
                n += ".";
                now[old] = n;
            },
            [&](std::string& n) { if( auto f = now.find(n); f != now.end() ) n = f->second; });
    }
}

// ─────────────────────────────────────────────────────────────

struct Function { std::size_t first, last; };       // prologue and epilogue

inline std::vector<Function> functions(const Code& code) {
    std::vector<Function> out;
    std::size_t first = 0;
    bool open = false;
    for( std::size_t i = 0; i < code.size(); i++ ) {
        if( std::holds_alternative<prologue>(code[i]) ) { first = i; open = true; }
        if( open && std::holds_alternative<epilogue>(code[i]) ) { out.push_back({ first, i }); open = false; }
    }
    return out;
}

// The body of a function (`body[0]` is its prologue) in the place of a call. Its names and labels get `tag`.
inline void paste_call(Code& out, const call_op& call, const Code& body, const std::string& tag) {
    const auto& pro = std::get<prologue>(body[0]);
    const std::string end = "Lend" + tag, value = "ret" + tag;
    const bool gives = ! is_void(pro.ret);

    std::unordered_set<std::string> own;
    for( auto i : body ) each_name(i, [&](std::string& n) { own.insert(n); }, [](std::string&) {});
    auto rename = [&](std::string& n) { if( own.count(n) ) n += tag; };

    if( gives ) out.push_back(alloc_op{ value, pro.ret });
    bool jumps = false;

    for( std::size_t k = 1; k < body.size(); k++ ) {
        Instruction i = body[k];
        each_name(i, rename, rename);
        if( auto* l = label_in(i) ) *l += tag;

        if( auto* names = std::get_if<destroyer_op>(&i) ) {     // parameters are copies
            for( std::size_t a = 0; a < call.args.size(); a++ ) {
                out.push_back(alloc_op{ names->args[a].name, pro.params[a] });
                out.push_back(store_op{ names->args[a].name, call.args[a] });
            }
        }
        else if( auto* r = std::get_if<ret_op>(&i) ) {
            if( gives ) out.push_back(store_op{ value, r->value });
            if( k + 1 < body.size() ) { out.push_back(br_op{ end }); jumps = true; }
        }
        else out.push_back(std::move(i));
    }
    if( jumps ) out.push_back(label_op{ end });
    if( gives && ! call.dst.empty() ) out.push_back(load_op{ call.dst, value });
}

inline Code inline_calls(Code code, const std::string& entrypoint, bool lanes) {
    // one that only makes numbers can be longer: its loop, inside the loop that calls it, is for `turn_lanes`
    constexpr std::size_t max_callee = 24, max_numbers = 48, max_caller = 1500;

    std::unordered_map<std::string, Code> bodies;       // without prologue and epilogue
    std::unordered_map<std::string, int> seen;
    for( const auto& f : functions(code) ) {
        const auto& pro = std::get<prologue>(code[f.first]);
        bool ok = seen[pro.identifier]++ == 0 && pro.identifier != entrypoint && (scalar(pro.ret) || is_void(pro.ret));
        for( const auto& p : pro.params ) ok &= scalar(p);

        std::size_t cost = 0;
        bool numbers = lanes;
        for( std::size_t i = f.first + 1; i < f.last && ok; i++ ) {
            const auto& ins = code[i];
            numbers &= ! opaque(ins) && ! std::holds_alternative<deref_op>(ins) && ! std::holds_alternative<storep_op>(ins) && ! std::holds_alternative<ptr_to_op>(ins);
            if( auto* c = std::get_if<call_op>(&ins) ) ok &= c->callee != pro.identifier;
            ok &= ! physical(ins) && ! std::holds_alternative<move_op>(ins);    // it can name a function
            if( auto* a = std::get_if<asm_op>(&ins) ) ok &= ! asm_names_label(a->text);
            cost += ! std::holds_alternative<load_op>(ins) && ! std::holds_alternative<label_op>(ins);
        }
        auto* names = std::get_if<destroyer_op>(&code[f.first + 1]);
        ok &= cost <= (numbers ? max_numbers : max_callee) && (pro.params.empty() || (names && names->args.size() == pro.params.size()));
        if( ok ) bodies[pro.identifier] = Code(code.begin() + static_cast<long>(f.first), code.begin() + static_cast<long>(f.last));
        else     bodies.erase(pro.identifier);
    }

    int copies = 0;
    std::unordered_set<std::string> inlined;

    for( int round = 0; round < 2; round++ ) {
        Code out;
        std::string self;
        std::size_t start = 0;

        for( auto& ins : code ) {
            if( auto* p = std::get_if<prologue>(&ins) ) { self = p->identifier; start = out.size(); }
            auto* call = std::get_if<call_op>(&ins);
            auto body = call ? bodies.find(call->callee) : bodies.end();
            if( body == bodies.end() || call->callee == self || self.empty() || out.size() - start > max_caller
                || call->args.size() != std::get<prologue>(body->second[0]).params.size() ) {
                out.push_back(std::move(ins));
                continue;
            }

            inlined.insert(call->callee);
            paste_call(out, *call, body->second, "_i" + std::to_string(copies++));
        }
        code = std::move(out);
    }

    // what was copied everywhere isn't needed anymore
    std::unordered_set<std::string> wanted;
    for( auto& ins : code ) {
        if( auto* c = std::get_if<call_op>(&ins) ) wanted.insert(c->callee);
        if( auto* p = std::get_if<ptr_to_op>(&ins) ) if( p->function ) wanted.insert(p->target);
        if( auto* a = std::get_if<asm_op>(&ins) ) for( auto& w : asm_words(a->text) ) wanted.insert(std::move(w));
    }
    Code out;
    bool drop = false;
    for( auto& ins : code ) {
        if( auto* p = std::get_if<prologue>(&ins) )
            drop = inlined.count(p->identifier) && ! wanted.count(p->identifier) && ! p->exported;
        const bool last = std::holds_alternative<epilogue>(ins);
        if(! drop ) out.push_back(std::move(ins));
        if( last ) drop = false;
    }
    return out;
}

// ─────────────────────────────────────────────────────────────
// `return f(...)` and `return x + f(...)` (or `*`) inside f: the sum is kept in an accumulator and
// the call becomes a jump to the start. Only when no local has its address taken.
// ─────────────────────────────────────────────────────────────
inline Code tail_recursion(Code in, const std::string& entrypoint) {
    const auto pro = std::get<prologue>(in.front());
    if( pro.identifier == entrypoint || ! scalar(pro.ret) || in.size() < 4 ) return in;
    auto* names = std::get_if<destroyer_op>(&in[1]);
    if(! names || names->args.size() != pro.params.size() ) return in;
    for( const auto& p : pro.params ) if(! scalar(p) ) return in;

    auto same = [&](const Ty& t) { return scalar(t) && t.kind == pro.ret.kind; };

    std::unordered_map<std::size_t, std::size_t> sites;         // call -> its ret
    std::string op;
    for( std::size_t i = 2; i < in.size(); i++ ) {
        if( physical(in[i]) || std::holds_alternative<call_indirect_op>(in[i]) ) return in;
        if( auto* o = std::get_if<ptr_to_op>(&in[i]); o && ! o->function ) return in;
        if( auto* o = std::get_if<deref_op>(&in[i]);  o && o->via_lea )    return in;
        if( auto* o = std::get_if<storep_op>(&in[i]); o && o->via_lea )    return in;

        auto* c = std::get_if<call_op>(&in[i]);
        if(! c || c->callee != pro.identifier || c->args.size() != pro.params.size() || i + 1 >= in.size() ) continue;

        if( auto* r = std::get_if<ret_op>(&in[i + 1]); r && ! r->value.literal && r->value.text == c->dst ) {
            sites[i] = i + 1;
            continue;
        }
        auto* b = std::get_if<binary_op>(&in[i + 1]);
        auto* r = i + 2 < in.size() ? std::get_if<ret_op>(&in[i + 2]) : nullptr;
        if(! b || ! r || r->value.literal || r->value.text != b->dst || (b->op != "add" && b->op != "mul") ) continue;
        if(! same(b->operand) || ! same(b->result) || (! op.empty() && op != b->op) ) continue;
        const bool left = ! b->a.literal && b->a.text == c->dst, right = ! b->b.literal && b->b.text == c->dst;
        if( left == right ) continue;
        op = b->op;
        sites[i] = i + 2;
    }
    if( sites.empty() ) return in;

    std::string answered;                                       // the test that the guard has already done
    const std::string acc = "acc_tail", top = "Ltail";
    int n = 0;
    Code out{ in[0], in[1] };

    // `if cond : return x;` at the start is repeated before the loop, so the prologue can see it
    for( std::size_t k = 2; k < in.size() && k < 12; k++ ) {
        if( std::holds_alternative<ret_op>(in[k]) ) {
            auto* l = k + 1 < in.size() ? std::get_if<label_op>(&in[k + 1]) : nullptr;
            Code guard(in.begin() + 2, in.begin() + static_cast<long>(k) + 1);
            std::unordered_set<std::string> own;
            int branches = 0;
            bool ok = l != nullptr;
            for( auto& g : guard ) {
                each_name(g, [&](std::string& d) { own.insert(d); }, [](std::string&) {});
                if( auto* b = std::get_if<branch_op>(&g) ) { branches++; ok &= l && b->target == l->name; }
            }
            if(! ok || branches != 1 ) break;
            auto rename = [&](std::string& d) { if( own.count(d) ) d += "_g"; };
            for( auto& g : guard ) {
                each_name(g, rename, rename);
                if( auto* t = label_in(g) ) *t += "_g";
                out.push_back(g);
            }
            out.push_back(label_op{ l->name + "_g" });
            answered = l->name;
            break;
        }
        if(! std::holds_alternative<load_op>(in[k]) && ! std::holds_alternative<binary_op>(in[k])
            && ! std::holds_alternative<branch_op>(in[k]) ) break;
    }

    if(! op.empty() ) {
        out.push_back(alloc_op{ acc, pro.ret });
        out.push_back(store_op{ acc, Operand{ op == "add" ? "0" : "1", true } });
    }
    if(! answered.empty() ) out.push_back(br_op{ answered });
    out.push_back(label_op{ top });

    for( std::size_t i = 2; i < in.size(); i++ ) {
        if( auto s = sites.find(i); s != sites.end() ) {
            const auto& c = std::get<call_op>(in[i]);
            const std::string tag = "_t" + std::to_string(n++);
            if( s->second == i + 2 ) {
                auto b = std::get<binary_op>(in[i + 1]);
                Operand x = ! b.a.literal && b.a.text == c.dst ? b.b : b.a;
                out.push_back(binary_op{ "sum" + tag, op, pro.ret, pro.ret, Operand{ acc, false }, x });
                out.push_back(store_op{ acc, Operand{ "sum" + tag, false } });
            }
            // the new arguments may read the old ones; a single one can't be overwritten too early
            const bool one = c.args.size() == 1;
            for( std::size_t a = 0; a < c.args.size() && ! one; a++ ) {
                const std::string t = "arg" + std::to_string(a) + tag;
                out.push_back(alloc_op{ t, pro.params[a] });
                out.push_back(store_op{ t, c.args[a] });
            }
            for( std::size_t a = 0; a < c.args.size(); a++ )
                out.push_back(store_op{ names->args[a].name,
                    one ? c.args[a] : Operand{ "arg" + std::to_string(a) + tag, false } });
            out.push_back(br_op{ top });
            i = s->second;
            continue;
        }
        if( auto* r = std::get_if<ret_op>(&in[i]); r && ! op.empty() ) {
            const std::string t = "res_t" + std::to_string(n++);
            out.push_back(binary_op{ t, op, pro.ret, pro.ret, Operand{ acc, false }, r->value });
            out.push_back(ret_op{ Operand{ t, false } });
            continue;
        }
        out.push_back(in[i]);
    }
    return out;
}

// ─────────────────────────────────────────────────────────────

struct Loop { std::size_t first, last; };               // label and last jump to it

struct Shape {
    NameMap<std::string> alias;
    NameMap<Places> defs, uses, jumps;
    NameMap<Places> reads, writes;                      // uses: both
    NameMap<std::size_t> labels;
    NameMap<Ty> allocs, types;
    NameSet boolean;                                    // results of a comparison
    NameSet known, exposed;                             // exposed: reached through an address
    std::vector<Loop> loops;                            // entered only from the top

    const std::string& root(const std::string& n) const {
        auto a = alias.find(n);
        return a == alias.end() ? n : a->second;
    }
    bool plain(const std::string& r) const { return known.count(r) && ! exposed.count(r); }

    bool fixed_in(const Operand& o, const Loop& l) const {
        if( o.literal ) return true;
        const std::string r = root(o.text);
        if(! plain(r) ) return false;
        if( auto d = defs.find(r); d != defs.end() )
            for( std::size_t at : d->second ) if( at >= l.first && at <= l.last ) return false;
        return true;
    }

    void record(Instruction& ins, std::size_t i) {
        if( auto* st = std::get_if<store_op>(&ins) ) {
            if(! st->value.literal ) reads[root(st->value.text)].push_back(i);
            writes[root(st->target)].push_back(i);
        }
        else if(! std::holds_alternative<load_op>(ins) )
            each_name(ins, [](std::string&) {}, [&](std::string& n) { reads[root(n)].push_back(i); });

        if( auto* o = std::get_if<destroyer_op>(&ins) )    for( auto& a : o->args ) types.emplace(a.name, a.type);
        else if( auto* o = std::get_if<alloc_op>(&ins) )   types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<binary_op>(&ins) )  {
            types.emplace(o->dst, o->result);
            if( is_comparison_op(o->op) ) boolean.insert(o->dst);
        }
        else if( auto* o = std::get_if<cast_op>(&ins) )    types.emplace(o->dst, o->to);
        else if( auto* o = std::get_if<deref_op>(&ins) )   types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<select_op>(&ins) )  types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<count_op>(&ins) )   types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<vmap_op>(&ins) )    types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<vlanes_op>(&ins) )  types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<vscan_op>(&ins) )   types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<vdiv_op>(&ins) )    types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<vhigh_op>(&ins) )   types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<vtotal_op>(&ins) )  types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<vshift_op>(&ins) )  types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<vreverse_op>(&ins) ) types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<call_op>(&ins) )    types.emplace(o->dst, o->ret);
        else if( auto* o = std::get_if<atomic_op>(&ins) )  types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<loc_get_op>(&ins) ) types.emplace(o->dst, o->type);
        else if( auto* o = std::get_if<loc_load_op>(&ins); o && o->loc.space != Loc::Space::vreg ) types.emplace(o->dst, unsigned_type(o->loc.bits));
        else if( auto* o = std::get_if<asm_op>(&ins); o && ! o->dst.empty() )
            for( const auto& p : o->parts ) if( p.value < 0 && p.place < 0 ) types.emplace(o->dst, p.type);
    }

    explicit Shape(Code& in, bool find_loops = true) {
        for( std::size_t i = 0; i < in.size(); i++ ) {
            auto define = [&](std::string& n) {
                if( std::holds_alternative<load_op>(in[i]) || std::holds_alternative<move_op>(in[i])
                 || std::holds_alternative<ptr_to_op>(in[i]) || std::holds_alternative<destroyer_op>(in[i]) ) return;
                known.insert(n);
                defs[n].push_back(i);
            };
            each_name(in[i], define, [&](std::string& n) { uses[root(n)].push_back(i); });
            record(in[i], i);

            if( auto* o = std::get_if<destroyer_op>(&in[i]) ) for( auto& a : o->args ) known.insert(a.name);
            if( auto* o = std::get_if<load_op>(&in[i]) )   { auto r = root(o->src); alias[o->dst] = r; }
            if( auto* o = std::get_if<move_op>(&in[i]) )   { auto r = root(o->src); alias[o->dst] = r; }
            if( auto* o = std::get_if<ptr_to_op>(&in[i]) ) { exposed.insert(o->dst); if(! o->function ) exposed.insert(root(o->target)); }
            if( auto* o = std::get_if<store_op>(&in[i]) )  defs[root(o->target)].push_back(i);
            if( auto* o = std::get_if<storep_op>(&in[i]); o && o->via_lea ) exposed.insert(root(o->ptr));
            if( auto* o = std::get_if<alloc_op>(&in[i]) )  allocs.emplace(o->dst, o->type);
            if( auto* o = std::get_if<label_op>(&in[i]) )  labels[o->name] = i;
            else if( auto* t = label_in(in[i]) )           jumps[*t].push_back(i);
        }

        if(! find_loops ) return;

        std::vector<std::pair<std::size_t, std::size_t>> edges;     // label, jump
        for( const auto& [name, from] : jumps.all() )
            if( auto l = labels.find(name); l != labels.end() )
                for( std::size_t f : from ) edges.push_back({ l->second, f });

        for( const auto& [name, from] : jumps.all() ) {
            auto at = labels.find(name);
            if( at == labels.end() ) continue;
            Loop l{ at->second, *std::max_element(from.begin(), from.end()) };
            bool ok = l.last > l.first;
            for( auto [to, f] : edges )
                if( to >= l.first && to <= l.last ) ok &= f >= l.first && f <= l.last;
            if( ok ) loops.push_back(l);
        }
        std::sort(loops.begin(), loops.end(), [](const Loop& a, const Loop& b) { return a.first < b.first; });
    }
};

// New instructions before some of the old ones; `gone` are dropped.
inline Code rebuild(Code& in, std::unordered_map<std::size_t, Code>& before, const std::unordered_set<std::size_t>& gone) {
    Code out;
    out.reserve(in.size());
    for( std::size_t i = 0; i < in.size(); i++ ) {
        if( auto b = before.find(i); b != before.end() )
            for( auto& n : b->second ) out.push_back(std::move(n));
        if(! gone.count(i) ) out.push_back(std::move(in[i]));
    }
    return out;
}

// ─────────────────────────────────────────────────────────────
// A short function that calls itself has a copy of itself in the place of each of those calls: most of
// the calls of a recursion are the last ones, that only answer the first test.
// ─────────────────────────────────────────────────────────────
inline Code unfold_recursion(Code in, const std::string& entrypoint, const Options& opt) {
    if( ! opt.recursion || in.size() < 4 ) return in;
    const auto pro = std::get<prologue>(in.front());
    if( pro.identifier == entrypoint || (! scalar(pro.ret) && ! is_void(pro.ret)) ) return in;
    auto* names = std::get_if<destroyer_op>(&in[1]);
    if(! names || names->args.size() != pro.params.size() ) return in;
    for( const auto& p : pro.params ) if(! scalar(p) ) return in;

    std::size_t cost = 0, calls = 0;
    for( std::size_t i = 2; i + 1 < in.size(); i++ ) {
        if( physical(in[i]) || std::holds_alternative<move_op>(in[i]) || std::holds_alternative<atomic_op>(in[i])
            || std::holds_alternative<thread_op>(in[i]) || std::holds_alternative<syscall_op>(in[i]) || std::holds_alternative<asm_op>(in[i]) ) return in;
        if( auto* a = std::get_if<alloc_op>(&in[i]); a && ! scalar(a->type) ) return in;
        if( auto* c = std::get_if<call_op>(&in[i]) ) {
            if( c->callee != pro.identifier || c->args.size() != pro.params.size() ) return in;
            calls++;
        }
        cost += ! std::holds_alternative<load_op>(in[i]) && ! std::holds_alternative<label_op>(in[i]) && ! std::holds_alternative<alloc_op>(in[i]);
    }
    if( calls == 0 || cost * calls > opt.recursion ) return in;

    // When a call passes on what the first test looks at, that test can't end it: nothing to gain.
    for( std::size_t i = 2; i + 1 < in.size(); i++ ) {
        auto* test = std::get_if<binary_op>(&in[i]);
        if( std::holds_alternative<load_op>(in[i]) || std::holds_alternative<alloc_op>(in[i]) ) continue;
        if(! test || ! std::holds_alternative<branch_op>(in[i + 1]) ) break;
        Code copy = in;
        Shape s(copy, false);
        for( const auto& c : in ) {
            auto* call = std::get_if<call_op>(&c);
            if(! call ) continue;
            bool same = true;
            for( std::size_t k = 0; k < names->args.size(); k++ ) {
                const std::string& p = names->args[k].name;
                const bool looks = (! test->a.literal && s.root(test->a.text) == p) || (! test->b.literal && s.root(test->b.text) == p);
                if( looks ) same &= ! call->args[k].literal && s.root(call->args[k].text) == p;
            }
            // unless there is another test, of something that changes: `if m == 0 {...} if x == 0 {...} f(m, x - 1)`
            for( std::size_t j = i + 2; j + 1 < in.size() && same; j++ ) {
                const auto* other = std::get_if<binary_op>(&in[j]);
                const auto* go = std::get_if<branch_op>(&in[j + 1]);
                if(! other || ! go || other->dst != go->cond ) continue;
                for( std::size_t k = 0; k < names->args.size(); k++ ) {
                    const std::string& p = names->args[k].name;
                    const bool looks = (! other->a.literal && s.root(other->a.text) == p) || (! other->b.literal && s.root(other->b.text) == p);
                    if( looks ) same &= ! call->args[k].literal && s.root(call->args[k].text) == p;
                }
            }
            if( same ) return in;
        }
        break;
    }

    const Code body(in.begin(), in.end() - 1);
    Code out;
    int n = 0;
    for( auto& ins : in ) {
        if( auto* c = std::get_if<call_op>(&ins) ) paste_call(out, *c, body, "_s" + std::to_string(n++));
        else out.push_back(std::move(ins));
    }
    return out;
}

// ─────────────────────────────────────────────────────────────
//     while i < n { body(i); i++; }
//  -> while i < n - 3 { body(i); body(i + 1); body(i + 2); body(i + 3); i += 4; }   and the loop itself for the rest
//
// One test and one step for every four turns, and `a[i + 1]` costs the same as `a[i]`. Only short loops without
// calls or divisions, that end in one place and whose variable changes once, in the end. `i >= n` with `i -= 1` too.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code unroll_loops(Code in, Size size_of, bool pairs) {
    constexpr std::size_t max_ops = 48;                         // of all the copies
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    int n = 0;

    for( const Loop& l : s.loops ) {
        bool ok = s.jumps[std::get<label_op>(in[l.first]).name].size() == 1 && std::holds_alternative<br_op>(in[l.last]);
        for( const Loop& o : s.loops ) ok &= ! (o.first > l.first && o.last < l.last);
        for( std::size_t k = l.first; k-- > 0 && k + 10 > l.first && ! std::holds_alternative<label_op>(in[k]); )     // what is left of a vectorized one
            ok &= ! std::holds_alternative<vsum_op>(in[k]) && ! std::holds_alternative<vmap_op>(in[k]);
        if(! ok ) continue;

        std::size_t at = l.first + 1;
        while( at < l.last && std::holds_alternative<load_op>(in[at]) ) at++;
        auto* test  = std::get_if<binary_op>(&in[at]);
        auto* leave = std::get_if<branch_op>(&in[at + 1]);
        if(! test || ! leave || leave->nonzero || leave->cond != test->dst || s.uses[test->dst].size() != 1 || test->a.literal
            || size_of(test->operand) != 8 || is_float(test->operand) || ! s.fixed_in(test->b, l) ) continue;
        if( auto to = s.labels.find(leave->target); to == s.labels.end() || (to->second >= l.first && to->second <= l.last) ) continue;
        const std::string& order = test->op;
        const bool up = order == "ult" || order == "ule" || order == "slt" || order == "sle";
        if(! up && order != "ugt" && order != "uge" && order != "sgt" && order != "sge" ) continue;

        const std::string i = s.root(test->a.text);
        auto type = s.allocs.find(i);
        if( type == s.allocs.end() || ! s.plain(i) || ! scalar(type->second) || size_of(type->second) != 8 ) continue;

        std::size_t step_at = 0;
        for( std::size_t w : s.writes[i] ) if( w > l.first && w <= l.last ) { ok &= step_at == 0; step_at = w; }
        auto* st = step_at ? std::get_if<store_op>(&in[step_at]) : nullptr;
        if(! ok || ! st || st->value.literal ) continue;
        const std::string stepped = s.root(st->value.text);
        auto def = s.defs.find(stepped);
        if( def == s.defs.end() || def->second.size() != 1 || def->second[0] < l.first || def->second[0] > step_at ) continue;
        auto* next = std::get_if<binary_op>(&in[def->second[0]]);
        long long c = 0;
        if(! next || next->op != (up ? "add" : "sub") || size_of(next->operand) != 8 || size_of(next->result) != 8
            || next->a.literal || s.root(next->a.text) != i || ! decimal(next->b, c) || c < 1 || c > 4096 ) continue;
        for( std::size_t u : s.reads[i] ) if( u > l.first && u <= l.last ) ok &= u < step_at;
        for( std::size_t k = step_at; k < l.last; k++ ) ok &= ! label_in(in[k]);

        const std::size_t start = at + 2;
        std::unordered_set<std::string> own, labels;
        std::size_t ops = 0, memory = 0;
        bool floats = false, divides = false;                   // sums of floats have to wait for each other anyway
        for( std::size_t k = l.first + 1; k < l.last && ok; k++ ) {
            each_name(in[k], [&](std::string& d) {
                own.insert(d);
                for( std::size_t u : s.uses[d] ) ok &= u > l.first && u <= l.last;
            }, [](std::string&) {});
            if( auto* x = std::get_if<alloc_op>(&in[k]) ) { ok &= scalar(x->type) && s.plain(x->dst); continue; }
            if( auto* x = std::get_if<load_op>(&in[k]) ) {      // a name can be read after the loop too
                for( std::size_t u = 0; u < in.size() && ok; u++ )
                    if( u < l.first || u > l.last ) each_name(in[u], [](std::string&) {}, [&](std::string& r) { ok &= r != x->dst; });
                continue;
            }
            if( auto* x = std::get_if<label_op>(&in[k]) ) { labels.insert(x->name); continue; }
            if( auto* b = std::get_if<binary_op>(&in[k]) ) {
                const std::string& o = b->op;
                ok &= scalar(b->operand) && scalar(b->result);
                floats |= is_float(b->operand);
                divides |= o == "fdiv" && size_of(b->operand) == 8;
                long long v = 0;
                if( o == "udiv" || o == "urem" || o == "sdiv" || o == "srem" ) ok &= decimal(b->b, v);
            }
            else if( auto* d = std::get_if<deref_op>(&in[k]) )  { ok &= ! d->via_lea && ! d->forced && scalar(d->type); memory++; }
            else if( auto* d = std::get_if<storep_op>(&in[k]) ) { ok &= ! d->via_lea && ! d->forced && scalar(d->type); memory++; }
            else ok &= std::holds_alternative<store_op>(in[k]) || std::holds_alternative<cast_op>(in[k])
                    || std::holds_alternative<br_op>(in[k]) || std::holds_alternative<branch_op>(in[k]);
            ops++;
        }
        for( std::size_t k = start; k < l.last && ok; k++ )
            if( auto* t = label_in(in[k]) ) ok &= labels.count(*t) == 1;        // it only ends in the test
        if(! ok || ! memory || (floats && ! pairs) ) continue;
        const long long times = ops * 4 <= max_ops && ! divides ? 4 : ops * 2 <= max_ops ? 2 : 1;
        const long long far = (times - 1) * c;
        long long bound = 0;
        if( times == 1 || (decimal(test->b, bound) && bound <= 4 * far) ) continue;

        // `h = h * 33 + x`: with x0..x3, h * 33^4 + (((x0 * 33) + x1) * 33 + x2) * 33 + x3. Only one product waits for `h`.
        std::size_t keep_at = 0, sum_at = 0, times_at = 0;
        Operand added;
        Operand first_part;
        long long factor = 0, power = 1;
        for( std::size_t k = start; k < l.last && ! floats; k++ ) {
            auto* w = std::get_if<store_op>(&in[k]);
            if(! w || k == step_at || w->value.literal ) continue;
            const std::string h = s.root(w->target);
            auto one = [&](const std::string& r) { auto d = s.defs.find(r); return d != s.defs.end() && d->second.size() == 1 && ! s.allocs.count(r) && d->second[0] >= start && d->second[0] < k ? d->second[0] : 0; };
            const std::size_t a = one(s.root(w->value.text));
            auto* sum = a ? std::get_if<binary_op>(&in[a]) : nullptr;
            if(! sum || sum->op != "add" || size_of(sum->operand) != 8 || size_of(sum->result) != 8 || s.uses[sum->dst].size() != 1 || ! s.plain(h) || ! s.allocs.count(h) || size_of(s.allocs.at(h)) != 8 ) continue;
            for( const Operand* o : { &sum->a, &sum->b } ) {
                const std::size_t m = o->literal ? 0 : one(s.root(o->text));
                auto* mul = m ? std::get_if<binary_op>(&in[m]) : nullptr;
                if(! mul || mul->op != "mul" || size_of(mul->operand) != 8 || size_of(mul->result) != 8 || mul->a.literal || s.root(mul->a.text) != h || ! decimal(mul->b, factor) || factor < 3 || factor > 50000 || s.uses[mul->dst].size() != 1 ) continue;
                int inner = 0, writes = 0;
                for( std::size_t u : s.reads[h] ) inner += u > l.first && u <= l.last;
                for( std::size_t u : s.writes[h] ) writes += u > l.first && u <= l.last;
                bool always = inner == 1 && writes == 1;                    // in every turn
                for( std::size_t j = start; j < l.last; j++ ) always &= ! label_in(in[j]);
                const Operand& other = o == &sum->a ? sum->b : sum->a;
                if(! always || other.literal || s.root(other.text) == h ) continue;
                keep_at = k; sum_at = a; times_at = m; added = other;
            }
            if( keep_at ) break;
        }

        const std::string tag = "_n" + std::to_string(n++), top = "Lunroll" + tag, rest = "Lrest" + tag;
        const Ty w = test->operand;
        auto number = [](long long v) { return Operand{ std::to_string(v), true }; };
        Operand edge = test->b;
        if(! edge.literal ) edge.text = s.root(edge.text);
        auto& out = before[l.first];

        // `n - 3` can go around: then there aren't enough turns
        out.push_back(binary_op{ "edge" + tag, up ? "sub" : "add", w, w, edge, number(far) });
        out.push_back(binary_op{ "some" + tag, std::string(1, order[0]) + (up ? "lt" : "gt"), w, test->result, Operand{ "edge" + tag, false }, edge });
        out.push_back(branch_op{ "some" + tag, rest, false });
        out.push_back(label_op{ top });
        out.push_back(binary_op{ "more" + tag, order, w, test->result, Operand{ i, false }, Operand{ "edge" + tag, false } });
        out.push_back(branch_op{ "more" + tag, rest, false });
        for( long long k = 0; k < times; k++ ) {
            const std::string mine = tag + "_" + std::to_string(k);
            std::string index = i;
            if( k ) {
                index = "at" + mine;
                out.push_back(binary_op{ index, up ? "add" : "sub", next->operand, next->result, Operand{ i, false }, number(k * c) });
            }
            for( std::size_t x = l.first + 1; x < l.last; x++ ) {   // the names made before the test too
                if( x == at || x == at + 1 || x == step_at ) continue;      // something else can use `i + 1`
                if( keep_at && (x == sum_at || x == times_at) ) continue;
                if( keep_at && x == keep_at ) {
                    const Ty& t = std::get<binary_op>(in[sum_at]).operand;
                    Operand now{ s.root(added.text), false };
                    if( now.text == i ) now.text = index;
                    else if( own.count(now.text) ) now.text += mine;
                    const std::string part = "part" + tag + "_";
                    if( k ) {
                        out.push_back(binary_op{ part + std::to_string(k) + "m", "mul", t, t, k == 1 ? first_part : Operand{ part + std::to_string(k - 1), false }, number(factor) });
                        out.push_back(binary_op{ part + std::to_string(k), "add", t, t, Operand{ part + std::to_string(k) + "m", false }, now });
                    }
                    else first_part = now;
                    power *= factor;
                    if( k + 1 == times ) {
                        const std::string h = s.root(std::get<store_op>(in[keep_at]).target);
                        out.push_back(binary_op{ part + "h", "mul", t, t, Operand{ h, false }, number(power) });
                        out.push_back(binary_op{ part + "all", "add", t, t, Operand{ part + "h", false }, Operand{ part + std::to_string(k), false } });
                        out.push_back(store_op{ h, Operand{ part + "all", false } });
                    }
                    continue;
                }
                Instruction copy = in[x];
                if( auto* m = std::get_if<binary_op>(&copy); k && m && m->op == "mul" && size_of(m->operand) == 8 && size_of(m->result) == 8 && ! m->a.literal && s.root(m->a.text) == i ) {
                    long long by = 0;                           // the first copy has i * 44, in the same block
                    bool straight = decimal(m->b, by) && by < 100000;
                    for( std::size_t j = start; j < l.last && straight; j++ ) straight = ! label_in(in[j]);
                    if( straight ) {
                        out.push_back(binary_op{ m->dst + mine, up ? "add" : "sub", m->operand, m->result, Operand{ m->dst + tag + "_0", false }, number(k * c * by) });
                        continue;
                    }
                }
                each_name(copy, [&](std::string& d) { d += mine; }, [&](std::string& u) {
                    if( s.root(u) == i ) u = index;
                    else if( own.count(u) ) u += mine;
                });
                if( auto* t = label_in(copy) ) *t += mine;
                out.push_back(std::move(copy));
            }
        }
        out.push_back(binary_op{ "next" + tag, up ? "add" : "sub", next->operand, next->result, Operand{ i, false }, number(times * c) });
        out.push_back(store_op{ i, Operand{ "next" + tag, false } });
        out.push_back(br_op{ top });
        out.push_back(label_op{ rest });
    }
    return n ? rebuild(in, before, {}) : in;
}

// ─────────────────────────────────────────────────────────────
//     while i < n { t += a[i] * k[3]; i++; }   ->   if i < n { x = k[3]; while i < n { t += a[i] * x; i++; } }
//
// Only in loops that don't write memory, and for what the first turn reads anyway: it can't fail before its time.
// ─────────────────────────────────────────────────────────────
template<class Size>
bool hoist_reads(Code& in, Size size_of) {
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_set<std::size_t> gone;
    int n = 0;
    for( const auto& ins : in ) if( auto* d = std::get_if<deref_op>(&ins) ) if( auto at = d->dst.rfind("_read"); at != std::string::npos ) n = std::max(n, std::atoi(d->dst.c_str() + at + 5) + 1);

    for( const Loop& l : s.loops ) {
        bool ok = s.jumps[std::get<label_op>(in[l.first]).name].size() == 1 && std::holds_alternative<br_op>(in[l.last]);
        for( std::size_t k = l.first; k <= l.last && ok; k++ )
            ok = ! opaque(in[k]) && ! std::holds_alternative<storep_op>(in[k]) && ! std::holds_alternative<vmap_op>(in[k]);
        std::size_t at = l.first + 1;
        while( ok && at < l.last && std::holds_alternative<load_op>(in[at]) ) at++;
        auto* test  = ok ? std::get_if<binary_op>(&in[at]) : nullptr;
        auto* leave = ok ? std::get_if<branch_op>(&in[at + 1]) : nullptr;
        if(! test || ! leave || leave->cond != test->dst || is_float(test->operand) ) continue;
        auto to = s.labels.find(leave->target);
        if( to == s.labels.end() || (to->second >= l.first && to->second <= l.last) ) continue;

        Code reads;
        const std::string tag = "_read" + std::to_string(n);
        int copies = 0;
        for( std::size_t k = at + 2; k < l.last && ! label_in(in[k]) && ! std::holds_alternative<ret_op>(in[k]); k++ ) {
            auto* d = std::get_if<deref_op>(&in[k]);
            if(! d || d->via_lea || ! scalar(d->type) || ! s.plain(d->dst) || s.defs[d->dst].size() != 1 || copies > 6 ) continue;
            Code made;
            bool fine = true;
            auto again = [&](auto& self, const Operand& o, int depth) -> Operand {
                if( o.literal ) return o;
                const std::string r = s.root(o.text);
                if( s.fixed_in(o, l) ) return Operand{ r, false };
                auto def = s.defs.find(r);
                auto* b = depth < 5 && s.plain(r) && ! s.allocs.count(r) && def != s.defs.end() && def->second.size() == 1 ? std::get_if<binary_op>(&in[def->second[0]]) : nullptr;
                if(! b || (b->op != "add" && b->op != "sub" && b->op != "mul") || is_float(b->operand) ) { fine = false; return o; }
                binary_op copy = *b;
                copy.a = self(self, b->a, depth + 1); copy.b = self(self, b->b, depth + 1);
                copy.dst = "at" + std::to_string(copies++) + tag;
                made.push_back(copy);
                return Operand{ copy.dst, false };
            };
            const Operand from = again(again, Operand{ d->src, false }, 0);
            if(! fine || from.literal ) continue;
            for( auto& m : made ) reads.push_back(std::move(m));
            const std::string name = "is" + std::to_string(copies++) + tag;
            reads.push_back(deref_op{ name, d->type, from.text, false });
            const std::string dst = d->dst;
            in[k] = load_op{ dst, name };
        }
        if( reads.empty() ) continue;
        binary_op first = *test;
        first.dst = "first" + tag;
        for( Operand* o : { &first.a, &first.b } ) if(! o->literal ) o->text = s.root(o->text);
        Code all{ first, branch_op{ first.dst, leave->target, leave->nonzero } };
        for( auto& r : reads ) all.push_back(std::move(r));
        before[l.first] = std::move(all);
        n++;
        break;                                                  // the places are others now
    }
    if( before.empty() ) return false;
    in = rebuild(in, before, gone);
    return true;
}

// Products have no side effects, so it's fine to do them even if the loop never runs.
inline Code hoist_products(Code in) {
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_set<std::size_t> gone;

    for( std::size_t i = 0; i < in.size(); i++ ) {
        auto* b = std::get_if<binary_op>(&in[i]);
        if(! b || ! s.plain(b->dst) || s.defs[b->dst].size() != 1 ) continue;
        if( b->op != "mul" ) {                                  // `n - 1` in `while i < n - 1`
            bool bound = b->op == "add" || b->op == "sub";
            for( std::size_t u : s.uses[b->dst] ) {
                if( std::holds_alternative<load_op>(in[u]) ) continue;
                auto* t = std::get_if<binary_op>(&in[u]);
                bound &= t && (t->op == "ult" || t->op == "ule" || t->op == "slt" || t->op == "sle");
            }
            if(! bound ) continue;
        }

        std::size_t to = i;
        for( const Loop& l : s.loops )
            if( l.first < to && l.first <= i && i <= l.last && s.fixed_in(b->a, l) && s.fixed_in(b->b, l) ) to = l.first;
        if( to == i ) continue;

        binary_op moved = *b;
        if(! moved.a.literal ) moved.a.text = s.root(moved.a.text);
        if(! moved.b.literal ) moved.b.text = s.root(moved.b.text);
        before[to].push_back(moved);
        gone.insert(i);
    }
    return gone.empty() ? in : rebuild(in, before, gone);
}

// In an innermost loop where `i` only changes with `i += c`, `i * n` is kept in a variable that
// grows `c * n` right after `i` does.
template<class Size>
Code reduce_products(Code in, Size size_of) {
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_map<std::size_t, Code> after;        // key: the instruction after the store
    int n = 0;

    for( const Loop& l : s.loops ) {
        bool innermost = true;
        for( const Loop& o : s.loops ) innermost &= ! (o.first > l.first && o.last < l.last);
        if(! innermost ) continue;

        int here = 0;
        for( std::size_t i = l.first; i < l.last && here < 3; i++ ) {
            auto* m = std::get_if<binary_op>(&in[i]);
            if(! m || m->op != "mul" || size_of(m->operand) != 8 || size_of(m->result) != 8 ) continue;
            if( m->a.literal || m->b.literal || ! s.plain(m->dst) || s.defs[m->dst].size() != 1 ) continue;

            Operand var = m->a, by = m->b;
            if(! s.fixed_in(by, l) ) std::swap(var, by);
            if(! s.fixed_in(by, l) ) continue;

            const std::string v = s.root(var.text);
            auto type = s.allocs.find(v);
            if( type == s.allocs.end() || ! s.plain(v) || ! scalar(type->second) || size_of(type->second) != 8 ) continue;

            std::size_t step_at = 0;
            int writes = 0;
            for( std::size_t d : s.defs[v] ) if( d >= l.first && d <= l.last ) { step_at = d; writes++; }
            auto* st = writes == 1 ? std::get_if<store_op>(&in[step_at]) : nullptr;
            if(! st || st->value.literal || step_at <= i ) continue;

            auto def = s.defs.find(s.root(st->value.text));
            if( def == s.defs.end() || def->second.size() != 1 || def->second[0] < l.first ) continue;
            auto* add = std::get_if<binary_op>(&in[def->second[0]]);
            long long c = 0;
            if(! add || add->op != "add" || size_of(add->operand) != 8 || size_of(add->result) != 8 ) continue;
            if( add->a.literal || s.root(add->a.text) != v || ! decimal(add->b, c) || c < 1 ) continue;

            bool ok = true;                                     // not read after it changes
            for( std::size_t u : s.uses[m->dst] ) ok &= u > i && u < step_at;
            if(! ok ) continue;

            const std::string tag = "_p" + std::to_string(n++), p = "prod" + tag;
            const Operand factor{ s.root(by.text), false };
            auto& b = before[l.first];
            b.push_back(binary_op{ "first" + tag, "mul", m->operand, m->result, Operand{ v, false }, factor });
            b.push_back(alloc_op{ p, m->result });
            b.push_back(store_op{ p, Operand{ "first" + tag, false } });
            Operand step = factor;
            if( c != 1 ) {
                b.push_back(binary_op{ "step" + tag, "mul", m->operand, m->result, factor, Operand{ std::to_string(c), true } });
                step = Operand{ "step" + tag, false };
            }
            auto& a = after[step_at + 1];
            a.push_back(binary_op{ "next" + tag, "add", m->operand, m->result, Operand{ p, false }, step });
            a.push_back(store_op{ p, Operand{ "next" + tag, false } });

            const std::string dst = m->dst;
            in[i] = load_op{ dst, p };
            here++;
        }
    }
    if( n == 0 ) return in;
    for( auto& [at, code] : after ) {                           // the step goes before anything else
        auto& b = before[at];
        b.insert(b.begin(), code.begin(), code.end());
    }
    return rebuild(in, before, {});
}

// ─────────────────────────────────────────────────────────────
//     cmp; jz else; x = a; br end; else: x = b; end:   ->   x = cmp ? a : b
//
// Both values are always computed, so they have to be cheap and unable to fail. With floats, only the biggest (or
// the smallest) of two: `if x > r { r = x; }`. x86_64 has that, NaN included: `fgreater a, b` is a > b ? a : b.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code select_values(Code in, Size size_of, bool pairs, const std::string& round = "") {
    constexpr int max_ops = 3;
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_set<std::size_t> gone;
    int n = 0;

    auto cheap = [](const Instruction& i) {
        if( std::holds_alternative<cast_op>(i) || std::holds_alternative<select_op>(i) ) return true;
        auto* b = std::get_if<binary_op>(&i);
        if(! b ) return false;
        long long v = 0;
        if( b->op == "udiv" || b->op == "urem" ) return decimal(b->b, v) && v > 0 && (v & (v - 1)) == 0;
        return b->op != "sdiv" && b->op != "srem" && b->op != "fdiv" && b->op != "frem";
    };
    // from `k` to the store that ends the arm
    auto arm = [&](std::size_t k, std::size_t& store) {
        for( int ops = 0; k < in.size(); k++ ) {
            if( std::holds_alternative<store_op>(in[k]) ) { store = k; return true; }
            if( std::holds_alternative<load_op>(in[k]) ) continue;
            if(! cheap(in[k]) || ++ops > max_ops ) return false;
        }
        return false;
    };
    auto from_memory = [&](const Operand& o) {
        if( o.literal ) return false;
        auto d = s.defs.find(s.root(o.text));
        return d != s.defs.end() && d->second.size() == 1 && std::holds_alternative<deref_op>(in[d->second[0]]);
    };
    auto is_index = [&](const std::string& x) {
        std::vector<std::string> next{ x };
        for( int depth = 0; depth < 4; depth++ ) {
            std::vector<std::string> made;
            for( const auto& v : next )
                for( std::size_t u : s.uses[v] ) {
                    if( auto* d = std::get_if<deref_op>(&in[u]); d && s.root(d->src) == v ) return true;
                    if( auto* b = std::get_if<binary_op>(&in[u]); b && (b->op == "add" || b->op == "sub" || b->op == "mul") ) made.push_back(b->dst);
                }
            next = std::move(made);
        }
        return false;
    };
    auto label_at = [&](std::size_t k) -> const std::string* {
        auto* l = k < in.size() ? std::get_if<label_op>(&in[k]) : nullptr;
        return l ? &l->name : nullptr;
    };
    // is the store at `d` the one of `if v > x { x = v; }`?
    auto most = [&](std::size_t d, const std::string& x) {
        const auto* st = std::get_if<store_op>(&in[d]);
        if(! st || st->value.literal ) return false;
        std::size_t k = d;
        while( k-- > 1 && std::holds_alternative<load_op>(in[k]) );
        const auto* go = std::get_if<branch_op>(&in[k]);
        const auto* c  = go ? std::get_if<binary_op>(&in[k - 1]) : nullptr;
        if(! c || c->dst != go->cond || c->a.literal || c->b.literal ) return false;
        const std::string v = s.root(st->value.text), p = s.root(c->a.text), q = s.root(c->b.text);
        return (p == x && q == v) || (p == v && q == x);
    };

    for( std::size_t i = 1; i + 3 < in.size(); i++ ) {
        auto* cmp = std::get_if<binary_op>(&in[i]);
        auto* br  = std::get_if<branch_op>(&in[i + 1]);
        if( pairs && cmp && br && (cmp->op == "flt" || cmp->op == "fgt") && ! br->nonzero && br->cond == cmp->dst && s.uses[cmp->dst].size() == 1 && i + 3 < in.size() ) {
            std::size_t k = i + 2;
            while( k + 1 < in.size() && std::holds_alternative<load_op>(in[k]) ) k++;
            auto* st = std::get_if<store_op>(&in[k]);
            auto* join = label_at(k + 1);
            if(! st || ! join || *join != br->target ) continue;
            const std::string x = s.root(st->target);
            if(! s.allocs.count(x) || ! s.plain(x) || s.allocs.at(x).kind != cmp->operand.kind || size_of(cmp->operand) < 4 ) continue;
            auto same = [&](const Operand& a, const Operand& b) { return a.literal == b.literal && (a.literal ? a.text == b.text : s.root(a.text) == s.root(b.text)); };
            const bool first = same(st->value, cmp->a), second = same(st->value, cmp->b);
            if( first == second ) continue;
            const Operand other = first ? cmp->b : cmp->a;
            bool holds = ! other.literal && s.root(other.text) == x;            // does `x` have the other one?
            for( std::size_t b = i; b-- > 0 && ! holds; ) {
                if( label_in(in[b]) ) break;
                auto* before_it = std::get_if<store_op>(&in[b]);
                if(! before_it ) continue;
                const std::string to = s.root(before_it->target);
                if( to == x ) { holds = same(before_it->value, other); break; }
                if(! other.literal && to == s.root(other.text) ) break;
            }
            if(! holds ) continue;
            const std::string dst = "sel_" + round + std::to_string(n++);
            before[k + 1] = { binary_op{ dst, (cmp->op == "fgt") == first ? "fgreater" : "fsmaller", cmp->operand, cmp->operand, st->value, other },
                              store_op{ x, Operand{ dst, false } } };
            for( std::size_t b = i; b <= k; b++ ) if(! std::holds_alternative<load_op>(in[b]) ) gone.insert(b);
            if( s.jumps[*join].size() == 1 ) gone.insert(k + 1);
            i = k;
            continue;
        }
        static const std::unordered_set<std::string> compares = {
            "eq", "ne", "slt", "sle", "sgt", "sge", "ult", "ule", "ugt", "uge" };
        if(! cmp || ! br || ! compares.count(cmp->op) || br->cond != cmp->dst || s.uses[cmp->dst].size() != 1 ) continue;

        std::size_t a = 0, b = 0, end = 0;                      // stores, and last instruction replaced
        if(! arm(i + 2, a) ) continue;
        const std::string x = s.root(std::get<store_op>(in[a]).target);
        auto type = s.allocs.find(x);
        if( type == s.allocs.end() || ! scalar(type->second) || is_float(type->second) || ! s.plain(x) ) continue;

        Operand yes = std::get<store_op>(in[a]).value, no{ x, false };
        if( auto* l = label_at(a + 1); l && *l == br->target ) end = a;
        else {
            auto* over = std::get_if<br_op>(&in[a + 1]);
            auto* other = label_at(a + 2);
            if(! over || ! other || *other != br->target || s.jumps[*other].size() != 1 || ! arm(a + 3, b) ) continue;
            if( s.root(std::get<store_op>(in[b]).target) != x ) continue;
            auto* join = label_at(b + 1);
            if(! join || *join != over->target ) continue;
            no  = std::get<store_op>(in[b]).value;
            end = b;
        }
        // The biggest until now: it changes less and less, so the jump is guessed, and with a select each turn would
        // have to wait for the one before.
        if( b == 0 && ! yes.literal ) {
            auto is = [&](const Operand& o, const std::string& r) { return ! o.literal && s.root(o.text) == r; };
            const std::string v = s.root(yes.text);
            bool runs = false;
            for( const Loop& l : s.loops ) {
                bool only = l.first < i && i < l.last && s.defs[x].front() < l.first;
                for( std::size_t d : s.defs[x] ) only &= d < l.first || d > l.last || most(d, x);       // with another store, it goes down too
                runs |= only;
            }
            if( runs && ((is(cmp->a, x) && is(cmp->b, v)) || (is(cmp->a, v) && is(cmp->b, x))) ) continue;
        }
        // Picking the next address by looking at memory: with a jump the processor goes on with its
        // guess, with a select it has to wait for both loads.
        if( from_memory(cmp->a) && from_memory(cmp->b) && is_index(x) ) continue;

        if( br->nonzero ) std::swap(yes, no);

        // the flags have to be set right before they are used: the comparison goes last, with
        // the operation that only feeds it
        std::size_t from = i;
        if( auto* m = std::get_if<binary_op>(&in[i - 1]);
            m && ! gone.count(i - 1) && ! cmp->a.literal && cmp->a.text == m->dst && s.uses[m->dst].size() == 1 ) from = i - 1;

        Code code;
        for( std::size_t k = i + 2; k <= end; k++ )
            if( std::holds_alternative<load_op>(in[k]) || std::holds_alternative<binary_op>(in[k])
                || std::holds_alternative<cast_op>(in[k]) || std::holds_alternative<select_op>(in[k]) ) code.push_back(in[k]);
        for( std::size_t k = from; k <= i; k++ ) code.push_back(in[k]);
        const std::string dst = "sel_" + round + std::to_string(n++);
        code.push_back(select_op{ dst, type->second, cmp->dst, yes, no });
        code.push_back(store_op{ x, Operand{ dst, false } });

        const std::size_t join = end + 1;
        for( std::size_t k = from; k <= end; k++ ) gone.insert(k);
        if( s.jumps[*label_at(join)].size() == 1 ) gone.insert(join);
        before[join] = std::move(code);
        i = end;
    }
    return gone.empty() ? in : rebuild(in, before, gone);
}

// ─────────────────────────────────────────────────────────────
//     n = n + (a < b)   ->   one instruction after the comparison: the carry
// ─────────────────────────────────────────────────────────────
template<class Size>
void count_tests(Code& in, Size size_of, std::size_t word) {
    Shape s(in, false);
    auto once = [&](const std::string& n) { return s.plain(n) && s.defs[n].size() == 1 && s.uses[n].size() == 1 && ! s.allocs.count(n); };
    for( std::size_t i = 0; i < in.size(); i++ ) {
        auto* sum = std::get_if<binary_op>(&in[i]);
        if(! sum || sum->op != "add" || size_of(sum->operand) != word || size_of(sum->result) != word || is_float(sum->operand) ) continue;
        for( const bool second : { true, false } ) {
            const Operand& test = second ? sum->b : sum->a;
            if( test.literal || ! once(s.root(test.text)) ) continue;
            const auto* c = std::get_if<cast_op>(&in[s.defs[s.root(test.text)][0]]);
            if(! c || size_of(c->from) != 1 || size_of(c->to) != word || is_float(c->to) || ! once(s.root(c->src)) ) continue;
            const std::size_t at = s.defs[s.root(c->src)][0];
            const auto* cmp = std::get_if<binary_op>(&in[at]);
            if(! cmp || size_of(cmp->operand) != word || is_float(cmp->operand) || (cmp->op != "ult" && cmp->op != "ugt") || at > i ) continue;
            bool same = true;                                   // is what it compares still there?
            for( const Operand* o : { &cmp->a, &cmp->b } ) {
                if( o->literal ) continue;
                const std::string r = s.root(o->text);
                same &= s.plain(r);
                for( std::size_t d : s.defs[r] ) same &= d < at || d > i;
            }
            for( std::size_t k = at; k < i && same; k++ ) same &= ! std::holds_alternative<label_op>(in[k]) && ! label_in(in[k]);
            if(! same ) continue;
            const bool less = cmp->op == "ult";
            const Operand value = second ? sum->a : sum->b;
            in[i] = count_op{ sum->dst, sum->result, value, less ? cmp->a : cmp->b, less ? cmp->b : cmp->a };
            break;
        }
    }
}

// ─────────────────────────────────────────────────────────────
//     n = n + (a && b)   ->   if a { n = n + b; }
//
// `a && b` is a variable, that has `a` when `b` isn't asked: then it is 0, and nothing changes.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code skip_zeros(Code in, Size size_of) {
    Shape s(in, false);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_set<std::size_t> gone;
    for( std::size_t i = 1; i + 1 < in.size(); i++ ) {
        const auto* go = std::get_if<branch_op>(&in[i]);
        const auto* st = std::get_if<store_op>(&in[i - 1]);
        if(! go || ! st || go->nonzero || st->value.literal || s.root(st->value.text) != s.root(go->cond) ) continue;
        const std::string t = s.root(st->target);
        auto to = s.labels.find(go->target);
        if( to == s.labels.end() || to->second < i || s.jumps[go->target].size() != 1 || ! s.allocs.count(t) || ! s.plain(t) || s.writes[t].size() != 2 ) continue;
        const std::size_t join = to->second;
        if(! std::holds_alternative<store_op>(in[join - 1]) || s.root(std::get<store_op>(in[join - 1]).target) != t ) continue;

        // t is only read by a cast, that is only added to a variable
        std::vector<std::string> made;
        std::size_t k = join + 1, end = 0;
        std::string n;
        for( ; k < in.size() && k < join + 6 && ! end; k++ ) {
            if( std::holds_alternative<load_op>(in[k]) ) continue;
            if( auto* c = std::get_if<cast_op>(&in[k]); c && made.empty() && s.root(c->src) == t && size_of(c->from) == 1 && ! is_float(c->to) ) { made.push_back(c->dst); continue; }
            if( auto* b = std::get_if<binary_op>(&in[k]); b && made.size() == 1 && b->op == "add" && ! b->a.literal && ! b->b.literal ) {
                const bool first = s.root(b->a.text) == made[0];
                if(! first && s.root(b->b.text) != made[0] ) break;
                n = s.root(first ? b->b.text : b->a.text);
                made.push_back(b->dst);
                continue;
            }
            auto* w = std::get_if<store_op>(&in[k]);
            if(! w || made.size() != 2 || w->value.literal || s.root(w->value.text) != made[1] || s.root(w->target) != n || ! s.allocs.count(n) || ! s.plain(n) ) break;
            end = k;
        }
        if(! end || s.reads[t].size() != 1 ) continue;
        bool ok = true;
        for( const auto& m : made ) ok &= s.uses[m].size() == 1 && s.plain(m);
        for( std::size_t q = join + 1; q <= end; q++ ) if( auto* l = std::get_if<load_op>(&in[q]) ) {      // nothing below reads these
            for( std::size_t v = end + 1; v < in.size() && ok; v++ ) each_name(in[v], [](std::string&) {}, [&](std::string& x) { ok &= x != l->dst; });
        }
        if(! ok ) continue;
        Code moved;
        for( std::size_t q = join + 1; q <= end; q++ ) { moved.push_back(in[q]); gone.insert(q); }
        before[join] = std::move(moved);
        gone.insert(i - 1);
        i = end;
    }
    return before.empty() ? in : rebuild(in, before, gone);
}

// ─────────────────────────────────────────────────────────────
//     while low < high { middle = (low + high) / 2; if a[middle] < x { low = middle + 1; } else { high = middle; } }
//
// Nobody can guess that jump: both variables are selected. What the guess was good for, reading the next middle
// before the answer, is done for the two of them that are possible.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code halve_ranges(Code in, Size size_of) {
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_set<std::size_t> gone;
    int n = 0;

    for( const Loop& l : s.loops ) {
        // the only `if` of the loop, after its test
        std::vector<std::size_t> branches;
        bool ok = l.last - l.first < 60;
        for( std::size_t k = l.first + 1; k < l.last && ok; k++ ) {
            if( std::holds_alternative<branch_op>(in[k]) ) branches.push_back(k);
            ok &= std::holds_alternative<binary_op>(in[k]) || std::holds_alternative<cast_op>(in[k]) || std::holds_alternative<load_op>(in[k])
               || std::holds_alternative<store_op>(in[k]) || std::holds_alternative<alloc_op>(in[k]) || std::holds_alternative<branch_op>(in[k])
               || std::holds_alternative<br_op>(in[k]) || std::holds_alternative<label_op>(in[k])
               || (std::holds_alternative<deref_op>(in[k]) && ! opaque(in[k]));
        }
        if(! ok || branches.size() != 2 ) continue;
        const std::size_t at = branches[1];
        auto out_of = s.labels.find(std::get<branch_op>(in[branches[0]]).target);
        if( out_of == s.labels.end() || (out_of->second >= l.first && out_of->second <= l.last) ) continue;
        auto* br  = std::get_if<branch_op>(&in[at]);
        auto* cmp = std::get_if<binary_op>(&in[at - 1]);
        if(! cmp || cmp->dst != br->cond || s.uses[cmp->dst].size() != 1 || ! is_comparison_op(cmp->op) || cmp->op[0] == 'f' ) continue;

        // each arm: what makes a number, and one store
        auto arm = [&](std::size_t k, std::size_t& store) {
            for( int ops = 0; k < l.last; k++ ) {
                if( std::holds_alternative<store_op>(in[k]) ) { store = k; return true; }
                if( std::holds_alternative<load_op>(in[k]) ) continue;
                auto* b = std::get_if<binary_op>(&in[k]);
                if(! b || (b->op != "add" && b->op != "sub") || ++ops > 2 ) return false;
            }
            return false;
        };
        std::size_t a = 0, b = 0;
        if(! arm(at + 1, a) ) continue;
        auto* over  = std::get_if<br_op>(&in[a + 1]);
        auto* other = a + 2 < l.last ? std::get_if<label_op>(&in[a + 2]) : nullptr;
        if(! over || ! other || other->name != br->target || s.jumps[other->name].size() != 1 || ! arm(a + 3, b) ) continue;
        auto* join = std::get_if<label_op>(&in[b + 1]);
        const bool to_top = b + 1 == l.last && over->target == std::get<label_op>(in[l.first]).name;     // the join had nothing in it
        if(! to_top && (! join || join->name != over->target || s.jumps[over->target].size() != 1) ) continue;

        const std::string x = s.root(std::get<store_op>(in[a]).target), y = s.root(std::get<store_op>(in[b]).target);
        auto variable = [&](const std::string& v) {
            if(! s.allocs.count(v) || ! s.plain(v) || ! scalar(s.allocs.at(v)) || is_float(s.allocs.at(v)) || size_of(s.allocs.at(v)) != 8 ) return false;
            int inside = 0;
            for( std::size_t w : s.writes[v] ) inside += w > l.first && w <= l.last;
            return inside == 1;
        };
        if( x == y || ! variable(x) || ! variable(y) ) continue;

        // the test looks at memory whose place depends on both
        std::string pointer;
        for( const Operand* o : { &cmp->a, &cmp->b } ) {
            if( o->literal ) continue;
            std::string r = s.root(o->text);
            for( int depth = 0; depth < 3; depth++ ) {
                auto d = s.defs.find(r);
                if( d == s.defs.end() || d->second.size() != 1 || d->second[0] <= l.first || d->second[0] >= at ) break;
                if( auto* c = std::get_if<cast_op>(&in[d->second[0]]) ) { r = s.root(c->src); continue; }
                if( auto* m = std::get_if<deref_op>(&in[d->second[0]]); m && ! m->via_lea ) pointer = m->src;
                break;
            }
        }
        if( pointer.empty() ) continue;

        const std::string tag = "_b" + std::to_string(n);
        Code code;
        for( std::size_t k = at + 1; k <= b; k++ )
            if( std::holds_alternative<load_op>(in[k]) || std::holds_alternative<binary_op>(in[k]) ) code.push_back(in[k]);
        const Operand to_x = std::get<store_op>(in[a]).value, to_y = std::get<store_op>(in[b]).value;

        // the address again, with the value that one of the variables would have
        int copies = 0;
        bool halves = false, both = false, fine = true;
        auto again = [&](auto& self, const Operand& o, const std::string& v, const Operand& value, int depth) -> Operand {
            if( o.literal ) return o;
            const std::string r = s.root(o.text);
            if( r == v ) { both = true; return value; }
            auto d = s.defs.find(r);
            if( s.allocs.count(r) || d == s.defs.end() || d->second.size() != 1 || d->second[0] <= l.first || d->second[0] >= at || depth > 8 ) {
                fine &= s.plain(r) && (r == x || r == y || s.fixed_in(o, l));
                return Operand{ r, false };
            }
            auto* m = std::get_if<binary_op>(&in[d->second[0]]);
            if(! m || is_float(m->operand) || size_of(m->operand) != 8 || size_of(m->result) != 8 || m->op == "sdiv" || m->op == "srem" ) { fine = false; return o; }
            long long two = 0;
            halves |= (m->op == "shr" && decimal(m->b, two) && two == 1) || (m->op == "udiv" && decimal(m->b, two) && two == 2);
            fine &= m->op != "urem" && (m->op != "udiv" || (decimal(m->b, two) && two == 2));
            binary_op copy = *m;
            copy.a = self(self, m->a, v, value, depth + 1);
            copy.b = self(self, m->b, v, value, depth + 1);
            copy.dst = "next" + std::to_string(copies++) + tag + (v == x ? "x" : "y");
            code.push_back(copy);
            return Operand{ copy.dst, false };
        };
        const Operand from{ pointer, false };
        const Operand first = again(again, from, x, to_x, 0);
        const bool uses_x = std::exchange(both, false);
        if(! first.literal ) code.push_back(prefetch_op{ first.text });
        const Operand second = again(again, from, y, to_y, 0);
        if(! second.literal ) code.push_back(prefetch_op{ second.text });
        if(! fine || ! halves || ! uses_x || ! both || first.literal || second.literal ) continue;

        // when the test is true and doesn't jump, the first arm runs
        for( int k = 0; k < 2; k++ ) {
            binary_op test = *cmp;
            test.dst = "half" + std::to_string(k) + tag;
            const std::string& v = k ? y : x;
            const bool takes = (k == 0) != br->nonzero;
            const Operand now{ v, false }, next = k ? to_y : to_x;
            code.push_back(test);
            code.push_back(select_op{ "new" + std::to_string(k) + tag, s.allocs.at(v), test.dst, takes ? next : now, takes ? now : next });
        }
        code.push_back(store_op{ x, Operand{ "new0" + tag, false } });
        code.push_back(store_op{ y, Operand{ "new1" + tag, false } });
        for( std::size_t k = at - 1; k <= (to_top ? b : b + 1); k++ ) gone.insert(k);
        before[to_top ? b + 1 : b + 2] = std::move(code);
        n++;
    }
    return n ? rebuild(in, before, gone) : in;
}

// ─────────────────────────────────────────────────────────────
// Clean-up, repeated until nothing changes:
//   - a variable written once is replaced by what was written;
//   - a jump to a test whose answer is already known goes straight to where the test would go.
//     `&&` and `||` arrive here as a boolean that is stored, tested, stored and tested again;
//   - what nobody reads is removed.
// ─────────────────────────────────────────────────────────────
inline bool is_test(const std::string& op) {
    return is_comparison_op(op);
}

// the literal means the same in a variable of this size, signed or not
inline bool literal_fits(const Operand& o, std::size_t size) {
    long long v = 0;
    return decimal(o, v) && (size >= 4 || v < (size == 1 ? 128 : 32768));
}

inline void each_operand(Instruction& ins, Callback<Operand> f) {
    std::visit([&](auto& o) {
        using T = std::decay_t<decltype(o)>;
        if constexpr( std::is_same_v<T, binary_op> || std::is_same_v<T, select_op> ) { f(o.a); f(o.b); }
        else if constexpr( std::is_same_v<T, store_op> || std::is_same_v<T, storep_op> || std::is_same_v<T, ret_op>
                        || std::is_same_v<T, loc_store_op> || std::is_same_v<T, loc_set_op> ) f(o.value);
        else if constexpr( std::is_same_v<T, call_op> || std::is_same_v<T, call_indirect_op> || std::is_same_v<T, syscall_op>
                        || std::is_same_v<T, atomic_op> || std::is_same_v<T, thread_op> || std::is_same_v<T, asm_op> )
            for( auto& a : o.args ) f(a);
    }, ins);
}

// What `simplify` knows about a function while its three passes go around: made again only when the code isn't the same.
struct Known {
    std::optional<Shape> shape;
    Shape& of(Code& in) { if(! shape ) shape.emplace(in, false); return *shape; }
    void forget() { shape.reset(); }
};

template<class Size>
bool propagate(Code& in, Size size_of, Known& tables) {
    Shape& s = tables.of(in);
    bool changed = false;
    struct Forget { Known& tables; bool code = false; ~Forget() { if( code ) tables.forget(); } } touched{ tables };

    std::vector<int> block(in.size());
    for( std::size_t i = 0, b = 0; i < in.size(); i++ ) {
        if( std::holds_alternative<label_op>(in[i]) ) b++;
        block[i] = static_cast<int>(b);
        if( label_in(in[i]) || std::holds_alternative<ret_op>(in[i]) ) b++;
    }
    auto alloc = [&](const std::string& r) { return s.allocs.count(r) && s.plain(r) && scalar(s.allocs.at(r)); };
    // made once in the whole function. A parameter that is stored to has two values: its own and that
    auto fixed = [&](const std::string& r) {
        auto d = s.defs.find(r);
        return s.plain(r) && ! s.allocs.count(r) && ! s.writes.count(r) && s.types.count(r) && (d == s.defs.end() || d->second.size() == 1);
    };
    auto same_type = [&](const std::string& a, const std::string& b) {
        const Ty &x = s.types.at(a), &y = s.types.at(b);
        if( s.boolean.count(a) && scalar(y) && ! is_float(y) ) return true;      // 0 or 1 is the same everywhere
        return scalar(x) && scalar(y) && (x.kind == y.kind || (size_of(x) == 8 && size_of(y) == 8 && is_float(x) == is_float(y)));
    };

    // 1. in the whole function
    std::unordered_map<std::string, std::string> names;
    std::unordered_map<std::string, Operand> literals;
    for( const auto& [x, type] : s.allocs.all() ) {
        if(! alloc(x) ) continue;
        auto w = s.writes.find(x);
        if( w == s.writes.end() || w->second.size() != 1 || s.defs[x].size() != 2 ) continue;
        const std::size_t at = w->second[0];
        bool after = true;
        for( std::size_t r : s.reads[x] ) after &= r > at;
        if(! after ) continue;

        const Operand& v = std::get<store_op>(in[at]).value;
        if( v.literal ) { if( literal_fits(v, size_of(type)) ) literals[x] = v; continue; }
        const std::string r = s.root(v.text);
        if( r == x || ! fixed(r) || ! same_type(r, x) ) continue;
        auto d = s.defs.find(r);
        if( d != s.defs.end() && (d->second[0] >= at || block[d->second[0]] != block[at]) ) continue;
        names[x] = r;
    }
    for( auto& ins : in ) {
        auto* b = std::get_if<binary_op>(&ins);
        long long x = 0, y = 0;
        if( b && ! b->a.literal && decimal(b->b, y) && ((y == 0 && (b->op == "add" || b->op == "sub")) || (y == 1 && b->op == "mul"))
            && size_of(b->operand) == 8 && size_of(b->result) == 8 && s.plain(b->dst) && s.defs[b->dst].size() == 1 ) {
            const std::string r = s.root(b->a.text);
            if( fixed(r) && size_of(s.types.at(r)) == 8 && ! is_float(s.types.at(r)) ) { const std::string dst = b->dst; ins = load_op{ dst, r }; changed = touched.code = true; continue; }
        }
        if(! b || ! fixed(b->dst) || size_of(b->operand) != 8 || size_of(b->result) != 8 || ! decimal(b->a, x) || ! decimal(b->b, y) ) continue;
        long long v = b->op == "add" ? x + y : b->op == "sub" ? x - y : b->op == "mul" ? x * y : -1;
        if( v >= 0 && v < 1000000000 ) literals[b->dst] = Operand{ std::to_string(v), true };
    }
    auto final_name = [&](std::string r) {
        for( auto f = names.find(r); f != names.end(); f = names.find(r) ) r = f->second;
        return r;
    };
    if(! names.empty() || ! literals.empty() ) {
        touched.code = true;
        for( auto& ins : in ) {
            each_operand(ins, [&](Operand& o) {
                if( o.literal ) return;
                if( auto l = literals.find(final_name(s.root(o.text))); l != literals.end() ) { o = l->second; changed = true; }
            });
            auto* st = std::get_if<store_op>(&ins);
            const std::string target = st ? st->target : "";
            each_name(ins, [](std::string&) {}, [&](std::string& n) {
                const std::string r = s.root(n);
                if( names.count(r) ) { n = final_name(r); changed = true; }
            });
            if( st && names.count(s.root(target)) ) ins = std::monostate{};
        }
    }
    if( changed ) return true;

    // 2. inside a block: only when no read of the variable is left, or it is a literal
    struct Use { std::string* name; Operand* operand; Operand value; };
    std::unordered_map<std::string, Operand> now;
    std::unordered_map<std::string, std::vector<Use>> found;
    for( auto& ins : in ) {
        if( std::holds_alternative<label_op>(ins) ) { now.clear(); continue; }
        each_operand(ins, [&](Operand& o) {
            if( o.literal ) return;
            const std::string r = s.root(o.text);
            if( auto v = now.find(r); v != now.end() ) found[r].push_back({ nullptr, &o, v->second });
        });
        if( auto* b = std::get_if<branch_op>(&ins) ) {
            const std::string r = s.root(b->cond);
            if( auto v = now.find(r); v != now.end() && ! v->second.literal ) found[r].push_back({ &b->cond, nullptr, v->second });
        }
        auto name = [&](std::string& n) {
            const std::string r = s.root(n);
            if( auto v = now.find(r); v != now.end() && ! v->second.literal ) found[r].push_back({ &n, nullptr, v->second });
        };
        if( auto* c = std::get_if<cast_op>(&ins) ) name(c->src);
        if( auto* d = std::get_if<deref_op>(&ins); d && ! d->via_lea )  name(d->src);
        if( auto* d = std::get_if<storep_op>(&ins); d && ! d->via_lea ) name(d->ptr);
        if( auto* st = std::get_if<store_op>(&ins) ) {
            const std::string x = s.root(st->target);
            now.erase(x);
            std::erase_if(now, [&](const auto& v) { return ! v.second.literal && v.second.text == x; });     // a copy of what it had
            if(! alloc(x) ) continue;
            if( st->value.literal ) { if( literal_fits(st->value, size_of(s.allocs.at(x))) ) now[x] = st->value; }
            else if( const std::string r = s.root(st->value.text); r != x && (fixed(r) || alloc(r)) && same_type(r, x) ) now[x] = Operand{ r, false };
        }
    }
    for( auto& [x, uses] : found ) {
        const bool all = uses.size() == s.reads[x].size();
        for( auto& u : uses ) {
            if(! all && ! u.value.literal ) continue;
            if( u.operand ) *u.operand = u.value; else *u.name = u.value.text;
            changed = touched.code = true;
        }
    }
    return changed;
}

inline bool thread_jumps(Code& in, Known& tables) {
    // jnz a; br b; a:   ->   jz b; a:
    for( std::size_t i = 0; i + 2 < in.size(); i++ ) {
        auto* br   = std::get_if<branch_op>(&in[i]);
        auto* over = std::get_if<br_op>(&in[i + 1]);
        auto* next = std::get_if<label_op>(&in[i + 2]);
        if(! br || ! over || ! next || br->target != next->name || over->target == next->name ) continue;
        br->target  = over->target;
        br->nonzero = ! br->nonzero;
        in[i + 1]   = std::monostate{};
        tables.forget();
    }

    Shape& s = tables.of(in);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_map<std::size_t, std::string> added;         // position -> label made there
    int n = 0;
    for( const auto& [name, at] : s.labels.all() ) if( name.rfind("Lthread", 0) == 0 ) n = std::max(n, std::atoi(name.c_str() + 7) + 1);

    std::unordered_map<std::string, bool> known;                // root -> is it not zero?
    std::vector<std::pair<std::string, std::string>> copies;    // stores since the last label
    bool changed = false;

    for( std::size_t i = 0; i < in.size(); i++ ) {
        if( std::holds_alternative<label_op>(in[i]) ) { copies.clear(); known.clear(); continue; }
        if( auto* st = std::get_if<store_op>(&in[i]) ) {
            const std::string x = s.root(st->target);
            known.erase(x);
            copies.erase(std::remove_if(copies.begin(), copies.end(),
                [&](auto& c) { return c.first == x || c.second == x; }), copies.end());
            long long v = 0;
            if(! s.plain(x) ) continue;
            if( decimal(st->value, v) && v < 128 ) known[x] = v != 0;
            else if(! st->value.literal && s.plain(s.root(st->value.text)) ) copies.push_back({ x, s.root(st->value.text) });
            continue;
        }
        auto* br = std::get_if<branch_op>(&in[i]);
        auto* jump = std::get_if<br_op>(&in[i]);
        if(! br && ! jump ) continue;

        auto facts = known;
        auto learn = [&](bool value) {
            const std::string c = s.root(br->cond);
            auto t = s.types.find(c);
            if(! s.plain(c) || t == s.types.end() ) return;
            facts[c] = value;
            for( auto& [x, v] : copies )                        // same type: nothing is cut
                if( v == c && s.types.count(x) && (s.types.at(x).kind == t->second.kind || ! value || s.boolean.count(c)) ) facts[x] = value;
        };
        if( br ) learn(br->nonzero);

        std::string& target = br ? br->target : jump->target;
        std::unordered_set<std::string> skipped;                // stores that the new jump misses
        auto at = s.labels.find(target);
        for( int steps = 0; at != s.labels.end() && steps < 24; ) {
            std::size_t k = at->second;
            const branch_op* test = nullptr;
            const br_op* over = nullptr;
            for( ; k < in.size() && steps < 24; k++, steps++ ) {
                if( std::holds_alternative<label_op>(in[k]) || std::holds_alternative<load_op>(in[k])
                 || std::holds_alternative<std::monostate>(in[k]) ) continue;
                if( auto* st = std::get_if<store_op>(&in[k]) ) {
                    const std::string x = s.root(st->target);
                    long long v = 0;
                    if(! s.plain(x) || ! s.allocs.count(x) ) break;
                    if( decimal(st->value, v) && v < 128 ) facts[x] = v != 0;
                    else if( auto f = st->value.literal ? facts.end() : facts.find(s.root(st->value.text)); f != facts.end()
                        && s.types.count(f->first) && s.types.at(f->first).kind == s.types.at(x).kind ) { const bool b = f->second; facts[x] = b; }
                    else break;
                    skipped.insert(x);
                    continue;
                }
                test = std::get_if<branch_op>(&in[k]);
                over = std::get_if<br_op>(&in[k]);
                break;
            }
            if( over && skipped.empty() && over->target != target ) {
                at = s.labels.find(over->target);
                if( at != s.labels.end() && at->second != i + 1 ) { target = over->target; changed = true; steps++; continue; }
                break;
            }
            if(! test ) break;
            const std::string c = s.root(test->cond);
            auto f = facts.find(c);
            bool ok = f != facts.end();
            for( const auto& x : skipped ) ok &= x == c ? s.reads[x].size() == 1 : false;
            if( skipped.size() == 2 && skipped.count(c) ) {     // a boolean copied to another one
                ok = f != facts.end() && s.reads[c].size() == 1;
                for( const auto& x : skipped ) if( x != c ) ok &= s.reads[x].size() == 1;
            }
            if(! ok ) break;

            std::string to;
            if( f->second == test->nonzero ) to = test->target;
            else {
                auto& l = added[k + 1];
                if( l.empty() ) { l = "Lthread" + std::to_string(n++); before[k + 1].push_back(label_op{ l }); }
                to = l;
            }
            if( to != target ) { target = to; changed = true; }
            break;
        }
        if( br ) {                                              // it goes on: the other answer, and
            facts = known;                                      // nothing of what the target would store
            learn(! br->nonzero);
            known = facts;
        }
        if( jump ) { known.clear(); copies.clear(); }
    }
    const bool grows = ! before.empty();
    if( grows ) in = rebuild(in, before, {});
    if( grows || changed ) tables.forget();
    return changed;
}

inline bool remove_dead(Code& in, Known& tables) {
    bool changed = false, again = true;
    while( again ) {
        again = false;
        Shape& s = tables.of(in);
        for( auto& ins : in )
            if( auto* st = std::get_if<store_op>(&ins) ) if( const std::string r = s.root(st->target); s.plain(r) ) st->target = r;

        NameMap<int> uses;                                      // by name, stores don't count
        for( auto& ins : in ) {
            auto* st = std::get_if<store_op>(&ins);
            if( st ) {
                if(! st->value.literal ) uses[st->value.text]++;
                if(! s.plain(st->target) ) uses[st->target]++;
            }
            else each_name(ins, [](std::string&) {}, [&](std::string& n) { uses[n]++; });
        }
        auto unused = [&](const std::string& n) { return ! uses.count(n); };

        std::vector<char> gone;                                 // empty while nothing is
        bool reachable = true;
        for( std::size_t i = 0; i < in.size(); i++ ) {
            auto& ins = in[i];
            bool dead = std::holds_alternative<std::monostate>(ins);
            if( auto* l = std::get_if<label_op>(&ins) ) {
                if( s.jumps.count(l->name) ) reachable = true;
                else dead = true;
            }
            if( std::holds_alternative<epilogue>(ins) ) reachable = true;
            // these only give names, that code after the next label may use
            const bool names = std::holds_alternative<load_op>(ins) || std::holds_alternative<move_op>(ins)
                            || std::holds_alternative<ptr_to_op>(ins) || std::holds_alternative<alloc_op>(ins);
            dead |= ! reachable && ! names;

            if( auto* o = std::get_if<binary_op>(&ins) ) {
                const bool divides = o->op.size() == 4 && o->op[0] != 'f' && (o->op.compare(1, 3, "div") == 0 || o->op.compare(1, 3, "rem") == 0);
                dead |= unused(o->dst) && (! divides || o->b.literal);
            }
            else if( auto* o = std::get_if<atomic_op>(&ins) ) {      // it's still done, but what was there isn't read
                if( ! o->dst.empty() && o->op != "load" && unused(o->dst) ) { o->dst.clear(); again = true; }
            }
            else if( auto* o = std::get_if<cast_op>(&ins) )   dead |= unused(o->dst);
            else if( auto* o = std::get_if<load_op>(&ins) )   dead |= unused(o->dst);
            else if( auto* o = std::get_if<select_op>(&ins) ) dead |= unused(o->dst);
            else if( auto* o = std::get_if<str_op>(&ins) )    dead |= unused(o->dst);
            else if( auto* o = std::get_if<store_op>(&ins) )  dead |= s.allocs.count(o->target) && s.plain(o->target) && unused(o->target);
            else if( auto* o = std::get_if<alloc_op>(&ins) )  dead |= unused(o->dst) && ! s.writes.count(o->dst);
            else if( auto* o = std::get_if<br_op>(&ins) ) {
                for( std::size_t k = i + 1; k < in.size() && ! dead; k++ ) {
                    auto* l = std::get_if<label_op>(&in[k]);
                    if(! l ) break;
                    dead = l->name == o->target;
                }
            }
            if( dead ) { again = true; gone.resize(in.size()); gone[i] = 1; continue; }
            if( std::holds_alternative<br_op>(ins) || std::holds_alternative<ret_op>(ins) ) reachable = false;
        }
        if( again ) tables.forget();
        if(! gone.empty() ) {
            std::size_t kept = 0;
            for( std::size_t i = 0; i < in.size(); i++ )
                if(! gone[i] ) { if( kept != i ) in[kept] = std::move(in[i]); kept++; }
            in.erase(in.begin() + static_cast<long>(kept), in.end());
        }
        changed |= again;
    }
    return changed;
}
inline bool remove_dead(Code& in) { Known tables; return remove_dead(in, tables); }

// ─────────────────────────────────────────────────────────────
//     x / 8   ->   x >> 3          x % 8   ->   x & 7
//
// With a sign, a negative number has to go up to 0: 7 is added to it first. `x % 8 == 0` doesn't care about the sign.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code shift_divisions(Code in, Size size_of) {
    Shape s(in, false);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_set<std::size_t> gone;
    int n = 0;
    auto number = [](long long v) { return Operand{ std::to_string(v), true }; };
    for( std::size_t k = 0; k < in.size(); k++ ) {
        auto* b = std::get_if<binary_op>(&in[k]);
        long long v = 0;
        if(! b || b->a.literal || ! decimal(b->b, v) || v < 1 || (v & (v - 1)) || ! scalar(b->operand) || size_of(b->operand) > 8 || size_of(b->result) != size_of(b->operand) ) continue;
        const std::string o = b->op;
        const bool sign = o == "sdiv" || o == "srem", rest = o == "urem" || o == "srem";
        if(! sign && ! rest && o != "udiv" ) continue;
        const long long bits = 8 * static_cast<long long>(size_of(b->operand));
        long long shift = 0;
        while( (1LL << shift) < v ) shift++;
        if( v == 1 || shift > bits - 2 ) continue;
        if(! sign ) {
            b->op = rest ? "and" : "shr";
            b->b  = number(rest ? v - 1 : shift);
            continue;
        }
        bool only_zero = rest && s.plain(b->dst) && ! s.uses[b->dst].empty();
        if( only_zero ) for( std::size_t u : s.uses[b->dst] ) {
            if( std::holds_alternative<load_op>(in[u]) ) continue;
            auto* t = std::get_if<binary_op>(&in[u]);
            long long zero = 1;
            only_zero &= t && (t->op == "eq" || t->op == "ne") && ! t->a.literal && decimal(t->b, zero) && zero == 0;
        }
        if( only_zero ) { b->op = "and"; b->b = number(v - 1); continue; }

        const std::string tag = "_half" + std::to_string(n++);
        const Ty t = b->operand;
        auto name = [&](const char* x) { return Operand{ x + tag, false }; };
        auto& out = before[k];
        if( shift > 1 ) out.push_back(binary_op{ "sign" + tag, "sar", t, t, b->a, number(bits - 1) });
        out.push_back(binary_op{ "add" + tag, "shr", t, t, shift > 1 ? name("sign") : b->a, number(bits - shift) });
        out.push_back(binary_op{ "up" + tag, "add", t, t, b->a, name("add") });
        if(! rest ) { out.push_back(binary_op{ b->dst, "sar", t, b->result, name("up"), number(shift) }); gone.insert(k); continue; }
        out.push_back(binary_op{ "low" + tag, "and", t, t, name("up"), number(v - 1) });
        out.push_back(binary_op{ b->dst, "sub", t, b->result, name("low"), name("add") });
        gone.insert(k);
    }
    return before.empty() ? in : rebuild(in, before, gone);
}

// `x % 10` in the same block as `x / 10` is x - (x / 10) * 10: share_values does the division once.
inline void share_divisions(Code& in) {
    Shape s(in, false);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_set<std::size_t> gone;
    int n = 0;
    for( std::size_t k = 0; k < in.size(); k++ ) {
        auto* r = std::get_if<binary_op>(&in[k]);
        long long c = 0;
        if(! r || (r->op != "urem" && r->op != "srem") || r->a.literal || ! decimal(r->b, c) || c < 3 || (c & (c - 1)) == 0
            || r->operand.kind != r->result.kind || r->dst.find("_rem") != std::string::npos ) continue;
        const std::string x = s.root(r->a.text), division = r->op[0] + std::string("div");
        if(! s.plain(x) ) continue;
        bool found = false;
        for( int way : { -1, 1 } )
            for( std::size_t j = k + static_cast<std::size_t>(way), steps = 0; j > 0 && j < in.size() && steps < 24 && ! found; j += static_cast<std::size_t>(way), steps++ ) {
                if( label_in(in[j]) || std::holds_alternative<ret_op>(in[j]) || opaque(in[j]) ) break;
                if( auto* st = std::get_if<store_op>(&in[j]); st && s.root(st->target) == x ) break;
                auto* d = std::get_if<binary_op>(&in[j]);
                found = d && d->op == division && ! d->a.literal && s.root(d->a.text) == x && d->b.literal && d->b.text == r->b.text
                     && d->operand.kind == r->operand.kind && d->result.kind == r->result.kind;
            }
        if(! found ) continue;
        const std::string tag = "_rem" + std::to_string(n++) + r->dst;
        before[k] = { binary_op{ "q" + tag, division, r->operand, r->result, r->a, r->b },
                      binary_op{ "p" + tag, "mul", r->operand, r->result, Operand{ "q" + tag, false }, r->b },
                      binary_op{ r->dst, "sub", r->operand, r->result, r->a, Operand{ "p" + tag, false } } };
        gone.insert(k);
    }
    if( n ) in = rebuild(in, before, gone);
}

// The same operation with the same operands, in the same block, is done once.
inline Code share_values(Code in) {
    Shape s(in, false);
    std::unordered_map<std::string, std::string> have;
    std::unordered_map<std::string, int> version;
    int memory = 0;

    auto key = [&](const Operand& o, bool& ok) -> std::string {
        if( o.literal ) return "#" + o.text;
        const std::string r = s.root(o.text);
        ok &= s.plain(r);
        return r + "@" + std::to_string(version[r]);
    };
    auto kind = [](const Ty& t) { return ":" + std::to_string(static_cast<int>(t.kind)); };

    for( auto& ins : in ) {
        if( std::holds_alternative<label_op>(ins) || opaque(ins) ) { have.clear(); continue; }
        if( auto* st = std::get_if<store_op>(&ins) ) { version[s.root(st->target)]++; continue; }
        if( std::holds_alternative<storep_op>(ins) || std::holds_alternative<vmap_op>(ins) || std::holds_alternative<vlanes_op>(ins) ) { memory++; continue; }

        std::string k, dst;
        bool ok = true;
        if( auto* b = std::get_if<binary_op>(&ins); b && ! is_test(b->op) && scalar(b->operand) && scalar(b->result) ) {
            std::string x = key(b->a, ok), y = key(b->b, ok);
            if( (b->op == "add" || b->op == "mul" || b->op == "and" || b->op == "or" || b->op == "xor") && y < x ) std::swap(x, y);
            k = b->op + kind(b->operand) + kind(b->result) + " " + x + " " + y;
            dst = b->dst;
        }
        else if( auto* c = std::get_if<cast_op>(&ins); c && scalar(c->to) && scalar(c->from) ) {
            k = "cast" + kind(c->to) + kind(c->from) + " " + key(Operand{ c->src, false }, ok);
            dst = c->dst;
        }
        else if( auto* d = std::get_if<deref_op>(&ins); d && ! d->via_lea && scalar(d->type) ) {
            k = "deref" + kind(d->type) + " " + key(Operand{ d->src, false }, ok) + " m" + std::to_string(memory);
            dst = d->dst;
        }
        if( k.empty() || ! ok || ! s.plain(dst) || s.defs[dst].size() != 1 ) continue;
        if( auto h = have.find(k); h != have.end() ) ins = load_op{ dst, h->second };
        else have[k] = dst;
        // names seen later resolve to the first one
        if( auto* l = std::get_if<load_op>(&ins) ) s.alias[l->dst] = l->src;
    }
    return in;
}

// ─────────────────────────────────────────────────────────────
//     while i < n { total += a[i]; i++; }
//
// over 8-byte integers: eight at a time with SSE2, and the loop itself does what is left.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code sum_vectors(Code in, Size size_of) {
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    int n = 0;

    for( const Loop& l : s.loops ) {
        std::vector<Instruction*> ops;
        for( std::size_t i = l.first + 1; i <= l.last && ops.size() < 11; i++ )
            if(! std::holds_alternative<load_op>(in[i]) ) ops.push_back(&in[i]);
        if( ops.size() != 10 || s.jumps[std::get<label_op>(in[l.first]).name].size() != 1 ) continue;

        auto *test = std::get_if<binary_op>(ops[0]), *scale = std::get_if<binary_op>(ops[2]), *place = std::get_if<binary_op>(ops[3]),
             *add = std::get_if<binary_op>(ops[5]), *next = std::get_if<binary_op>(ops[7]);
        auto *leave = std::get_if<branch_op>(ops[1]);
        auto *value = std::get_if<deref_op>(ops[4]);
        auto *keep = std::get_if<store_op>(ops[6]), *step = std::get_if<store_op>(ops[8]);
        if(! test || ! scale || ! place || ! add || ! next || ! leave || ! value || ! keep || ! step
            || ! std::holds_alternative<br_op>(*ops[9]) ) continue;

        auto is = [&](const Operand& o, const std::string& r) { return ! o.literal && s.root(o.text) == r; };
        auto wide = [&](const binary_op* b) { return size_of(b->operand) == 8 && size_of(b->result) == 8; };
        long long eight = 0, one = 0;
        if( test->op != "ult" || test->a.literal || size_of(test->operand) != 8 || leave->nonzero || s.root(leave->cond) != test->dst ) continue;
        const std::string i = s.root(test->a.text), total = s.root(keep->target);
        if( i == total || ! s.allocs.count(i) || ! s.allocs.count(total) || ! s.plain(i) || ! s.plain(total) ) continue;
        if( size_of(s.allocs.at(i)) != 8 || size_of(s.allocs.at(total)) != 8 || ! s.fixed_in(test->b, l) ) continue;
        if( scale->op != "mul" || ! is(scale->a, i) || ! decimal(scale->b, eight) || eight != 8 || ! wide(scale) ) continue;
        if( place->op != "add" || ! is(place->b, scale->dst) || ! s.fixed_in(place->a, l) || ! wide(place) ) continue;
        if( value->forced || value->via_lea || s.root(value->src) != place->dst || ! scalar(value->type) || size_of(value->type) != 8 ) continue;
        if( add->op != "add" || ! wide(add) || ! is(keep->value, add->dst)
            || ! ((is(add->a, total) && is(add->b, value->dst)) || (is(add->b, total) && is(add->a, value->dst))) ) continue;
        if( next->op != "add" || ! wide(next) || ! is(next->a, i) || ! decimal(next->b, one) || one != 1
            || s.root(step->target) != i || ! is(step->value, next->dst) ) continue;

        const std::string t = "_v" + std::to_string(n++);
        const Ty w = test->operand, p = place->result;
        auto v = [&](const char* name) { return Operand{ name + t, false }; };
        auto lit = [](const char* x) { return Operand{ x, true }; };
        auto root = [&](Operand o) { if(! o.literal ) o.text = s.root(o.text); return o; };
        const Operand at{ i, false }, sum{ total, false };
        before[l.first] = {
            binary_op{ "left" + t, "sub", w, w, root(test->b), at },
            binary_op{ "groups" + t, "shr", w, w, v("left"), lit("3") },
            binary_op{ "whole" + t, "shl", w, w, v("groups"), lit("3") },
            binary_op{ "some" + t, "ult", w, test->result, at, root(test->b) },
            select_op{ "count" + t, w, "some" + t, v("whole"), lit("0") },
            binary_op{ "bytes" + t, "mul", w, w, at, lit("8") },
            binary_op{ "start" + t, "add", p, p, root(place->a), v("bytes") },
            vsum_op{ "sum" + t, value->type, v("start"), v("count") },
            binary_op{ "total" + t, "add", add->operand, add->result, sum, v("sum") },
            store_op{ total, v("total") },
            binary_op{ "index" + t, "add", w, w, at, v("count") },
            store_op{ i, v("index") },
        };
    }
    return n ? rebuild(in, before, {}) : in;
}

// ─────────────────────────────────────────────────────────────
//     while i < n { out[i] = f(a[i + 1], b[i], x, 3); i++; }
//
// over integers of one size: 16 bytes at a time with SSE2, and the loop itself does what is left.
//
// A lane can be smaller than the type of the operation: the low bits of `+ - * & | ^ <<` only need the
// low bits of what they read. A comparison and `>>` need all of the number, so `most` keeps how big it
// can be: the sum of eight bytes as `u64` fits in 16 bits. The smallest lane where everything is right
// is the one that is used.
//
// With AVX2, that is asked when the program runs, a loop can also go down, sum what it makes (`total += a[i] * b[i]`),
// multiply and compare 64 bits, and store or sum only where a test says so: `if x < a[i] { a[i] = x; }`. What a jump
// protected isn't written, and isn't read unless the loop read it before too.
//
// A sum that doesn't fit can also stop at the biggest number of the lane (`paddusb`): it's `clamped`, and
// it still answers a comparison with a smaller number. `(a + b + c | d) == 3` over bytes needs no more
// than bytes.
// ─────────────────────────────────────────────────────────────
template<class Size>
struct VectorMap {
    using Big = unsigned __int128;
    struct Node {
        int at = -1;                                    // a virtual register
        std::size_t size = 0; bool sgn = false; std::optional<Big> most;
        bool clamped = false;                           // the lane has min(number, the biggest of the lane)
        bool decimal = false;                           // a float
    };
    struct Address { std::map<std::string, long long> terms; long long index = 0, constant = 0; };   // names * times
    struct Fail {};

    Code& in; Shape& s; const Loop& l; Size size_of; const std::string tag; const std::size_t registers;

    std::string i;                                      // the variable of the loop
    std::size_t store_at = 0, step_at = 0;
    Code before;                                        // what doesn't change, done before the loop
    std::unordered_map<std::string, std::string> outside;   // name in the loop -> its copy
    vmap_op out;
    std::size_t lane = 0;
    bool avx = false;                                   // 32 bytes at a time, with what only AVX2 has
    const branch_op* guard = nullptr;                   // jumps over the store (or the sum)
    std::size_t guard_at = 0;
    std::vector<std::pair<int, long long>> loaded;      // places read by the turns where the guard jumps
    bool saturate = false;                              // sums that don't fit in the lane are clamped

    std::vector<std::size_t> strides;                   // by base: the size of its numbers
    int iota = -1;                                      // the register with 0, 1, 2...
    const Ty* total_type = nullptr;                     // of the variable that sums, if there is one
    Operand summed;                                     // what it adds
    std::size_t sum_at = 0;

    std::vector<vector_step> steps;                     // with virtual registers
    int count = 0;
    std::unordered_map<std::string, Node> made;
    std::vector<std::pair<int, std::uint64_t>> numbers;
    std::vector<std::pair<int, Operand>> scalars;
    std::vector<std::string> base_keys;
    std::vector<Address> base_of;
    std::vector<std::vector<long long>> reads;          // by base: the constants of its loads

    static bool is_signed(const Ty& t) {
        #define X(m, str, sgn, size) if( t.kind == morgana_type::m ) return int(sgn) == 1;
        TYPE_SET(X)
        #undef X
        return false;
    }
    bool number(const Ty& t) const { return is_integer(t.kind) && ! is_wide(t); }
    static Big top(std::size_t size, bool sgn) { return (Big(1) << (8 * size - (sgn ? 1 : 0))) - 1; }
    [[noreturn]] static void fail() { throw Fail{}; }
    std::string suffix() const { return lane == 1 ? "b" : lane == 2 ? "w" : lane == 4 ? "d" : "q"; }
    bool inside(std::size_t k) const { return k > l.first && k <= l.last; }

    // the instruction of the loop that makes the value, following variables that are written once
    const Instruction* maker(std::string& r, std::size_t& at) const {
        for( int k = 0; k < 16; k++ ) {
            auto d = s.defs.find(r);
            if( d == s.defs.end() || ! s.plain(r) ) return nullptr;
            if(! s.allocs.count(r) ) {
                if( d->second.size() != 1 || ! inside(d->second[0]) || d->second[0] >= at ) return nullptr;
                at = d->second[0];
                return &in[at];
            }
            auto w = s.writes.find(r);
            if( w == s.writes.end() || w->second.size() != 1 || ! inside(w->second[0]) || w->second[0] >= at ) return nullptr;
            const auto& v = std::get<store_op>(in[w->second[0]]).value;
            if( v.literal || size_of(s.types.at(r)) == 0 ) return nullptr;
            const std::string from = s.root(v.text);
            // the variable can't change the value: 0 or 1, or the same type
            auto t = s.types.find(from);
            if( t == s.types.end() || (t->second.kind != s.types.at(r).kind && ! s.boolean.count(from)) ) return nullptr;
            at = w->second[0];
            r = from;
        }
        return nullptr;
    }

    // A value that doesn't change in the loop, as it's called before it. Empty if it does.
    std::string fixed(const Operand& o, std::size_t at, int depth = 0) {
        if( o.literal || depth > 8 ) return "";
        std::string r = s.root(o.text);
        if( r == i ) return "";
        if( s.fixed_in(o, l) ) return s.types.count(r) ? r : "";
        if( auto f = outside.find(r); f != outside.end() ) return f->second;
        const std::string name = r;
        auto* b = std::get_if<binary_op>(maker(r, at));
        if(! b || (b->op != "add" && b->op != "sub" && b->op != "mul") || ! number(b->operand) ) return "";
        auto part = [&](const Operand& x) {
            if( x.literal ) return x;
            return Operand{ fixed(x, at, depth + 1), false };
        };
        const Operand x = part(b->a), y = part(b->b);
        if( (! x.literal && x.text.empty()) || (! y.literal && y.text.empty()) ) return "";
        const std::string copy = "out" + std::to_string(outside.size()) + tag;
        before.push_back(binary_op{ copy, b->op, b->operand, b->result, x, y });
        return outside[name] = copy;
    }

    void address(const Operand& o, std::size_t at, long long times, Address& a, int depth = 0) {
        long long v = 0;
        if( depth > 12 || times > 4096 || times < -4096 ) fail();
        if( o.literal ) {
            if(! decimal(o, v) || v > 1000000 ) fail();
            a.constant += v * times;
            if( a.constant > 1000000000 || a.constant < -1000000000 ) fail();
            return;
        }
        std::string r = s.root(o.text);
        if( r == i ) { a.index += times; return; }
        if( const std::string f = fixed(o, at); ! f.empty() ) {
            const Ty* t = nullptr;
            if( auto k = s.types.find(f); k != s.types.end() ) t = &k->second;
            else for( auto& c : before ) if( auto* b = std::get_if<binary_op>(&c); b && b->dst == f ) t = &b->result;
            if(! t || ! scalar(*t) || is_float(*t) || size_of(*t) != 8 ) fail();
            a.terms[f] += times;
            return;
        }
        auto* ins = maker(r, at);
        if( auto* c = std::get_if<cast_op>(ins) ) {
            if( size_of(c->from) != 8 || size_of(c->to) != 8 || is_float(c->from) || is_float(c->to) ) fail();
            return address(Operand{ c->src, false }, at, times, a, depth + 1);
        }
        auto* b = std::get_if<binary_op>(ins);
        if(! b || size_of(b->operand) != 8 || size_of(b->result) != 8 || is_float(b->operand) ) fail();
        if( b->op == "add" || b->op == "sub" ) {
            address(b->a, at, times, a, depth + 1);
            address(b->b, at, b->op == "sub" ? -times : times, a, depth + 1);
        }
        else if( b->op == "mul" && decimal(b->b, v) && v <= 4096 ) address(b->a, at, times * v, a, depth + 1);
        else if( b->op == "mul" && decimal(b->a, v) && v <= 4096 ) address(b->b, at, times * v, a, depth + 1);
        else if( b->op == "shl" && decimal(b->b, v) && v <= 12 )   address(b->a, at, times * (1LL << v), a, depth + 1);
        else fail();
    }

    // which base, and the constant
    std::pair<int, long long> place(const std::string& pointer, std::size_t at, std::size_t size = 0) {
        if( size == 0 ) size = out.size;
        Address a;
        address(Operand{ pointer, false }, at, 1, a);
        if( a.index != static_cast<long long>(size) ) fail();
        std::string key = size == out.size ? "" : std::to_string(size) + ": ";
        for( auto t = a.terms.begin(); t != a.terms.end(); )
            if( t->second == 0 ) t = a.terms.erase(t);
            else { key += t->first + "*" + std::to_string(t->second) + " "; ++t; }
        if( a.terms.empty() ) fail();
        const auto k = static_cast<std::size_t>(std::find(base_keys.begin(), base_keys.end(), key) - base_keys.begin());
        if( k == base_keys.size() ) { base_keys.push_back(key); base_of.push_back(a); reads.emplace_back(); strides.push_back(size); }
        return { static_cast<int>(k), a.constant };
    }

    // the sum of the terms of an address, done before the loop
    Operand base(std::size_t k) {
        std::string sum;
        const std::string t = std::to_string(k) + tag;
        const Ty w = make_ty(morgana_type::mu64);
        int n = 0;
        for( auto& [name, times] : base_of[k].terms ) {
            Operand x{ name, false };
            if( times != 1 && times != -1 ) {
                const std::string p = "times" + std::to_string(n) + "_" + t;
                before.push_back(binary_op{ p, "mul", w, w, x, Operand{ std::to_string(times < 0 ? -times : times), true } });
                x.text = p;
            }
            if( sum.empty() && times > 0 ) { sum = x.text; n++; continue; }
            const std::string p = "base" + std::to_string(n++) + "_" + t;
            before.push_back(binary_op{ p, times < 0 ? "sub" : "add", w, w, sum.empty() ? Operand{ "0", true } : Operand{ sum, false }, x });
            sum = p;
        }
        return Operand{ sum, false };
    }

    // ───────────── values ─────────────

    std::map<std::tuple<std::string, int, int, long long>, int> did;
    int op(const std::string& name, int a, int b = -1, long long number = 0) {
        if( auto d = did.find({ name, a, b, number }); d != did.end() ) return d->second;
        did[{ name, a, b, number }] = count;
        steps.push_back(vector_step{ name, count, a, b, number });
        return count++;
    }
    int repeated(std::uint64_t v) {
        if( lane < 8 ) v &= (std::uint64_t(1) << (8 * lane)) - 1;
        for( auto& [at, x] : numbers ) if( x == v ) return at;
        numbers.push_back({ count, v });
        return count++;
    }

    // What an operation gives, when its lanes have the low bits and the number is at most `most`.
    Node wrapped(int at, std::size_t size, bool sgn, std::optional<Big> most, bool clamped = false) {
        const bool fits = most && *most <= top(size, sgn);
        if( clamped && ! fits ) fail();
        if(! fits && size < lane ) {
            if( sgn ) fail();
            at = op("pand", at, repeated(static_cast<std::uint64_t>(top(size, false))));
        }
        if(! fits ) most = sgn ? std::nullopt : std::optional<Big>(top(size, false));
        return { at, size, sgn, most, clamped };
    }

    // f32 and f64: a lane has the size of the number, and nothing changes its order
    bool decimals(const Ty& t) const { return is_float(t) && size_of(t) == lane && size_of(t) >= 4; }

    // The operand of an operation of this type.
    Node operand(const Operand& o, const Ty& t, std::size_t at) {
        if( is_float(t) ) {
            if(! decimals(t) ) fail();
            if( o.literal ) {                                   // its bits
                char* end = nullptr;
                const std::uint64_t bits = o.text[0] == '-' ? static_cast<std::uint64_t>(std::strtoll(o.text.c_str(), &end, 10)) : std::strtoull(o.text.c_str(), &end, 10);
                if( o.text.empty() || *end ) fail();
                return { repeated(bits), lane, false, std::nullopt, false, true };
            }
            const Node n = value(o, at);
            auto kind = s.types.find(s.root(o.text));
            if(! n.decimal || kind == s.types.end() || kind->second.kind != t.kind ) fail();
            return n;
        }
        const std::size_t size = size_of(t);
        const bool sgn = is_signed(t);
        if( o.literal ) {
            long long v = 0;
            if(! decimal(o, v) || Big(v) > top(size, sgn) ) fail();
            return { repeated(static_cast<std::uint64_t>(v)), size, sgn, Big(v) };
        }
        Node n = value(o, at);
        if( n.decimal ) fail();
        if( n.size == size && n.sgn == sgn ) return n;
        if(! n.most || *n.most > top(std::min(size, n.size), true) ) fail();      // the same number in both
        return { n.at, size, sgn, n.most, n.clamped };
    }

    // Is all of the number in its lane? As a signed one, or as an unsigned one.
    bool whole(const Node& n) const { return n.size <= lane || (n.most && *n.most <= top(lane, false)); }

    // the index itself: i, i + 1, i + 2...
    Node counted() {
        if( auto m = made.find(i); m != made.end() ) return m->second;
        if( iota < 0 ) iota = count++;
        vector_step index{ "index", count, -1, iota };
        steps.push_back(index);
        const Ty& t = s.allocs.at(i);
        return made[i] = Node{ count++, 8, is_signed(t), is_signed(t) ? std::nullopt : std::optional<Big>(top(8, false)) };
    }

    Node value(const Operand& o, std::size_t at) {
        std::string r = s.root(o.text);
        if( r == i ) return counted();
        if( auto m = made.find(r); m != made.end() ) return m->second;
        const std::string name = r;

        if( s.fixed_in(o, l) ) {
            auto t = s.types.find(r);
            if( t == s.types.end() || (! number(t->second) && ! decimals(t->second)) ) fail();
            scalars.push_back({ count, Operand{ r, false } });
            if( is_float(t->second) ) return made[name] = Node{ count++, lane, false, std::nullopt, false, true };
            const bool sgn = is_signed(t->second);
            const std::size_t size = size_of(t->second);
            Node n{ count++, size, sgn, std::nullopt };
            if( s.boolean.count(r) ) n.most = Big(1);
            else if(! sgn ) n.most = top(size, false);
            return made[name] = n;
        }

        auto* ins = maker(r, at);
        if(! ins && r == i ) return made[name] = counted();
        if(! ins ) fail();
        Node n;
        if( auto* d = std::get_if<deref_op>(ins) ) {
            if( d->forced || d->via_lea || (! number(d->type) && ! decimals(d->type)) ) fail();
            const std::size_t own = size_of(d->type);
            if( own != out.size && (! avx || own > lane) ) fail();
            const auto [base, constant] = place(d->src, at, own);
            const bool sgn = is_signed(d->type);
            if( guard && ! out.extreme && at > guard_at && std::find(loaded.begin(), loaded.end(), std::pair{ base, constant }) == loaded.end() ) fail();
            const bool flips = sgn && own < lane && lane == 8 && ! avx;     // SSE2 has no `psraq`
            vector_step load{ "load", count, -1, -1, constant, base, sgn && ! flips };
            load.size = own;
            if( own < lane && ! load.sign && ! avx ) load.b = repeated(0);
            load.dst = count++;
            steps.push_back(load);
            reads[static_cast<std::size_t>(base)].push_back(constant);
            int at_lane = load.dst;
            if( flips ) {                                               // the sign, from 32 bits: (x ^ 2^31) - 2^31
                const int flip = repeated(std::uint64_t(1) << 31);
                at_lane = op("psubq", op("pxor", at_lane, flip), flip);
            }
            n = { at_lane, own, sgn, sgn ? std::nullopt : std::optional<Big>(top(own, false)) };
            if( is_float(d->type) ) n = Node{ at_lane, lane, false, std::nullopt, false, true };
        }
        else if( auto* c = std::get_if<cast_op>(ins) ) {
            if(! number(c->from) || (! number(c->to) && ! decimals(c->to)) ) fail();
            Node x = operand(Operand{ c->src, false }, c->from, at);
            if( is_float(c->to) ) {                                     // from a lane that has all of it, with its sign
                if( lane != 4 || x.clamped || (x.most ? *x.most > top(4, true) : x.size > 4) ) fail();
                return made[name] = Node{ op("cvtdq2ps", x.at), lane, false, std::nullopt, false, true };
            }
            n = wrapped(x.at, size_of(c->to), is_signed(c->to), x.most, x.clamped);
        }
        else if( auto* b = std::get_if<binary_op>(ins) ) n = binary(*b, at);
        else if( auto* z = std::get_if<select_op>(ins) ) n = chosen(*z, at);
        else fail();
        return made[name] = n;
    }

    // All the bits of the lanes where it's true, or where it's false (the second one says).
    std::pair<int, bool> compared(const std::string& o, const Node& x, const Node& y, std::size_t size, bool sgn) {
        if( (lane == 8 && ! avx) || (! whole(x) && ! x.clamped) || (! whole(y) && ! y.clamped) ) fail();
        if( o == "eq" || o == "ne" ) return { op("pcmpeq" + suffix(), x.at, y.at), o == "ne" };
        if( o[0] == 'f' ) fail();
        int p = x.at, q = y.at;
        const Big half = top(lane, true);
        const bool small = x.most && y.most && *x.most <= half && *y.most <= half;
        const bool as_signed = sgn && size <= lane;
        if(! small && ! as_signed ) {
            const int flip = repeated(std::uint64_t(1) << (8 * lane - 1));
            p = op("pxor", p, flip);
            q = op("pxor", q, flip);
        }
        const std::string order = o.substr(1);
        const bool swap = order == "lt" || order == "ge";           // the only one there is: greater
        const int more = op("pcmpgt" + suffix(), swap ? q : p, swap ? p : q);
        return { more, order == "ge" || order == "le" };
    }

    // test ? a : b, in every lane
    Node chosen(const select_op& z, std::size_t at) {
        std::string r = s.root(z.cond);
        std::size_t test_at = at;
        auto* made_by = maker(r, test_at);
        auto* b = made_by ? std::get_if<binary_op>(made_by) : nullptr;
        if(! b || ! is_comparison_op(b->op) || ! number(b->operand) || ! number(z.type) ) fail();
        const Node p = operand(b->a, b->operand, test_at), q = operand(b->b, b->operand, test_at);
        if( p.clamped || q.clamped ) fail();
        const auto [mask, inverted] = compared(b->op, p, q, size_of(b->operand), is_signed(b->operand));
        const Node x = operand(z.a, z.type, at), y = operand(z.b, z.type, at);
        if( x.clamped || y.clamped || (size_of(z.type) > lane && (! whole(x) || ! whole(y))) ) fail();
        const int yes = inverted ? y.at : x.at, no = inverted ? x.at : y.at;
        std::optional<Big> most;
        if( x.most && y.most ) most = std::max(*x.most, *y.most);
        return { op("por", op("pand", mask, yes), op("pandn", mask, no)), size_of(z.type), is_signed(z.type), most };
    }

    // the lanes where the guard lets the store happen
    int allowed() {
        std::string r = s.root(guard->cond);
        std::size_t at = guard_at;
        auto* made = maker(r, at);
        auto* b = made ? std::get_if<binary_op>(made) : nullptr;
        if(! b || ! is_comparison_op(b->op) || ! number(b->operand) ) fail();
        const Node x = operand(b->a, b->operand, at), y = operand(b->b, b->operand, at);
        if( x.clamped || y.clamped ) fail();
        auto [mask, inverted] = compared(b->op, x, y, size_of(b->operand), is_signed(b->operand));
        if( inverted != guard->nonzero ) mask = op("pandn", mask, repeated(~std::uint64_t(0)));
        return mask;
    }

    Node binary(const binary_op& b, std::size_t at) {
        if( is_float(b.operand) ) {
            const bool known = b.op == "fadd" || b.op == "fsub" || b.op == "fmul" || b.op == "fdiv";
            if(! known || b.result.kind != b.operand.kind ) fail();
            const Node x = operand(b.a, b.operand, at), y = operand(b.b, b.operand, at);
            return { op(b.op.substr(1) + (lane == 8 ? "pd" : "ps"), x.at, y.at), lane, false, std::nullopt, false, true };
        }
        if(! number(b.operand) || ! number(b.result) ) fail();
        const std::size_t size = size_of(b.operand);
        const bool sgn = is_signed(b.operand);
        const std::string& o = b.op;
        const Node x = operand(b.a, b.operand, at);

        long long bits = 0;
        const bool shift = o == "shl" || o == "shr" || o == "sar";
        if( shift || (o == "mul" && decimal(b.b, bits) && bits > 0 && (bits & (bits - 1)) == 0) ) {
            if(! decimal(b.b, bits) || size_of(b.result) != size || x.clamped ) fail();
            if(! shift ) bits = __builtin_ctzll(static_cast<unsigned long long>(bits));
            if( bits >= static_cast<long long>(8 * size) ) fail();
            if( bits == 0 ) return x;
            if( o == "shl" || o == "mul" ) {
                std::optional<Big> most;
                if( x.most ) most = *x.most << bits;
                if( bits >= static_cast<long long>(8 * lane) ) return wrapped(repeated(0), size, sgn, most);
                int r = lane == 1 ? op("psllw", x.at, -1, bits) : op("psll" + suffix(), x.at, -1, bits);
                if( lane == 1 ) r = op("pand", r, repeated((0xFFu << bits) & 0xFF));
                return wrapped(r, size, sgn, most);
            }
            if(! whole(x) || (o == "shr" && sgn) || (o == "sar" && ! sgn && *x.most > top(size, true)) ) fail();
            const bool negative = ! x.most;                 // it can be: the sign goes in
            if( negative && (lane == 1 || lane == 8) ) fail();
            if( bits >= static_cast<long long>(8 * lane) ) {
                if( negative ) fail();
                return { repeated(0), size, sgn, Big(0) };
            }
            int r = op((negative ? "psra" : "psrl") + (lane == 1 ? std::string("w") : suffix()), x.at, -1, bits);
            if( lane == 1 ) r = op("pand", r, repeated(0xFFu >> bits));
            if( negative ) return { r, size, sgn, std::nullopt };
            return { r, size, sgn, *x.most >> bits };
        }

        if( o == "mul" && lane >= 4 && decimal(b.b, bits) && __builtin_popcountll(static_cast<unsigned long long>(bits)) == 2 && ! x.clamped ) {     // x * 5 = (x << 2) + x
            auto shifted = [&](int by) { return by ? op("psll" + suffix(), x.at, -1, by) : x.at; };
            const int low = __builtin_ctzll(static_cast<unsigned long long>(bits)), high = 63 - __builtin_clzll(static_cast<unsigned long long>(bits));
            if( high >= static_cast<int>(8 * std::min(size, lane)) ) fail();
            std::optional<Big> most;
            if( x.most && *x.most <= (Big(1) << 64) ) most = *x.most * Big(bits);
            return wrapped(op("padd" + suffix(), shifted(high), shifted(low)), size, sgn, most);
        }

        const Node y = operand(b.b, b.operand, at);
        const bool clamped = x.clamped || y.clamped;
        if( clamped && is_comparison_op(o) ) {          // the other one has to be smaller than what they stop at
            const Node& exact = x.clamped ? y : x;
            if( exact.clamped || ! exact.most || *exact.most >= top(lane, false) ) fail();
        }
        if( is_comparison_op(o) ) {
            const auto [same, inverted] = compared(o, x, y, size, sgn);
            return { op(inverted ? "pandn" : "pand", same, repeated(1)), size_of(b.result), false, Big(1) };
        }

        if( size_of(b.result) != size ) fail();
        std::optional<Big> most;
        const bool both = x.most && y.most;
        if( o == "add" ) {
            if( both ) most = *x.most + *y.most;
            if( saturate && lane <= 2 && both && (clamped || *most > top(lane, false)) ) {
                if( (! x.clamped && ! whole(x)) || (! y.clamped && ! whole(y)) ) fail();
                return wrapped(op("paddus" + suffix(), x.at, y.at), size, sgn, most, true);
            }
            if( clamped ) fail();
            return wrapped(op("padd" + suffix(), x.at, y.at), size, sgn, most);
        }
        if( clamped && o != "or" ) fail();
        if( o == "sub" ) return wrapped(op("psub" + suffix(), x.at, y.at), size, sgn, most);
        if( o == "mul" ) {
            if( lane == 1 || (lane > 2 && ! avx) ) fail();
            if( lane == 4 ) return wrapped(op("pmulld", x.at, y.at), size, sgn, std::nullopt);
            if( lane == 8 ) {                                   // from products of 32 bits
                const int low = op("pmuludq", x.at, y.at);
                const Big word = (Big(1) << 32) - 1;
                const bool xs = x.most && *x.most <= word, ys = y.most && *y.most <= word;
                if( xs && ys ) return wrapped(low, size, sgn, *x.most * *y.most);
                int high = -1;
                if(! xs ) high = op("pmuludq", op("psrlq", x.at, -1, 32), y.at);
                if(! ys ) {
                    const int other = op("pmuludq", op("psrlq", y.at, -1, 32), x.at);
                    high = high < 0 ? other : op("paddq", high, other);
                }
                return wrapped(op("paddq", low, op("psllq", high, -1, 32)), size, sgn, std::nullopt);
            }
            if( both && *x.most <= top(8, false) && *y.most <= top(8, false) && (*x.most >> 32) == 0 && (*y.most >> 32) == 0 ) most = *x.most * *y.most;
            return wrapped(op("pmullw", x.at, y.at), size, sgn, most);
        }
        if( o == "and" || o == "or" || o == "xor" ) {
            if( o == "and" ) { if( x.most ) most = x.most; if( y.most && (! most || *y.most < *most) ) most = y.most; }
            else if( both ) {
                most = Big(1);
                while( *most <= std::max(*x.most, *y.most) ) most = *most << 1;
                most = *most - 1;
                if( clamped && ((! x.clamped && ! whole(x)) || (! y.clamped && ! whole(y))) ) fail();
            }
            else if( clamped ) fail();
            return { op(o == "and" ? "pand" : o == "or" ? "por" : "pxor", x.at, y.at), size, sgn, most, clamped };
        }
        fail();
    }

    // Real registers: what doesn't change from the last one down, the others from the first one up.
    void assign() {
        std::vector<int> reg(static_cast<std::size_t>(count), -1), last(static_cast<std::size_t>(count), -1);
        int top_one = static_cast<int>(registers);
        for( auto& [at, o] : scalars ) { reg[at] = --top_one; out.scalars.push_back(o); out.scalar_at.push_back(top_one); }
        out.other_total = -1;
        if( total_type ) { out.total_at = --top_one; out.other_total = --top_one; }
        out.iota_at = -1;
        if( iota >= 0 ) { reg[static_cast<std::size_t>(iota)] = --top_one; out.iota_at = top_one; }
        for( auto& [at, v] : numbers ) { reg[at] = --top_one; out.numbers.push_back({ top_one, v }); }
        // the general registers go through the first ones
        if( top_one < 2 || static_cast<int>(registers - out.scalars.size()) - 3 < static_cast<int>(out.bases.size()) + 2 ) fail();
        const std::vector<int> lasting = reg;

        for( std::size_t k = 0; k < steps.size(); k++ ) {
            if( steps[k].a >= 0 ) last[steps[k].a] = static_cast<int>(k);
            if( steps[k].b >= 0 ) last[steps[k].b] = static_cast<int>(k);
        }
        std::vector<bool> busy(static_cast<std::size_t>(top_one), false);
        auto take = [&] {
            for( std::size_t r = 0; r < busy.size(); r++ ) if(! busy[r] ) { busy[r] = true; return static_cast<int>(r); }
            fail();
        };
        auto ends = [&](int v, std::size_t k) { return v >= 0 && lasting[v] < 0 && last[v] == static_cast<int>(k); };
        static const std::unordered_set<std::string> either = { "paddb", "paddw", "paddd", "paddq", "paddusb", "paddusw", "pand", "por", "pxor",
                                                                "pcmpeqb", "pcmpeqw", "pcmpeqd", "pcmpeqq", "pmullw", "pmulld", "pmuludq" };
        for( std::size_t k = 0; k < steps.size(); k++ ) {
            vector_step st = steps[k];
            if( st.a >= 0 && st.b >= 0 && ! ends(st.a, k) && ends(st.b, k) && either.count(st.op) ) std::swap(st.a, st.b);
            const int a = st.a, b = st.b, d = st.dst;
            int to;
            if( ends(a, k) && a != b && st.op != "extreme" ) to = reg[a];     // in its place
            else to = take();
            st.a = a >= 0 ? reg[a] : -1;
            st.b = b >= 0 ? reg[b] : -1;
            st.dst = to;
            for( int v : { a, b } ) if( ends(v, k) && reg[v] != to ) busy[static_cast<std::size_t>(reg[v])] = false;
            if( d >= 0 && last[d] >= 0 ) reg[d] = to;
            else busy[static_cast<std::size_t>(to)] = false;            // nothing reads it
            out.steps.push_back(st);
        }
    }

    bool with_lane(std::size_t bytes, bool clamps, const storep_op* st, bool wide = false) {
        const auto [first_before, first_outside] = std::pair{ before, outside };
        lane = bytes;
        saturate = clamps;
        avx = out.avx2 = wide;
        loaded.clear();
        did.clear();
        steps.clear(); made.clear(); numbers.clear(); scalars.clear(); base_keys.clear(); base_of.clear(); reads.clear(); strides.clear();
        count = 0; iota = -1;
        out.steps.clear(); out.numbers.clear(); out.scalars.clear(); out.scalar_at.clear(); out.bases.clear(); out.overlaps.clear(); out.apart.clear();
        try {
            const long long group = static_cast<long long>((avx ? 32 : 16) / lane * out.size);      // bytes of memory of each turn
            out.twice = true;
            int mask = -1, to = -1;
            long long constant = 0;
            if( guard && ! out.extreme ) {
                mask = allowed();
                for( const auto& step : steps ) if( step.op == "load" ) loaded.push_back({ step.base, step.number });
            }
            if( st ) {
                Node v = operand(st->value, st->type, store_at);
                if( v.clamped ) fail();
                std::tie(to, constant) = place(st->ptr, store_at);
                vector_step end{ guard ? "guard" : "store", -1, v.at, mask, constant, to };
                if( out.size == 1 && lane > 1 && ! (v.most && *v.most <= 255) ) end.a = op("pand", v.at, repeated(255));
                end.dst = count++;                              // a register to pack it in
                steps.push_back(end);
            }
            else {
                Node v = operand(summed, *total_type, sum_at);
                if( v.clamped ) fail();
                if( out.extreme ) {                             // the test is the operation
                    if( lane == 8 && ! out.extreme_signed ) v.at = op("pxor", v.at, repeated(std::uint64_t(1) << 63));
                    if( ! whole(v) ) fail();
                }
                else if( mask >= 0 ) v.at = op("pand", v.at, mask);
                vector_step end{ out.extreme ? "extreme" : "sum", count++, v.at };
                steps.push_back(end);
            }

            // A turn reads all its numbers before it writes. That is only different from one at a time if
            // it reads what the same turn should have written: 0 < store - load < group (going down, the other way)
            for( std::size_t k = 0; k < reads.size() && st; k++ ) {
                if( reads[k].empty() ) continue;
                if( strides[k] != out.size ) {
                    if( out.down ) fail();
                    const auto [low, high] = std::minmax_element(reads[k].begin(), reads[k].end());
                    out.apart.push_back({ static_cast<int>(k), strides[k], *low, *high, constant });
                    continue;
                }
                if( static_cast<int>(k) == to ) {
                    for( long long c : reads[k] ) {
                        const long long after = out.down ? c - constant : constant - c;
                        if( after > 0 && after < group ) fail();
                        out.twice &= ! (constant - c > 0 && constant - c < 2 * group);
                    }
                    continue;
                }
                const auto [low, high] = std::minmax_element(reads[k].begin(), reads[k].end());
                out.overlaps.push_back({ static_cast<int>(k), (out.down ? 1 - group : 1) - constant + *low, (out.down ? -1 : group - 1) - constant + *high });
            }
            out.out = to;

            if( base_of.size() > (out.apart.empty() ? 6 : 4) ) fail();
            for( std::size_t k = 0; k < base_of.size(); k++ ) out.bases.push_back(base(k));
            out.lane = lane;
            assign();
            return true;
        }
        catch( const Fail& ) {
            before = first_before; outside = first_outside;
            return false;
        }
    }

    // `i` changes once, after everything that reads it, and by one
    bool steps_by_one(bool down = false) {
        if(! s.allocs.count(i) || ! s.plain(i) || ! number(s.allocs.at(i)) || size_of(s.allocs.at(i)) != 8 ) return false;
        for( std::size_t w : s.writes[i] )
            if( inside(w) ) { if( step_at ) return false; step_at = w; }
        if(! step_at ) return false;
        long long one = 0;
        const Operand& stepped = std::get<store_op>(in[step_at]).value;
        if( stepped.literal ) return false;
        std::string r = s.root(stepped.text);
        std::size_t next_at = step_at;
        auto* next = std::get_if<binary_op>(maker(r, next_at));
        if(! next || next->op != (down ? "sub" : "add") || size_of(next->operand) != 8 || next->a.literal || s.root(next->a.text) != i
            || ! decimal(next->b, one) || one != 1 ) return false;
        for( std::size_t u : s.reads[i] ) if( inside(u) && u > step_at ) return false;
        return true;
    }

    bool replaced = false;                              // by scan: nothing of the loop is needed anymore

    // A loop that only looks for the place where it stops: see scan_vectors.
    bool scan() {
        if( s.jumps[std::get<label_op>(in[l.first]).name].size() != 1 || ! std::holds_alternative<br_op>(in[l.last]) ) return false;

        struct Exit { const binary_op* test; std::size_t at; bool stays; };     // stays: when the test is true
        std::vector<Exit> exits;
        const store_op* step = nullptr;
        std::string leave;
        replaced = true;
        for( std::size_t k = l.first + 1; k < l.last; k++ ) {
            if( auto* b = std::get_if<branch_op>(&in[k]) ) {
                auto to = s.labels.find(b->target);
                std::string r = s.root(b->cond);
                std::size_t at = k;
                auto* made = maker(r, at);
                auto* test = made ? std::get_if<binary_op>(made) : nullptr;
                if( step || ! test || to == s.labels.end() || (to->second >= l.first && to->second <= l.last) || exits.size() == 4 ) return false;
                exits.push_back({ test, at, ! b->nonzero });
                replaced &= leave.empty() || leave == b->target;
                leave = b->target;
            }
            else if( auto* st = std::get_if<store_op>(&in[k]) ) { if( step ) return false; step = st; }
            else if( ! std::holds_alternative<binary_op>(in[k]) && ! std::holds_alternative<cast_op>(in[k]) && ! std::holds_alternative<load_op>(in[k])
                  && ! (std::holds_alternative<deref_op>(in[k]) && ! opaque(in[k])) ) return false;
        }
        if(! step ) return false;
        i = s.root(step->target);
        if(! steps_by_one() ) return false;
        std::unordered_set<std::string> own;
        for( std::size_t k = l.first; k <= l.last; k++ ) each_name(in[k], [&](std::string& d) { own.insert(d); }, [](std::string&) {});
        for( std::size_t k = 0; k < in.size() && replaced; k++ )
            if( k < l.first || k > l.last ) each_name(in[k], [](std::string&) {}, [&](std::string& u) { replaced &= ! own.count(u); });

        vscan_op found;
        Operand end;
        const binary_op* bound = nullptr;
        std::vector<std::pair<int, long long>> places;          // of each pointer: base and constant
        out.size = 0;
        const auto first_before = before;
        try {
            struct Side { int pointer = -1; long long number = 0; std::vector<morgana_type> path; };
            auto side = [&](const Operand& o, std::size_t at) {
                Side x;
                if( o.literal ) { if(! decimal(o, x.number) ) fail(); return x; }
                std::string r = s.root(o.text);
                for( int depth = 0; depth < 6; depth++ ) {
                    auto* ins = maker(r, at);
                    if(! ins ) fail();
                    if( auto* c = std::get_if<cast_op>(ins) ) {         // different numbers stay different
                        if(! number(c->from) || ! number(c->to) || size_of(c->to) < size_of(c->from) ) fail();
                        x.path.push_back(c->to.kind);
                        r = s.root(c->src);
                        continue;
                    }
                    auto* d = std::get_if<deref_op>(ins);
                    if(! d || d->forced || d->via_lea || ! number(d->type) || size_of(d->type) > 4 ) fail();
                    if( out.size && out.size != size_of(d->type) ) fail();
                    out.size = size_of(d->type);
                    x.path.push_back(d->type.kind);
                    const auto at_memory = place(d->src, at);
                    const auto k = static_cast<std::size_t>(std::find(places.begin(), places.end(), at_memory) - places.begin());
                    if( k == places.size() ) places.push_back(at_memory);
                    if( places.size() > 2 ) fail();
                    x.pointer = static_cast<int>(k);
                    return x;
                }
                fail();
            };
            for( const auto& e : exits ) {
                const std::string& o = e.test->op;
                if( (o == "ult" || o == "slt") && e.stays && ! bound && ! e.test->a.literal && s.root(e.test->a.text) == i && size_of(e.test->operand) == 8 ) {
                    bound = e.test;
                    end = bound->b;
                    if(! end.literal ) end.text = fixed(end, e.at);
                    if(! end.literal && end.text.empty() ) return false;
                    continue;
                }
                if( (o != "eq" && o != "ne") || ! number(e.test->operand) ) fail();
                Side x = side(e.test->a, e.at), y = side(e.test->b, e.at);
                if( x.pointer < 0 ) std::swap(x, y);
                if( x.pointer < 0 ) fail();
                if( y.pointer < 0 ) {
                    bool sgn = false;
                    for( auto kind : x.path ) sgn |= is_signed(make_ty(kind));
                    if( Big(y.number) > top(out.size, sgn) ) fail();
                }
                else if( x.path != y.path ) fail();
                found.tests.push_back({ x.pointer, y.pointer, static_cast<std::uint64_t>(y.number), (o == "eq") == e.stays });
            }
            if( found.tests.empty() ) fail();

            const Ty w = make_ty(morgana_type::mu64);
            const Operand now{ i, false };
            auto name = [&](const char* n) { return n + tag; };
            auto number_of = [](long long v) { return Operand{ std::to_string(v), true }; };
            if( bound ) {
                before.push_back(binary_op{ name("some"), bound->op, bound->operand, bound->result, now, end });
                before.push_back(branch_op{ name("some"), replaced ? leave : name("Lscan"), false });
                before.push_back(binary_op{ name("left"), "sub", w, w, end, now });
                before.push_back(binary_op{ name("bytes"), "mul", w, w, Operand{ name("left"), false }, number_of(static_cast<long long>(out.size)) });
                found.bounded = true;
                found.limit   = Operand{ name("bytes"), false };
            }
            before.push_back(binary_op{ name("scaled"), "mul", w, w, now, number_of(static_cast<long long>(out.size)) });
            Operand shared;
            for( std::size_t k = 0; k < places.size(); k++ ) {
                const std::string at = std::to_string(k) + tag;
                before.push_back(binary_op{ "first" + at, "add", w, w, k && places[k].first == places[0].first ? shared : (shared = base(static_cast<std::size_t>(places[k].first))), Operand{ name("scaled"), false } });
                const long long more = places[k].second;
                if( more ) before.push_back(binary_op{ "moved" + at, more < 0 ? "sub" : "add", w, w, Operand{ "first" + at, false }, number_of(more < 0 ? -more : more) });
                found.pointers.push_back(Operand{ (more ? "moved" : "first") + at, false });
            }
            found.dst  = name("found");
            found.type = s.allocs.at(i);
            found.size = out.size;
            before.push_back(found);
            before.push_back(binary_op{ name("next"), "add", found.type, found.type, now, Operand{ found.dst, false } });
            before.push_back(store_op{ i, Operand{ name("next"), false } });
            if( replaced )   before.push_back(br_op{ leave });
            else if( bound ) before.push_back(label_op{ name("Lscan") });
            return true;
        }
        catch( const Fail& ) { before = first_before; return false; }
    }

    // The address `k` for the present value of `i`, moved by `more`, made here.
    std::string pointer(int k, long long more, const std::string& name) {
        const Ty w = make_ty(morgana_type::mu64);
        const Operand sum = base(static_cast<std::size_t>(k));
        before.push_back(binary_op{ "scaled_" + name, "mul", w, w, Operand{ i, false }, Operand{ std::to_string(out.size), true } });
        before.push_back(binary_op{ "sum_" + name, "add", w, w, sum, Operand{ "scaled_" + name, false } });
        before.push_back(binary_op{ name, more < 0 ? "sub" : "add", w, w, Operand{ "sum_" + name, false }, Operand{ std::to_string(more < 0 ? -more : more), true } });
        return name;
    }

    // while j > n && a[j - 1] > x { a[j] = a[j - 1]; j -= 1; }
    bool shift() {
        if( s.jumps[std::get<label_op>(in[l.first]).name].size() != 1 || ! std::holds_alternative<br_op>(in[l.last]) ) return false;
        const binary_op *bound = nullptr, *test = nullptr;
        const storep_op* write = nullptr;
        std::size_t bound_at = 0, value_at = 0;
        for( std::size_t k = l.first + 1; k < l.last; k++ ) {
            if( auto* b = std::get_if<branch_op>(&in[k]) ) {
                auto to = s.labels.find(b->target);
                std::string r = s.root(b->cond);
                std::size_t at = k;
                auto* made = maker(r, at);
                auto* t = made ? std::get_if<binary_op>(made) : nullptr;
                if(! t || b->nonzero || write || test || to == s.labels.end() || (to->second >= l.first && to->second <= l.last) ) return false;
                if(! bound ) { bound = t; bound_at = at; } else { test = t; value_at = at; }
            }
            else if( auto* w = std::get_if<storep_op>(&in[k]) ) {
                if( write || ! test || w->forced || w->via_lea ) return false;
                write = w; store_at = k;
            }
            else if( auto* st = std::get_if<store_op>(&in[k]) ) {
                const std::string x = s.root(st->target);
                if(! s.plain(x) || (i.empty() ? false : x == i) ) { if( step_at ) return false; }
            }
            else if( ! std::holds_alternative<binary_op>(in[k]) && ! std::holds_alternative<cast_op>(in[k]) && ! std::holds_alternative<load_op>(in[k])
                  && ! (std::holds_alternative<deref_op>(in[k]) && ! opaque(in[k])) ) return false;
        }
        if(! bound || ! test || ! write || (bound->op != "ugt" && bound->op != "sgt") || bound->a.literal || size_of(bound->operand) != 8 ) return false;
        i = s.root(bound->a.text);
        if(! steps_by_one(true) || step_at < store_at || ! number(write->type) || write->value.literal ) return false;
        for( std::size_t k = l.first + 1; k < l.last; k++ )             // only the index is written
            if( std::holds_alternative<store_op>(in[k]) && k != step_at ) return false;
        for( std::size_t k = l.first; k <= l.last; k++ ) {
            bool ok = true;
            each_name(in[k], [&](std::string& n) { for( std::size_t u : s.uses[n] ) ok &= inside(u); }, [](std::string&) {});
            if(! ok ) return false;
        }
        out.size = size_of(write->type);
        if( out.size != 4 && out.size != 8 ) return false;
        const auto first_before = before;
        try {
            auto memory = [&](const Operand& o, std::size_t at) -> const deref_op* {
                if( o.literal ) return nullptr;
                std::string r = s.root(o.text);
                auto* made = maker(r, at);
                auto* d = made ? std::get_if<deref_op>(made) : nullptr;
                if( d && (d->forced || d->via_lea || d->type.kind != write->type.kind) ) fail();
                return d;
            };
            auto* moved = memory(write->value, store_at);
            const bool left = memory(test->a, value_at) != nullptr;
            const deref_op* seen = memory(left ? test->a : test->b, value_at);
            if(! moved || ! seen || test->operand.kind != write->type.kind ) fail();
            std::string order = test->op;
            if(! left ) order = order[0] + std::string(order.substr(1) == "lt" ? "gt" : order.substr(1) == "gt" ? "lt" : order.substr(1) == "le" ? "ge" : "le");
            if( test->op == "eq" || test->op == "ne" || (order.substr(1) != "gt" && order.substr(1) != "lt") ) fail();
            const Operand limit = left ? test->b : test->a;
            if( limit.literal || ! s.fixed_in(limit, l) || s.types.at(s.root(limit.text)).kind != write->type.kind ) fail();
            const auto a = place(seen->src, value_at), b = place(moved->src, store_at), c = place(write->ptr, store_at);
            const long long size = static_cast<long long>(out.size);
            if( a != b || c.first != a.first || c.second - a.second != size ) fail();

            const Ty w = make_ty(morgana_type::mu64);
            Operand end = bound->b;
            if(! end.literal ) { end.text = fixed(end, bound_at); if( end.text.empty() ) fail(); }
            const Operand now{ i, false };
            before.push_back(binary_op{ "some" + tag, bound->op, bound->operand, bound->result, now, end });
            before.push_back(branch_op{ "some" + tag, "Lshift" + tag, false });
            before.push_back(binary_op{ "count" + tag, "sub", w, w, now, end });
            const std::string from = pointer(a.first, a.second, "from" + tag);
            before.push_back(vshift_op{ "moved" + tag, s.allocs.at(i), Operand{ from, false }, Operand{ "count" + tag, false }, Operand{ s.root(limit.text), false }, order, out.size });
            before.push_back(binary_op{ "next" + tag, "sub", s.allocs.at(i), s.allocs.at(i), now, Operand{ "moved" + tag, false } });
            before.push_back(store_op{ i, Operand{ "next" + tag, false } });
            before.push_back(label_op{ "Lshift" + tag });
            return true;
        }
        catch( const Fail& ) { before = first_before; return false; }
    }

    // ───────────── tables ─────────────
    // See carry_rows. Every way through the body is followed, with what each variable has in it, and where two of
    // them meet there is a select.
    struct State { std::unordered_map<std::string, Operand> has; Operand cell, to; bool stored = false; };
    bool flat = false;                                  // see flatten: every way stores once, in the same place
    struct Test { std::string op; Ty operand, result; Operand a, b; };
    std::unordered_map<std::string, Test> tests;
    std::unordered_map<std::string, binary_op> sums;
    std::map<std::pair<int, long long>, std::pair<Operand, morgana_type>> known;     // read in every turn
    std::pair<int, long long> cell_at{ -1, 0 };
    std::string carried;
    Code body;
    int fresh = 0;
    bool used_carried = false;
    int merged = 0;

    std::string new_name() { return "row" + std::to_string(fresh++) + tag; }

    Operand look(const State& st, const Operand& o) {
        if( o.literal ) return o;
        const std::string r = s.root(o.text);
        if( auto h = st.has.find(r); h != st.has.end() ) return h->second;
        for( std::size_t d : s.defs[r] ) if( inside(d) && ! s.allocs.count(r) ) fail();     // made in another way
        if(! s.plain(r) || (s.allocs.count(r) && inside(s.defs[r].front())) ) fail();
        return Operand{ r, false };
    }
    // The variables don't change before the end of the turn, so the same operation always gives the same: what comes
    // after an `if` is followed twice, and it's done once.
    std::unordered_map<std::string, std::string> again;
    static std::string kinds(const Ty& a, const Ty& b) { return ":" + std::to_string(static_cast<int>(a.kind)) + ":" + std::to_string(static_cast<int>(b.kind)) + " "; }
    static bool equal(const Operand& a, const Operand& b) { return a.literal == b.literal && a.text == b.text; }

    static bool whole_number(const Ty& t) { return scalar(t) && ! is_float(t) && ! is_wide(t); }      // an address too
    State follow(std::size_t k, State st, int depth) {
        for( std::size_t steps_done = 0; ; k++ ) {
            if( k >= l.last ) return st;
            if( body.size() > 60 || ++steps_done > 120 || depth > 3 ) fail();
            const Instruction& it = in[k];
            if( std::holds_alternative<label_op>(it) || std::holds_alternative<alloc_op>(it) || std::holds_alternative<load_op>(it) || std::holds_alternative<std::monostate>(it) ) continue;
            if( auto* b = std::get_if<br_op>(&it) ) {
                auto to = s.labels.find(b->target);
                if( to == s.labels.end() || to->second <= k || to->second > l.last ) fail();
                k = to->second;
            }
            else if( auto* b = std::get_if<binary_op>(&it) ) {
                binary_op copy = *b;
                if(! whole_number(b->operand) || ! whole_number(b->result) || b->op == "udiv" || b->op == "urem" || b->op == "sdiv" || b->op == "srem" ) fail();
                copy.a = look(st, b->a); copy.b = look(st, b->b);
                std::string& same = again[b->op + kinds(b->operand, b->result) + (copy.a.literal ? "#" : "") + copy.a.text + " " + (copy.b.literal ? "#" : "") + copy.b.text];
                if(! same.empty() ) { st.has[b->dst] = Operand{ same, false }; continue; }
                same = copy.dst = new_name();
                if( b->op == "add" && b->operand.kind == b->result.kind ) sums.emplace(copy.dst, copy);
                if( is_comparison_op(b->op) ) tests.emplace(copy.dst, Test{ b->op, b->operand, b->result, copy.a, copy.b });
                st.has[b->dst] = Operand{ copy.dst, false };
                body.push_back(copy);
            }
            else if( auto* c = std::get_if<cast_op>(&it) ) {
                const Operand from = look(st, Operand{ c->src, false });
                if( from.literal || ! whole_number(c->from) || ! whole_number(c->to) ) fail();
                std::string& same = again["cast" + kinds(c->to, c->from) + from.text];
                if( same.empty() ) { same = new_name(); body.push_back(cast_op{ same, c->to, c->from, from.text }); }
                st.has[c->dst] = Operand{ same, false };
            }
            else if( auto* w = std::get_if<store_op>(&it) ) {
                const std::string x = s.root(w->target);
                if(! s.plain(x) || ! s.allocs.count(x) || ! whole_number(s.allocs.at(x)) ) fail();
                const Operand v = look(st, w->value);
                if(! v.literal ) {                                      // the same number in the variable
                    const Operand from{ s.root(w->value.text), false };
                    auto t = s.types.find(from.text);
                    if( t == s.types.end() || size_of(t->second) != size_of(s.allocs.at(x)) || is_signed(t->second) != is_signed(s.allocs.at(x)) ) fail();
                }
                else if(! literal_fits(v, size_of(s.allocs.at(x))) ) fail();
                st.has[x] = v;
            }
            else if( auto* d = std::get_if<deref_op>(&it) ) {
                if( d->forced || d->via_lea || ! number(d->type) ) fail();
                Operand v;
                const auto size = out.size;
                std::optional<std::pair<int, long long>> at;
                if( size_of(d->type) == size ) at = where(d->src, k);
                if( at && *at == cell_at && st.cell.text.size() ) v = st.cell;
                else if( at && at->first == cell_at.first && at->second == cell_at.second - static_cast<long long>(size) && d->type.kind == cell_type->kind ) {
                    v = Operand{ carried, false };
                    used_carried = true;
                }
                else if( auto have = at ? known.find(*at) : known.end(); at && have != known.end() && have->second.second == d->type.kind ) v = have->second.first;
                else {
                    if( depth || st.stored ) fail();                    // it may not be there; or may have been written
                    Operand from = look(st, Operand{ d->src, false });
                    if( from.literal ) fail();
                    if( at && *at == cell_at ) from.text = "cell_is" + tag;
                    v = Operand{ new_name(), false };
                    body.push_back(deref_op{ v.text, d->type, from.text, false });
                    if( at ) known[*at] = { v, d->type.kind };
                }
                if( at && *at == cell_at && ! st.cell.text.size() ) {
                    if( d->type.kind != cell_type->kind ) fail();
                    st.cell = first_cell = v;
                }
                st.has[d->dst] = v;
            }
            else if( auto* w = std::get_if<storep_op>(&it) ) {
                if( flat ) {
                    if( st.stored ) fail();
                    st.to = look(st, Operand{ w->ptr, false });
                }
                else if( st.cell.text.empty() ) fail();                 // the turn has to read it first
                st.cell = look(st, w->value);
                if( st.cell.literal && ! literal_fits(st.cell, out.size) ) fail();
                st.stored = true;
            }
            else if( auto* b = std::get_if<branch_op>(&it) ) {
                auto to = s.labels.find(b->target);
                const Operand cond = look(st, Operand{ b->cond, false });
                auto test = tests.find(cond.text);
                if( cond.literal || test == tests.end() || to == s.labels.end() || to->second <= k || to->second > l.last ) fail();
                const Test t = test->second;
                State there = follow(to->second, st, depth + 1), here = follow(k + 1, st, depth + 1);
                State& yes = b->nonzero ? there : here;                 // when the test is true
                State& no  = b->nonzero ? here : there;
                merged++;
                std::function<Operand(const Operand&, const Operand&, const Ty&)> choose = [&](const Operand& a, const Operand& c, const Ty& type) {
                    if( equal(a, c) ) return a;
                    // t + p or t + q: t + (p or q), and t + p or t: t + (p or 0)
                    if( flat && ! a.literal && ! c.literal ) {
                        auto p = sums.find(a.text), q = sums.find(c.text);
                        const bool one = p != sums.end(), two = q != sums.end();
                        auto joined = [&](const binary_op& like, const Operand& x, const Operand& y) {
                            binary_op sum = like;
                            sum.b = choose(x, y, type);
                            sum.dst = new_name();
                            sums.emplace(sum.dst, sum);
                            body.push_back(sum);
                            return Operand{ sum.dst, false };
                        };
                        const Operand zero{ "0", true };
                        if( one && two && equal(p->second.a, q->second.a) && p->second.operand.kind == type.kind && q->second.operand.kind == type.kind ) { const binary_op like = p->second; const Operand y = q->second.b; return joined(like, like.b, y); }
                        if( one && equal(p->second.a, c) && p->second.operand.kind == type.kind ) { const binary_op like = p->second; return joined(like, like.b, zero); }
                        if( two && equal(q->second.a, a) && q->second.operand.kind == type.kind ) { const binary_op like = q->second; return joined(like, zero, like.b); }
                    }
                    const std::string flag = new_name(), dst = new_name();
                    body.push_back(binary_op{ flag, t.op, t.operand, t.result, t.a, t.b });
                    body.push_back(select_op{ dst, type, flag, a, c });
                    return Operand{ dst, false };
                };
                State both;
                both.stored = yes.stored || no.stored;
                if( flat && (yes.stored != no.stored || ! equal(yes.to, no.to)) ) fail();
                both.to = yes.to;
                if( cell_type && (yes.cell.text.size() || no.cell.text.size()) ) both.cell = choose(yes.cell, no.cell, *cell_type);
                for( auto& [x, a] : yes.has ) {
                    if(! s.allocs.count(x) ) continue;
                    auto other = no.has.find(x);
                    if( other == no.has.end() && inside(s.defs[x].front()) ) continue;
                    both.has[x] = choose(a, other == no.has.end() ? Operand{ x, false } : other->second, s.allocs.at(x));
                }
                for( auto& [x, c] : no.has )
                    if( s.allocs.count(x) && ! yes.has.count(x) && ! inside(s.defs[x].front()) ) both.has[x] = choose(Operand{ x, false }, c, s.allocs.at(x));
                return both;
            }
            else fail();
        }
    }
    Operand first_cell;
    const Ty* cell_type = nullptr;
    std::optional<std::pair<int, long long>> where(const std::string& p, std::size_t at) {
        const auto keep = before; const auto keep_outside = outside;
        try { return place(p, at); }
        catch( const Fail& ) { before = keep; outside = keep_outside; return std::nullopt; }
    }

    // The same loop without jumps, if it can be: what `run` looks at when it can't with this one.
    //     while i < n { if a[i] < 0 { b[i] = 0; } else { b[i] = a[i]; } i++; }   ->   while i < n { b[i] = a[i] < 0 ? 0 : a[i]; i++; }
    std::optional<Code> flatten(const std::string& top) {
        if( s.jumps[std::get<label_op>(in[l.first]).name].size() != 1 || ! std::holds_alternative<br_op>(in[l.last]) ) return std::nullopt;
        std::size_t at = l.first + 1;
        while( at < l.last && std::holds_alternative<load_op>(in[at]) ) at++;
        auto* test  = std::get_if<binary_op>(&in[at]);
        auto* leave = std::get_if<branch_op>(&in[at + 1]);
        if(! test || ! leave || leave->nonzero || leave->cond != test->dst || test->a.literal || (test->op != "ult" && test->op != "slt") || size_of(test->operand) != 8 ) return std::nullopt;
        auto to = s.labels.find(leave->target);
        if( to == s.labels.end() || (to->second >= l.first && to->second <= l.last) ) return std::nullopt;
        i = s.root(test->a.text);
        const storep_op* store = nullptr;
        bool jumps = false;
        for( std::size_t k = at + 2; k < l.last; k++ ) {
            jumps |= std::holds_alternative<branch_op>(in[k]);
            if( auto* w = std::get_if<storep_op>(&in[k]) ) {
                if( w->forced || w->via_lea || ! number(w->type) || (store && w->type.kind != store->type.kind) ) return std::nullopt;
                store = w;
            }
        }
        if(! jumps || l.last - l.first > 90 || ! steps_by_one() ) return std::nullopt;
        for( std::size_t k = l.first; k < l.last && ! store && ! out.size; k++ ) if( auto* d = std::get_if<deref_op>(&in[k]) ) out.size = size_of(d->type);
        if( store ) { out.size = size_of(store->type); cell_type = &store->type; }
        if(! out.size ) return std::nullopt;
        flat = true;
        try {
            const State end = follow(at + 2, State{}, 0);
            if( store ? (! end.stored || end.to.literal || end.to.text.empty()) : end.stored ) return std::nullopt;
            std::string total;                                  // without a store: the variable that sums
            for( const auto& [x, v] : end.has ) {
                if( x == i || ! s.allocs.count(x) || inside(s.defs[x].front()) || equal(v, Operand{ x, false }) ) continue;
                if( store || ! total.empty() || v.literal ) return std::nullopt;
                total = x;
            }
            if(! store && total.empty() ) return std::nullopt;
            Code made{ label_op{ top }, *test, *leave };
            std::get<binary_op>(made[1]).dst = std::get<branch_op>(made[2]).cond = "more" + tag;
            for( Operand* o : { &std::get<binary_op>(made[1]).a, &std::get<binary_op>(made[1]).b } ) if(! o->literal ) o->text = s.root(o->text);
            if( const Operand& b = std::get<binary_op>(made[1]).b; ! b.literal && ! s.fixed_in(b, l) ) return std::nullopt;
            for( auto& b : body ) made.push_back(std::move(b));
            if( store ) made.push_back(storep_op{ *cell_type, end.to.text, false, end.cell });
            else        made.push_back(store_op{ total, end.has.at(total) });
            made.push_back(binary_op{ "step" + tag, "add", s.allocs.at(i), s.allocs.at(i), Operand{ i, false }, Operand{ "1", true } });
            made.push_back(store_op{ i, Operand{ "step" + tag, false } });
            made.push_back(br_op{ top });

            std::unordered_set<std::string> wanted;             // what was joined into something else isn't used
            Code used;
            for( std::size_t k = made.size(); k-- > 0; ) {
                std::string dst;
                each_name(made[k], [&](std::string& d) { dst = d; }, [](std::string&) {});
                if(! dst.empty() && ! wanted.count(dst) ) continue;
                each_name(made[k], [](std::string&) {}, [&](std::string& u) { wanted.insert(u); });
                used.push_back(std::move(made[k]));
            }
            std::reverse(used.begin(), used.end());
            return used;
        }
        catch( const Fail& ) { return std::nullopt; }
    }

    // while i + 3 <= n { a[i] = f(b[i]); a[i + 1] = f(b[i + 1]); a[i + 2] = f(b[i + 2]); i += 3; }   ->   one number in each turn
    struct Rolled { Code before, loop, after; };
    std::optional<Rolled> reroll(const std::string& top) {
        if( s.jumps[std::get<label_op>(in[l.first]).name].size() != 1 || ! std::holds_alternative<br_op>(in[l.last]) ) return std::nullopt;
        const binary_op* test = nullptr;
        std::vector<std::size_t> stores;
        for( std::size_t k = l.first + 1; k < l.last; k++ ) {
            if( auto* b = std::get_if<branch_op>(&in[k]) ) {
                std::string r = s.root(b->cond);
                std::size_t at = k;
                auto* made_by = maker(r, at);
                if( test || b->nonzero || ! made_by || ! stores.empty() ) return std::nullopt;
                test = std::get_if<binary_op>(made_by);
                if(! test ) return std::nullopt;
            }
            else if( auto* w = std::get_if<storep_op>(&in[k]) ) {
                if( w->forced || w->via_lea || (! number(w->type) && ! is_float(w->type)) || size_of(w->type) < 4 ) return std::nullopt;
                stores.push_back(k);
            }
            else if( ! std::holds_alternative<binary_op>(in[k]) && ! std::holds_alternative<cast_op>(in[k]) && ! std::holds_alternative<load_op>(in[k])
                  && ! std::holds_alternative<store_op>(in[k]) && ! std::holds_alternative<alloc_op>(in[k])
                  && ! (std::holds_alternative<deref_op>(in[k]) && ! opaque(in[k])) ) return std::nullopt;
        }
        const long long c = static_cast<long long>(stores.size());
        if(! test || c < 2 || c > 8 || (test->op != "ult" && test->op != "ule") || test->a.literal || size_of(test->operand) != 8 ) return std::nullopt;
        const Ty type = std::get<storep_op>(in[stores[0]]).type;
        for( std::size_t k : stores ) if( std::get<storep_op>(in[k]).type.kind != type.kind ) return std::nullopt;
        out.size = lane = size_of(type);

        // the variable: `i` or `i + 3` in the test
        long long ahead = 0;
        std::string r = s.root(test->a.text);
        if(! s.allocs.count(r) ) {
            std::size_t at = l.last;
            auto* made_by = maker(r, at);
            auto* add = made_by ? std::get_if<binary_op>(made_by) : nullptr;
            if(! add || add->op != "add" || add->a.literal || ! decimal(add->b, ahead) ) return std::nullopt;
            r = s.root(add->a.text);
        }
        i = r;
        if(! s.allocs.count(i) || ! s.plain(i) || ! number(s.allocs.at(i)) || size_of(s.allocs.at(i)) != 8 ) return std::nullopt;
        for( std::size_t w : s.writes[i] ) if( inside(w) ) { if( step_at ) return std::nullopt; step_at = w; }
        for( std::size_t k = l.first + 1; k < l.last; k++ )             // only the variable is written
            if( auto* st = std::get_if<store_op>(&in[k]); st && k != step_at && (! s.plain(s.root(st->target)) || ! inside(s.defs[s.root(st->target)].front()) || s.writes[s.root(st->target)].size() != 1) ) return std::nullopt;
        if(! step_at || step_at < stores.back() || std::get<store_op>(in[step_at]).value.literal ) return std::nullopt;
        std::string by = s.root(std::get<store_op>(in[step_at]).value.text);
        std::size_t by_at = step_at;
        auto* made_by = maker(by, by_at);
        auto* next = made_by ? std::get_if<binary_op>(made_by) : nullptr;
        long long step = 0;
        if(! next || next->op != "add" || next->a.literal || s.root(next->a.text) != i || ! decimal(next->b, step) || step != c ) return std::nullopt;
        for( std::size_t u : s.reads[i] ) if( inside(u) && u > step_at ) return std::nullopt;
        for( std::size_t k = l.first; k <= l.last; k++ ) {
            bool ok = true;
            each_name(in[k], [&](std::string& n) { for( std::size_t u : s.uses[n] ) ok &= inside(u); }, [](std::string&) {});
            if(! ok ) return std::nullopt;
        }

        try {
            std::vector<std::pair<long long, std::size_t>> order;
            int to = -1;
            for( std::size_t k : stores ) {
                const auto [b, constant] = place(std::get<storep_op>(in[k]).ptr, k);
                if( to >= 0 && b != to ) fail();
                to = b;
                order.push_back({ constant, k });
            }
            std::sort(order.begin(), order.end());
            const long long size = static_cast<long long>(out.size);
            for( long long j = 0; j < c; j++ ) {
                const auto& now = order[static_cast<std::size_t>(j)];
                if( now.first != order[0].first + j * size || now.second != stores[static_cast<std::size_t>(j)] ) fail();     // in this order
            }

            // what each one stores, written without the part that moves
            int nodes = 0;
            auto shape = [&](auto& self, const Operand& o, std::size_t at, long long j) -> std::string {
                if( ++nodes > 200 ) fail();
                if( o.literal ) return "#" + o.text;
                if( s.fixed_in(o, l) ) return s.root(o.text);
                std::string v = s.root(o.text);
                if( v == i ) fail();
                auto* ins = maker(v, at);
                if( auto* d = std::get_if<deref_op>(ins) ) {
                    if( d->forced || d->via_lea || size_of(d->type) != out.size ) fail();
                    // the arrays can overlap: each number is read after the one before is written, as the new loop does
                    if( j && at < stores[static_cast<std::size_t>(j) - 1] ) fail();
                    const auto [b, constant] = place(d->src, at);
                    return "[" + std::to_string(static_cast<int>(d->type.kind)) + "," + std::to_string(b) + "," + std::to_string(constant - j * size) + "]";
                }
                if( auto* b = std::get_if<binary_op>(ins) )
                    return "(" + b->op + std::to_string(static_cast<int>(b->operand.kind)) + " " + self(self, b->a, at, j) + " " + self(self, b->b, at, j) + ")";
                fail();
            };
            std::string first;
            for( long long j = 0; j < c; j++ ) {
                const std::size_t k = order[static_cast<std::size_t>(j)].second;
                const std::string now = shape(shape, std::get<storep_op>(in[k]).value, k, j);
                if( j && now != first ) fail();
                first = now;
            }
            before.clear(); outside.clear();                            // `run` makes its own

            Rolled out_loop;
            const std::string x = "each" + tag, end = "Lrolled" + tag;
            const Ty w = make_ty(morgana_type::mu64);
            auto lit = [](long long v) { return Operand{ std::to_string(v), true }; };
            auto name = [&](const char* n) { return Operand{ n + tag, false }; };
            if(! s.fixed_in(test->b, l) ) fail();
            const Operand limit = test->b.literal ? test->b : Operand{ s.root(test->b.text), false }, now{ i, false };
            auto& b = out_loop.before;
            b.push_back(binary_op{ "fits" + tag, "ule", w, test->result, now, limit });     // `i + 3` didn't go around
            b.push_back(branch_op{ "fits" + tag, end, false });
            b.push_back(binary_op{ "left" + tag, "sub", w, w, limit, now });
            const long long needs = ahead + (test->op == "ult" ? 1 : 0);
            b.push_back(binary_op{ "some" + tag, "uge", w, test->result, name("left"), lit(needs) });
            b.push_back(branch_op{ "some" + tag, end, false });
            b.push_back(binary_op{ "span" + tag, "sub", w, w, name("left"), lit(needs) });
            b.push_back(binary_op{ "turns" + tag, "udiv", w, w, name("span"), lit(c) });
            b.push_back(binary_op{ "times" + tag, "mul", w, w, name("turns"), lit(c) });
            b.push_back(binary_op{ "all" + tag, "add", w, w, name("times"), lit(c) });
            b.push_back(binary_op{ "end" + tag, "add", w, w, now, name("all") });
            b.push_back(alloc_op{ x, w });
            b.push_back(store_op{ x, now });

            auto& loop = out_loop.loop;
            loop.push_back(label_op{ top });
            loop.push_back(binary_op{ "more" + tag, "ult", w, test->result, Operand{ x, false }, name("end") });
            loop.push_back(branch_op{ "more" + tag, end + "_out", false });
            int copies = 0;
            auto copy = [&](auto& self, const Operand& o, std::size_t at) -> Operand {
                if( o.literal ) return o;
                std::string v = s.root(o.text);
                if( v == i ) return Operand{ x, false };
                if( s.fixed_in(o, l) ) return Operand{ v, false };
                auto* ins = maker(v, at);
                if( v == i ) return Operand{ x, false };
                const std::string dst = "one" + std::to_string(copies++) + tag;
                if( auto* d = std::get_if<deref_op>(ins) ) {
                    const Operand p = self(self, Operand{ d->src, false }, at);
                    loop.push_back(deref_op{ dst, d->type, p.text, false });
                }
                else if( auto* m = std::get_if<binary_op>(ins) ) {
                    binary_op made_one = *m;
                    made_one.a = self(self, m->a, at); made_one.b = self(self, m->b, at); made_one.dst = dst;
                    loop.push_back(made_one);
                }
                else fail();
                return Operand{ dst, false };
            };
            const std::size_t k = order[0].second;
            const Operand value_of = copy(copy, std::get<storep_op>(in[k]).value, k), where_to = copy(copy, Operand{ std::get<storep_op>(in[k]).ptr, false }, k);
            loop.push_back(storep_op{ type, where_to.text, false, value_of });
            loop.push_back(binary_op{ "step" + tag, "add", w, w, Operand{ x, false }, lit(1) });
            loop.push_back(store_op{ x, name("step") });
            loop.push_back(br_op{ top });
            out_loop.after = { label_op{ end + "_out" }, store_op{ i, name("end") }, label_op{ end } };
            return out_loop;
        }
        catch( const Fail& ) { return std::nullopt; }
    }

    bool carry() {
        if( s.jumps[std::get<label_op>(in[l.first]).name].size() != 1 || ! std::holds_alternative<br_op>(in[l.last]) ) return false;
        std::size_t at = l.first + 1;
        while( at < l.last && std::holds_alternative<load_op>(in[at]) ) at++;
        auto* test  = std::get_if<binary_op>(&in[at]);
        auto* leave = std::get_if<branch_op>(&in[at + 1]);
        if(! test || ! leave || leave->nonzero || leave->cond != test->dst || test->a.literal || (test->op != "ult" && test->op != "slt")
            || size_of(test->operand) != 8 || ! s.fixed_in(test->b, l) ) return false;
        auto to = s.labels.find(leave->target);
        if( to == s.labels.end() || (to->second >= l.first && to->second <= l.last) ) return false;
        i = s.root(test->a.text);
        const storep_op* write = nullptr;
        bool jumps = false;
        for( std::size_t k = at + 2; k < l.last; k++ ) {
            jumps |= std::holds_alternative<branch_op>(in[k]);
            if( auto* w = std::get_if<storep_op>(&in[k]) ) {
                if( w->forced || w->via_lea || ! number(w->type) || (write && w->type.kind != write->type.kind) ) return false;
                write = w; store_at = k;
            }
        }
        if(! write || ! jumps || l.last - l.first > 90 || ! steps_by_one() ) return false;
        out.size = size_of(write->type);
        if( out.size != 8 && out.size != 4 ) return false;
        cell_type = &write->type;
        const auto first_before = before;
        try {
            for( std::size_t k = at + 2; k < l.last; k++ )
                if( auto* w = std::get_if<storep_op>(&in[k]) ) {
                    const auto here = place(w->ptr, k);
                    if( cell_at.first >= 0 && here != cell_at ) fail();
                    cell_at = here;
                }
            carried = "carried" + tag;
            State end = follow(at + 2, State{}, 0);
            if(! used_carried || ! merged || merged > 3 || end.cell.text.empty() || first_cell.text.empty() ) fail();
            // names of the loop that are read after it stay in the loop below, that ends with nothing to do
            for( std::size_t k = l.first; k <= l.last; k++ ) {
                bool ok = true;
                each_name(in[k], [&](std::string& n) { for( std::size_t u : s.uses[n] ) ok &= inside(u); }, [](std::string&) {});
                if(! ok ) fail();
            }
            const Ty w = make_ty(morgana_type::mu64);
            const std::string old = "Lrows" + tag, top = "Lrow" + tag, nowhere = "nowhere" + tag;
            auto lit = [](long long v) { return Operand{ std::to_string(v), true }; };
            auto name = [](const std::string& n) { return Operand{ n, false }; };
            Operand limit = test->b;
            if(! limit.literal ) limit.text = s.root(limit.text);
            // what the first turn could read is in the same page as what it does read
            before.push_back(binary_op{ "some" + tag, test->op, test->operand, test->result, name(i), limit });
            before.push_back(branch_op{ "some" + tag, old, false });
            const std::string first = pointer(cell_at.first, cell_at.second - static_cast<long long>(out.size), "left" + tag);
            before.push_back(binary_op{ "inpage" + tag, "and", w, w, name(first), lit(4095) });
            before.push_back(binary_op{ "safe" + tag, "ult", w, test->result, name("inpage" + tag), lit(4096 - static_cast<long long>(out.size)) });
            before.push_back(branch_op{ "safe" + tag, old, false });
            before.push_back(deref_op{ "start" + tag, *cell_type, first, false });
            before.push_back(alloc_op{ carried, *cell_type });
            before.push_back(store_op{ carried, name("start" + tag) });
            before.push_back(alloc_op{ nowhere, *cell_type });
            before.push_back(ptr_to_op{ "hole" + tag, nowhere });
            before.push_back(binary_op{ "hole_at" + tag, "add", w, w, name("hole" + tag), lit(0) });
            before.push_back(alloc_op{ "hole_is" + tag, w });
            before.push_back(store_op{ "hole_is" + tag, name("hole_at" + tag) });
            before.push_back(binary_op{ "cell_at" + tag, "add", w, w, name(first), lit(static_cast<long long>(out.size)) });
            before.push_back(alloc_op{ "cell_is" + tag, w });
            before.push_back(store_op{ "cell_is" + tag, name("cell_at" + tag) });
            before.push_back(label_op{ top });
            before.push_back(binary_op{ "more" + tag, test->op, test->operand, test->result, name(i), limit });
            before.push_back(branch_op{ "more" + tag, old, false });
            for( auto& b : body ) before.push_back(std::move(b));
            // a turn that doesn't change it doesn't write it: the store goes to a place of ours
            before.push_back(binary_op{ "changed" + tag, "ne", *cell_type, test->result, end.cell, first_cell });
            before.push_back(select_op{ "place" + tag, w, "changed" + tag, name("cell_is" + tag), name("hole_is" + tag) });
            before.push_back(storep_op{ *cell_type, "place" + tag, false, end.cell });
            before.push_back(binary_op{ "cell_next" + tag, "add", w, w, name("cell_is" + tag), lit(static_cast<long long>(out.size)) });
            before.push_back(store_op{ "cell_is" + tag, name("cell_next" + tag) });
            std::vector<std::pair<std::string, Operand>> last;
            int copies = 0;
            for( auto& [x, v] : end.has ) {
                if(! s.allocs.count(x) || inside(s.defs[x].front()) || (! v.literal && v.text == x) ) continue;
                Operand from = v;
                if(! v.literal && s.allocs.count(v.text) ) {            // what another variable had: before it changes
                    const std::string t = "had" + std::to_string(copies++) + tag;
                    before.push_back(alloc_op{ t, s.allocs.at(v.text) });
                    before.push_back(store_op{ t, v });
                    from = name(t);
                }
                if( x == i ) {                                          // the step goes last, not to hold a register
                    before.push_back(binary_op{ "step" + tag, "add", s.allocs.at(i), s.allocs.at(i), name(i), lit(1) });
                    from = name("step" + tag);
                }
                last.push_back({ x, from });
            }
            if(! end.cell.literal && s.allocs.count(end.cell.text) ) fail();
            before.push_back(store_op{ carried, end.cell });
            for( auto& [x, v] : last ) if( x != i ) before.push_back(store_op{ x, v });
            for( auto& [x, v] : last ) if( x == i ) before.push_back(store_op{ x, v });
            before.push_back(br_op{ top });
            before.push_back(label_op{ old });
            return true;
        }
        catch( const Fail& ) { before = first_before; return false; }
    }

    bool run() {
        if( s.jumps[std::get<label_op>(in[l.first]).name].size() != 1 || ! std::holds_alternative<br_op>(in[l.last]) ) return false;

        const binary_op* test = nullptr;
        const branch_op* leave = nullptr;
        const storep_op* write = nullptr;
        std::size_t test_at = 0, size = 0, guard_end = 0;
        for( std::size_t k = l.first + 1; k < l.last; k++ ) {
            if( auto* b = std::get_if<branch_op>(&in[k]) ) {
                if( leave ) {                                   // `if test { a[i] = x; }`
                    auto to = s.labels.find(b->target);
                    if( guard || write || to == s.labels.end() || to->second <= k || to->second >= l.last || s.jumps[b->target].size() != 1 ) return false;
                    guard = b; guard_at = k; guard_end = to->second;
                    continue;
                }
                leave = b;
                std::string r = s.root(b->cond);
                test_at = k;
                test = std::get_if<binary_op>(maker(r, test_at));
            }
            else if( auto* w = std::get_if<storep_op>(&in[k]) ) {
                if( write || w->forced || w->via_lea ) return false;
                write = w; store_at = k;
            }
            else if( std::holds_alternative<label_op>(in[k]) ) { if(! guard || k != guard_end ) return false; }
            else if( ! std::holds_alternative<select_op>(in[k]) && ! std::holds_alternative<binary_op>(in[k]) && ! std::holds_alternative<cast_op>(in[k]) && ! std::holds_alternative<load_op>(in[k])
                  && ! std::holds_alternative<store_op>(in[k]) && ! std::holds_alternative<alloc_op>(in[k])
                  && ! (std::holds_alternative<deref_op>(in[k]) && ! opaque(in[k])) ) return false;
            if( ++size > 96 ) return false;
        }
        if(! test || ! leave || leave->nonzero || test->a.literal || ! number(test->operand) || size_of(test->operand) != 8 ) return false;
        const std::string& order = test->op;
        const bool up = order == "ult" || order == "slt";
        if(! up && order != "ugt" && order != "uge" && order != "sgt" && order != "sge" ) return false;
        out.down = up ? 0 : order[2] == 't' ? 1 : 2;
        if( write && ! number(write->type) && ! (is_float(write->type) && size_of(write->type) >= 4) ) return false;
        if( guard && write && (store_at < guard_at || store_at > guard_end) ) return false;
        for( std::size_t k = l.first + 1; std::get_if<branch_op>(&in[k]) != leave; k++ )       // before the exit: only the test
            if( std::holds_alternative<store_op>(in[k]) || std::holds_alternative<deref_op>(in[k]) ) return false;

        i = s.root(test->a.text);
        if(! steps_by_one(out.down) || step_at < store_at || step_at < guard_end ) return false;
        std::string total;

        // what the loop makes stays in it, and each variable is written once
        for( std::size_t k = l.first + 1; k < l.last; k++ ) {
            bool ok = true;
            each_name(in[k], [&](std::string& n) { for( std::size_t u : s.uses[n] ) ok &= inside(u); }, [](std::string&) {});
            if( auto* st = std::get_if<store_op>(&in[k]) ) {
                const std::string x = s.root(st->target);
                if( x != i && ! write && total.empty() && s.plain(x) && s.allocs.count(x) && ! inside(s.defs[x].front()) ) {
                    // total += value: nothing else looks at it
                    total = x; sum_at = k;
                    const Ty& t = s.allocs.at(x);
                    if( guard && k > guard_at && k < guard_end && ! st->value.literal && number(t) && size_of(t) >= 4 ) {     // if v > x { x = v; }
                        std::string c = s.root(guard->cond);
                        std::size_t where_at = guard_at;
                        auto* tested = maker(c, where_at);
                        auto* t2 = tested ? std::get_if<binary_op>(tested) : nullptr;
                        auto is = [&](const Operand& o, const std::string& v) { return ! o.literal && s.root(o.text) == v; };
                        std::string v = s.root(st->value.text);
                        if( t2 && ! write )                     // `if a[i] > m { m = a[i]; }` reads it twice: it's the same
                            for( const Operand* o : { &t2->a, &t2->b } ) {
                                if( o->literal || is(*o, x) || is(*o, v) ) continue;
                                std::string p = v, q = s.root(o->text);
                                std::size_t p_at = k, q_at = where_at;
                                auto *one = maker(p, p_at), *two = maker(q, q_at);
                                auto *d1 = one ? std::get_if<deref_op>(one) : nullptr, *d2 = two ? std::get_if<deref_op>(two) : nullptr;
                                if(! d1 || ! d2 || d1->forced || d2->forced || d1->via_lea || d2->via_lea || d1->type.kind != d2->type.kind ) continue;
                                out.size = size_of(d1->type);
                                const auto here = where(d1->src, p_at), there = where(d2->src, q_at);
                                if( here && there && *here == *there ) v = s.root(o->text);
                            }
                        if( t2 && t2->operand.kind == t.kind && t2->op.size() == 3 && (t2->op[0] == 'u' || t2->op[0] == 's')
                            && ((is(t2->a, v) && is(t2->b, x)) || (is(t2->a, x) && is(t2->b, v))) && s.types.count(v) && s.types.at(v).kind == t.kind ) {
                            // the value has to be made in every turn, not only where it's stored
                            auto made_at = s.defs.find(v);
                            if( made_at == s.defs.end() || made_at->second.empty() || made_at->second.back() > guard_at ) return false;
                            int inner = 0;
                            for( std::size_t u : s.reads[x] ) inner += inside(u);
                            for( std::size_t w : s.writes[x] ) ok &= w == k || ! inside(w);
                            if( inner != 1 || ! ok ) return false;
                            const bool bigger = (t2->op[1] == 'g') == is(t2->a, v);        // v > x
                            out.extreme = bigger != guard->nonzero ? 1 : -1;
                            out.extreme_signed = is_signed(t);
                            out.start = Operand{ x, false };
                            summed = Operand{ v, false };
                            total_type = &t;
                            continue;
                        }
                    }
                    std::string r = st->value.literal ? "" : s.root(st->value.text);
                    std::size_t at = k;
                    auto* made = r.empty() ? nullptr : maker(r, at);
                    auto* add = made ? std::get_if<binary_op>(made) : nullptr;
                    if(! add || add->op != "add" || ! number(t) || size_of(t) < 4 || add->operand.kind != t.kind || add->result.kind != t.kind ) return false;
                    const bool left = ! add->a.literal && s.root(add->a.text) == x, right = ! add->b.literal && s.root(add->b.text) == x;
                    if( left == right ) return false;
                    summed = left ? add->b : add->a;
                    total_type = &t;
                    int inner = 0;
                    for( std::size_t u : s.reads[x] ) inner += inside(u);
                    ok &= inner == 1 && (! guard || (k > guard_at && k < guard_end && at > guard_at));
                    for( std::size_t w : s.writes[x] ) ok &= w == k || ! inside(w);
                }
                else if( x != i ) {
                    ok &= ! guard || k < guard_at || k > guard_end;     // it would keep the one of another turn
                    ok &= s.plain(x) && s.allocs.count(x) && s.writes[x].size() == 1;
                    for( std::size_t u : s.uses[x] ) ok &= inside(u);
                    for( std::size_t u : s.reads[x] ) ok &= u > k;
                }
            }
            if(! ok ) return false;
        }

        if( ! write && ! total_type ) return false;
        if( write ) out.size = size_of(write->type);
        else {
            out.size = 0;
            for( std::size_t k = l.first; k < l.last && ! out.size; k++ ) if( auto* d = std::get_if<deref_op>(&in[k]) ) out.size = size_of(d->type);
            if( out.size != 1 && out.size != 2 && out.size != 4 && out.size != 8 ) return false;
        }
        out.type = s.allocs.at(i);
        out.is_signed = order[0] == 's';
        out.index = Operand{ i, false };
        long long most = 0;
        out.limit = test->b;
        if(! test->b.literal ) {
            const std::string f = fixed(test->b, test_at);
            if( f.empty() ) return false;
            out.limit = Operand{ f, false };
        }
        else if(! decimal(test->b, most) ) return false;

        auto done = [&] {
            out.dst = "index" + tag;
            before.push_back(out);
            if( total_type ) {
                const std::string made = "made" + tag, sum = "total" + tag;
                before.push_back(vtotal_op{ made, *total_type, out.total_at, out.extreme && lane == 8 && ! out.extreme_signed });
                if( out.extreme ) before.push_back(store_op{ total, Operand{ made, false } });
                else before.push_back(binary_op{ sum, "add", *total_type, *total_type, Operand{ total, false }, Operand{ made, false } });
                if( ! out.extreme )
                before.push_back(store_op{ total, Operand{ sum, false } });
            }
            before.push_back(store_op{ i, Operand{ out.dst, false } });
            return true;
        };
        for( std::size_t bytes = out.size; bytes <= 8 && write && ! guard && up; bytes *= 2 ) {
            if( bytes == 8 && out.size < 4 ) break;
            if( test->b.literal && most < static_cast<long long>(16 / bytes) ) break;
            if( with_lane(bytes, false, write) || (bytes <= 2 && with_lane(bytes, true, write)) ) return done();
        }
        const std::size_t bytes = write ? out.size : size_of(*total_type);
        if( (guard && bytes < 4) || bytes < out.size || (up && test->b.literal && most < static_cast<long long>(64 / bytes)) ) return false;
        if( with_lane(bytes, false, write, true) ) return done();
        return false;
    }
};

template<class Size>
Code map_vectors(Code in, Size size_of, std::size_t registers) {
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    int n = 0;
    for( const Loop& l : s.loops ) {
        const std::string number = std::to_string(n), top = "Lsame" + number;
        VectorMap<Size> m{ in, s, l, size_of, "_m" + number, registers };
        if( m.run() ) { before[l.first] = std::move(m.before); n++; continue; }

        // written in another way, does it work? `before + loop + after`, instead of the loop
        bool innermost = l.last - l.first < 200;
        for( const Loop& o : s.loops ) innermost &= ! (o.first > l.first && o.last < l.last);
        if(! innermost ) continue;
        auto attempt = [&](const Code& first, const Code& loop, const Code& last) -> std::optional<Code> {
            Code whole(in.begin(), in.begin() + static_cast<std::ptrdiff_t>(l.first));
            for( const Code* part : { &first, &loop, &last } ) whole.insert(whole.end(), part->begin(), part->end());
            whole.insert(whole.end(), in.begin() + static_cast<std::ptrdiff_t>(l.first), in.end());
            Shape other(whole);
            for( const Loop& o : other.loops ) {
                if( std::get<label_op>(whole[o.first]).name != top ) continue;
                VectorMap<Size> v{ whole, other, o, size_of, "_m" + number, registers };
                if( v.run() ) return std::move(v.before);
            }
            return std::nullopt;
        };
        VectorMap<Size> f{ in, s, l, size_of, "_f" + number, registers }, g{ in, s, l, size_of, "_g" + number, registers };
        if( auto flat = f.flatten(top) ) {
            if( auto made = attempt({}, *flat, {}) ) { before[l.first] = std::move(*made); n++; }
        }
        else if( auto rolled = g.reroll(top) ) {
            auto made = attempt(rolled->before, rolled->loop, rolled->after);
            if(! made ) continue;
            Code all = std::move(rolled->before);
            for( Code* part : { &*made, &rolled->loop, &rolled->after } ) for( auto& i : *part ) all.push_back(std::move(i));
            before[l.first] = std::move(all);
            n++;
        }
    }
    return n ? rebuild(in, before, {}) : in;
}

// ─────────────────────────────────────────────────────────────
// Four turns of a loop that has loops inside, at the same time: one in each lane of 32 bytes.
//
//     while i < n { let x := i; let steps := 0; while x != 1 { ... steps++; } total += steps; i++; }
//
// The turns can't depend on each other: what they share is a total, or the biggest or the smallest. The body is
// read once, from the top to the bottom. `mask` has the lanes that are at that place, and a jump that only some
// of them take leaves them in `waiting`, until the label. The loops inside go on while there is a lane in them.
//   - A value that is the same in all the lanes is `stride` 0: a jump on it is still a jump.
//   - Each way through the body has its own values: they're only blended where two of them meet, if they're still read.
//     In a loop inside, what goes around has a home, and there it waits for the other lanes too.
//   - Memory is only touched where the four lanes are, so nothing is read that the program doesn't read. There can be
//     one array written, a[i] of each turn: if something that is read is there, the group is given up before it writes.
// ─────────────────────────────────────────────────────────────
template<class Size>
struct LaneMap {
    Code& in;
    const Shape& s;
    Loop l;
    Size size_of;
    std::string tag;
    Code before;

    struct Fail {};
    struct Val { int reg = 0; bool mask = false, inverted = false; std::optional<long long> stride; const binary_op* test = nullptr; int x = 0, y = 0;
                 bool small = false; std::uint64_t most = ~0ULL; };      // small: an integer that is in a f64, exact. most: its limit
    struct Jump { std::size_t from, to; };
    static constexpr int full = -1, nobody = -2;

    vlanes_op out;
    std::vector<Loop> inner;
    std::string i;
    std::size_t leave_at = 0, step_at = 0;
    long long by = 1;                                                       // what each turn adds to the index
    int quick = 0, by_constant = 0, by_any = 0;                             // divisions by a number: only the quotient, or the rest
    int divisions = 0, index_reg = -1, index_small = -1;
    static constexpr std::uint64_t exact = (1ULL << 52) - 1, short_index = (1ULL << 26) - 1;
    std::set<std::pair<std::size_t, std::string>> floats, next_floats, whole_only;     // homes that are small
    std::map<std::pair<std::size_t, std::string>, std::uint64_t> bounds, next_bounds;
    std::map<std::pair<int, int>, Val> smalls;                              // made from a register, for the lanes of a mask
    std::map<std::pair<std::size_t, std::string>, int> grown;
    std::set<std::pair<int, int>> not_zero;                                 // a register, and the lanes that saw it
    bool search = false;                                                    // see `ahead`
    const storep_op* write = nullptr;
    std::unordered_map<std::string, std::string> base;                      // a copy that can be read from where it was
    std::unordered_map<std::string, std::vector<std::size_t>> stores;       // of a variable, in this loop
    std::unordered_map<std::size_t, std::unordered_set<std::string>> live;  // at a label
    struct Total { std::string name; int extreme; bool sign; Ty type; };
    std::vector<Total> totals;

    using Values = std::unordered_map<std::string, Val>;
    struct Split { int whole, test; bool inverted; };

    // of each reading of the body, until two are the same
    std::map<std::pair<std::size_t, std::string>, bool> mixed, next_mixed;  // at the top of a loop: its stride isn't the one it came with
    std::unordered_set<std::size_t> uneven, next_uneven;                    // loops that the lanes leave at different turns
    std::unordered_set<std::size_t> whole, next_whole;                      // labels where all of the lanes are
    std::vector<Jump> jumps;

    Values vals;
    struct Waiting { int mask; Values vals; };
    std::unordered_map<std::size_t, Waiting> waiting;                       // the lanes that jumped to a label, and what they have
    std::map<std::pair<int, int>, Split> splits;                            // two masks that a test made of one
    std::unordered_map<std::string, int> homes;                             // of the loop that is being read
    std::unordered_map<std::string, Val> around;
    int loop_mask = full;
    int mask = full, regs = 0;

    [[noreturn]] static void fail() { throw Fail{}; }
    bool inside(std::size_t k) const { return k > l.first && k < l.last; }
    const std::string& of(const std::string& n) const { auto b = base.find(n); return b == base.end() ? n : b->second; }
    bool number(const Ty& t) const { return scalar(t) && size_of(t) == 8 && ! is_vec(t); }
    static bool is_signed(const Ty& t) { return t.kind == morgana_type::mi64 || t.kind == morgana_type::mint; }
    std::size_t label(const std::string& name) const { auto a = s.labels.find(name); if( a == s.labels.end() ) fail(); return a->second; }
    const Loop* loop_of(std::size_t k) const { for( const auto& o : inner ) if( k >= o.first && k <= o.last ) return &o; return nullptr; }
    bool is_total(const std::string& n) const { for( const auto& t : totals ) if( t.name == n ) return true; return false; }

    // What the instruction reads, by the name of where it is
    void reads_of(std::size_t k, Callback<std::string> f) const {
        if( auto* st = std::get_if<store_op>(&in[k]) ) { if(! st->value.literal ) { std::string n = of(st->value.text); f(n); } return; }
        each_name(in[k], [](std::string&) {}, [&](std::string& n) { std::string b = of(n); f(b); });
    }

    // ───────────── before the body is read ─────────────

    void copies() {
        std::unordered_map<std::string, std::size_t> last;
        std::unordered_map<std::string, std::vector<std::size_t>> used;
        for( std::size_t k = leave_at + 1; k < l.last; k++ ) {
            if( auto* st = std::get_if<store_op>(&in[k]) ) { stores[st->target].push_back(k); if(! st->value.literal ) used[st->value.text].push_back(k); continue; }
            each_name(in[k], [](std::string&) {}, [&](std::string& n) { used[n].push_back(k); });
        }
        for( std::size_t k = leave_at + 1; k < l.last; k++ ) {
            std::string dst, src;
            if( auto* o = std::get_if<load_op>(&in[k]) ) dst = o->dst, src = o->src;
            else if( auto* c = std::get_if<cast_op>(&in[k]); c && number(c->from) && number(c->to) && ! is_float(c->from) && ! is_float(c->to) ) dst = c->dst, src = c->src;
            else continue;
            const std::string from = of(src);
            const Loop* here = loop_of(k);
            std::size_t end = k;
            bool ok = true;
            for( std::size_t u : used[dst] ) {
                const Loop* there = loop_of(u);
                ok &= u > k;
                end = std::max(end, there != here && there ? there->last : u);
                if( auto* o = std::get_if<load_op>(&in[u]) ) for( std::size_t v : used[o->dst] ) end = std::max(end, v);
                if( auto* o = std::get_if<cast_op>(&in[u]) ) for( std::size_t v : used[o->dst] ) end = std::max(end, v);
            }
            if( auto w = stores.find(from); w != stores.end() ) for( std::size_t at : w->second ) ok &= at < k || at >= end;
            if( ok ) base[dst] = from;
        }
    }

    void liveness() {
        std::unordered_set<std::string> now;
        for( bool changed = true; changed; ) {
            changed = false;
            now.clear();
            for( std::size_t k = l.last; k-- > leave_at + 1; ) {
                if( auto* b = std::get_if<br_op>(&in[k]) ) { now = live[label(b->target)]; continue; }
                if( auto* b = std::get_if<branch_op>(&in[k]) ) for( const auto& n : live[label(b->target)] ) now.insert(n);
                if( auto* st = std::get_if<store_op>(&in[k]) ) now.erase(st->target);
                else each_name(in[k], [&](std::string& n) { now.erase(n); }, [](std::string&) {});
                reads_of(k, [&](std::string& n) { now.insert(n); });
                if( std::holds_alternative<label_op>(in[k]) ) {
                    auto& there = live[k];
                    for( const auto& n : now ) changed |= there.insert(n).second;
                }
            }
        }
    }

    const binary_op* maker(const std::string& name) const {
        auto d = s.defs.find(name);
        if( d == s.defs.end() || d->second.size() != 1 || ! inside(d->second[0]) ) return nullptr;
        return std::get_if<binary_op>(&in[d->second[0]]);
    }
    std::string name_of(const Operand& o) const { return o.literal ? std::string() : of(o.text); }

    bool from(const Operand& o, const std::string& array, int depth) const {     // is it an address in this array?
        const std::string n = name_of(o);
        if( n == array ) return true;
        const auto* b = o.literal || depth > 6 ? nullptr : maker(n);
        return b && (b->op == "add" || b->op == "sub") && (from(b->a, array, depth + 1) || from(b->b, array, depth + 1));
    }

    struct Line { std::string base; long long times = 0, constant = 0; };    // of the index
    Line line(const Operand& o, int depth) const {
        long long v = 0;
        if( o.literal ) { if(! decimal(o, v) ) fail(); return { "", 0, v }; }
        const std::string n = of(o.text);
        if( n == i ) return { "", 1, 0 };
        if( s.fixed_in(Operand{ n, false }, l) ) return { n, 0, 0 };
        const auto* b = maker(n);
        if(! b || depth > 6 || size_of(b->operand) != 8 || is_float(b->operand) ) fail();
        if( b->op == "add" || b->op == "sub" ) {
            Line x = line(b->a, depth + 1), y = line(b->b, depth + 1);
            if( (! x.base.empty() && ! y.base.empty()) || (b->op == "sub" && ! y.base.empty()) ) fail();
            const long long sign = b->op == "add" ? 1 : -1;
            return { x.base + y.base, x.times + sign * y.times, x.constant + sign * y.constant };
        }
        if( b->op == "mul" || b->op == "shl" ) {
            if(! b->b.literal || ! decimal(b->b, v) || v < 0 || v > (b->op == "shl" ? 12 : 4096) ) fail();
            if( b->op == "shl" ) v = 1LL << v;
            const Line x = line(b->a, depth + 1);
            if(! x.base.empty() || x.constant > (1LL << 40) || x.constant < -(1LL << 40) ) fail();
            return { "", x.times * v, x.constant * v };
        }
        fail();
    }

    // The variables that come from outside: the index, and what all the turns make together
    void shared() {
        for( const auto& [name, at] : stores ) {
            auto a = s.allocs.find(name);
            if( a == s.allocs.end() || ! s.plain(name) || ! number(a->second) ) fail();
            if( inside(s.defs.at(name).front()) ) {                 // of one turn
                if( s.defs.at(name).front() <= leave_at ) fail();
                continue;
            }
            if( at.size() != 1 ) fail();
            const auto& st = std::get<store_op>(in[at[0]]);
            std::vector<std::size_t> read;
            for( std::size_t k = leave_at + 1; k < l.last; k++ ) {
                if( std::holds_alternative<load_op>(in[k]) && base.count(std::get<load_op>(in[k]).dst) ) continue;
                if( auto* c = std::get_if<cast_op>(&in[k]); c && base.count(c->dst) ) continue;
                reads_of(k, [&](std::string& n) { if( n == name ) read.push_back(k); });
            }
            const binary_op* made = st.value.literal ? nullptr : maker(of(st.value.text));
            const bool sum = made && made->op == "add" && (name_of(made->a) == name || name_of(made->b) == name);
            if( name == i ) {
                const Operand& more = made && name_of(made->a) == name ? made->b : made ? made->a : st.value;
                if(! sum || ! decimal(more, by) || by < 1 || by > 4096 || loop_of(at[0]) ) fail();
                step_at = at[0];
                for( std::size_t r : read ) if( r > step_at ) fail();
                continue;
            }
            const Ty& t = a->second;
            if( is_float(t) || is_ptr(t) || read.size() != 1 || totals.size() == 3 ) fail();
            if( sum ) { totals.push_back({ name, 0, false, t }); continue; }

            // if v > x { x = v; }
            const auto* test = std::get_if<binary_op>(&in[read[0]]);
            if(! test || test->op.size() != 3 || size_of(test->operand) != 8 || is_float(test->operand) ) fail();
            const bool first = name_of(test->a) == name;
            const Operand& other = first ? test->b : test->a;
            if( st.value.literal || other.literal || of(st.value.text) != of(other.text) || (test->op[1] != 'g' && test->op[1] != 'l') ) fail();
            std::size_t k = read[0] + 1;
            const auto* go = std::get_if<branch_op>(&in[k]);
            if(! go || go->nonzero || go->cond != test->dst || label(go->target) <= at[0] ) fail();
            for( k++; k < at[0]; k++ ) if(! std::holds_alternative<load_op>(in[k]) ) fail();
            totals.push_back({ name, (test->op[1] == 'g') != first ? 1 : -1, test->op[0] == 's', t });
        }
        if( step_at == 0 ) fail();
    }

    // ───────────── the body ─────────────

    int fresh() { return regs++; }
    int add_step(const std::string& op, int dst, int a = 0, int b = 0, int c = 0, long long number = 0) {
        out.steps.push_back({ op, dst, a, b, c, number });
        if( out.steps.size() > 400 ) fail();
        return dst;
    }
    int constant(std::uint64_t v) {
        for( std::size_t k = 0; k < out.pool.size(); k++ ) if(! out.pool[k].fixed && out.pool[k].number == v ) return -static_cast<int>(k) - 1;
        out.pool.push_back({ false, v, {} });
        return -static_cast<int>(out.pool.size());
    }
    int outsider(const Operand& o, bool small = false) {
        for( std::size_t k = 0; k < out.pool.size(); k++ ) if( out.pool[k].fixed && out.pool[k].small == small && out.pool[k].value.text == o.text ) return -static_cast<int>(k) - 1;
        std::size_t many = 0;
        for( const auto& p : out.pool ) many += p.fixed;
        if( many == 8 ) fail();
        out.pool.push_back({ true, 0, o, small });
        return -static_cast<int>(out.pool.size());
    }
    int in_register(int r) { return r >= 0 ? r : add_step("vmovdqu", fresh(), r); }

    static std::uint64_t bits(const Operand& o) {
        char* end = nullptr;
        errno = 0;
        const std::uint64_t v = o.text[0] == '-' ? static_cast<std::uint64_t>(std::strtoll(o.text.c_str(), &end, 10)) : std::strtoull(o.text.c_str(), &end, 10);
        if( errno || end == o.text.c_str() || *end ) fail();
        return v;
    }

    Val value(const Operand& o) {
        if( o.literal ) { Val v{ constant(bits(o)), false, false, 0, nullptr }; v.most = bits(o); return v; }
        const std::string& n = of(o.text);
        if( auto v = vals.find(n); v != vals.end() ) return v->second;
        if( stores.count(n) || ! s.fixed_in(Operand{ n, false }, l) ) fail();       // it isn't written yet
        if( auto t = s.types.find(s.root(n)); t == s.types.end() || ! number(t->second) ) fail();
        return { outsider(Operand{ n, false }), false, false, 0, nullptr };
    }

    void define(const std::string& name, const Val& v) { vals[name] = v; }

    int lanes_of(int m) { return m == full ? constant(~0ULL) : m; }

    // The same number as a f64. If it has 52 bits or more in a lane of `who`, the group is given up
    Val as_small(const Val& v, int who) {
        if( v.small ) return v;
        Val r{ 0, false, false, v.stride && *v.stride == 0 ? v.stride : std::nullopt, nullptr };
        r.small = true; r.most = std::min(v.most, exact);
        if( v.reg < 0 ) {
            const auto p = out.pool[static_cast<std::size_t>(-v.reg - 1)];
            if( p.fixed ) { r.reg = outsider(p.value, true); return r; }
            if( p.number > exact ) fail();
            const double d = static_cast<double>(p.number);
            std::uint64_t as = 0;
            std::memcpy(&as, &d, 8);
            r.reg = constant(as); r.most = p.number;
            return r;
        }
        if( v.reg == index_reg ) { r.reg = index_small; r.most = short_index; return r; }
        if( auto f = smalls.find({ v.reg, who }); f != smalls.end() ) return f->second;
        r.reg = add_step("small", fresh(), v.reg, 0, lanes_of(who));
        return smalls[{ v.reg, who }] = r;
    }
    Val as_whole(const Val& v) {
        if(! v.small ) return v;
        Val r = v;
        r.small = false; r.stride = v.stride && *v.stride == 0 ? v.stride : std::nullopt;
        r.reg = add_step("whole", fresh(), in_register(v.reg));
        return r;
    }
    bool can_be_small(const Val& v) const {                         // without looking at it
        if( v.small || (v.reg == index_reg && search) ) return true;
        return v.reg < 0 && (out.pool[static_cast<std::size_t>(-v.reg - 1)].fixed ? search : out.pool[static_cast<std::size_t>(-v.reg - 1)].number <= exact);
    }

    bool read_at(std::size_t to, const std::string& name) const {
        if( is_total(name) ) return true;
        auto at = live.find(to);
        return at != live.end() && at->second.count(name) > 0;
    }

    // At the label `to`, `more` arrive where `there` is: what each one has. `other`: the mask of what is there
    void meet(Values& there, int other, const Values& more, int who, std::size_t to) {
        int test = who;
        bool inverted = false;
        if( auto sp = splits.find({ who, other }); sp != splits.end() ) { test = sp->second.test; inverted = sp->second.inverted; }
        else if( who < 0 ) { test = other; inverted = true; }
        std::vector<std::string> names;
        for( const auto& [name, v] : more ) names.push_back(name);
        std::sort(names.begin(), names.end());
        for( const auto& name : names ) {
            if(! read_at(to, name) ) continue;
            const Val& v = more.at(name);
            auto mine = there.find(name);
            if( mine == there.end() ) { there[name] = v; continue; }
            Val& w = mine->second;
            if( w.reg == v.reg ) continue;
            if( w.mask || v.mask || test < 0 ) fail();
            Val a = w, b = v;
            if( a.small != b.small ) {
                if( can_be_small(a) && can_be_small(b) ) { a = as_small(a, full); b = as_small(b, full); }
                else {
                    // the home of a loop: the next reading has it like the other one
                    const Loop* here = loop_of(to);
                    const Val& other = a.small ? b : a;
                    if( auto h = homes.find(name); here && h != homes.end() && h->second == other.reg && ! whole_only.count({ here->first, name }) ) next_floats.insert({ here->first, name });
                    a = as_whole(a); b = as_whole(b);
                }
            }
            const int yes = inverted ? a.reg : b.reg, no = inverted ? b.reg : a.reg;
            w = { add_step("blend", fresh(), yes, test, in_register(no)), false, false, std::nullopt, nullptr };
            w.small = a.small; w.most = std::max(a.most, b.most);
        }
    }

    int both(const Val& test, bool holds) {                         // the lanes that are here, where the test is `holds`
        if( test.inverted == holds ) return add_step("vpandn", fresh(), test.reg, mask == full ? constant(~0ULL) : mask);
        if( mask == full ) return test.reg;
        return add_step("vpand", fresh(), test.reg, mask);
    }

    int together(int a, int b) {                                    // two masks, of different lanes
        if( auto sp = splits.find({ a, b }); sp != splits.end() ) return sp->second.whole;
        return add_step("vpor", fresh(), in_register(a), b);
    }

    void leave_for(std::size_t to, std::size_t k, int who) {        // `who` jump
        jumps.push_back({ k, to });
        const Loop* here = loop_of(k);
        auto w = waiting.find(to);
        if( here && to > here->last ) {                             // out of the loop: the homes keep what they had
            next_uneven.insert(here->first);
            if( loop_mask == full ) return;                         // the next reading knows it
            if( w == waiting.end() ) fail();
            Values left = vals;
            std::vector<std::string> names;
            for( const auto& [name, home] : homes ) names.push_back(name);
            std::sort(names.begin(), names.end());
            for( const auto& name : names ) {
                if(! read_at(to, name) ) continue;
                auto v = vals.find(name);
                if( v == vals.end() ) continue;
                const bool small = around[name].small;
                if( v->second.reg != homes[name] ) {
                    const Val now = small ? as_small(v->second, who) : as_whole(v->second);
                    add_step("blend", homes[name], now.reg, who, homes[name]);
                }
                Val stays{ homes[name], false, false, std::nullopt, nullptr };
                stays.small = small; stays.most = std::max(around[name].most, v->second.most);
                left[name] = stays;
            }
            for( const auto& [name, v] : left ) if( read_at(to, name) ) w->second.vals[name] = v;
            if(! whole.count(to) ) add_step("vpor", w->second.mask, w->second.mask, who);
            return;
        }
        if( w == waiting.end() ) { waiting[to] = { who, vals }; return; }
        if( here && w->second.mask == full ) fail();
        meet(w->second.vals, w->second.mask, vals, who, to);
        if( w->second.mask != full ) w->second.mask = together(w->second.mask, who);       // it also says whose values are whose
    }

    static bool same_for_all(const Val& v) { return v.stride && *v.stride == 0; }

    // With numbers that are small, if it can be done
    bool small_binary(const binary_op& o, const Val& a, const Val& b) {
        const std::string& op = o.op;
        long long c = 0;
        const bool by_number = o.b.literal && decimal(o.b, c), two = by_number && c > 0 && (c & (c - 1)) == 0;
        Val r;
        r.small = true;
        if( same_for_all(a) && same_for_all(b) ) r.stride = 0;
        if( op == "urem" || op == "udiv" || op == "srem" || op == "sdiv" ) {
            if( (by_number && c <= 0) || (two && ! a.small) ) return false;
            const Val x = as_small(a, mask), y = as_small(b, mask);
            const int left = in_register(x.reg);
            divisions++;
            (by_number ? op[1] == 'r' ? by_constant : quick : by_any)++;
            if( op[1] == 'r' && by_number && c > 1 ) r.reg = add_step("near", fresh(), left, 0, 0, c);
            else {
                if(! by_number && ! not_zero.count({ b.reg, mask }) ) {
                    if( search && mask == full ) leaves.push_back(add_step("vpcmpeqq", fresh(), in_register(y.reg), constant(0)));
                    else add_step("nonzero", 0, in_register(y.reg), 0, lanes_of(mask));
                }
                r.reg = add_step(op[1] == 'r' ? "rem" : "quot", fresh(), left, y.reg);
            }
            r.most = op[1] == 'r' ? std::min(x.most, by_number ? static_cast<std::uint64_t>(c) - 1 : y.most) : x.most;
            define(o.dst, r);
            return true;
        }
        if( (! a.small && ! b.small && ! search) || ! can_be_small(a) || ! can_be_small(b) ) return false;
        if( op == "mul" || op == "add" ) {
            if( search && ! a.small && ! b.small && op == "add" ) return false;
            Val x = as_small(a, mask), y = as_small(b, mask);
            const unsigned __int128 most = op == "mul" ? static_cast<unsigned __int128>(x.most) * y.most : static_cast<unsigned __int128>(x.most) + y.most;
            if( most > exact ) return false;
            if( x.reg < 0 ) std::swap(x, y);
            r.reg = add_step(op == "mul" ? "vmulpd" : "vaddpd", fresh(), in_register(x.reg), y.reg);
            r.most = static_cast<std::uint64_t>(most);
            define(o.dst, r);
            return true;
        }
        if( is_comparison_op(op) ) {
            static const std::unordered_map<std::string, int> how = { { "eq", 0 }, { "ne", 4 }, { "ult", 17 }, { "ule", 18 }, { "ugt", 30 }, { "uge", 29 },
                                                                      { "slt", 17 }, { "sle", 18 }, { "sgt", 30 }, { "sge", 29 } };
            const Val x = as_small(a, mask), y = as_small(b, mask);
            Val t;
            t.mask = true;
            t.reg = add_step("vcmppd", fresh(), in_register(x.reg), y.reg, 0, how.at(op));
            if( op == "ne" && by_number && c == 0 ) t.x = a.reg, t.y = 1;                 // see `not_zero`
            if( op == "eq" && by_number && c == 0 ) t.x = a.reg, t.y = 2;
            define(o.dst, t);
            return true;
        }
        return false;
    }

    void binary(const binary_op& o, std::size_t k) {
        if(! number(o.operand) ) fail();
        const bool f = is_float(o.operand);
        Val a = value(o.a), b = value(o.b);
        if( a.mask || b.mask ) fail();
        const std::string& op = o.op;
        if(! f && ! (same_for_all(a) && same_for_all(b) && is_comparison_op(op)) && small_binary(o, a, b) ) return;
        if( a.small ) a = as_whole(a);
        if( b.small ) b = as_whole(b);
        const bool same = same_for_all(a) && same_for_all(b);
        Val r;
        if( is_comparison_op(op) ) {
            r.mask = true;
            if( same ) { r.stride = 0; r.test = &o; r.x = a.reg; r.y = b.reg; }
            if( f ) {
                static const std::unordered_map<std::string, int> how = { { "feq", 0 }, { "fne", 4 }, { "flt", 17 }, { "fle", 18 }, { "fgt", 30 }, { "fge", 29 } };
                r.test = nullptr; r.stride = std::nullopt;
                r.reg = add_step("vcmppd", fresh(), in_register(a.reg), b.reg, 0, how.at(op));
                define(o.dst, r);
                return;
            }
            if( op == "eq" || op == "ne" ) {
                if( a.reg < 0 ) std::swap(a, b);
                r.reg = add_step("vpcmpeqq", fresh(), in_register(a.reg), b.reg);
                r.inverted = op == "ne";
            }
            else {
                const bool sign = op[0] == 's', greater = op[1] == 'g', equal = op[2] == 'e';
                if( greater == equal ) std::swap(a, b);             // a > b, or not a > b
                auto flip = [&](const Val& v) {
                    if( sign ) return v.reg;
                    if( v.reg < 0 && ! out.pool[static_cast<std::size_t>(-v.reg - 1)].fixed ) return constant(out.pool[static_cast<std::size_t>(-v.reg - 1)].number ^ (1ULL << 63));
                    return add_step("vpxor", fresh(), in_register(v.reg), constant(1ULL << 63));
                };
                const int x = flip(a), y = flip(b);
                r.reg = add_step("vpcmpgtq", fresh(), in_register(x), y);
                r.inverted = equal;
            }
            define(o.dst, r);
            return;
        }
        if( same ) r.stride = 0;
        long long c = 0;
        const bool by_number = o.b.literal && decimal(o.b, c), two = by_number && c > 0 && (c & (c - 1)) == 0;
        const int log = two ? __builtin_ctzll(static_cast<unsigned long long>(c)) : 0;
        auto shifted = [&](const char* what, long long by) { return by ? add_step(what, fresh(), in_register(a.reg), 0, 0, by) : a.reg; };
        auto scaled = [&](long long by) { if( a.stride ) r.stride = static_cast<long long>(static_cast<unsigned long long>(*a.stride) * static_cast<unsigned long long>(by)); };

        if( f ) {
            static const std::unordered_map<std::string, const char*> how = { { "fadd", "vaddpd" }, { "fsub", "vsubpd" }, { "fmul", "vmulpd" }, { "fdiv", "vdivpd" } };
            auto h = how.find(op);
            if( h == how.end() ) fail();
            if( a.reg < 0 && b.reg >= 0 && (op == "fadd" || op == "fmul") ) std::swap(a, b);
            r.reg = add_step(h->second, fresh(), in_register(a.reg), b.reg);
        }
        else if( op == "add" || op == "sub" ) {
            if( a.stride && b.stride ) r.stride = op == "add" ? *a.stride + *b.stride : *a.stride - *b.stride;
            if( op == "add" && a.reg < 0 ) std::swap(a, b);
            r.reg = add_step(op == "add" ? "vpaddq" : "vpsubq", fresh(), in_register(a.reg), b.reg);
        }
        else if( op == "and" || op == "or" || op == "xor" ) {
            if( a.reg < 0 ) std::swap(a, b);
            r.reg = add_step(op == "and" ? "vpand" : op == "or" ? "vpor" : "vpxor", fresh(), in_register(a.reg), b.reg);
        }
        else if( op == "mul" && by_number && c > 0 && (two || ((c - 1) & (c - 2)) == 0) ) {
            scaled(c);
            if( two ) r.reg = shifted("vpsllq", log);
            else { const int x = in_register(a.reg); r.reg = add_step("vpaddq", fresh(), add_step("vpsllq", fresh(), x, 0, 0, __builtin_ctzll(static_cast<unsigned long long>(c - 1))), x); }
        }
        else if( op == "mul" ) {
            if( by_number ) scaled(c);
            if( a.reg < 0 ) std::swap(a, b);
            r.reg = add_step("mul", fresh(), in_register(a.reg), b.reg);
        }
        else if( op == "shl" && by_number && c >= 0 && c < 63 ) { scaled(1LL << c); r.reg = shifted("vpsllq", c); }
        else if( op == "shr" && by_number && c >= 0 && c < 64 && ! is_signed(o.operand) ) r.reg = shifted("vpsrlq", c);
        else if( op == "udiv" && two )  r.reg = shifted("vpsrlq", log);
        else if( op == "urem" && two )  r.reg = add_step("vpand", fresh(), in_register(a.reg), constant(static_cast<std::uint64_t>(c) - 1));
        else if( (op == "urem" || op == "udiv" || op == "srem" || op == "sdiv") && ! (by_number && c == 0) ) {
            fail();
        }
        else fail();
        define(o.dst, r);
    }

    std::size_t skip = 0;
    std::vector<int> leaves;                                                // in a search: who has a reason
    // From k + 1 to a jump out of the loop, only with what is written for who is there. 0: it isn't that
    std::size_t way_out(std::size_t k) const {
        for( std::size_t r = k + 1; r < l.last && r < k + 8; r++ ) {
            if( auto* b = std::get_if<br_op>(&in[r]) ) { const std::size_t to = label(b->target); return to < l.first || to > l.last ? r : 0; }
            if( ! std::holds_alternative<store_op>(in[r]) && ! std::holds_alternative<load_op>(in[r]) ) return 0;
        }
        return 0;
    }

    // `while d * d <= x { if x % d == 0 { return 0; } d += 2; }`: only the index changes, and each turn only looks for a
    // reason to leave. Four of them at the same time, while none of them has one: the loop below finds which one it is.
    bool ahead() {
        search = true;
        const std::string top = std::get<label_op>(in[l.first]).name;
        if( s.jumps.at(top).size() != 1 || ! std::holds_alternative<br_op>(in[l.last]) || l.last - l.first > 80 ) return false;
        for( const Loop& o : s.loops ) if( o.first > l.first && o.last < l.last ) return false;
        leave_at = l.first;
        std::vector<std::pair<std::size_t, std::size_t>> outs;      // not for the lanes
        bool divides = false;
        for( std::size_t k = l.first + 1; k < l.last; k++ ) {
            if( auto* b = std::get_if<branch_op>(&in[k]); b && s.labels.count(b->target) ) if( std::size_t r = way_out(k) ) if( label(b->target) == r + 1 ) outs.push_back({ k + 1, r });
            long long v = 0;
            if( auto* b = std::get_if<binary_op>(&in[k]) ) { divides |= (b->op == "urem" || b->op == "udiv" || b->op == "srem" || b->op == "sdiv") && ! decimal(b->b, v); continue; }
            if( auto* t = label_in(in[k]); t && ! s.labels.count(*t) ) return false;
            if( ! std::holds_alternative<cast_op>(in[k]) && ! std::holds_alternative<load_op>(in[k]) && ! std::holds_alternative<store_op>(in[k]) && ! std::holds_alternative<alloc_op>(in[k])
             && ! std::holds_alternative<label_op>(in[k]) && ! std::holds_alternative<br_op>(in[k]) && ! std::holds_alternative<branch_op>(in[k]) ) return false;
        }
        if(! divides ) return false;
        auto aside = [&](std::size_t k) { for( auto [a, b] : outs ) if( k >= a && k <= b ) return true; return false; };
        try {
            for( std::size_t k = l.first + 1; k < l.last; k++ ) {
                auto* st = std::get_if<store_op>(&in[k]);
                if( st && ! aside(k) && s.allocs.count(st->target) && ! inside(s.defs.at(st->target).front()) ) { if(! i.empty() ) fail(); i = st->target; }
                each_name(in[k], [&](std::string& n) { for( std::size_t u : s.uses.count(n) ? s.uses.at(n) : Places{} ) if( u <= l.first || u >= l.last ) fail(); }, [](std::string&) {});
                if( auto* o = std::get_if<load_op>(&in[k]) )        // a name of the loop, read after it
                    for( std::size_t u = 0; u < in.size(); u++ ) if( u < l.first || u > l.last ) each_name(in[u], [](std::string&) {}, [&](std::string& n) { if( n == o->dst ) fail(); });
            }
            if( i.empty() || ! s.plain(i) || ! number(s.allocs.at(i)) || is_float(s.allocs.at(i)) ) fail();
            copies();
            for( auto& [name, at] : stores ) at.erase(std::remove_if(at.begin(), at.end(), aside), at.end());
            for( auto it = stores.begin(); it != stores.end(); ) it = it->second.empty() ? stores.erase(it) : std::next(it);
            liveness();
            shared();
            if(! totals.empty() ) fail();
            for( std::size_t k = step_at; k < l.last; k++ ) if( label_in(in[k]) ) fail();       // in every turn, and the last thing
            read_body();
            if( mask != full || divisions == 0 || leaves.empty() ) fail();
            int any = leaves[0];
            for( std::size_t k = 1; k < leaves.size(); k++ ) any = add_step("vpor", fresh(), any, leaves[k]);
            add_step("leave", 0, any);
            remove_unused();
            assign();
        } catch( const Fail& ) { return false; }

        // the first turns one by one: most searches end there
        for( int turn = 0; turn < 4; turn++ ) {
            const std::string mine = tag + "_p" + std::to_string(turn);
            std::unordered_set<std::string> own, places;
            for( std::size_t k = l.first + 1; k < l.last; k++ ) {
                each_name(in[k], [&](std::string& n) { own.insert(n); }, [](std::string&) {});
                if( auto* b = std::get_if<label_op>(&in[k]) ) places.insert(b->name);
            }
            for( std::size_t k = l.first + 1; k < l.last; k++ ) {
                Instruction copy = in[k];
                auto rename = [&](std::string& n) { if( own.count(n) ) n += mine; };
                each_name(copy, rename, rename);
                if( auto* t = label_in(copy); t && places.count(*t) ) *t += mine;
                if( auto* b = std::get_if<binary_op>(&copy); b && (b->op == "urem" || b->op == "udiv") && size_of(b->operand) == 8 && size_of(b->result) == 8 ) b->pipelined = true;
                before.push_back(std::move(copy));
            }
        }
        out.search = true;
        out.dst   = "ahead" + tag;
        out.type  = s.allocs.at(i);
        out.index = Operand{ i, false };
        out.limit = Operand{ "0", true };
        out.by    = by;
        before.push_back(out);
        before.push_back(store_op{ i, Operand{ out.dst, false } });
        return true;
    }

    void instruction(std::size_t k) {
        if( k <= skip && skip ) return;
        Instruction& it = in[k];
        if( auto* lb = std::get_if<label_op>(&it) ) { arrive(k, lb->name); return; }
        if( mask == nobody ) return;                                // no lane gets here
        if( std::holds_alternative<alloc_op>(it) || k == step_at ) return;
        if( auto* o = std::get_if<load_op>(&it) ) {
            if( base.count(o->dst) ) return;
            const Val v = value(Operand{ o->src, false });
            if( v.mask ) fail();
            Val copy{ add_step("vmovdqu", fresh(), v.reg), false, false, v.stride, nullptr };
            copy.small = v.small; copy.most = v.most;
            define(o->dst, copy);
        }
        else if( auto* c = std::get_if<cast_op>(&it) ) {
            if( base.count(c->dst) ) return;
            if(! number(c->from) || ! number(c->to) ) fail();
            Val v = value(Operand{ c->src, false });
            if( v.mask || is_float(c->from) ) fail();
            if( v.small && is_float(c->to) ) { define(c->dst, { add_step("vmovdqu", fresh(), v.reg), false, false, same_for_all(v) ? v.stride : std::nullopt, nullptr }); return; }
            if( v.small ) v = as_whole(v);
            if( is_float(c->to) ) define(c->dst, { add_step(is_signed(c->from) ? "signed" : "unsigned", fresh(), in_register(v.reg)), false, false, same_for_all(v) ? v.stride : std::nullopt, nullptr });
            else define(c->dst, { add_step("vmovdqu", fresh(), v.reg), false, false, v.stride, nullptr });
        }
        else if( auto* o = std::get_if<binary_op>(&it) ) {
            if( auto u = s.uses.find(o->dst); k < step_at && u != s.uses.end() && u->second.size() == 1 && u->second[0] == step_at ) return;     // i + 1
            binary(*o, k);
        }
        else if( auto* st = std::get_if<store_op>(&it) ) { const Val v = value(st->value); if( v.mask ) fail(); vals[st->target] = v; }
        else if( auto* d = std::get_if<deref_op>(&it) ) {
            if( mask != full || d->forced || d->via_lea || ! number(d->type) ) fail();
            const Val p = as_whole(value(Operand{ d->src, false }));
            if( p.mask ) fail();
            const char* how = ! p.stride ? "gather" : *p.stride == 0 ? "load" : *p.stride == 8 ? "row" : "gather";
            if( how[0] == 'g' && loop_of(k) ) fail();                // four reads and putting them together take longer than the sum
            define(d->dst, { add_step(how, fresh(), in_register(p.reg)), false, false, same_for_all(p) ? p.stride : std::nullopt, nullptr });
        }
        else if( auto* w = std::get_if<storep_op>(&it) ) {
            if( mask != full ) fail();
            const Val v = value(w->value);
            if( v.mask ) fail();
            add_step("store", 0, in_register(as_whole(v).reg));
        }
        else if( auto* b = std::get_if<br_op>(&it) ) {
            const std::size_t to = label(b->target);
            if( to < k ) { go_back(k, to); return; }
            leave_for(to, k, mask);
            mask = nobody;
        }
        else if( auto* b = std::get_if<branch_op>(&it) ) {
            const std::size_t to = label(b->target);
            if( search ) {
                const Val c = value(Operand{ b->cond, false });
                if(! c.mask || c.stride ) fail();
                if( to < l.first || to > l.last ) {                 // if one of them leaves, this group isn't done
                    if( mask != full ) fail();
                    leaves.push_back(both(c, b->nonzero));
                    return;
                }
                if( std::size_t r = way_out(k); r && to == r + 1 ) {
                    if( mask != full ) fail();
                    leaves.push_back(both(c, ! b->nonzero));
                    skip = r;
                    return;
                }
            }
            if( to < k ) fail();
            const Val c = value(Operand{ b->cond, false });
            if(! c.mask ) fail();
            const Loop* here = loop_of(k);
            if( mask == full && c.test && here && to > here->last ) {       // all of them leave the loop, or none
                if( even_exit ) fail();
                even_exit = to;
                for( const auto& [name, v] : vals ) if( read_at(to, name) ) {
                    if( auto h = homes.find(name); h != homes.end() && h->second != v.reg ) fail();
                    even_vals[name] = v;
                }
                add_step((b->nonzero ? "if " : "unless ") + c.test->op, 0, c.x, c.y, 0, static_cast<long long>(to));
                return;
            }
            if( mask == nobody ) return;
            const int before = mask, go = both(c, b->nonzero), stay = both(c, ! b->nonzero);
            // c.reg is true where: the lanes that go, if `nonzero`
            splits[{ go, stay }] = { before, c.reg, b->nonzero == c.inverted };
            splits[{ stay, go }] = { before, c.reg, b->nonzero != c.inverted };
            if( ! c.test && (c.y == 1 || c.y == 2) ) not_zero.insert({ c.x, (c.y == 1) == b->nonzero ? go : stay });
            leave_for(to, k, go);
            mask = stay;
        }
        else fail();
    }

    std::size_t even_exit = 0;
    Values even_vals;

    void enter(const Loop& o) {
        const std::size_t k = o.first;
        if( waiting.count(k) || mask == nobody ) fail();
        const bool alone = mask != full || uneven.count(k);
        if( alone ) next_uneven.insert(k);
        homes.clear(); around.clear(); even_vals.clear(); even_exit = 0; smalls.clear();

        std::unordered_set<std::size_t> exits;
        std::unordered_set<std::string> written;
        for( std::size_t j = o.first + 1; j < o.last; j++ ) {
            if( auto* t = label_in(in[j]); t && ! std::holds_alternative<label_op>(in[j]) && label(*t) > o.last ) exits.insert(label(*t));
            if( auto* st = std::get_if<store_op>(&in[j]) ) written.insert(st->target);
            else each_name(in[j], [&](std::string& n) { written.insert(n); }, [](std::string&) {});
        }
        std::vector<std::string> names(written.begin(), written.end());
        std::sort(names.begin(), names.end());
        for( const auto& name : names ) {
            bool after = false;
            for( std::size_t e : exits ) after |= read_at(e, name);
            auto v = vals.find(name);
            if( v != vals.end() && ! read_at(k, name) && ! after ) { vals.erase(v); continue; }
            if( v == vals.end() && ! after ) continue;
            if( v != vals.end() && v->second.mask ) fail();
            if( v == vals.end() && ! alone ) continue;
            Val home = v == vals.end() ? Val{ constant(0), false, false, std::nullopt, nullptr } : v->second;
            const std::pair<std::size_t, std::string> here{ k, name };
            if( whole_only.count(here) || ! floats.count(here) ) home = as_whole(home);
            else { home = as_small(home, mask); next_floats.insert(here); }
            if( v == vals.end() ) home.most = 0;
            if( auto b = bounds.find(here); b != bounds.end() ) home.most = std::max(home.most, b->second);
            next_bounds[here] = home.most;
            home.reg = homes[name] = add_step("vmovdqu", fresh(), home.reg);
            if( alone || mixed.count({ k, name }) ) { home.stride = std::nullopt; next_mixed[{ k, name }] = true; }
            around[name] = home;
            if( v != vals.end() ) vals[name] = home;
        }
        if( alone ) {
            std::vector<std::size_t> sorted(exits.begin(), exits.end());
            std::sort(sorted.begin(), sorted.end());
            for( std::size_t e : sorted ) {
                if( waiting.count(e) ) fail();
                waiting[e] = { whole.count(e) ? full : add_step("vmovdqu", fresh(), constant(0)), {} };
            }
            mask = loop_mask = add_step("vmovdqu", fresh(), mask == full ? constant(~0ULL) : mask);
        }
        else loop_mask = full;
        add_step("label", 0, 0, 0, 0, static_cast<long long>(k));
    }

    void arrive(std::size_t k, const std::string&) {
        for( const auto& o : inner ) if( o.first == k ) { enter(o); return; }
        if( even_exit == k ) {
            if( mask != nobody || waiting.count(k) ) fail();
            add_step("label", 0, 0, 0, 0, static_cast<long long>(k));
            vals = even_vals; mask = full; even_exit = 0;
            return;
        }
        // is there a lane that isn't here? Only those that jumped over this place, or still go around
        bool all = ! loop_of(k) || loop_mask == full;
        for( const auto& j : jumps ) all &= ! (j.from < k && j.to > k);
        if( all && ! loop_of(k) ) next_whole.insert(k);
        auto w = waiting.find(k);
        if( w != waiting.end() ) {
            if( mask == nobody ) { mask = w->second.mask; vals = w->second.vals; }
            else {
                meet(vals, mask, w->second.vals, w->second.mask, k);
                if(! all ) mask = together(mask, w->second.mask);
            }
            waiting.erase(w);
        }
        if( all && mask != nobody ) mask = full;
    }

    void go_back(std::size_t k, std::size_t to) {
        const Loop* o = loop_of(k);
        if(! o || o->first != to || o->last != k ) fail();          // `continue`
        if( loop_mask == full && mask != full && ! next_uneven.count(to) ) fail();
        if( loop_mask != full && (mask == nobody || mask == full) ) fail();
        std::vector<std::string> names;
        for( const auto& [name, home] : homes ) names.push_back(name);
        std::sort(names.begin(), names.end());
        std::vector<std::pair<std::string, int>> news;
        for( const auto& name : names ) {
            auto v = vals.find(name);
            if( v == vals.end() || v->second.reg == homes[name] || ! read_at(to, name) ) continue;
            if( v->second.mask ) fail();
            if( v->second.stride != around[name].stride ) next_mixed[{ to, name }] = true;
            const std::pair<std::size_t, std::string> here{ to, name };
            Val now = v->second;
            if( now.small && ! around[name].small && ! whole_only.count(here) ) next_floats.insert(here);
            if( ! now.small && around[name].small ) {
                if( can_be_small(now) ) now = as_small(now, mask);
                else { whole_only.insert(here); next_floats.erase(here); now = as_small(now, mask); }
            }
            else if( now.small && ! around[name].small ) now = as_whole(now);
            if( now.most > next_bounds[here] ) next_bounds[here] = grown[here]++ < 3 ? now.most : around[name].small ? exact : ~0ULL;
            int r = now.reg;
            for( const auto& other : homes ) if( other.second == r ) { r = add_step("vmovdqu", fresh(), r); break; }     // it's written here too
            news.push_back({ name, r });
        }
        for( const auto& [name, r] : news ) {
            bool after = false;                                     // the lanes that left it still need theirs
            for( const auto& e : waiting ) after |= e.first > k && read_at(e.first, name);
            if( loop_mask != full && after ) add_step("blend", homes[name], r, mask, homes[name]);
            else add_step("vmovdqu", homes[name], r);
        }
        if( loop_mask == full ) add_step("jump", 0, 0, 0, 0, static_cast<long long>(to));
        else {
            add_step("vmovdqu", loop_mask, mask);
            add_step("any", 0, loop_mask, 0, 0, static_cast<long long>(to));
        }
        mask = nobody;
        homes.clear(); smalls.clear();
    }

    void read_body() {
        out.steps.clear(); out.pool.clear();
        divisions = quick = by_constant = by_any = 0; skip = 0; leaves.clear();
        vals.clear(); homes.clear(); around.clear(); waiting.clear(); splits.clear();
        next_mixed.clear(); next_uneven.clear(); next_whole.clear(); jumps.clear();
        mask = full; regs = 0; loop_mask = full; even_exit = 0;
        out.totals.clear();
        for( const auto& t : totals ) {
            const int home = fresh();
            vals[t.name] = { home, false, false, std::nullopt, nullptr };
            out.totals.push_back({ home, t.extreme, t.sign, Operand{ t.name, false } });
        }
        index_reg = add_step("index", fresh());
        index_small = add_step("smallindex", fresh());
        smalls.clear(); not_zero.clear(); next_floats.clear(); next_bounds.clear();
        vals[i] = { index_reg, false, false, by, nullptr };
        for( std::size_t k = leave_at + 1; k < l.last; k++ ) instruction(k);
        if( uneven != next_uneven ) return;                         // the next reading is another one
        if( mask != full ) fail();
        for( std::size_t k = 0; k < totals.size(); k++ ) add_step("vmovdqu", out.totals[k].at, as_whole(vals.at(totals[k].name)).reg);
    }

    // Registers: two are of the backend
    void assign() {
        int running = -1;
        for( auto st = out.steps.begin(); st != out.steps.end(); ++st ) if( st->op == "smallindex" ) { running = st->dst; out.steps.erase(st); break; }
        out.small_at = running;
        const int n = static_cast<int>(out.steps.size());
        struct Life { int first = 1 << 30, last = -1, writes = 0; };
        std::vector<Life> life(static_cast<std::size_t>(regs));
        std::vector<std::pair<int, int>> loops;
        std::unordered_map<long long, int> labels;
        for( int k = 0; k < n; k++ ) {
            const auto& st = out.steps[static_cast<std::size_t>(k)];
            if( st.op == "label" ) labels[st.number] = k;
            if( (st.op == "jump" || st.op == "any") && labels.count(st.number) ) loops.push_back({ labels[st.number], k });
        }
        auto touch = [&](int r, int k) { if( r < 0 ) return; auto& v = life[static_cast<std::size_t>(r)]; v.first = std::min(v.first, k); v.last = std::max(v.last, k); };
        for( int k = 0; k < n; k++ ) {
            const auto& st = out.steps[static_cast<std::size_t>(k)];
            if( st.writes() ) { touch(st.dst, k); life[static_cast<std::size_t>(st.dst)].writes++; }
            if( st.one() ) touch(st.a, k);
            if( st.two() ) touch(st.b, k);
            if( st.three() ) touch(st.c, k);
        }
        for( const auto& t : out.totals ) life[static_cast<std::size_t>(t.at)] = { -1, n, 2 };
        if( running >= 0 ) life[static_cast<std::size_t>(running)] = { -1, n, 2 };
        for( auto& v : life ) for( auto [a, b] : loops )            // it's read again in the next turn
            if( v.first <= b && v.last >= a && (v.first < a || v.writes > 1) ) { v.first = std::min(v.first, a); v.last = std::max(v.last, b); }

        std::vector<int> order, home(static_cast<std::size_t>(regs), -1), until(16, -2);
        for( int r = 0; r < regs; r++ ) if( life[static_cast<std::size_t>(r)].last >= 0 ) order.push_back(r);
        std::sort(order.begin(), order.end(), [&](int a, int b) { return std::pair{ life[static_cast<std::size_t>(a)].first, a } < std::pair{ life[static_cast<std::size_t>(b)].first, b }; });
        for( int r : order ) {
            const auto& v = life[static_cast<std::size_t>(r)];
            for( int x = 2; x < 16 && home[static_cast<std::size_t>(r)] < 0; x++ )
                if( until[static_cast<std::size_t>(x)] <= v.first && ! (v.writes > 1 && until[static_cast<std::size_t>(x)] == v.first) ) { home[static_cast<std::size_t>(r)] = x; until[static_cast<std::size_t>(x)] = v.last; }
            if( home[static_cast<std::size_t>(r)] < 0 ) fail();
        }
        auto put = [&](int& r) { if( r >= 0 ) r = home[static_cast<std::size_t>(r)]; };
        for( auto& st : out.steps ) {
            if( st.writes() ) put(st.dst);
            if( st.one() ) put(st.a);
            if( st.two() ) put(st.b);
            if( st.three() ) put(st.c);
        }
        for( auto& t : out.totals ) put(t.at);
        put(out.small_at);
    }

    void remove_unused() {
        for( bool changed = true; changed; ) {
            changed = false;
            std::unordered_set<int> read;
            for( const auto& t : out.totals ) read.insert(t.at);
            for( const auto& st : out.steps ) { if( st.one() ) read.insert(st.a); if( st.two() ) read.insert(st.b); if( st.three() ) read.insert(st.c); }
            std::vector<lane_step> kept;
            for( auto& st : out.steps ) {
                if( st.writes() && ! read.count(st.dst) ) { changed = true; continue; }
                kept.push_back(std::move(st));
            }
            out.steps = std::move(kept);
        }
    }

    bool run() {
        const std::string top = std::get<label_op>(in[l.first]).name;
        if( s.jumps.at(top).size() != 1 || ! std::holds_alternative<br_op>(in[l.last]) || l.last - l.first > 250 ) return false;
        for( const Loop& o : s.loops ) if( o.first > l.first && o.last < l.last ) inner.push_back(o);
        for( const auto& a : inner ) for( const auto& b : inner ) if( a.first < b.first && b.first < a.last ) return false;

        for( leave_at = l.first + 1; leave_at < l.last && ! std::holds_alternative<branch_op>(in[leave_at]); leave_at++ )
            if( ! std::holds_alternative<load_op>(in[leave_at]) && ! std::holds_alternative<binary_op>(in[leave_at]) ) return false;
        if( leave_at == l.last || leave_at - l.first > 4 ) return false;
        const auto& leave = std::get<branch_op>(in[leave_at]);
        const auto* test = std::get_if<binary_op>(&in[leave_at - 1]);
        if(! test || test->dst != leave.cond || leave.nonzero || test->a.literal || size_of(test->operand) != 8 ) return false;
        if( test->op != "ult" && test->op != "ule" && test->op != "slt" && test->op != "sle" ) return false;
        for( std::size_t k = l.first + 1; k < leave_at; k++ ) if( auto* b = std::get_if<binary_op>(&in[k]); b && b != test ) return false;
        i = s.root(test->a.text);
        if(! s.plain(i) || ! s.allocs.count(i) || ! s.fixed_in(test->b, l) ) return false;
        out.is_signed = test->op[0] == 's';
        out.equal     = test->op[2] == 'e';

        bool worth = false;
        for( std::size_t k = leave_at + 1; k < l.last; k++ ) {
            if( auto* t = label_in(in[k]) ) { auto a = s.labels.find(*t); if( a == s.labels.end() || a->second <= l.first || a->second > l.last ) return false; }
            else if( auto* w = std::get_if<storep_op>(&in[k]) ) {
                if( write || w->forced || w->via_lea || size_of(w->type) != 8 || is_tuple(w->type) || loop_of(k) ) return false;
                write = w;
            }
            else if( std::holds_alternative<deref_op>(in[k]) ) { if( write ) return false; }
            else if( ! std::holds_alternative<binary_op>(in[k]) && ! std::holds_alternative<cast_op>(in[k]) && ! std::holds_alternative<load_op>(in[k])
                  && ! std::holds_alternative<store_op>(in[k]) && ! std::holds_alternative<alloc_op>(in[k]) && ! std::holds_alternative<label_op>(in[k]) ) return false;
        }
        try {
            copies();
            liveness();
            shared();
            if( write ) {                                           // base + i * 8 + a constant
                Line at = line(Operand{ of(write->ptr), false }, 0);
                if( at.times != 8 || by != 1 || at.base.empty() || at.constant != static_cast<int>(at.constant) ) fail();
                out.writes = true;
                out.base   = Operand{ at.base, false };
                out.offset = at.constant;
                for( std::size_t k = leave_at + 1; k < l.last; k++ )            // it would be given up all the time
                    if( auto* d = std::get_if<deref_op>(&in[k]) ) if( from(Operand{ d->src, false }, at.base, 0) ) fail();
            }
            bool same = false;
            for( int round = 0; round < 16 && ! same; round++ ) {
                read_body();
                same = round > 0 && mixed == next_mixed && uneven == next_uneven && whole == next_whole && floats == next_floats && bounds == next_bounds;
                mixed = next_mixed; floats = next_floats; bounds = next_bounds; uneven = next_uneven; whole = next_whole;
            }
            if(! same ) fail();

            // Is there something that a loop inside can't do by itself? Turns of their own, an `if`, or a sum of floats
            for( const auto& o : inner ) {
                worth |= uneven.count(o.first) > 0;
                for( const auto& j : jumps ) worth |= j.from > o.first && j.from < o.last && j.to < o.last && j.to != o.first;      // an `if`
                for( const auto& [name, at] : stores ) if( is_float(s.allocs.at(name)) ) for( std::size_t k : at ) worth |= k > o.first && k < o.last;
            }
            worth |= inner.empty() && divisions >= 4;               // a loop inside that was all written
            if(! worth || (quick && ! by_any) ) fail();             // x / 10 is only a product, one by one
            remove_unused();
            assign();
        } catch( const Fail& ) { return false; }

        out.dst   = "lane" + tag;
        out.by    = by;
        out.type  = s.allocs.at(i);
        out.index = Operand{ i, false };
        out.limit = test->b;
        if(! out.limit.literal ) out.limit.text = s.root(out.limit.text);
        before.push_back(out);
        for( std::size_t k = 0; k < totals.size(); k++ ) {
            const auto& t = totals[k];
            const std::string made = "lanes" + std::to_string(k) + tag, sum = "lanesum" + std::to_string(k) + tag;
            before.push_back(vtotal_op{ made, t.type, out.totals[k].at, false });
            if( t.extreme ) { before.push_back(store_op{ t.name, Operand{ made, false } }); continue; }
            before.push_back(binary_op{ sum, "add", t.type, t.type, Operand{ t.name, false }, Operand{ made, false } });
            before.push_back(store_op{ t.name, Operand{ sum, false } });
        }
        before.push_back(store_op{ i, Operand{ out.dst, false } });
        return true;
    }
};

template<class Size>
Code turn_lanes(Code in, Size size_of) {
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    int n = 0;
    std::vector<std::size_t> searches;
    for( const Loop& l : s.loops ) {
        LaneMap<Size> m{ in, s, l, size_of, "_a" + std::to_string(searches.size()) };
        if( m.ahead() ) { before[l.first] = std::move(m.before); searches.push_back(l.first); }
    }
    for( const Loop& l : s.loops ) {
        bool searched = false;                                  // each one ends when it wants: better inside
        for( std::size_t at : searches ) searched |= at >= l.first && at <= l.last;
        if( searched ) continue;
        LaneMap<Size> m{ in, s, l, size_of, "_l" + std::to_string(n) };
        if( m.run() ) { before[l.first] = std::move(m.before); n++; }
    }
    n += static_cast<int>(searches.size());
    return n ? rebuild(in, before, {}) : in;
}

// ─────────────────────────────────────────────────────────────
//     while x != 0 { x = x & (x - 1); n++; }   ->   n = n + how many bits x has; x = 0
//
// With sums inside the number, two bits, four and eight at a time: the same work for any number, and no jumps.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code count_bits(Code in, Size size_of) {
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_set<std::size_t> gone;
    int n = 0;
    for( const Loop& l : s.loops ) {
        if( l.last - l.first > 14 || s.jumps[std::get<label_op>(in[l.first]).name].size() != 1 || ! std::holds_alternative<br_op>(in[l.last]) ) continue;
        std::vector<const binary_op*> ops;
        std::vector<const store_op*> stores;
        const branch_op* leave = nullptr;
        bool ok = true;
        for( std::size_t k = l.first + 1; k < l.last && ok; k++ ) {
            if( auto* b = std::get_if<binary_op>(&in[k]) ) ops.push_back(b);
            else if( auto* st = std::get_if<store_op>(&in[k]) ) stores.push_back(st);
            else if( auto* b = std::get_if<branch_op>(&in[k]) ) { ok = ! leave && ! b->nonzero && ops.size() == 1 && stores.empty(); leave = b; }
            else ok = std::holds_alternative<load_op>(in[k]);
            each_name(in[k], [&](std::string& d) { for( std::size_t u : s.uses[d] ) ok &= u > l.first && u <= l.last; }, [](std::string&) {});
        }
        if(! ok || ! leave || ops.size() != 4 || stores.size() != 2 || s.root(leave->cond) != ops[0]->dst ) continue;
        long long zero = 1, one = 0, step = 0;
        const binary_op *test = ops[0], *less = nullptr, *keep = nullptr, *more = nullptr;
        for( const auto* b : { ops[1], ops[2], ops[3] } ) (b->op == "sub" ? less : b->op == "and" ? keep : more) = b;
        if( test->op != "ne" || test->a.literal || ! decimal(test->b, zero) || zero != 0 || ! less || ! keep || ! more || more->op != "add" ) continue;
        const std::string x = s.root(test->a.text);
        auto is = [&](const Operand& o, const std::string& r) { return ! o.literal && s.root(o.text) == r; };
        auto wide = [&](const binary_op* b) { return size_of(b->operand) == 8 && size_of(b->result) == 8 && ! is_float(b->operand); };
        if( size_of(test->operand) != 8 || ! wide(less) || ! wide(keep) || ! wide(more) || ! is(less->a, x) || ! decimal(less->b, one) || one != 1
            || ! ((is(keep->a, x) && is(keep->b, less->dst)) || (is(keep->b, x) && is(keep->a, less->dst))) || ! decimal(more->b, step) || step != 1 || more->a.literal ) continue;
        const std::string total = s.root(more->a.text);
        auto variable = [&](const std::string& v) { return s.allocs.count(v) && s.plain(v) && size_of(s.allocs.at(v)) == 8 && s.defs[v].front() < l.first; };
        int right = 0;
        for( const auto* st : stores ) right += (s.root(st->target) == x && is(st->value, keep->dst)) || (s.root(st->target) == total && is(st->value, more->dst));
        // `x` is changed after both have read it
        if( right != 2 || x == total || ! variable(x) || ! variable(total) ) continue;

        const std::string tag = "_bits" + std::to_string(n++);
        const Ty w = make_ty(morgana_type::mu64);
        auto& b = before[l.first];
        int made = 0;
        auto op = [&](const char* what, const Operand& p, const Operand& q) {
            const std::string dst = "c" + std::to_string(made++) + tag;
            b.push_back(binary_op{ dst, what, w, w, p, q });
            return Operand{ dst, false };
        };
        auto lit = [](const char* v) { return Operand{ v, true }; };
        const Operand v{ x, false };
        const Operand two = op("sub", v, op("and", op("shr", v, lit("1")), lit("6148914691236517205")));                          // 0x5555...
        const Operand four = op("add", op("and", two, lit("3689348814741910323")), op("and", op("shr", two, lit("2")), lit("3689348814741910323")));   // 0x3333...
        const Operand eight = op("and", op("add", four, op("shr", four, lit("4"))), lit("1085102592571150095"));                 // 0x0f0f...
        const Operand all = op("shr", op("mul", eight, lit("72340172838076673")), lit("56"));                                     // 0x0101...
        b.push_back(binary_op{ "sum" + tag, "add", more->operand, more->result, Operand{ total, false }, all });
        b.push_back(store_op{ total, Operand{ "sum" + tag, false } });
        b.push_back(store_op{ x, lit("0") });
        b.push_back(br_op{ leave->target });
        for( std::size_t k = l.first; k <= l.last; k++ ) gone.insert(k);
    }
    return n ? rebuild(in, before, gone) : in;
}

// ─────────────────────────────────────────────────────────────
//     while i < j { t = a[i]; a[i] = a[j]; a[j] = t; i++; j -= 1; }
//
// 32 bytes of each side at a time, until both are near.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code reverse_ranges(Code in, Size size_of) {
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    int n = 0;
    for( const Loop& l : s.loops ) {
        if( l.last - l.first > 40 || s.jumps[std::get<label_op>(in[l.first]).name].size() != 1 || ! std::holds_alternative<br_op>(in[l.last]) ) continue;
        std::vector<std::size_t> reads, writes, steps, tests;
        bool ok = true;
        for( std::size_t k = l.first + 1; k < l.last && ok; k++ ) {
            if( auto* d = std::get_if<deref_op>(&in[k]) )       { ok = ! d->forced && ! d->via_lea; reads.push_back(k); }
            else if( auto* w = std::get_if<storep_op>(&in[k]) ) { ok = ! w->forced && ! w->via_lea; writes.push_back(k); }
            else if( std::holds_alternative<branch_op>(in[k]) ) tests.push_back(k);
            else if( auto* st = std::get_if<store_op>(&in[k]) ) {
                const std::string x = s.root(st->target);
                ok = s.allocs.count(x) && s.plain(x);
                if( ok && s.defs[x].front() < l.first ) steps.push_back(k);
                else ok &= s.writes[x].size() == 1;
            }
            else ok = std::holds_alternative<binary_op>(in[k]) || std::holds_alternative<load_op>(in[k]) || std::holds_alternative<alloc_op>(in[k]);
            each_name(in[k], [&](std::string& d) { for( std::size_t u : s.uses[d] ) ok &= u > l.first && u <= l.last; }, [](std::string&) {});
        }
        if(! ok || reads.size() != 2 || writes.size() != 2 || steps.size() != 2 || tests.size() != 1 || reads[1] > writes[0] || steps[0] < writes[1] || tests[0] > reads[0] ) continue;

        auto made = [&](const Operand& o) -> const Instruction* {       // through variables written once
            std::string r = o.literal ? "" : s.root(o.text);
            for( int depth = 0; depth < 4 && ! r.empty(); depth++ ) {
                auto d = s.defs.find(r);
                if( d == s.defs.end() ) return nullptr;
                if(! s.allocs.count(r) ) return d->second.size() == 1 && d->second[0] > l.first && d->second[0] < l.last ? &in[d->second[0]] : nullptr;
                if( s.writes[r].size() != 1 || s.writes[r][0] < l.first ) return nullptr;
                const Operand& v = std::get<store_op>(in[s.writes[r][0]]).value;
                if( v.literal ) return nullptr;
                r = s.root(v.text);
            }
            return nullptr;
        };
        const auto& leave = std::get<branch_op>(in[tests[0]]);
        auto* made_test = made(Operand{ leave.cond, false });
        auto* test = made_test ? std::get_if<binary_op>(made_test) : nullptr;
        if(! test || leave.nonzero || (test->op != "ult" && test->op != "slt") || test->a.literal || test->b.literal || size_of(test->operand) != 8 ) continue;
        const std::string i = s.root(test->a.text), j = s.root(test->b.text);
        auto steps_by = [&](const std::string& v, const char* op) {
            for( std::size_t k : steps ) {
                const auto& st = std::get<store_op>(in[k]);
                if( s.root(st.target) != v ) continue;
                auto* m = made(st.value);
                auto* b = m ? std::get_if<binary_op>(m) : nullptr;
                long long one = 0;
                return b && b->op == op && size_of(b->operand) == 8 && ! b->a.literal && s.root(b->a.text) == v && decimal(b->b, one) && one == 1;
            }
            return false;
        };
        if( i == j || ! s.allocs.count(i) || ! s.allocs.count(j) || size_of(s.allocs.at(i)) != 8 || size_of(s.allocs.at(j)) != 8 || ! steps_by(i, "add") || ! steps_by(j, "sub") ) continue;

        const Ty type = std::get<deref_op>(in[reads[0]]).type;
        const std::size_t size = size_of(type);
        std::string array;
        auto index = [&](const std::string& pointer) -> std::string {       // of a[index]
            auto* m = made(Operand{ pointer, false });
            auto* add = m ? std::get_if<binary_op>(m) : nullptr;
            if(! add || add->op != "add" || add->a.literal || add->b.literal || ! s.fixed_in(add->a, l) ) return "";
            const std::string base = s.root(add->a.text);
            if(! array.empty() && array != base ) return "";
            array = base;
            auto* t = made(add->b);
            auto* times = t ? std::get_if<binary_op>(t) : nullptr;
            long long v = 0;
            if( times && times->op == "mul" && decimal(times->b, v) && v == static_cast<long long>(size) && ! times->a.literal ) return s.root(times->a.text);
            return size == 1 ? s.root(add->b.text) : "";
        };
        auto type_ok = [&](const Ty& t) { return t.kind == type.kind; };
        const auto &r0 = std::get<deref_op>(in[reads[0]]), &r1 = std::get<deref_op>(in[reads[1]]);
        const auto &w0 = std::get<storep_op>(in[writes[0]]), &w1 = std::get<storep_op>(in[writes[1]]);
        if(! scalar(type) || size > 8 || ! type_ok(r1.type) || ! type_ok(w0.type) || ! type_ok(w1.type) ) continue;
        const std::string a0 = index(r0.src), a1 = index(r1.src), b0 = index(w0.ptr), b1 = index(w1.ptr);
        auto *v0 = made(w0.value), *v1 = made(w1.value);
        auto from = [&](const Instruction* v) -> std::string { return v == &in[reads[0]] ? a0 : v == &in[reads[1]] ? a1 : ""; };
        if( ! ((a0 == i && a1 == j) || (a0 == j && a1 == i)) || ! ((b0 == i && b1 == j) || (b0 == j && b1 == i)) || from(v0) != b1 || from(v1) != b0 ) continue;

        const std::string tag = "_z" + std::to_string(n++), skip = "Lreverse" + tag;
        const Ty w = make_ty(morgana_type::mu64);
        auto name = [&](const char* x) { return Operand{ x + tag, false }; };
        auto& b = before[l.first];
        b = {
            binary_op{ "some" + tag, test->op, test->operand, test->result, Operand{ i, false }, Operand{ j, false } },
            branch_op{ "some" + tag, skip, false },
            binary_op{ "li" + tag, "mul", w, w, Operand{ i, false }, Operand{ std::to_string(size), true } },
            binary_op{ "lj" + tag, "mul", w, w, Operand{ j, false }, Operand{ std::to_string(size), true } },
            binary_op{ "low" + tag, "add", w, w, Operand{ array, false }, name("li") },
            binary_op{ "high" + tag, "add", w, w, Operand{ array, false }, name("lj") },
            vreverse_op{ "moved" + tag, w, name("low"), name("high"), size },
            binary_op{ "ni" + tag, "add", s.allocs.at(i), s.allocs.at(i), Operand{ i, false }, name("moved") },
            binary_op{ "nj" + tag, "sub", s.allocs.at(j), s.allocs.at(j), Operand{ j, false }, name("moved") },
            store_op{ i, name("ni") },
            store_op{ j, name("nj") },
            label_op{ skip },
        };
    }
    return n ? rebuild(in, before, {}) : in;
}

// ─────────────────────────────────────────────────────────────
//     while j > 0 && a[j - 1] > x { a[j] = a[j - 1]; j -= 1; }
//
// Making room in a sorted array: four numbers of 64 bits at a time, while all of them are bigger.
// ─────────────────────────────────────────────────────────────
//     while j < n { if a[i] == b[j] { row[j + 1] = diagonal + 1; } else if row[j] > row[j + 1] { row[j + 1] = row[j]; } ... }
//
// A table made row by row: what a turn reads in `row[j]` is what the turn before left in `row[j + 1]`, so it stays in
// a register. Then the tests, that nobody can guess, can be selects, as nothing waits for the memory.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code carry_rows(Code in, Size size_of, bool shifts) {
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    int n = 0;
    for( const Loop& l : s.loops ) {
        const std::string number = std::to_string(n);
        VectorMap<Size> a{ in, s, l, size_of, "_h" + number, 0 }, b{ in, s, l, size_of, "_r" + number, 0 };
        if( shifts && a.shift() ) { before[l.first] = std::move(a.before); n++; }
        else if( b.carry() )      { before[l.first] = std::move(b.before); n++; }
    }
    return n ? rebuild(in, before, {}) : in;
}

// ─────────────────────────────────────────────────────────────
//     while i < n && a[i] == b[i] { i++; }        while s[i] != 0 { i++; }
//
// The first turns are answered 16 bytes at a time, without a jump for each one that the processor would have to
// guess. It never reads from a page that the loop itself doesn't. The loop only stays if it has two ways out, or if
// something that it read is used after it.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code scan_vectors(Code in, Size size_of) {
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_set<std::size_t> gone;
    int n = 0;
    for( const Loop& l : s.loops ) {
        VectorMap<Size> m{ in, s, l, size_of, "_c" + std::to_string(n), 0 };
        if(! m.scan() ) continue;
        before[l.first] = std::move(m.before);
        for( std::size_t k = l.first; k <= l.last && m.replaced; k++ ) gone.insert(k);
        n++;
    }
    return n ? rebuild(in, before, gone) : in;
}

// A loop of divisions where each one needs the one before, and nothing else: no memory, no calls.
inline bool slow_loop(const Code& in, const Loop& l) {
    bool divides = false;
    for( std::size_t k = l.first; k <= l.last; k++ ) {
        auto* b = std::get_if<binary_op>(&in[k]);
        divides |= b && b->op == "fdiv";
        if( ! b && ! std::holds_alternative<cast_op>(in[k]) && ! std::holds_alternative<load_op>(in[k]) && ! std::holds_alternative<store_op>(in[k])
            && ! std::holds_alternative<label_op>(in[k]) && ! std::holds_alternative<br_op>(in[k]) && ! std::holds_alternative<branch_op>(in[k])
            && ! std::holds_alternative<alloc_op>(in[k]) ) return false;
    }
    return divides;
}

// ─────────────────────────────────────────────────────────────
//     slow loop 1; work 1; slow loop 2; work 2   ->   slow loop 1; slow loop 2; work 1; work 2
//
// The processor does two slow loops at the same time if both fit in what it looks ahead. The work between them, that
// waits for the first one, takes that place: what the second loop doesn't need goes after it. Up to four together.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code delay_work(Code in, Size size_of) {
    constexpr int together = 4;
    std::unordered_set<std::string> done;                       // labels of the loops already seen
    std::string after;                                          // the label where the last one ends
    int chain = 0;

    for( bool again = true; again; ) {
        again = false;
        Shape s(in);
        for( const Loop& l : s.loops ) {
            const std::string name = std::get<label_op>(in[l.first]).name;
            if( done.count(name) || ! slow_loop(in, l) ) continue;
            done.insert(name);
            again = true;

            // it has one way out, to what follows
            auto* end = l.last + 1 < in.size() ? std::get_if<label_op>(&in[l.last + 1]) : nullptr;
            bool ok = end && s.jumps[name].size() == 1;
            for( std::size_t k = l.first + 1; k <= l.last && ok; k++ )
                if( auto* to = label_in(in[k]); to && ! std::holds_alternative<label_op>(in[k]) ) {
                    auto at = s.labels.find(*to);
                    ok = at != s.labels.end() && at->second >= l.first && at->second <= l.last + 1;
                }
            if( ok ) for( std::size_t u : s.jumps[end->name] ) ok &= u > l.first && u < l.last;
            if(! ok ) { after.clear(); chain = 0; break; }

            std::size_t start = l.first;                        // the block before it
            while( start > 1 && ! label_in(in[start - 1]) && ! std::holds_alternative<ret_op>(in[start - 1]) ) start--;
            auto* from = std::get_if<label_op>(&in[start - 1]);
            const bool follows = from && ! after.empty() && from->name == after;
            after = end->name;
            if(! follows || chain + 1 >= together ) { chain = 0; break; }

            struct Effect { std::unordered_set<std::string> reads, writes; };
            auto effect = [&](Instruction& i) {
                Effect e;
                each_name(i, [&](std::string& n) { e.writes.insert(n); }, [&](std::string& n) { e.reads.insert(n); e.reads.insert(s.root(n)); });
                if( auto* st = std::get_if<store_op>(&i) ) {
                    e.reads.clear();
                    if(! st->value.literal ) { e.reads.insert(st->value.text); e.reads.insert(s.root(st->value.text)); }
                    e.writes.insert(s.root(st->target));
                }
                return e;
            };
            auto meet = [](const std::unordered_set<std::string>& a, const std::unordered_set<std::string>& b) {
                for( const auto& x : a ) if( b.count(x) ) return true;
                return false;
            };
            struct Place { std::string base; long long at = 0; std::size_t size = 0; bool writes = false; };
            auto place = [&](const Instruction& i, Place& p) {          // false: it isn't a memory access
                std::string r;
                if( auto* d = std::get_if<deref_op>(&i) )       { r = s.root(d->src); p.size = size_of(d->type); }
                else if( auto* w = std::get_if<storep_op>(&i) ) { r = s.root(w->ptr); p.size = size_of(w->type); p.writes = true; }
                else return false;
                for( int depth = 0; depth < 6; depth++ ) {
                    auto d = s.defs.find(r);
                    long long v = 0;
                    auto* b = d != s.defs.end() && d->second.size() == 1 && ! s.allocs.count(r) ? std::get_if<binary_op>(&in[d->second[0]]) : nullptr;
                    if(! b || b->op != "add" || b->a.literal || ! decimal(b->b, v) ) break;
                    p.at += v;
                    r = s.root(b->a.text);
                }
                auto d = s.defs.find(r);
                const bool same = s.plain(r) && ! s.writes.count(r) && (d == s.defs.end() || d->second.size() == 1);
                p.base = same ? r : "";
                return true;
            };
            auto apart = [](const Place& a, const Place& b) {
                return (! a.writes && ! b.writes)
                    || (! a.base.empty() && a.base == b.base && (a.at + static_cast<long long>(a.size) <= b.at || b.at + static_cast<long long>(b.size) <= a.at));
            };

            Effect stay;                                        // of the loop, and of what stays before it
            std::vector<Place> memory;
            for( std::size_t k = l.first; k <= l.last; k++ ) {
                const Effect e = effect(in[k]);
                stay.reads.insert(e.reads.begin(), e.reads.end());
                stay.writes.insert(e.writes.begin(), e.writes.end());
            }
            std::vector<char> goes(l.first - start, 0);
            int floats = 0;
            for( std::size_t k = l.first; k-- > start; ) {
                const bool known = std::holds_alternative<binary_op>(in[k]) || std::holds_alternative<cast_op>(in[k]) || std::holds_alternative<load_op>(in[k])
                                || std::holds_alternative<store_op>(in[k])
                                || ((std::holds_alternative<deref_op>(in[k]) || std::holds_alternative<storep_op>(in[k])) && ! opaque(in[k]));
                if( ! known && ! std::holds_alternative<alloc_op>(in[k]) && ! std::holds_alternative<std::monostate>(in[k]) ) { floats = 0; ok = false; break; }
                const Effect e = effect(in[k]);
                bool can = known && ! meet(e.writes, stay.reads) && ! meet(e.writes, stay.writes) && ! meet(e.reads, stay.writes);
                for( const auto& n : e.reads ) can &= ! s.exposed.count(n);
                for( const auto& n : e.writes ) can &= ! s.exposed.count(n);
                Place p;
                const bool touches = place(in[k], p);
                for( std::size_t m = 0; m < memory.size() && touches && can; m++ ) can = apart(p, memory[m]);
                if( can ) {
                    goes[k - start] = 1;
                    auto* b = std::get_if<binary_op>(&in[k]);
                    floats += b && is_float(b->operand);
                    continue;
                }
                stay.reads.insert(e.reads.begin(), e.reads.end());
                stay.writes.insert(e.writes.begin(), e.writes.end());
                if( touches ) memory.push_back(p);
            }
            if(! ok || floats < 4 ) { chain = 0; break; }

            Code out(in.begin(), in.begin() + static_cast<std::ptrdiff_t>(start)), later;
            for( std::size_t k = start; k < l.first; k++ ) (goes[k - start] ? later : out).push_back(in[k]);
            out.insert(out.end(), in.begin() + static_cast<std::ptrdiff_t>(l.first), in.begin() + static_cast<std::ptrdiff_t>(l.last) + 2);
            for( auto& i : later ) out.push_back(std::move(i));
            out.insert(out.end(), in.begin() + static_cast<std::ptrdiff_t>(l.last) + 2, in.end());
            in = std::move(out);
            chain++;
            break;
        }
    }
    return in;
}

// ─────────────────────────────────────────────────────────────
// A loop that always does the same few turns has no loop: `i = 0; while i < 4 { ... i++; }`. Each turn gets
// jumps of its own, that the processor learns on their own, and addresses that are known.
// ─────────────────────────────────────────────────────────────
template<class Size>
bool unfold_loops(Code& in, Size size_of, int times, std::size_t word, std::size_t max_ops) {
    constexpr std::size_t max_turns = 8, max_function = 1600;
    const std::size_t max_slow_ops = max_ops * 5;
    Shape s(in);
    if( in.size() > max_function ) return false;

    for( const Loop& l : s.loops ) {
        if( s.jumps[std::get<label_op>(in[l.first]).name].size() != 1 || ! std::holds_alternative<br_op>(in[l.last]) ) continue;
        std::size_t at = l.first + 1;
        while( at < l.last && std::holds_alternative<load_op>(in[at]) ) at++;
        auto* test  = std::get_if<binary_op>(&in[at]);
        auto* leave = std::get_if<branch_op>(&in[at + 1]);
        long long bound = 0, value = 0, c = 0;
        if(! test || ! leave || leave->nonzero || leave->cond != test->dst || s.uses[test->dst].size() != 1 || test->a.literal
            || (test->op != "ult" && test->op != "ule" && test->op != "slt" && test->op != "sle")
            || size_of(test->operand) != word || ! decimal(test->b, bound) || (word < 4 && bound > 16000) ) continue;
        const std::string i = s.root(test->a.text);
        auto type = s.allocs.find(i);
        if( type == s.allocs.end() || ! s.plain(i) || ! scalar(type->second) || is_float(type->second) || size_of(type->second) != word ) continue;

        if( auto to = s.labels.find(leave->target); to == s.labels.end() || (to->second >= l.first && to->second <= l.last) ) continue;

        // what it has when the loop starts
        const store_op* start = nullptr;
        for( std::size_t k = l.first; k-- > 0 && ! start; ) {
            if( std::holds_alternative<label_op>(in[k]) || std::holds_alternative<br_op>(in[k]) || std::holds_alternative<ret_op>(in[k])
                || std::holds_alternative<prologue>(in[k]) ) break;
            if( auto* st = std::get_if<store_op>(&in[k]); st && s.root(st->target) == i ) start = st;
        }
        if(! start || ! decimal(start->value, value) ) continue;

        bool ok = true;
        std::size_t step_at = 0;
        for( std::size_t w : s.writes[i] ) if( w > l.first && w <= l.last ) { ok &= step_at == 0; step_at = w; }
        auto* st = step_at ? std::get_if<store_op>(&in[step_at]) : nullptr;
        if(! ok || ! st || st->value.literal ) continue;
        auto def = s.defs.find(s.root(st->value.text));
        if( def == s.defs.end() || def->second.size() != 1 || def->second[0] < l.first || def->second[0] > step_at ) continue;
        auto* next = std::get_if<binary_op>(&in[def->second[0]]);
        if(! next || next->op != "add" || size_of(next->operand) != word || size_of(next->result) != word
            || next->a.literal || s.root(next->a.text) != i || ! decimal(next->b, c) || c < 1 || (word < 4 && c > 16000) ) continue;
        for( std::size_t u : s.reads[i] ) if( u > l.first && u <= l.last ) ok &= u < step_at;
        for( std::size_t k = step_at; k < l.last; k++ ) ok &= ! label_in(in[k]);

        std::size_t turns = 0;
        const bool equal = test->op == "ule" || test->op == "sle";
        for( long long v = value; (equal ? v <= bound : v < bound) && turns <= max_turns; v += c ) turns++;
        if( turns == 0 || turns > max_turns ) continue;

        std::unordered_set<std::string> own, labels;
        std::size_t ops = 0;
        bool waits = false;                                     // see delay_work: it's worth more code
        for( std::size_t k = l.first + 1; k < l.last && ok; k++ ) {
            ok &= ! std::holds_alternative<move_op>(in[k]) && ! std::holds_alternative<ptr_to_op>(in[k]) && ! opaque(in[k])
               && ! std::holds_alternative<ret_op>(in[k]);
            if( auto* a = std::get_if<alloc_op>(&in[k]) ) ok &= scalar(a->type) && s.plain(a->dst);
            each_name(in[k], [&](std::string& d) { own.insert(d); }, [](std::string&) {});
            if( auto* x = std::get_if<label_op>(&in[k]) ) labels.insert(x->name);
            else ops += ! std::holds_alternative<load_op>(in[k]) && ! std::holds_alternative<alloc_op>(in[k]);
        }
        for( const Loop& o : s.loops ) waits |= o.first > l.first && o.last < l.last && slow_loop(in, o);
        if(! ok || ops * turns > (waits ? max_slow_ops : max_ops) ) continue;
        for( std::size_t u = 0; u < in.size() && ok; u++ )
            if( u < l.first || u > l.last ) each_name(in[u], [](std::string&) {}, [&](std::string& r) { ok &= ! own.count(r); });
        if(! ok ) continue;

        Code out(in.begin(), in.begin() + static_cast<std::ptrdiff_t>(l.first));
        const std::string tag = "_w" + std::to_string(times) + "_";
        for( std::size_t t = 0; t < turns; t++ ) {
            const std::string mine = tag + std::to_string(t), index = "at" + mine;
            out.push_back(binary_op{ index, "add", next->operand, next->result,
                Operand{ std::to_string(value + static_cast<long long>(t) * c), true }, Operand{ "0", true } });
            for( std::size_t x = l.first + 1; x < l.last; x++ ) {   // the names made before the test too
                if( x == at || x == at + 1 ) continue;
                Instruction copy = in[x];
                each_name(copy, [&](std::string& d) { d += mine; }, [&](std::string& u) {
                    if( auto* w = std::get_if<store_op>(&in[x]); w && &u == &std::get<store_op>(copy).target && s.root(u) == i ) { u = i; return; }
                    if( s.root(u) == i ) u = index;
                    else if( own.count(u) ) u += mine;
                });
                if( auto* to = label_in(copy) ) if( labels.count(*to) ) *to += mine;
                out.push_back(std::move(copy));
            }
        }
        out.push_back(br_op{ leave->target });
        out.insert(out.end(), in.begin() + static_cast<std::ptrdiff_t>(l.last) + 1, in.end());
        in = std::move(out);
        return true;
    }
    return false;
}

// ─────────────────────────────────────────────────────────────
// `x % d == 0` in a loop: nothing waits for the answer but a jump that was already guessed, so what counts is how
// many divisions can be going on at the same time. That is one with `div`, and several with `divsd`, which is exact
// for numbers of 52 bits. The backend tests that they are.
// ─────────────────────────────────────────────────────────────
template<class Size>
void quick_divisions(Code& in, Size size_of) {
    Shape s(in);
    for( const Loop& l : s.loops )
        for( std::size_t k = l.first; k < l.last; k++ ) {
            auto* b = std::get_if<binary_op>(&in[k]);
            if(! b || (b->op != "udiv" && b->op != "urem") || b->b.literal || size_of(b->operand) < 4 || size_of(b->operand) > 8
                || ! s.plain(b->dst) || s.uses[b->dst].empty() ) continue;
            bool only_tests = true;
            for( std::size_t u : s.uses[b->dst] ) {
                if( std::holds_alternative<load_op>(in[u]) ) continue;
                auto* t = std::get_if<binary_op>(&in[u]);
                only_tests &= t && is_comparison_op(t->op);
            }
            b->pipelined = only_tests;
        }
}

// ─────────────────────────────────────────────────────────────
// Two f64 divisions of the same block, where none needs the other, are done together. The first one waits for the
// second, with everything that uses it; the order of all the sums stays the same.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code pair_divisions(Code in, Size size_of) {
    constexpr std::size_t max_distance = 48;
    auto division = [&](const Instruction& i) {
        auto* b = std::get_if<binary_op>(&i);
        return b && b->op == "fdiv" && size_of(b->operand) == 8 ? b : nullptr;
    };
    for( std::size_t p = 0; p < in.size(); p++ ) {
        if(! division(in[p]) ) continue;
        std::size_t q = p + 1;
        while( q < in.size() && q - p < max_distance && ! label_in(in[q]) && ! std::holds_alternative<ret_op>(in[q]) && ! division(in[q]) ) q++;
        if( q >= in.size() || ! division(in[q]) ) continue;

        Shape s(in, false);
        struct Effect { std::unordered_set<std::string> reads, writes; bool loads = false, stores = false; };
        auto effect = [&](Instruction& i) {
            Effect e;
            each_name(i, [&](std::string& n) { e.writes.insert(n); }, [&](std::string& n) { e.reads.insert(s.root(n)); });
            if( auto* st = std::get_if<store_op>(&i) ) {
                e.reads.clear();
                if(! st->value.literal ) e.reads.insert(s.root(st->value.text));
                e.writes.insert(s.root(st->target));
            }
            e.loads  = std::holds_alternative<deref_op>(i);
            e.stores = std::holds_alternative<storep_op>(i);
            return e;
        };
        auto meet = [](const std::unordered_set<std::string>& a, const std::unordered_set<std::string>& b) {
            for( const auto& x : a ) if( b.count(x) ) return true;
            return false;
        };
        bool ok = true;
        for( std::size_t k = p; k <= q && ok; k++ ) {
            ok &= std::holds_alternative<binary_op>(in[k]) || std::holds_alternative<cast_op>(in[k]) || std::holds_alternative<load_op>(in[k])
               || std::holds_alternative<store_op>(in[k]) || std::holds_alternative<alloc_op>(in[k])
               || ((std::holds_alternative<deref_op>(in[k]) || std::holds_alternative<storep_op>(in[k])) && ! opaque(in[k]));
            each_name(in[k], [](std::string&) {}, [&](std::string& n) { ok &= ! s.exposed.count(s.root(n)); });
        }
        if(! ok ) continue;

        Code early, late;
        std::vector<Effect> waiting{ effect(in[p]) };
        const std::unordered_set<std::string> needs = waiting[0].reads;
        for( std::size_t k = p + 1; k <= q && ok; k++ ) {
            const Effect e = effect(in[k]);
            bool waits = false, blocked = false;
            for( const auto& w : waiting ) {
                waits   |= meet(w.writes, e.reads);
                blocked |= meet(e.writes, w.reads) || meet(e.writes, w.writes) || (e.stores && (w.loads || w.stores)) || (e.loads && w.stores);
            }
            waits |= blocked;                                   // it can't go before them
            if( k == q ) { ok = ! waits; break; }
            if( waits ) {
                ok &= ! meet(e.writes, needs);
                waiting.push_back(e);
                late.push_back(in[k]);
            }
            else early.push_back(in[k]);
        }
        if(! ok ) continue;
        const auto first = std::get<binary_op>(in[p]), second = std::get<binary_op>(in[q]);
        std::size_t to = p;
        for( auto& i : early ) in[to++] = std::move(i);
        in[to++] = vdiv_op{ first.dst, first.result, first.a, first.b, second.a, second.b };
        in[to++] = vhigh_op{ second.dst, second.result };
        for( auto& i : late ) in[to++] = std::move(i);
        p = q;
    }
    return in;
}

// ─────────────────────────────────────────────────────────────
// `a[row * n + i]`, when only `i` changes in the loop: `a + row * n` is done once, before it, and
// what is left (a base, one index and a constant) fits in the instruction that uses the memory.
// ─────────────────────────────────────────────────────────────
template<class Size>
Code split_addresses(Code in, Size size_of) {
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    int n = 0;

    auto wide = [&](const binary_op* b) { return b && size_of(b->operand) == 8 && size_of(b->result) == 8; };
    auto made_by = [&](const Operand& o, const Loop& l, std::size_t& at) -> const binary_op* {
        if( o.literal ) return nullptr;
        const std::string r = s.root(o.text);
        auto d = s.defs.find(r);
        if(! s.plain(r) || s.allocs.count(r) || d == s.defs.end() || d->second.size() != 1 ) return nullptr;
        at = d->second[0];
        return at > l.first && at < l.last ? std::get_if<binary_op>(&in[at]) : nullptr;
    };

    for( const Loop& l : s.loops ) {
        bool simple = true;
        for( const Loop& o : s.loops ) simple &= ! (o.first > l.first && o.last < l.last);
        for( std::size_t i = l.first; i <= l.last && simple; i++ )
            simple = ! opaque(in[i]);
        if(! simple ) continue;

        std::unordered_map<std::string, std::string> bases;
        for( std::size_t i = l.first; i < l.last; i++ ) {
            auto* p = std::get_if<binary_op>(&in[i]);
            if(! wide(p) || p->op != "add" || p->a.literal || p->b.literal || ! s.plain(p->dst) || s.defs[p->dst].size() != 1 ) continue;
            bool address = ! s.uses[p->dst].empty();
            for( std::size_t u : s.uses[p->dst] )
                address &= std::holds_alternative<load_op>(in[u]) || std::holds_alternative<deref_op>(in[u]) || std::holds_alternative<storep_op>(in[u]);
            if(! address || ! s.fixed_in(p->a, l) ) continue;

            // index = fixed terms + one that changes + constant
            std::size_t at = i;
            long long scale = 1, constant = 0;
            Operand index = p->b;
            if( auto* m = made_by(index, l, at); wide(m) && m->op == "mul" && decimal(m->b, scale)
                && (scale == 2 || scale == 4 || scale == 8 || scale == 1) && ! m->a.literal ) index = m->a;
            else { scale = 1; at = i; }

            struct Term { std::string name; bool minus; };
            std::vector<Term> fixed;
            std::string moving;
            bool ok = true;
            int steps = 0;
            auto flatten = [&](auto& self, const Operand& o, bool minus, std::size_t from) -> void {
                long long v = 0;
                if(! ok || ++steps > 12 ) { ok = false; return; }
                if( o.literal ) { ok &= decimal(o, v) && v < 1000000; constant += minus ? -v : v; return; }
                if( s.fixed_in(o, l) ) { fixed.push_back({ s.root(o.text), minus }); return; }
                std::size_t d = 0;
                if( auto* b = made_by(o, l, d); wide(b) && d < from && (b->op == "add" || b->op == "sub") ) {
                    self(self, b->a, minus, d);
                    self(self, b->b, minus != (b->op == "sub"), d);
                    return;
                }
                const std::string r = s.root(o.text);
                auto t = s.types.find(r);
                ok &= ! minus && moving.empty() && s.plain(r) && t != s.types.end() && scalar(t->second) && size_of(t->second) == 8;
                for( std::size_t w : s.defs[r] ) ok &= w < from || w > i;       // still the same value here
                moving = r;
            };
            flatten(flatten, index, false, at);
            if(! ok || moving.empty() || fixed.empty() ) continue;

            std::sort(fixed.begin(), fixed.end(), [](const Term& a, const Term& b) { return a.name < b.name; });
            std::string key = s.root(p->a.text) + "*" + std::to_string(scale);
            for( auto& f : fixed ) key += (f.minus ? " -" : " +") + f.name;
            if(! bases.count(key) ) {
                if( bases.size() >= 4 ) continue;
                const std::string t = "_a" + std::to_string(n++);
                auto& b = before[l.first];
                Operand sum{ fixed[0].name, false };
                if( fixed[0].minus ) {
                    b.push_back(binary_op{ "t" + t, "sub", p->operand, p->result, Operand{ "0", true }, sum });
                    sum = Operand{ "t" + t, false };
                }
                for( std::size_t k = 1; k < fixed.size(); k++ ) {
                    const std::string x = "t" + std::to_string(k) + t;
                    b.push_back(binary_op{ x, fixed[k].minus ? "sub" : "add", p->operand, p->result, sum, Operand{ fixed[k].name, false } });
                    sum = Operand{ x, false };
                }
                if( scale != 1 ) {
                    b.push_back(binary_op{ "scaled" + t, "mul", p->operand, p->result, sum, Operand{ std::to_string(scale), true } });
                    sum = Operand{ "scaled" + t, false };
                }
                b.push_back(binary_op{ "base" + t, "add", p->operand, p->result, Operand{ s.root(p->a.text), false }, sum });
                bases[key] = "base" + t;
            }

            const std::string t = "_x" + std::to_string(n++);
            auto& b = before[i];
            Operand rest{ moving, false };
            if( constant ) {
                b.push_back(binary_op{ "off" + t, constant < 0 ? "sub" : "add", p->operand, p->result, rest,
                    Operand{ std::to_string(constant < 0 ? -constant : constant), true } });
                rest = Operand{ "off" + t, false };
            }
            if( scale != 1 ) {
                b.push_back(binary_op{ "idx" + t, "mul", p->operand, p->result, rest, Operand{ std::to_string(scale), true } });
                rest = Operand{ "idx" + t, false };
            }
            p->a = Operand{ bases[key], false };
            p->b = rest;
        }
    }
    return n ? rebuild(in, before, {}) : in;
}

// The blocks that return and that the code has to jump over go to the end of the function:
//
//     jnz on; x; ret; on:   ->   jz out; on: ... out: x; ret
//
// The first test of the function stays: the prologue wants to answer it (see early_return).
inline Code sink_returns(Code in) {
    if( in.size() < 4 || (! std::holds_alternative<ret_op>(in[in.size() - 2]) && ! std::holds_alternative<br_op>(in[in.size() - 2])) ) return in;

    // a block that nothing falls into and that returns can be anywhere
    {
        auto ends = [&](std::size_t k) { return std::holds_alternative<ret_op>(in[k]) || std::holds_alternative<br_op>(in[k]); };
        Code tail;
        std::unordered_set<std::size_t> gone;
        for( std::size_t i = 2; i + 2 < in.size(); i++ ) {
            if( ! std::holds_alternative<label_op>(in[i]) || ! ends(i - 1) ) continue;
            std::size_t r = i + 1;
            while( r + 2 < in.size() && r - i < 24 && ! label_in(in[r]) && ! std::holds_alternative<ret_op>(in[r]) ) r++;
            if( ! std::holds_alternative<ret_op>(in[r]) || r + 2 >= in.size() ) continue;
            std::unordered_set<std::string> own;
            for( std::size_t k = i; k <= r; k++ ) each_name(in[k], [&](std::string& d) { own.insert(d); }, [](std::string&) {});
            bool ok = true;
            for( std::size_t k = r + 1; k < in.size(); k++ ) each_name(in[k], [](std::string&) {}, [&](std::string& u) { ok &= ! own.count(u); });
            if(! ok ) continue;
            for( std::size_t k = i; k <= r; k++ ) { gone.insert(k); tail.push_back(in[k]); }
            i = r;
        }
        if(! tail.empty() ) {
            std::unordered_map<std::size_t, Code> before;
            before[in.size() - 1] = std::move(tail);
            in = rebuild(in, before, gone);
        }
    }

    Shape s(in, false);
    Code tail;
    std::unordered_set<std::size_t> gone;
    bool first = true;
    int n = 0;

    for( std::size_t i = 1; i + 2 < in.size(); i++ ) {
        auto* over = std::get_if<br_op>(&in[i]);
        auto* test = std::get_if<branch_op>(&in[i]);
        if(! over && ! test ) continue;
        if( test && std::exchange(first, false) ) continue;
        if( over && ! std::holds_alternative<label_op>(in[i + 1]) ) continue;

        const std::string target = over ? over->target : test->target;
        auto to = s.labels.find(target);
        if( to == s.labels.end() || to->second < i + 2 || to->second - i > 24 || ! std::holds_alternative<ret_op>(in[to->second - 1]) ) continue;
        const std::size_t r = to->second - 1;

        std::unordered_set<std::string> own;            // its names aren't used after it
        for( std::size_t k = i + 1; k <= r; k++ ) each_name(in[k], [&](std::string& d) { own.insert(d); }, [](std::string&) {});
        bool ok = true;
        for( std::size_t k = r + 1; k < in.size(); k++ ) each_name(in[k], [](std::string&) {}, [&](std::string& u) { ok &= ! own.count(u); });
        if(! ok ) continue;

        if( over ) gone.insert(i);
        else {
            const std::string out = "Lreturn" + std::to_string(n++);
            test->nonzero = ! test->nonzero;
            test->target  = out;
            tail.push_back(label_op{ out });
        }
        for( std::size_t k = i + 1; k <= r; k++ ) { gone.insert(k); tail.push_back(in[k]); }
        i = r;
    }
    if( tail.empty() ) return in;
    std::unordered_map<std::size_t, Code> before;
    before[in.size() - 1] = std::move(tail);
    return rebuild(in, before, gone);
}

// ─────────────────────────────────────────────────────────────
// Loop rotation
//
//     top: cond; jz exit; body; br top; exit:
//  -> top: cond; jz exit; in: body; cond'; jnz in; exit:
//
// One jump per turn instead of two. The condition can have several tests (`a && b`). It is copied
// with fresh names, and only when it is short and without side effects.
// ─────────────────────────────────────────────────────────────
inline std::vector<Instruction> rotate_loops(std::vector<Instruction> in) {
    constexpr std::size_t max_header = 16;
    Shape s(in, false);

    struct Header { std::size_t first, last; };                 // last: the last conditional branch
    auto header_of = [&](std::size_t label, std::size_t back, Header& h) {
        bool found = false;
        std::string exit;
        for( std::size_t k = label + 1; k < back && k <= label + max_header; k++ ) {
            if( auto* b = std::get_if<branch_op>(&in[k]) ) {
                if( found ) {
                    auto t = s.labels.find(b->target);
                    if( b->target != exit || t == s.labels.end() || t->second < back ) break;
                }
                exit = b->target;
                h = { label + 1, k };
                found = k > label + 1;
                if(! found ) return false;
                continue;
            }
            if(! std::holds_alternative<binary_op>(in[k]) && ! std::holds_alternative<cast_op>(in[k])
                && ! std::holds_alternative<deref_op>(in[k]) && ! std::holds_alternative<load_op>(in[k]) ) break;
        }
        return found;
    };

    std::unordered_map<std::size_t, Header> rotated;            // `br` index -> header
    std::unordered_map<std::size_t, std::string> entry;         // branch index -> label after it
    std::unordered_map<std::size_t, std::vector<std::size_t>> by_header;
    for( std::size_t i = 0; i < in.size(); i++ ) {
        auto* b = std::get_if<br_op>(&in[i]);
        if(! b ) continue;
        auto l = s.labels.find(b->target);
        Header h;
        if( l == s.labels.end() || l->second >= i || ! header_of(l->second, i, h) ) continue;
        by_header[l->second].push_back(i);
        rotated[i]    = h;
        entry[h.last] = b->target + "_in";
    }

    // a value made in the header and read after it has two makers now: it becomes a variable
    std::unordered_map<std::size_t, std::pair<std::string, Ty>> variable;   // instruction -> its variable
    for( auto& [label, backs] : by_header ) {
        const Header h = rotated[backs[0]];
        for( std::size_t k = h.first; k <= h.last; k++ ) {
            const std::string* dst = nullptr;
            if( auto* o = std::get_if<binary_op>(&in[k]) )     dst = &o->dst;
            else if( auto* o = std::get_if<cast_op>(&in[k]) )  dst = &o->dst;
            else if( auto* o = std::get_if<deref_op>(&in[k]) ) dst = &o->dst;
            if(! dst ) continue;
            bool outside = false;
            for( std::size_t u : s.uses[*dst] ) outside |= u < h.first || u > h.last;
            auto t = s.types.find(*dst);
            if(! outside ) continue;
            if( t == s.types.end() || ! scalar(t->second) || ! s.plain(*dst) ) {
                for( std::size_t b : backs ) rotated.erase(b);
                entry.erase(h.last);
                for( std::size_t j = h.first; j <= h.last; j++ ) variable.erase(j);
                break;
            }
            variable[k] = { *dst + "_v", t->second };
        }
    }
    if(! variable.empty() ) {
        std::unordered_map<std::string, std::string> to;
        for( auto& [k, v] : variable ) to[v.first.substr(0, v.first.size() - 2)] = v.first;
        for( auto& ins : in ) {
            each_name(ins, [](std::string&) {}, [&](std::string& n) {
                if( auto f = to.find(s.root(n)); f != to.end() ) n = f->second;
            });
        }
    }

    std::vector<Instruction> out;
    out.reserve(in.size() + rotated.size() * max_header);
    for( std::size_t i = 0; i < 2 && i < in.size(); i++ ) {     // prologue, names of the parameters
        if( i == 1 && ! std::holds_alternative<destroyer_op>(in[i]) )
            for( auto& [k, v] : variable ) out.push_back(alloc_op{ v.first, v.second });
        out.push_back(in[i]);
        if( i == 1 && std::holds_alternative<destroyer_op>(in[i]) )
            for( auto& [k, v] : variable ) out.push_back(alloc_op{ v.first, v.second });
    }

    for( std::size_t i = 2; i < in.size(); i++ ) {
        auto r = rotated.find(i);
        if( r == rotated.end() ) {
            out.push_back(in[i]);
            if( auto v = variable.find(i); v != variable.end() ) {
                std::string dst;
                each_name(in[i], [&](std::string& d) { dst = d; }, [](std::string&) {});
                out.push_back(store_op{ v->second.first, Operand{ dst, false } });
            }
            if( auto e = entry.find(i); e != entry.end() ) out.push_back(label_op{ e->second });
            continue;
        }

        std::unordered_map<std::string, std::string> fresh;
        for( std::size_t k = r->second.first; k < r->second.last; k++ ) {
            Instruction c = in[k];
            std::string dst;
            each_name(c,
                [&](std::string& n) { dst = fresh[n] = n + "_r" + std::to_string(i); n = dst; },
                [&](std::string& n) { if( auto f = fresh.find(n); f != fresh.end() ) n = f->second; });
            out.push_back(std::move(c));
            if( auto v = variable.find(k); v != variable.end() ) out.push_back(store_op{ v->second.first, Operand{ dst, false } });
        }

        branch_op back = std::get<branch_op>(in[r->second.last]);
        const std::string exit = back.target;
        if( auto f = fresh.find(back.cond); f != fresh.end() ) back.cond = f->second;
        const std::string& inside = entry[r->second.last];

        // after the header, does the code leave the function? Then the loop goes on at the target
        std::size_t k = r->second.last + 1;
        while( k < in.size() && ! std::holds_alternative<ret_op>(in[k]) && ! label_in(in[k]) ) k++;
        if( k < in.size() && std::holds_alternative<ret_op>(in[k]) ) {
            out.push_back(back);
            out.push_back(br_op{ inside });
            continue;
        }

        back.target  = inside;
        back.nonzero = ! back.nonzero;
        out.push_back(back);
        out.push_back(br_op{ exit });
    }
    return out;
}

// ─────────────────────────────────────────────────────────────
//     in: body (jz next); next: i++; cond; jnz in
//  -> br in; next: i++; cond; jz out; in: body (jz next); br next; out:
//
// An `if` that skips the end of the body goes straight to the next turn: one taken jump, not two.
// ─────────────────────────────────────────────────────────────
inline Code turn_loops(Code in) {
    constexpr std::size_t max_step = 14;
    int made = 0;

    // labels of the same place become one
    std::unordered_map<std::string, std::string> same;
    Code merged;
    for( auto& ins : in ) {
        auto* l = std::get_if<label_op>(&ins);
        auto* before = merged.empty() ? nullptr : std::get_if<label_op>(&merged.back());
        if( l && before ) same[l->name] = before->name;
        else              merged.push_back(std::move(ins));
    }
    in = std::move(merged);
    for( auto& ins : in )
        if( auto* l = label_in(ins) )
            if( auto f = same.find(*l); f != same.end() ) *l = f->second;

    for( bool again = true; again; ) {
        again = false;
        Shape s(in, false);
        for( std::size_t t = 1; t + 1 < in.size() && ! again; t++ ) {
            auto* back = std::get_if<branch_op>(&in[t]);
            if(! back || back->target.rfind("Lnext", 0) == 0 ) continue;
            auto to = s.labels.find(back->target);
            if( to == s.labels.end() || to->second >= t ) continue;
            const std::size_t b = to->second;

            std::size_t j = t;                              // the last label: where the step begins
            while( j > b && ! std::holds_alternative<label_op>(in[j]) ) j--;
            if( j == b || t - j > max_step ) continue;
            const std::string join = std::get<label_op>(in[j]).name;

            bool ok = true, skips = false;
            for( std::size_t k = j + 1; k < t; k++ )
                ok &= std::holds_alternative<binary_op>(in[k]) || std::holds_alternative<cast_op>(in[k])
                   || std::holds_alternative<load_op>(in[k])   || std::holds_alternative<store_op>(in[k]);
            for( std::size_t k = b + 1; k < j && ok; k++ ) {
                if( auto* l = std::get_if<label_op>(&in[k]) ) {
                    for( std::size_t u : s.jumps[l->name] ) ok &= u > b && u < k;
                    continue;
                }
                auto* br = std::get_if<branch_op>(&in[k]);
                skips |= br && br->target == join;
            }
            for( std::size_t u : s.jumps[join] ) ok &= u > b && u < j;
            if(! ok || ! skips ) continue;

            // what the step uses from the body is made after it now
            std::unordered_map<std::string, std::size_t> body;
            std::size_t branches = j;                       // up to here, the body always runs
            for( std::size_t k = b + 1; k < j; k++ ) {
                each_name(in[k], [&](std::string& d) { body[d] = k; }, [](std::string&) {});
                if( branches == j && label_in(in[k]) ) branches = k;
            }
            std::unordered_set<std::string> wanted;
            for( std::size_t k = j + 1; k <= t; k++ )
                each_name(in[k], [](std::string&) {}, [&](std::string& n) {
                    const std::string r = s.root(n);
                    if( auto d = body.find(r); d != body.end() ) {
                        wanted.insert(r);
                        ok &= s.plain(r) && s.types.count(r) && scalar(s.types.at(r))
                           && (std::holds_alternative<alloc_op>(in[d->second]) || d->second < branches);
                    }
                    else if( body.count(n) ) ok &= s.plain(r);
                });
            if(! ok ) continue;

            Code out(in.begin(), in.begin() + static_cast<std::ptrdiff_t>(b));
            std::unordered_map<std::string, std::string> variable;
            for( const auto& r : wanted ) {
                const bool is_alloc = std::holds_alternative<alloc_op>(in[body[r]]);
                alloc_op a{};
                a.dst  = is_alloc ? r : r + "_t";
                a.type = s.types.at(r);
                out.push_back(a);
                if(! is_alloc ) variable[r] = a.dst;
            }
            auto rename = [&](Instruction& ins, bool roots) {
                each_name(ins, [](std::string&) {}, [&](std::string& n) {
                    const std::string r = s.root(n);
                    if( auto v = variable.find(r); v != variable.end() ) n = v->second;
                    else if( roots && body.count(n) ) n = r;
                });
            };

            const std::string id = std::to_string(made++), next = "Lnext" + id + "_in", inside = "Lturn" + id, leave = "Lleave" + id;
            out.push_back(br_op{ inside });
            out.push_back(label_op{ next });
            for( std::size_t k = j + 1; k < t; k++ ) { rename(in[k], true); out.push_back(in[k]); }
            branch_op test = *back;
            { Instruction x = test; rename(x, true); test = std::get<branch_op>(x); }
            const std::string old = back->target;
            test.target  = leave;
            test.nonzero = ! test.nonzero;
            out.push_back(test);
            out.push_back(label_op{ inside });
            for( std::size_t k = b + 1; k < j; k++ ) {
                // it is before the loop now: a second one would be another place with the same name
                if( auto* a = std::get_if<alloc_op>(&in[k]); a && wanted.count(a->dst) ) continue;
                rename(in[k], false);
                out.push_back(in[k]);
                for( const auto& [r, v] : variable )
                    if( body[r] == k ) out.push_back(store_op{ v, Operand{ r, false } });
            }
            out.push_back(br_op{ next });
            out.push_back(label_op{ leave });
            for( std::size_t k = t + 1; k < in.size(); k++ ) out.push_back(in[k]);
            for( auto& ins : out )
                if( auto* l = label_in(ins) ) {
                    if( *l == join ) *l = next;
                    else if( *l == old ) *l = inside;
                }
            in = std::move(out);
            again = true;
        }
    }
    return in;
}

// `x as u64`, x a smaller integer: a register always has it extended to 64 bits, so it's the same register. Only for
// what looks at the size of its operands, and not of the values: operations of 64 bits.
template<class Size>
void drop_casts(Code& in, Size size_of) {
    Shape s(in, false);
    for( auto& ins : in ) {
        auto* c = std::get_if<cast_op>(&ins);
        if( c && ! is_float(c->from) && ! is_float(c->to) && scalar(c->from) && scalar(c->to) && size_of(c->from) == 8 && size_of(c->to) < 8 ) {
            // only stored in memory: the store takes the bytes it needs
            const std::string from = s.root(c->src);
            bool ok = s.plain(from) && ! s.allocs.count(from) && s.defs[from].size() == 1 && s.plain(c->dst) && s.defs[c->dst].size() == 1 && ! s.uses[c->dst].empty();
            for( std::size_t u : s.uses[c->dst] ) {
                auto* w = std::get_if<storep_op>(&in[u]);
                ok &= w && ! w->forced && size_of(w->type) == size_of(c->to) && ! is_float(w->type) && (w->value.literal || s.root(w->value.text) == c->dst) && s.root(w->ptr) != c->dst;
            }
            if( ok ) { const std::string dst = c->dst; ins = load_op{ dst, from }; continue; }
        }
        if(! c || is_float(c->from) || is_float(c->to) || ! scalar(c->from) || ! scalar(c->to) || size_of(c->to) != 8 || size_of(c->from) >= 8 ) continue;
        const std::string from = s.root(c->src);
        if(! s.plain(from) || s.allocs.count(from) || s.defs[from].size() != 1 || ! s.plain(c->dst) || s.defs[c->dst].size() != 1 || s.uses[c->dst].empty() ) continue;
        bool ok = s.types.count(from) && s.types.at(from).kind == c->from.kind;
        for( std::size_t u : s.uses[c->dst] ) {
            auto* b = std::get_if<binary_op>(&in[u]);
            ok &= b && size_of(b->operand) == 8 && ! is_float(b->operand);
        }
        if( ok ) { const std::string dst = c->dst; ins = load_op{ dst, from }; }
    }
}

// ─────────────────────────────────────────────────────────────
// Is a variable 0? What is true in all the ways to a place is known there, copies too, and a test that was already
// answered goes away. A call that passes something that isn't 0 says it, for a function that starts with that test.
// ─────────────────────────────────────────────────────────────
template<class Size>
void answered_tests(Code& in, Size size_of) {
    Shape s(in, false);
    if( in.size() > 4000 ) return;
    using Facts = std::map<std::string, bool>;                  // is it 0?
    std::unordered_map<std::string, Facts> at;                  // of a label. Without one, nothing got there yet
    struct Test { std::string name; bool equal; };
    bool changed = false;

    auto whole = [&](const Ty& t) { return scalar(t) && ! is_float(t) && ! is_wide(t) && ! is_vec(t); };
    auto meet = [&](const std::string& label, const Facts& now) {
        auto known = at.find(label);
        if( known == at.end() ) { at[label] = now; changed = true; return; }
        for( auto f = known->second.begin(); f != known->second.end(); ) {
            auto n = now.find(f->first);
            if( n == now.end() || n->second != f->second ) { f = known->second.erase(f); changed = true; }
            else ++f;
        }
    };
    auto read = [&](bool last) {
        Facts now;
        std::map<std::string, Test> tests;
        bool here = true;                                       // does anything get here?
        auto written = [&](const std::string& x) {
            now.erase(x);
            for( auto t = tests.begin(); t != tests.end(); ) t = t->second.name == x || t->first == x ? tests.erase(t) : std::next(t);
        };
        for( std::size_t k = 0; k < in.size(); k++ ) {
            if( auto* l = std::get_if<label_op>(&in[k]) ) {
                if( here ) meet(l->name, now);
                auto known = at.find(l->name);
                here = known != at.end();
                now = here ? known->second : Facts{};
                tests.clear();
                if( ! here && last ) in[k] = std::monostate{};
                continue;
            }
            if(! here ) {                                       // nothing gets here anymore
                if( last && ! std::holds_alternative<alloc_op>(in[k]) && ! std::holds_alternative<epilogue>(in[k]) ) in[k] = std::monostate{};
                continue;
            }
            if( auto* st = std::get_if<store_op>(&in[k]) ) {
                const std::string x = s.root(st->target);
                std::optional<bool> zero;
                long long v = 0;
                if( decimal(st->value, v) ) { if( v < 128 ) zero = v == 0; }
                else if(! st->value.literal ) {
                    const std::string y = s.root(st->value.text);
                    auto f = now.find(y);
                    auto a = s.types.find(x), b = s.types.find(y);
                    if( f != now.end() && a != s.types.end() && b != s.types.end() && a->second.kind == b->second.kind ) zero = f->second;
                }
                written(x);
                if( zero && s.plain(x) && s.types.count(x) && whole(s.types.at(x)) ) now[x] = *zero;
                continue;
            }
            if( auto* b = std::get_if<br_op>(&in[k]) ) { meet(b->target, now); here = false; continue; }
            if( std::holds_alternative<ret_op>(in[k]) ) { here = false; continue; }
            if( auto* b = std::get_if<branch_op>(&in[k]) ) {
                auto t = tests.find(s.root(b->cond));
                if( t == tests.end() ) { meet(b->target, now); continue; }
                const Test test = t->second;
                const bool zero = b->nonzero == test.equal;     // when it jumps
                auto f = now.find(test.name);
                if( f != now.end() ) {
                    const bool jumps = f->second == zero;
                    if( jumps ) { meet(b->target, now); here = false; }
                    if( last ) { if( jumps ) in[k] = br_op{ b->target }; else in[k] = std::monostate{}; }
                    continue;
                }
                Facts there = now;
                there[test.name] = zero;
                meet(b->target, there);
                now[test.name] = ! zero;
                continue;
            }
            if( auto* c = std::get_if<call_op>(&in[k]); c && last ) {
                c->not_zero = 0;
                for( std::size_t a = 0; a < c->args.size() && a < 32; a++ ) {
                    long long v = 0;
                    if( c->args[a].literal ) { if( decimal(c->args[a], v) && v > 0 && v < 128 ) c->not_zero |= 1u << a; continue; }
                    auto f = now.find(s.root(c->args[a].text));
                    if( f != now.end() && ! f->second ) c->not_zero |= 1u << a;
                }
            }
            if( std::holds_alternative<load_op>(in[k]) || std::holds_alternative<destroyer_op>(in[k]) ) continue;
            each_name(in[k], [&](std::string& d) { written(d); }, [](std::string&) {});
            if( auto* b = std::get_if<binary_op>(&in[k]); b && (b->op == "eq" || b->op == "ne") && ! b->a.literal && b->b.literal && whole(b->operand) ) {
                const std::string x = s.root(b->a.text);
                auto t = s.types.find(x);
                long long v = 1;
                if( decimal(b->b, v) && v == 0 && s.plain(x) && t != s.types.end() && whole(t->second) && size_of(t->second) == size_of(b->operand) ) tests[b->dst] = { x, b->op == "eq" };
            }
        }
    };
    for( int round = 0; round < 20; round++ ) {
        changed = false;
        read(false);
        if(! changed ) { read(true); break; }
    }

    // jnz a; br b:   ->   jz b; br a    when `b` is above: going around takes one jump, not two
    std::unordered_map<std::string, std::size_t> labels;
    for( std::size_t k = 0; k < in.size(); k++ ) {
        if( auto* l = std::get_if<label_op>(&in[k]) ) { labels[l->name] = k; continue; }
        auto* b = std::get_if<branch_op>(&in[k]);
        auto* o = b && k + 1 < in.size() ? std::get_if<br_op>(&in[k + 1]) : nullptr;
        if(! o || ! labels.count(o->target) ) continue;
        std::swap(b->target, o->target);
        b->nonzero = ! b->nonzero;
    }

    // a short block that nothing falls into goes to the place of the last jump to it
    in.erase(std::remove_if(in.begin(), in.end(), [](const Instruction& i) { return std::holds_alternative<std::monostate>(i); }), in.end());
    auto leaves = [&](std::size_t k) { return std::holds_alternative<br_op>(in[k]) || std::holds_alternative<ret_op>(in[k]); };
    for( std::size_t k = 2; k + 2 < in.size(); k++ ) {
        const auto* l = std::get_if<label_op>(&in[k]);
        if(! l || ! leaves(k - 1) ) continue;
        std::size_t end = k + 1;
        while( end + 1 < in.size() && end - k < 10 && ! label_in(in[end]) && ! std::holds_alternative<label_op>(in[end]) && ! std::holds_alternative<ret_op>(in[end]) ) end++;
        if(! std::holds_alternative<br_op>(in[end]) ) continue;
        std::size_t from = 0;
        bool above = false;                                     // the top of a loop stays
        for( std::size_t q = 0; q < in.size(); q++ ) {
            const auto* b = std::get_if<br_op>(&in[q]);
            if( b && b->target == l->name && q > end ) from = q;
            if( q > k && q <= end ) if( auto* t = label_in(in[q]) ) above |= *t == l->name;
        }
        if(! from || above ) continue;
        std::unordered_set<std::string> own;                    // what it makes has to be above what reads it
        for( std::size_t q = k; q <= end; q++ ) each_name(in[q], [&](std::string& d) { own.insert(d); }, [](std::string&) {});
        bool ok = true;
        for( std::size_t q = end + 1; q < from; q++ ) each_name(in[q], [](std::string&) {}, [&](std::string& u) { ok &= ! own.count(u); });
        if(! ok ) continue;
        Code block(in.begin() + static_cast<std::ptrdiff_t>(k), in.begin() + static_cast<std::ptrdiff_t>(end) + 1), out;
        for( std::size_t q = 0; q < in.size(); q++ ) {
            if( q >= k && q <= end ) continue;
            if( q == from ) { for( auto& b : block ) out.push_back(b); continue; }
            out.push_back(in[q]);
        }
        in = std::move(out);
        k--;
    }
    for( std::size_t k = 0; k + 1 < in.size(); k++ ) {
        auto* b = std::get_if<br_op>(&in[k]);
        auto* l = std::get_if<label_op>(&in[k + 1]);
        if( b && l && b->target == l->name ) in[k] = std::monostate{};
    }
}

// A block that only a loop of unreachable code jumps to isn't reached either, and what it reads may have been dropped
// already. The names stay (code below can use them), but not those of something that is gone.
inline bool drop_unreachable(Code& in) {
    std::unordered_map<std::string, std::size_t> labels;
    for( std::size_t k = 0; k < in.size(); k++ ) if( auto* l = std::get_if<label_op>(&in[k]) ) labels[l->name] = k;
    std::vector<char> reached(in.size(), 0);
    std::vector<std::size_t> todo{ 0 };
    while(! todo.empty() ) {
        std::size_t k = todo.back();
        todo.pop_back();
        for( ; k < in.size() && ! reached[k]; k++ ) {
            reached[k] = 1;
            if( auto* to = label_in(in[k]) ) if( auto l = labels.find(*to); l != labels.end() ) todo.push_back(l->second);
            if( std::holds_alternative<br_op>(in[k]) || std::holds_alternative<ret_op>(in[k]) ) break;
        }
    }
    bool changed = false;
    std::unordered_set<std::string> gone;
    for( std::size_t k = 0; k < in.size(); k++ ) {
        if( reached[k] || std::holds_alternative<epilogue>(in[k]) || std::holds_alternative<alloc_op>(in[k]) || std::holds_alternative<std::monostate>(in[k]) ) continue;
        const std::string* from = nullptr;
        if( auto* l = std::get_if<load_op>(&in[k]) )        from = &l->src;
        else if( auto* m = std::get_if<move_op>(&in[k]) )   from = &m->src;
        else if( auto* p = std::get_if<ptr_to_op>(&in[k]) ) from = p->function ? nullptr : &p->target;
        if( from && ! gone.count(*from) ) continue;
        each_name(in[k], [&](std::string& d) { gone.insert(d); }, [](std::string&) {});
        in[k] = std::monostate{};
        changed = true;
    }
    return changed;
}

template<class Size>
Code optimize_function(Code code, const std::string& entrypoint, Size size_of, const Options& opt = { true, true }) {
    for( const auto& i : code ) if( physical(i) ) return code;
    auto simplify = [&] {
        Known tables;
        for( int round = 0; round < 12; round++ ) {
            bool changed = propagate(code, size_of, tables);
            changed |= thread_jumps(code, tables);
            changed |= remove_dead(code, tables);
            if(! changed ) break;
        }
    };
    code = tail_recursion(std::move(code), entrypoint);
    simplify();
    if( opt.powers ) { code = shift_divisions(std::move(code), size_of); simplify(); }
    code = unfold_recursion(std::move(code), entrypoint, opt);
    simplify();
    if( opt.counts ) { code = skip_zeros(std::move(code), size_of); simplify(); }
    if( opt.unfold ) for( int k = 0; k < 24 && unfold_loops(code, size_of, k, opt.word, opt.unfold); k++ ) simplify();
    if( opt.unrolls ) {                                         // the vectors compare places by name
        code = share_values(std::move(code));
        simplify();
        for( int k = 0; k < 8 && hoist_reads(code, size_of); k++ );
        if( opt.pairs ) { code = count_bits(std::move(code), size_of); simplify(); }
    }
    if( opt.lanes ) code = turn_lanes(std::move(code), size_of);
    if( opt.vector_sums ) code = sum_vectors(std::move(code), size_of);
    if( opt.vector_maps ) code = map_vectors(std::move(code), size_of, opt.vector_maps);
    if( opt.vector_scans ) code = scan_vectors(std::move(code), size_of);
    if( opt.vector_scans ) { code = carry_rows(std::move(code), size_of, true); remove_dead(code); code = reverse_ranges(std::move(code), size_of); }
    share_divisions(code);
    code = share_values(std::move(code));
    simplify();
    code = hoist_products(std::move(code));
    code = reduce_products(std::move(code), size_of);
    if( opt.unrolls ) code = unroll_loops(std::move(code), size_of, opt.pairs);
    code = split_addresses(std::move(code), size_of);
    code = share_values(std::move(code));
    remove_dead(code);
    if( opt.pairs ) quick_divisions(code, size_of);
    if( opt.pairs ) code = halve_ranges(std::move(code), size_of);
    if( opt.selects ) {
        code = select_values(std::move(code), size_of, opt.pairs);
        remove_dead(code);
        code = select_values(std::move(code), size_of, opt.pairs, "in_");       // an `if` that had one inside
        remove_dead(code);
        if( opt.counts ) { count_tests(code, size_of, opt.word); remove_dead(code); }
    }
    if( opt.pairs ) code = delay_work(std::move(code), size_of);
    code = rotate_loops(std::move(code));
    remove_dead(code);
    code = turn_loops(std::move(code));
    remove_dead(code);
    code = sink_returns(std::move(code));
    remove_dead(code);
    if( opt.casts ) drop_casts(code, size_of);
    if( opt.pairs ) code = pair_divisions(std::move(code), size_of);
    if( opt.answers ) { answered_tests(code, size_of); remove_dead(code); }
    if( drop_unreachable(code) ) remove_dead(code);
    return code;
}

// Calls `change` on every function, prologue to epilogue, and puts back what it returns. They are changed at the same
// time, by all the threads of the machine: `change` only sees its function, and the order of the program is the same.
template<class F>
void each_function(Ins& ins, F change) {
    const auto all = functions(ins.set);
    std::vector<Code> bodies(all.size());
    for( std::size_t k = 0; k < all.size(); k++ ) {
        const auto from = ins.set.begin() + static_cast<long>(all[k].first), to = ins.set.begin() + static_cast<long>(all[k].last) + 1;
        bodies[k].assign(std::make_move_iterator(from), std::make_move_iterator(to));
    }
    std::vector<std::size_t> sizes;
    for( const auto& b : bodies ) sizes.push_back(b.size());
    many_hands(sizes, [&](std::size_t k) { bodies[k] = change(std::move(bodies[k])); });

    Code out;
    out.reserve(ins.set.size());
    std::size_t i = 0;
    for( std::size_t k = 0; k < all.size(); k++ ) {
        for( ; i < all[k].first; i++ ) out.push_back(std::move(ins.set[i]));
        for( auto& r : bodies[k] ) out.push_back(std::move(r));
        bodies[k] = {};
        i = all[k].last + 1;
    }
    for( ; i < ins.set.size(); i++ ) out.push_back(std::move(ins.set[i]));
    ins.set = std::move(out);
}

// The whole program: names, inlining, then every function on its own.
// `size_of` is a pointer, not a type for each backend: this way the passes above are compiled only once.
// `x.trailing_zeros()` gives the address of `x` to a function. After its body is here, nobody needs that address: what is
// read and written through it is `x`, that can be in a register then. Only when the address goes nowhere else.
inline Code direct_variables(Code in) {
    std::unordered_map<std::string, std::string> alias;         // another name for the same slot
    auto root = [&](std::string n) { for( auto a = alias.find(n); a != alias.end(); a = alias.find(n) ) n = a->second; return n; };
    std::unordered_map<std::string, Ty> types;
    std::unordered_map<std::string, int> stores;
    std::unordered_map<std::string, std::string> points;        // a pointer -> the variable; also the parameters that got it
    std::unordered_set<std::string> allocated;
    for( auto& ins : in ) {
        if( auto* o = std::get_if<load_op>(&ins) )      alias[o->dst] = o->src;
        else if( auto* o = std::get_if<move_op>(&ins) ) alias[o->dst] = o->src;
        else if( auto* o = std::get_if<alloc_op>(&ins) ) { types.emplace(o->dst, o->type); allocated.insert(o->dst); }
        else if( auto* o = std::get_if<destroyer_op>(&ins) ) for( auto& a : o->args ) types.emplace(a.name, a.type);
    }
    for( auto& ins : in ) {
        if( auto* o = std::get_if<store_op>(&ins) ) stores[root(o->target)]++;
        if( auto* o = std::get_if<ptr_to_op>(&ins); o && ! o->function ) {
            auto type = types.find(root(o->target));
            if( type != types.end() && scalar(type->second) && ! is_wide(type->second) ) points[o->dst] = root(o->target);
        }
    }
    if( points.empty() ) return in;
    for( bool more = true; more; ) {
        more = false;
        for( auto& ins : in ) {
            auto* o = std::get_if<store_op>(&ins);
            if(! o || o->value.literal ) continue;
            const std::string to = root(o->target);
            auto p = points.find(root(o->value.text));
            if( p != points.end() && allocated.count(to) && stores[to] == 1 && ! points.count(to) ) { points[to] = p->second; more = true; }
        }
    }

    // a variable with one address that is used in another way keeps all of them
    std::unordered_set<std::string> kept;
    auto keep = [&](const std::string& n) { if( auto p = points.find(root(n)); p != points.end() ) kept.insert(p->second); };
    auto same = [&](const std::string& pointer, const Ty& type) { return type_name(types.at(points.at(root(pointer)))) == type_name(type); };
    for( auto& ins : in ) {
        if( std::holds_alternative<load_op>(ins) || std::holds_alternative<move_op>(ins) ) continue;
        if( auto* o = std::get_if<deref_op>(&ins); o && points.count(root(o->src)) ) {
            if( o->via_lea || o->forced || ! same(o->src, o->type) ) keep(o->src);
            continue;
        }
        if( auto* o = std::get_if<storep_op>(&ins); o && points.count(root(o->ptr)) ) {
            if( o->via_lea || o->forced || ! same(o->ptr, o->type) ) keep(o->ptr);
            if(! o->value.literal ) keep(o->value.text);
            continue;
        }
        if( auto* o = std::get_if<store_op>(&ins); o && points.count(root(o->target)) && ! o->value.literal && points.count(root(o->value.text)) ) continue;
        each_name(ins, [](std::string&) {}, [&](std::string& n) { keep(n); });
    }

    Code out;
    out.reserve(in.size());
    auto goes = [&](const std::string& n) { auto p = points.find(root(n)); return p != points.end() && ! kept.count(p->second); };
    for( auto& ins : in ) {
        if( auto* o = std::get_if<ptr_to_op>(&ins); o && ! o->function && goes(o->dst) ) continue;
        if( auto* o = std::get_if<alloc_op>(&ins); o && goes(o->dst) ) continue;
        if( auto* o = std::get_if<load_op>(&ins); o && goes(o->dst) ) continue;
        if( auto* o = std::get_if<move_op>(&ins); o && goes(o->dst) ) continue;
        if( auto* o = std::get_if<store_op>(&ins); o && goes(o->target) ) continue;
        if( auto* o = std::get_if<deref_op>(&ins); o && goes(o->src) ) {        // what it has now, and not another name for it
            const std::string from = points.at(root(o->src));
            out.push_back(alloc_op{ o->dst, o->type });
            out.push_back(store_op{ o->dst, Operand{ from, false } });
            continue;
        }
        if( auto* o = std::get_if<storep_op>(&ins); o && goes(o->ptr) ) {
            out.push_back(store_op{ points.at(root(o->ptr)), o->value });
            continue;
        }
        out.push_back(std::move(ins));
    }
    return out;
}

// `x | 0`, `x + 0` and `x << 0` are `x`: they come from the constants of a function that was copied here
inline Code drop_nothings(Code in) {
    Code out;
    out.reserve(in.size());
    for( auto& ins : in ) {
        auto* b = std::get_if<binary_op>(&ins);
        const bool nothing = b && b->b.literal && b->b.text == "0" && ! b->a.literal && scalar(b->operand) && ! is_wide(b->operand) && ! is_float(b->operand)
            && type_name(b->operand) == type_name(b->result)
            && (b->op == "or" || b->op == "xor" || b->op == "add" || b->op == "sub" || b->op == "shl" || b->op == "shr" || b->op == "sar");
        if(! nothing ) { out.push_back(std::move(ins)); continue; }
        const auto copy = *b;
        out.push_back(alloc_op{ copy.dst, copy.result });
        out.push_back(store_op{ copy.dst, copy.a });
    }
    return out;
}

inline void optimize_program(Ins& ins, const std::string& entrypoint, std::size_t (*size_of)(const Ty&), const Options& opt) {
    each_function(ins, [](Code c) { unique_names(c); return c; });
    ins.set = inline_calls(std::move(ins.set), entrypoint, opt.lanes);
    each_function(ins, [&](Code c) { return optimize_function(drop_nothings(direct_variables(std::move(c))), entrypoint, size_of, opt); });
}

}  // namespace ir_passes
