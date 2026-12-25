#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#include "src/recognize/parser.hpp"

/*
 * Rewrites of the program before registers are assigned, in this order:
 *
 *   unique_names      every definition gets its own name (the others count on it)
 *   inline_calls      small functions are copied into their callers
 *   tail_recursion    `return x + f(...)`, inside f, becomes a loop
 *   simplify          copies, constants, `&&` and `||`, dead code
 *   share_values      the same operation isn't done twice
 *   hoist_products    products that don't change in a loop are done before it
 *   reduce_products   `i * n`, when the loop does `i += c`, becomes a sum
 *   split_addresses   the fixed part of an address is done before the loop
 *   sum_vectors       the sum of an array uses SSE2
 *   select_values     a short if/else that only picks a value has no branches
 *   rotate_loops      one jump per turn instead of two
 *   turn_loops        an `if` at the end of a loop's body jumps straight to the next turn
 *   sink_returns      the blocks that return don't stay in the way
 *
 * `load` and `move` don't copy: they make another name for the same slot. `root` follows them.
 *
 * Nothing here depends on the target: `size_of` comes from the backend, and `Options` turns off
 * what makes an instruction the backend doesn't have (`vsum`, `select`). Every backend calls
 * `optimize_program` from its `program()`.
 */
namespace ir_passes {

using Code = std::vector<Instruction>;

struct Options {
    bool vector_sums = false;   // sum_vectors: the backend has `vsum_op`
    bool selects     = true;    // select_values: the backend has `select_op`
};

// Runs code that isn't seen here, or shares the memory with the ones that do: nothing that was read
// before is still known after it, and no loop with one inside is changed.
inline bool opaque(const Instruction& i) {
    if( auto* o = std::get_if<deref_op>(&i) )  return o->forced;
    if( auto* o = std::get_if<storep_op>(&i) ) return o->forced;
    return std::holds_alternative<call_op>(i) || std::holds_alternative<call_indirect_op>(i) || std::holds_alternative<syscall_op>(i)
        || std::holds_alternative<atomic_op>(i) || std::holds_alternative<thread_op>(i);
}

// Calls `use` on every name an instruction reads (or stores to) and then `def` on those it makes.
template<class Def, class Use>
void each_name(Instruction& ins, Def def, Use use) {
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
        else if constexpr( std::is_same_v<T, select_op> ) { use(o.cond); operand(o.a); operand(o.b); }
        else {
            if constexpr( std::is_same_v<T, call_indirect_op> ) use(o.target);
            if constexpr( requires { o.src; } )   use(o.src);
            if constexpr( requires { o.value; } ) operand(o.value);
            if constexpr( std::is_same_v<T, call_op> || std::is_same_v<T, call_indirect_op> || std::is_same_v<T, syscall_op>
                       || std::is_same_v<T, atomic_op> || std::is_same_v<T, thread_op> )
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

inline bool physical(const Instruction& i) {
    return std::holds_alternative<loc_load_op>(i) || std::holds_alternative<loc_store_op>(i)
        || std::holds_alternative<loc_get_op>(i)  || std::holds_alternative<loc_set_op>(i);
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

inline Code inline_calls(Code code, const std::string& entrypoint) {
    constexpr std::size_t max_callee = 24, max_caller = 1500;

    std::unordered_map<std::string, Code> bodies;       // without prologue and epilogue
    std::unordered_map<std::string, int> seen;
    for( const auto& f : functions(code) ) {
        const auto& pro = std::get<prologue>(code[f.first]);
        bool ok = seen[pro.identifier]++ == 0 && pro.identifier != entrypoint && (scalar(pro.ret) || is_void(pro.ret));
        for( const auto& p : pro.params ) ok &= scalar(p);

        std::size_t cost = 0;
        for( std::size_t i = f.first + 1; i < f.last && ok; i++ ) {
            const auto& ins = code[i];
            if( auto* c = std::get_if<call_op>(&ins) ) ok &= c->callee != pro.identifier;
            ok &= ! physical(ins) && ! std::holds_alternative<move_op>(ins);    // it can name a function
            cost += ! std::holds_alternative<load_op>(ins) && ! std::holds_alternative<label_op>(ins);
        }
        auto* names = std::get_if<destroyer_op>(&code[f.first + 1]);
        ok &= cost <= max_callee && (pro.params.empty() || (names && names->args.size() == pro.params.size()));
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

            const auto& pro = std::get<prologue>(body->second[0]);
            const std::string tag = "_i" + std::to_string(copies++), end = "Lend" + tag, value = "ret" + tag;
            const bool gives = ! is_void(pro.ret);
            inlined.insert(call->callee);

            std::unordered_set<std::string> own;
            for( auto i : body->second ) each_name(i, [&](std::string& n) { own.insert(n); }, [](std::string&) {});
            auto rename = [&](std::string& n) { if( own.count(n) ) n += tag; };

            if( gives ) out.push_back(alloc_op{ value, pro.ret });
            bool jumps = false;

            for( std::size_t k = 1; k < body->second.size(); k++ ) {
                Instruction i = body->second[k];
                each_name(i, rename, rename);
                if( auto* l = label_in(i) ) *l += tag;

                if( auto* names = std::get_if<destroyer_op>(&i) ) {     // parameters are copies
                    for( std::size_t a = 0; a < call->args.size(); a++ ) {
                        out.push_back(alloc_op{ names->args[a].name, pro.params[a] });
                        out.push_back(store_op{ names->args[a].name, call->args[a] });
                    }
                }
                else if( auto* r = std::get_if<ret_op>(&i) ) {
                    if( gives ) out.push_back(store_op{ value, r->value });
                    if( k + 1 < body->second.size() ) { out.push_back(br_op{ end }); jumps = true; }
                }
                else out.push_back(std::move(i));
            }
            if( jumps ) out.push_back(label_op{ end });
            if( gives && ! call->dst.empty() ) out.push_back(load_op{ call->dst, value });
        }
        code = std::move(out);
    }

    // what was copied everywhere isn't needed anymore
    std::unordered_set<std::string> wanted;
    for( auto& ins : code ) {
        if( auto* c = std::get_if<call_op>(&ins) ) wanted.insert(c->callee);
        if( auto* p = std::get_if<ptr_to_op>(&ins) ) if( p->function ) wanted.insert(p->target);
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
    std::unordered_map<std::string, std::string> alias;
    std::unordered_map<std::string, std::vector<std::size_t>> defs, uses, jumps;
    std::unordered_map<std::string, std::vector<std::size_t>> reads, writes;    // uses: both
    std::unordered_map<std::string, std::size_t> labels;
    std::unordered_map<std::string, Ty> allocs, types;
    std::unordered_set<std::string> boolean;            // results of a comparison
    std::unordered_set<std::string> known, exposed;     // exposed: reached through an address
    std::vector<Loop> loops;                            // entered only from the top

    std::string root(const std::string& n) const {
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
        else if( auto* o = std::get_if<call_op>(&ins) )    types.emplace(o->dst, o->ret);
        else if( auto* o = std::get_if<atomic_op>(&ins) )  types.emplace(o->dst, o->type);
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
        for( const auto& [name, from] : jumps )
            if( auto l = labels.find(name); l != labels.end() )
                for( std::size_t f : from ) edges.push_back({ l->second, f });

        for( const auto& [name, from] : jumps ) {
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
// Both values are always computed, so they have to be cheap and unable to fail.
// ─────────────────────────────────────────────────────────────
inline Code select_values(Code in) {
    constexpr int max_ops = 3;
    Shape s(in);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_set<std::size_t> gone;
    int n = 0;

    auto cheap = [](const Instruction& i) {
        if( std::holds_alternative<cast_op>(i) ) return true;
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

    for( std::size_t i = 1; i + 3 < in.size(); i++ ) {
        auto* cmp = std::get_if<binary_op>(&in[i]);
        auto* br  = std::get_if<branch_op>(&in[i + 1]);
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
                || std::holds_alternative<cast_op>(in[k]) ) code.push_back(in[k]);
        for( std::size_t k = from; k <= i; k++ ) code.push_back(in[k]);
        const std::string dst = "sel_" + std::to_string(n++);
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

template<class F>
void each_operand(Instruction& ins, F f) {
    std::visit([&](auto& o) {
        using T = std::decay_t<decltype(o)>;
        if constexpr( std::is_same_v<T, binary_op> || std::is_same_v<T, select_op> ) { f(o.a); f(o.b); }
        else if constexpr( std::is_same_v<T, store_op> || std::is_same_v<T, storep_op> || std::is_same_v<T, ret_op> ) f(o.value);
        else if constexpr( std::is_same_v<T, call_op> || std::is_same_v<T, call_indirect_op> || std::is_same_v<T, syscall_op>
                        || std::is_same_v<T, atomic_op> || std::is_same_v<T, thread_op> )
            for( auto& a : o.args ) f(a);
    }, ins);
}

template<class Size>
bool propagate(Code& in, Size size_of) {
    Shape s(in, false);
    bool changed = false;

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
    for( const auto& [x, type] : s.allocs ) {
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
        if(! b || ! fixed(b->dst) || size_of(b->operand) != 8 || size_of(b->result) != 8 || ! decimal(b->a, x) || ! decimal(b->b, y) ) continue;
        long long v = b->op == "add" ? x + y : b->op == "sub" ? x - y : b->op == "mul" ? x * y : -1;
        if( v >= 0 && v < 1000000000 ) literals[b->dst] = Operand{ std::to_string(v), true };
    }
    auto final_name = [&](std::string r) {
        for( auto f = names.find(r); f != names.end(); f = names.find(r) ) r = f->second;
        return r;
    };
    if(! names.empty() || ! literals.empty() )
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
        if( auto* st = std::get_if<store_op>(&ins) ) {
            const std::string x = s.root(st->target);
            now.erase(x);
            if(! alloc(x) ) continue;
            if( st->value.literal ) { if( literal_fits(st->value, size_of(s.allocs.at(x))) ) now[x] = st->value; }
            else if( const std::string r = s.root(st->value.text); fixed(r) && same_type(r, x) ) now[x] = Operand{ r, false };
        }
    }
    for( auto& [x, uses] : found ) {
        const bool all = uses.size() == s.reads[x].size();
        for( auto& u : uses ) {
            if(! all && ! u.value.literal ) continue;
            if( u.operand ) *u.operand = u.value; else *u.name = u.value.text;
            changed = true;
        }
    }
    return changed;
}

inline bool thread_jumps(Code& in) {
    // jnz a; br b; a:   ->   jz b; a:
    for( std::size_t i = 0; i + 2 < in.size(); i++ ) {
        auto* br   = std::get_if<branch_op>(&in[i]);
        auto* over = std::get_if<br_op>(&in[i + 1]);
        auto* next = std::get_if<label_op>(&in[i + 2]);
        if(! br || ! over || ! next || br->target != next->name || over->target == next->name ) continue;
        br->target  = over->target;
        br->nonzero = ! br->nonzero;
        in[i + 1]   = std::monostate{};
    }

    Shape s(in, false);
    std::unordered_map<std::size_t, Code> before;
    std::unordered_map<std::size_t, std::string> added;         // position -> label made there
    int n = 0;
    for( const auto& [name, at] : s.labels ) if( name.rfind("Lthread", 0) == 0 ) n = std::max(n, std::atoi(name.c_str() + 7) + 1);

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
    if(! before.empty() ) in = rebuild(in, before, {});
    return changed;
}

inline bool remove_dead(Code& in) {
    bool changed = false, again = true;
    while( again ) {
        again = false;
        Shape s(in, false);
        for( auto& ins : in )
            if( auto* st = std::get_if<store_op>(&ins) ) if( const std::string r = s.root(st->target); s.plain(r) ) st->target = r;

        std::unordered_map<std::string, int> uses;              // by name, stores don't count
        for( auto& ins : in ) {
            auto* st = std::get_if<store_op>(&ins);
            if( st ) {
                if(! st->value.literal ) uses[st->value.text]++;
                if(! s.plain(st->target) ) uses[st->target]++;
            }
            else each_name(ins, [](std::string&) {}, [&](std::string& n) { uses[n]++; });
        }
        auto unused = [&](const std::string& n) { return ! uses.count(n); };

        Code out;
        out.reserve(in.size());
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
            if( dead ) { again = true; continue; }
            if( std::holds_alternative<br_op>(ins) || std::holds_alternative<ret_op>(ins) ) reachable = false;
            out.push_back(std::move(ins));
        }
        in = std::move(out);
        changed |= again;
    }
    return changed;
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
        if( std::holds_alternative<storep_op>(ins) ) { memory++; continue; }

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

template<class Size>
Code optimize_function(Code code, const std::string& entrypoint, Size size_of, const Options& opt = { true, true }) {
    for( const auto& i : code ) if( physical(i) ) return code;
    auto simplify = [&] {
        for( int round = 0; round < 12; round++ ) {
            bool changed = propagate(code, size_of);
            changed |= thread_jumps(code);
            changed |= remove_dead(code);
            if(! changed ) break;
        }
    };
    code = tail_recursion(std::move(code), entrypoint);
    simplify();
    if( opt.vector_sums ) code = sum_vectors(std::move(code), size_of);
    code = share_values(std::move(code));
    simplify();
    code = hoist_products(std::move(code));
    code = reduce_products(std::move(code), size_of);
    code = split_addresses(std::move(code), size_of);
    code = share_values(std::move(code));
    remove_dead(code);
    if( opt.selects ) {
        code = select_values(std::move(code));
        remove_dead(code);
    }
    code = rotate_loops(std::move(code));
    remove_dead(code);
    code = turn_loops(std::move(code));
    remove_dead(code);
    code = sink_returns(std::move(code));
    remove_dead(code);
    return code;
}

// Calls `change` on every function, prologue to epilogue, and puts back what it returns.
template<class F>
void each_function(Ins& ins, F change) {
    Code out, body;
    bool open = false;
    for( auto& it : ins.set ) {
        open |= std::holds_alternative<prologue>(it);
        const bool end = open && std::holds_alternative<epilogue>(it);
        (open ? body : out).push_back(std::move(it));
        if(! end ) continue;
        for( auto& r : change(std::move(body)) ) out.push_back(std::move(r));
        body = {};
        open = false;
    }
    for( auto& it : body ) out.push_back(std::move(it));
    ins.set = std::move(out);
}

// The whole program: names, inlining, then every function on its own.
template<class Size>
void optimize_program(Ins& ins, const std::string& entrypoint, Size size_of, const Options& opt) {
    each_function(ins, [](Code c) { unique_names(c); return c; });
    ins.set = inline_calls(std::move(ins.set), entrypoint);
    each_function(ins, [&](Code c) { return optimize_function(std::move(c), entrypoint, size_of, opt); });
}

}  // namespace ir_passes
