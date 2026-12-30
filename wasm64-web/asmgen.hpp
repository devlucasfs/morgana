#pragma once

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
