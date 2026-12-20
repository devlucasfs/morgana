#pragma once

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
