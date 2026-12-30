#pragma once

#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>

#include "exports.hpp"
#include "../hash.hpp"
#include "../recognize/parser.hpp"
#include "./interface.hpp"
#include "./optimizer.hpp"

// `llvm@stm32f405` -> { "llvm", "stm32f405" }
inline std::pair<std::string, std::string> split_extensor(const std::string& target) {
    auto at = target.find('@');
    if( at == std::string::npos ) return { target, "" };
    return { target.substr(0, at), target.substr(at + 1) };
}

std::unique_ptr<codegen_interface_methods> instance(
    std::string target,
    FILE *output
) {
    auto [name, spec] = split_extensor(target);
    std::unique_ptr<codegen_interface_methods> made;

    #define C(id, class_name, _, entry) \
    case const_hash(id): made = std::make_unique<class_name>(output, entry); break;

    switch(const_hash(name.c_str())) {
        EXTENSORS(C)
        default: throw std::runtime_error(target + " isnt a valid extensor");
    }
    #undef C

    made->configure(spec);
    return made;
}

std::unique_ptr<behaviour_interface_methods> behaviours(
    std::string target
) {
    auto [name, spec] = split_extensor(target);
    std::unique_ptr<behaviour_interface_methods> made;

    #define B(id, _, class_name, entry) \
    case const_hash(id): made = std::make_unique<class_name>(); break;

    switch(const_hash(name.c_str())) {
        EXTENSORS(B)
        default: throw std::runtime_error(target + " isnt a valid extensor");
    }
    #undef B

    made->configure(spec);
    return made;
}

#define check_it(T, block)                                       \
if( std::holds_alternative<T>(it) ) do {                         \
    auto data = std::get<T>(it);                                 \
    block                                                        \
    continue;                                                    \
} while(false)

#define inline_it(T)                                            \
check_it(T, { backend->T(data); });

// A type that the target can't operate is an error here, and not wrong code in the backend.
inline void check_integers(const std::string& target, const Ins& ins) {
    const std::size_t max = behaviours(target)->max_int;
    auto check = [&](const Ty& t) {
        if( is_wide(t) && *fixed_size(t.kind) * 8 > max )
            throw std::runtime_error("codegen: " + type_name(t) + " isn't supported by " + target
                                     + ", which goes up to " + std::to_string(max) + " bits");
    };
    for( const auto& it : ins.set )
        std::visit([&](const auto& o) {
            if constexpr( requires { o.type; } )    check(o.type);
            if constexpr( requires { o.to; } )      check(o.to);
            if constexpr( requires { o.ret; } )     check(o.ret);
            if constexpr( requires { o.operand; } ) check(o.operand);
            if constexpr( requires { o.params; } )  for( const auto& p : o.params ) check(p);
        }, it);
}

void codegen(std::string target, FILE *output, Ins ins) {
    auto backend = instance(target, output);
    auto nis = optimize(ins, opt_options {
        .roots = { backend->entrypoint },
        .prune_declarations = true,
    });
    check_integers(target, nis);

    backend->program(nis);

    for( std::size_t i = 0; i < nis.set.size(); i++ ) {
        auto& it = nis.set[i];
        backend->at(i);
        inline_it(prologue);
        inline_it(epilogue);
        inline_it(extern_op);
        inline_it(unfold_op);
        inline_it(destroyer_op);

        inline_it(alloc_op);
        inline_it(ptr_to_op);
        inline_it(move_op);
        inline_it(load_op);
        inline_it(pack_op);
        inline_it(deref_op);
        inline_it(store_op);
        inline_it(storep_op);
        inline_it(str_op);

        inline_it(call_op);
        inline_it(call_indirect_op);
        inline_it(ret_op);
        inline_it(syscall_op);
        inline_it(atomic_op);
        inline_it(thread_op);
        inline_it(asm_op);

        inline_it(binary_op);
        inline_it(cast_op);
        inline_it(select_op);
        inline_it(count_op);
        inline_it(vsum_op);
        inline_it(vlanes_op);
        inline_it(vmap_op);
        inline_it(vscan_op);
        inline_it(vdiv_op);
        inline_it(vhigh_op);
        inline_it(vtotal_op);
        inline_it(vshift_op);
        inline_it(prefetch_op);
        inline_it(vreverse_op);
        inline_it(label_op);
        inline_it(br_op);
        inline_it(branch_op);

        inline_it(loc_load_op);
        inline_it(loc_store_op);
        inline_it(loc_get_op);
        inline_it(loc_set_op);
    }
    backend->finish();
}
