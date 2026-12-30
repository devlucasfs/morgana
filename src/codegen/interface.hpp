#pragma once

#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <stdexcept>
#include <string>

#include "../recognize/parser.hpp"
#include "externs.hpp"
#include "hash.hpp"

inline const char *c(const std::string &s) {
    return s.c_str();
}

#define repeat3(x) (x), (x), (x)
#define repeat2(x) (x), (x)

class codegen_interface_methods {
protected:
    FILE *output;

public:
    bool into = false;
    std::string entrypoint;

    explicit codegen_interface_methods(FILE *output, std::string entrypoint)
        : output(output), entrypoint(entrypoint) {}

    virtual ~codegen_interface_methods() = default;

    // `extensor@spec` (e.g. llvm@stm32f405): the machine of an extensor that has many. Before any code.
    virtual void configure(const std::string& spec) {
        if( ! spec.empty() ) throw std::runtime_error("this extensor has no `@" + spec + "`");
    }

    __attribute__((format(printf, 2, 3)))
    void emit(const char *fmt, ...) {
        va_list ap;
        va_start(ap, fmt);

        if(! into ) {
            vfprintf(output, fmt, ap);
            va_end(ap);
            return;
        }

        std::string indented;
        indented.reserve(std::char_traits<char>::length(fmt) * 2 + 1);

        bool bol = true;
        for( const char *s = fmt; *s; s++ ) {
            if( bol && *s != '\n' ) indented += '\t';
            indented += *s;
            bol = (*s == '\n');
        }

        vfprintf(output, indented.c_str(), ap);
        va_end(ap);
    }

    /* optimization: the whole program before anything is generated, then the index of
       every instruction right before its method is called */
    virtual void program(Ins&) {}
    virtual void at(std::size_t) {}

    // after the last instruction: for who only writes when it knows all of the program
    virtual void finish() {}

    /* functions */
    virtual void prologue(prologue_t prologue) = 0;
    virtual void epilogue(epilogue_t epilogue) = 0;
    virtual void extern_op(extern_op_t op) = 0;
    virtual void unfold_op(unfold_op_t op) = 0;
    virtual void destroyer_op(destroyer_op_t op) = 0;

    /* memory */
    virtual void alloc_op(alloc_op_t op) = 0;
    virtual void ptr_to_op(ptr_to_op_t op) = 0;
    virtual void move_op(move_op_t op) = 0;
    virtual void load_op(load_op_t op) = 0;
    virtual void pack_op(pack_op_t op) = 0;
    virtual void deref_op(deref_op_t op) = 0;
    virtual void store_op(store_op_t op) = 0;
    virtual void storep_op(storep_op_t op) = 0;
    virtual void str_op(str_op_t op) = 0;

    /* calls */
    virtual void call_op(call_op_t op) = 0;
    virtual void call_indirect_op(call_indirect_op_t op) = 0;
    virtual void ret_op(ret_op_t op) = 0;
    virtual void syscall_op(syscall_op_t op) = 0;
    virtual void atomic_op(atomic_op_t op) = 0;
    virtual void asm_op(asm_op_t) {
        throw std::runtime_error("codegen: `asm` is not supported by this target");
    }

    /* only where the kernel is Linux */
    virtual void thread_op(thread_op_t) {
        throw std::runtime_error("codegen: `thread` only exists on Linux: declare the function of the system with `extern`");
    }

    /* arithmetic and control flow */
    virtual void binary_op(binary_op_t op) = 0;
    virtual void cast_op(cast_op_t op) = 0;
    virtual void label_op(label_op_t op) = 0;
    virtual void br_op(br_op_t op) = 0;
    virtual void branch_op(branch_op_t op) = 0;

    /* registers and mapped io */
    virtual void loc_load_op(loc_load_op_t op) = 0;
    virtual void loc_store_op(loc_store_op_t op) = 0;
    virtual void loc_get_op(loc_get_op_t op) = 0;
    virtual void loc_set_op(loc_set_op_t op) = 0;

    /* only reaches the targets whose program() makes it */
    virtual void select_op(select_op_t) {
        throw std::runtime_error("select is not supported by this target");
    }

    virtual void count_op(count_op_t) {
        throw std::runtime_error("count is not supported by this target");
    }

    virtual void vsum_op(vsum_op_t) {
        throw std::runtime_error("vsum is not supported by this target");
    }

    virtual void vlanes_op(vlanes_op_t) {
        throw std::runtime_error("vlanes is not supported by this target");
    }

    virtual void vmap_op(vmap_op_t) {
        throw std::runtime_error("vmap is not supported by this target");
    }

    virtual void vscan_op(vscan_op_t) {
        throw std::runtime_error("vscan is not supported by this target");
    }

    virtual void vdiv_op(vdiv_op_t) {
        throw std::runtime_error("vdiv is not supported by this target");
    }

    virtual void vshift_op(vshift_op_t) {
        throw std::runtime_error("vshift is not supported by this target");
    }

    virtual void prefetch_op(prefetch_op_t) {}              // only a hint

    virtual void vreverse_op(vreverse_op_t) {
        throw std::runtime_error("vreverse is not supported by this target");
    }

    virtual void vtotal_op(vtotal_op_t) {
        throw std::runtime_error("vtotal is not supported by this target");
    }

    virtual void vhigh_op(vhigh_op_t) {
        throw std::runtime_error("vhigh is not supported by this target");
    }

    /* tuples */
    virtual void extract_op(extract_op_t op) {
        throw std::runtime_error("extract is not supported by this target");
    }
};

class behaviour_interface_methods {
public:
    explicit behaviour_interface_methods() {};
    virtual ~behaviour_interface_methods() = default;

    inline void build_fail(std::string e) {
        throw std::runtime_error(e);
    }

    std::string runner(std::string name) {
        switch(hash(name)) {
        case const_hash("static-archive"): return "static_archive";
        case const_hash("shared-object"):  return "shared_object";
        case const_hash("native-bin"):     return "native_bin";
        default: return name;
        }
    }

    std::size_t index_sz = 8;       // bytes of int, uint and ptr: Carla's `int` has this size
    std::size_t max_int  = 64;      // bits of the biggest integer that the target can operate

    // `extensor@spec` (e.g. llvm@stm32f405): the machine of an extensor that has many. Before anything.
    virtual void configure(const std::string& spec) {
        if( ! spec.empty() ) throw std::runtime_error("this extensor has no `@" + spec + "`");
    }
    std::vector<lib_spec> libs;
    virtual bool supports_libs() const { return false; }
    virtual void build (char *sake, std::filesystem::path path, std::string output, std::string extra) = 0;
    virtual void upload(char *sake, std::filesystem::path path, std::string baudrate, std::string device, std::string mcu)  {
        throw std::runtime_error("there is no implementation for upload in this target");
    };
};
