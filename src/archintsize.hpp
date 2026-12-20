#pragma once

#include <cstddef>
#include <cstdio>

#include "general.hpp"
#include "codegen/make.hpp"

extern "C"
std::size_t mangled(arch_sz) (cstring extensor) try_pattern({
    auto behaviour = behaviours(extensor);
    return behaviour->index_sz;
})

// bits of the biggest integer that the target can operate
extern "C"
std::size_t mangled(int_limit) (cstring extensor) try_pattern({
    return behaviours(extensor)->max_int;
})
