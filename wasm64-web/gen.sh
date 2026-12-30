#!/bin/sh
# runtime.hpp, from carla.js and page.html
cd "$(dirname "$0")" || exit 1
{
    echo '#pragma once'
    echo '// Made by gen.sh'
    # a literal has a limit of size in some compilers: one for each part, and they are joined
    for f in carla.js:WASM64_WEB_RUNTIME page.html:WASM64_WEB_PAGE; do
        echo "inline const char* const ${f#*:} ="
        split -C 8000 --filter='printf "R\"CARLA("; cat; printf ")CARLA\"\n"' "${f%%:*}"
        echo ';'
    done
} > runtime.hpp
