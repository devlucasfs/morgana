#!/bin/sh
# Builds src/codegen/half/half.hpp: half.c (f16 <-> f32, f64 -> f16) as the assembly of each
# backend that needs it, compiled by that target's gcc. Run it after changing half.c: sh gen.sh
# (xtensa-esp32-elf-gcc comes from ESP-IDF: `. ~/esp/esp-idf/export.sh` first).
set -e
HERE=$(cd "$(dirname "$0")" && pwd)

# the assembly of half.c for one target, its labels renamed (.Lx -> .Lhalf_x: they can't meet the
# program's). No `.text`: the backend puts it in a section of its own, and a `.text` would put it
# in the middle of the function being written
assembly() {
    "$@" -fno-asynchronous-unwind-tables -fno-ident -S -o - "$HERE/half.c" | sed \
        -e '/^[[:space:]]*\.text[[:space:]]*$/d' \
        -e '/^[[:space:]]*\.file/d' \
        -e '/^[[:space:]]*\.ident/d' \
        -e '/^[[:space:]]*\.section[[:space:]]\.note/d' \
        -e 's/\.L\([A-Za-z0-9_]\)/.Lhalf_\1/g'
}

for cc in xtensa-esp32-elf-gcc avr-gcc; do
    command -v $cc >/dev/null || { echo "gen.sh: $cc isn't installed (or not in PATH)" >&2; exit 1; }
done

xtensa=$(assembly xtensa-esp32-elf-gcc -O2 -mlongcalls)     # the windowed ABI of ESP-IDF, its default
avr=$(assembly avr-gcc -mmcu=atmega328p -O2)

{
    printf '// Made by gen.sh from half.c: do not edit.\n#pragma once\n\nnamespace half_routines {\n\n'
    printf 'inline const char* xtensa = R"HALF(\n%s\n)HALF";\n\n' "$xtensa"
    printf 'inline const char* avr = R"HALF(\n%s\n)HALF";\n\n' "$avr"
    printf '}\n'
} > "$HERE/half.hpp"
echo "half.hpp: xtensa, avr"
