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

for cc in xtensa-esp32-elf-gcc avr-gcc gcc; do
    command -v $cc >/dev/null || { echo "gen.sh: $cc isn't installed (or not in PATH)" >&2; exit 1; }
done

xtensa=$(assembly xtensa-esp32-elf-gcc -O2 -mlongcalls)     # the windowed ABI of ESP-IDF, its default
avr=$(assembly avr-gcc -mmcu=atmega328p -O2)
# For a processor without F16C: the number goes and comes in eax (rax for a f64) and nothing else changes. The names are
# local, so that two objects can have them, and nothing is said in ELF only, for Windows
saved=$(for r in rcx rdx rsi rdi r8 r9 r10 r11; do printf -- '-fcall-saved-%s ' $r; done)
x86=$(assembly gcc -m64 -O2 -mgeneral-regs-only -fcf-protection=none -fno-stack-protector -fno-pic -fno-ipa-ra -fno-partial-inlining $saved | sed \
    -e '/^[[:space:]]*\.\(type\|size\|globl\)/d' -e 's/round_half/.Lhalf_round/g' -e 's/__carla_/.Lhalf_to_/g')
for f in h2f f2h d2h; do
    x86="$x86
.LV$f:
	pushq	%rdi
	movq	%rax, %rdi
	call	.Lhalf_to_$f
	popq	%rdi
	ret"
done

{
    printf '// Made by gen.sh from half.c: do not edit.\n#pragma once\n\nnamespace half_routines {\n\n'
    printf 'inline const char* xtensa = R"HALF(\n%s\n)HALF";\n\n' "$xtensa"
    printf 'inline const char* avr = R"HALF(\n%s\n)HALF";\n\n' "$avr"
    printf 'inline const char* x86_64 = R"HALF(\n%s\n)HALF";\n\n' "$x86"
    printf '}\n'
} > "$HERE/half.hpp"
echo "half.hpp: xtensa, avr, x86_64"
