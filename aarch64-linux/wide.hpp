#pragma once

#include <cstdint>
#include <string>
#include <vector>

/*
 * Routines of the AArch64 backends, written once in the object that needs them, out of the
 * functions. They are called with `bl` between two statements, when no value is in a register:
 * they may change x0..x17 and v16..v17, never x18 (the platform register of Windows and Android)
 * nor x19..x29.
 *
 * Integers of more than 64 bits (i128 .. i2048) live in memory, in words of 64 bits, the lowest
 * one first. Sums, copies, bitwise operations and comparisons are written inline; products,
 * divisions and shifts are these routines:
 *
 *     x0: result   x1, x2: operands (x2 is the amount, in a shift)   x3: number of words
 *     x4: what to do (division: 1 signed, 2 remainder; shift: 0 shl, 1 shr, 2 sar)
 */
namespace aarch64_wide {

// a decimal literal in two's complement
inline std::vector<std::uint64_t> words_of(const std::string& text, std::size_t count) {
    std::vector<std::uint64_t> w(count, 0);
    const bool negative = ! text.empty() && text[0] == '-';
    for( std::size_t k = negative; k < text.size(); k++ ) {
        unsigned __int128 carry = static_cast<unsigned>(text[k] - '0');
        for( auto& x : w ) {
            carry += static_cast<unsigned __int128>(x) * 10;
            x = static_cast<std::uint64_t>(carry);
            carry >>= 64;
        }
    }
    if( negative ) {
        bool carry = true;
        for( auto& x : w ) { x = ~x + carry; carry = carry && x == 0; }
    }
    return w;
}

// Schoolbook, only the words that fit in the result.
inline constexpr const char* multiply = R"(
.p2align 2
.LWIDE_MUL:
	mov x4, #0
.LWIDE_MUL_zero:
	str xzr, [x0, x4, lsl #3]
	add x4, x4, #1
	cmp x4, x3
	b.lo .LWIDE_MUL_zero
	mov x4, #0
.LWIDE_MUL_row:
	ldr x5, [x2, x4, lsl #3]
	cbz x5, .LWIDE_MUL_next
	mov x6, #0
	mov x7, #0
	add x9, x0, x4, lsl #3
	sub x10, x3, x4
.LWIDE_MUL_col:
	ldr x11, [x1, x6, lsl #3]
	mul x12, x11, x5
	umulh x13, x11, x5
	adds x12, x12, x7
	adc x13, x13, xzr
	ldr x14, [x9, x6, lsl #3]
	adds x14, x14, x12
	adc x7, x13, xzr
	str x14, [x9, x6, lsl #3]
	add x6, x6, #1
	cmp x6, x10
	b.lo .LWIDE_MUL_col
.LWIDE_MUL_next:
	add x4, x4, #1
	cmp x4, x3
	b.lo .LWIDE_MUL_row
	ret
)";

// Shift and subtract, one bit at a time, on the magnitudes. The quotient takes the sign of
// a ^ b and the remainder the sign of a, like in C. A division by zero gives a quotient of all
// ones and a remainder equal to a (AArch64 has no trap for it).
//
// sp: |a| (32 words), +256: |b|, +512: quotient, +768: remainder
inline constexpr const char* divide = R"(
.p2align 2
.LWIDE_NEG:
	and x10, x9, #1
	mov x11, #0
.LWIDE_NEG_loop:
	ldr x12, [x8, x11, lsl #3]
	eor x12, x12, x9
	adds x12, x12, x10
	cset x10, hs
	str x12, [x7, x11, lsl #3]
	add x11, x11, #1
	cmp x11, x3
	b.lo .LWIDE_NEG_loop
	ret
.p2align 2
.LWIDE_DIV:
	mov x15, x30
	sub sp, sp, #1024
	mov x5, #0
	mov x6, #0
	tbz x4, #0, .LWIDE_DIV_abs
	sub x7, x3, #1
	ldr x5, [x1, x7, lsl #3]
	asr x5, x5, #63
	ldr x6, [x2, x7, lsl #3]
	asr x6, x6, #63
.LWIDE_DIV_abs:
	mov x7, sp
	mov x8, x1
	mov x9, x5
	bl .LWIDE_NEG
	add x7, sp, #256
	mov x8, x2
	mov x9, x6
	bl .LWIDE_NEG
	mov x11, #0
.LWIDE_DIV_clear:
	add x7, sp, #512
	str xzr, [x7, x11, lsl #3]
	add x7, sp, #768
	str xzr, [x7, x11, lsl #3]
	add x11, x11, #1
	cmp x11, x3
	b.lo .LWIDE_DIV_clear
	lsl x13, x3, #6
.LWIDE_DIV_bit:
	sub x13, x13, #1
	lsr x10, x13, #6
	ldr x10, [sp, x10, lsl #3]
	and x11, x13, #63
	lsr x10, x10, x11
	and x10, x10, #1
	add x7, sp, #768
	mov x11, #0
.LWIDE_DIV_shift:
	ldr x12, [x7, x11, lsl #3]
	lsr x14, x12, #63
	orr x12, x10, x12, lsl #1
	mov x10, x14
	str x12, [x7, x11, lsl #3]
	add x11, x11, #1
	cmp x11, x3
	b.lo .LWIDE_DIV_shift
	add x8, sp, #256
	cbnz x10, .LWIDE_DIV_sub
	mov x11, #0
	mov x16, x3
	cmp xzr, xzr
.LWIDE_DIV_cmp:
	ldr x12, [x7, x11, lsl #3]
	ldr x14, [x8, x11, lsl #3]
	sbcs xzr, x12, x14
	add x11, x11, #1
	sub x16, x16, #1
	cbnz x16, .LWIDE_DIV_cmp
	b.lo .LWIDE_DIV_skip
.LWIDE_DIV_sub:
	mov x11, #0
	mov x16, x3
	cmp xzr, xzr
.LWIDE_DIV_sub_loop:
	ldr x12, [x7, x11, lsl #3]
	ldr x14, [x8, x11, lsl #3]
	sbcs x12, x12, x14
	str x12, [x7, x11, lsl #3]
	add x11, x11, #1
	sub x16, x16, #1
	cbnz x16, .LWIDE_DIV_sub_loop
	lsr x10, x13, #6
	add x8, sp, #512
	ldr x12, [x8, x10, lsl #3]
	and x11, x13, #63
	mov x14, #1
	lsl x14, x14, x11
	orr x12, x12, x14
	str x12, [x8, x10, lsl #3]
.LWIDE_DIV_skip:
	cbnz x13, .LWIDE_DIV_bit
	tbnz x4, #1, .LWIDE_DIV_rem
	add x8, sp, #512
	eor x9, x5, x6
	b .LWIDE_DIV_out
.LWIDE_DIV_rem:
	add x8, sp, #768
	mov x9, x5
.LWIDE_DIV_out:
	mov x7, x0
	bl .LWIDE_NEG
	add sp, sp, #1024
	ret x15
)";

// Every word of the result is made of two words of `a` (or of what comes in from outside it:
// zero, or the sign in `sar`). The amount is taken modulo the width, like x86_64 does.
// The second word goes in shifted by 1 and then by 63 - s: for s = 0 that is nothing.
inline constexpr const char* shift = R"(
.p2align 2
.LWIDE_SHIFT:
	lsl x5, x3, #6
	sub x5, x5, #1
	and x2, x2, x5
	lsr x5, x2, #6
	and x6, x2, #63
	mov x13, #63
	sub x13, x13, x6
	mov x7, #0
	cmp x4, #2
	b.ne .LWIDE_SHIFT_go
	sub x8, x3, #1
	ldr x7, [x1, x8, lsl #3]
	asr x7, x7, #63
.LWIDE_SHIFT_go:
	mov x9, #0
.LWIDE_SHIFT_word:
	cbnz x4, .LWIDE_SHIFT_right
	sub x10, x9, x5
	mov x11, x7
	cmp x10, x3
	b.hs .LWIDE_SHIFT_l1
	ldr x11, [x1, x10, lsl #3]
.LWIDE_SHIFT_l1:
	sub x10, x10, #1
	mov x12, x7
	cmp x10, x3
	b.hs .LWIDE_SHIFT_l2
	ldr x12, [x1, x10, lsl #3]
.LWIDE_SHIFT_l2:
	lsl x11, x11, x6
	lsr x12, x12, #1
	lsr x12, x12, x13
	b .LWIDE_SHIFT_put
.LWIDE_SHIFT_right:
	add x10, x9, x5
	mov x11, x7
	cmp x10, x3
	b.hs .LWIDE_SHIFT_r1
	ldr x11, [x1, x10, lsl #3]
.LWIDE_SHIFT_r1:
	add x10, x10, #1
	mov x12, x7
	cmp x10, x3
	b.hs .LWIDE_SHIFT_r2
	ldr x12, [x1, x10, lsl #3]
.LWIDE_SHIFT_r2:
	lsr x11, x11, x6
	lsl x12, x12, #1
	lsl x12, x12, x13
.LWIDE_SHIFT_put:
	orr x11, x11, x12
	str x11, [x0, x9, lsl #3]
	add x9, x9, #1
	cmp x9, x3
	b.lo .LWIDE_SHIFT_word
	ret
)";

// fmod of f64, exact (the result always fits): d16 = fmod(d16, d17). The algorithm of musl, on
// the integer bits. f32 and f16 come here as f64, which holds them exactly.
//
//     x9: |x| mantissa   x10: |y| mantissa   x11, x12: their exponents   x13: sign of x
inline constexpr const char* fmod = R"(
.p2align 2
.LFMOD:
	fmov x9, d16
	fmov x10, d17
	ubfx x11, x9, #52, #11
	ubfx x12, x10, #52, #11
	lsr x13, x9, #63
	lsl x14, x10, #1
	cbz x14, .LFMOD_nan
	cmp x11, #2047
	b.eq .LFMOD_nan
	fcmp d17, d17
	b.vs .LFMOD_nan
	lsl x15, x9, #1
	cmp x15, x14
	b.lo .LFMOD_x
	b.eq .LFMOD_zero
	cbnz x11, .LFMOD_xn
	lsl x14, x9, #12
	clz x14, x14
	neg x11, x14
	add x14, x14, #1
	lsl x9, x9, x14
	b .LFMOD_y
.LFMOD_xn:
	and x9, x9, #0xfffffffffffff
	orr x9, x9, #0x10000000000000
.LFMOD_y:
	cbnz x12, .LFMOD_yn
	lsl x14, x10, #12
	clz x14, x14
	neg x12, x14
	add x14, x14, #1
	lsl x10, x10, x14
	b .LFMOD_loop
.LFMOD_yn:
	and x10, x10, #0xfffffffffffff
	orr x10, x10, #0x10000000000000
.LFMOD_loop:
	cmp x11, x12
	b.le .LFMOD_last
	subs x14, x9, x10
	b.mi .LFMOD_shift
	b.eq .LFMOD_zero
	mov x9, x14
.LFMOD_shift:
	lsl x9, x9, #1
	sub x11, x11, #1
	b .LFMOD_loop
.LFMOD_last:
	subs x14, x9, x10
	b.mi .LFMOD_norm
	b.eq .LFMOD_zero
	mov x9, x14
.LFMOD_norm:
	lsr x14, x9, #52
	cbnz x14, .LFMOD_scale
	lsl x9, x9, #1
	sub x11, x11, #1
	b .LFMOD_norm
.LFMOD_scale:
	cmp x11, #0
	b.le .LFMOD_sub
	and x9, x9, #0xfffffffffffff
	orr x9, x9, x11, lsl #52
	b .LFMOD_sign
.LFMOD_sub:
	neg x14, x11
	add x14, x14, #1
	lsr x9, x9, x14
.LFMOD_sign:
	orr x9, x9, x13, lsl #63
	fmov d16, x9
.LFMOD_x:
	ret
.LFMOD_zero:
	movi d17, #0
	fmul d16, d16, d17
	ret
.LFMOD_nan:
	fmul d16, d16, d17
	fdiv d16, d16, d16
	ret
)";

} // namespace aarch64_wide
