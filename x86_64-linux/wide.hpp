#pragma once

#include <cstdint>
#include <string>
#include <vector>

/*
 * Integers of more than 64 bits: i128 .. i2048.
 *
 * They live in memory, in words of 64 bits, the lowest one first. Copies, and/or/xor and equality
 * use SSE2, 128 bits at a time. A SIMD addition doesn't pass the carry from one lane to the next,
 * so sums and order comparisons use `adc` and `sbb`, and products use `mul`.
 *
 * Products of 256 bits or more and divisions are routines written once in the object that needs
 * them, out of the functions:
 *
 *     r10: result   rax, rdx: operands   rcx: number of words (and flags, in the division)
 *
 * They only change rax, rcx, rdx and r10, the scratch registers of the codegen.
 */
namespace x86_wide {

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

// Schoolbook, only the words that fit. The zeros at the end of the operands cost nothing: that is
// how a product of two numbers that were made wider to hold it arrives here.
inline constexpr const char* multiply = R"(
.p2align 4
.LWIDE_MUL:
	pushq %rbp
	pushq %rbx
	pushq %rsi
	pushq %rdi
	pushq %r8
	pushq %r9
	pushq %r11
	pushq %r12
	pushq %r13
	movq %rax, %rsi
	movq %rdx, %rdi
	xorl %eax, %eax
	movq %rcx, %r11
1:	movq %rax, -8(%r10,%r11,8)
	decq %r11
	jnz 1b
	movq %rcx, %r8
2:	cmpq $0, -8(%rsi,%r8,8)
	jne 3f
	decq %r8
	jnz 2b
	jmp 9f
3:	xorl %r9d, %r9d
4:	movq (%rdi,%r9,8), %rbx
	testq %rbx, %rbx
	jz 8f
	leaq (%r10,%r9,8), %r13
	movq %rcx, %r12
	subq %r9, %r12
	cmpq %r8, %r12
	cmovaq %r8, %r12
	movq %r12, %rbp
	xorl %r11d, %r11d
	xorl %r12d, %r12d
5:	movq (%rsi,%r11,8), %rax
	mulq %rbx
	addq %r12, %rax
	adcq $0, %rdx
	addq %rax, (%r13,%r11,8)
	adcq $0, %rdx
	movq %rdx, %r12
	incq %r11
	cmpq %rbp, %r11
	jb 5b
	addq %r9, %r11
	cmpq %rcx, %r11
	jae 8f
	movq %r12, (%r10,%r11,8)
8:	incq %r9
	cmpq %rcx, %r9
	jb 4b
9:	popq %r13
	popq %r12
	popq %r11
	popq %r9
	popq %r8
	popq %rdi
	popq %rsi
	popq %rbx
	popq %rbp
	ret
)";

// Knuth's algorithm D. rcx: words, +256 if signed, +512 for the remainder. Like the instruction
// of the processor, a division by zero raises SIGFPE.
//
// rsp: numerator (33 words), +272: denominator, +528: quotient
inline constexpr const char* divide = R"(
.p2align 4
.LWIDE_COPY:
	movq %r8, %r9
	xorl %r11d, %r11d
	negq %r9
1:	movq (%rsi,%r11,8), %rax
	xorq %r8, %rax
	addq %r9, %rax
	movl $0, %r9d
	adcq $0, %r9
	movq %rax, (%rdi,%r11,8)
	incq %r11
	cmpq %r12, %r11
	jb 1b
	ret
.p2align 4
.LWIDE_DIV:
	pushq %rbp
	pushq %rbx
	pushq %rsi
	pushq %rdi
	pushq %r8
	pushq %r9
	pushq %r11
	pushq %r12
	pushq %r13
	pushq %r14
	pushq %r15
	subq $816, %rsp
	movq %r10, 784(%rsp)
	movzbl %cl, %r12d
	movq %rcx, 792(%rsp)
	movq %rdx, %rbx
	movq %rax, %rsi
	xorl %r14d, %r14d
	xorl %r15d, %r15d
	testl $256, %ecx
	jz 1f
	movq -8(%rsi,%r12,8), %r14
	sarq $63, %r14
	movq -8(%rbx,%r12,8), %r15
	sarq $63, %r15
1:	movq %rsp, %rdi
	movq %r14, %r8
	call .LWIDE_COPY
	movq $0, (%rsp,%r12,8)
	movq %rbx, %rsi
	leaq 272(%rsp), %rdi
	movq %r15, %r8
	call .LWIDE_COPY
	xorq %r14, %r15
	movq %r14, 800(%rsp)
	movq %r15, 808(%rsp)
	xorl %eax, %eax
	movq %r12, %r11
2:	movq %rax, 520(%rsp,%r11,8)
	decq %r11
	jnz 2b
	movq %r12, %r13
3:	cmpq $0, 264(%rsp,%r13,8)
	jne 4f
	decq %r13
	jnz 3b
	xorl %ecx, %ecx
	divq %rcx
4:	movq %r12, %r14
5:	cmpq $0, -8(%rsp,%r14,8)
	jne 6f
	decq %r14
	jnz 5b
6:	cmpq %r13, %r14
	jb .LWIDE_DONE
	cmpq $1, %r13
	jne 8f
	movq 272(%rsp), %rbx
	xorl %edx, %edx
7:	movq -8(%rsp,%r14,8), %rax
	divq %rbx
	movq %rax, 520(%rsp,%r14,8)
	movq $0, -8(%rsp,%r14,8)
	decq %r14
	jnz 7b
	movq %rdx, (%rsp)
	jmp .LWIDE_DONE
8:	bsrq 264(%rsp,%r13,8), %rcx
	xorl $63, %ecx
	movq %rcx, %rbp
	movq %r13, %r11
	decq %r11
9:	movq 264(%rsp,%r11,8), %rax
	shldq %cl, %rax, 272(%rsp,%r11,8)
	decq %r11
	jnz 9b
	shlq %cl, 272(%rsp)
	movq %r14, %r11
10:	movq -8(%rsp,%r11,8), %rax
	shldq %cl, %rax, (%rsp,%r11,8)
	decq %r11
	jnz 10b
	shlq %cl, (%rsp)
	movq 264(%rsp,%r13,8), %rbx
	subq %r13, %r14
.LWIDE_DIGIT:
	leaq (%rsp,%r14,8), %rsi
	movq (%rsi,%r13,8), %rdx
	movq -8(%rsi,%r13,8), %rax
	cmpq %rbx, %rdx
	jb 1f
	movq $-1, %r8
	movq %rax, %r9
	addq %rbx, %r9
	jc 3f
	jmp 2f
1:	divq %rbx
	movq %rax, %r8
	movq %rdx, %r9
2:	movq %r8, %rax
	mulq 256(%rsp,%r13,8)
	cmpq %r9, %rdx
	jb 3f
	ja 4f
	cmpq -16(%rsi,%r13,8), %rax
	jbe 3f
4:	decq %r8
	addq %rbx, %r9
	jnc 2b
3:	xorl %r11d, %r11d
	xorl %r10d, %r10d
5:	movq 272(%rsp,%r11,8), %rax
	mulq %r8
	addq %r10, %rax
	adcq $0, %rdx
	subq %rax, (%rsi,%r11,8)
	adcq $0, %rdx
	movq %rdx, %r10
	incq %r11
	cmpq %r13, %r11
	jb 5b
	subq %r10, (%rsi,%r13,8)
	jnc 7f
	decq %r8
	xorl %r11d, %r11d
	xorl %r10d, %r10d
6:	movq 272(%rsp,%r11,8), %rax
	addq %r10, %rax
	movl $0, %r10d
	adcq $0, %r10
	addq %rax, (%rsi,%r11,8)
	adcq $0, %r10
	incq %r11
	cmpq %r13, %r11
	jb 6b
	addq %r10, (%rsi,%r13,8)
7:	movq %r8, 528(%rsp,%r14,8)
	decq %r14
	jns .LWIDE_DIGIT
	movq %rbp, %rcx
	xorl %r11d, %r11d
8:	movq 8(%rsp,%r11,8), %rax
	shrdq %cl, %rax, (%rsp,%r11,8)
	incq %r11
	cmpq %r13, %r11
	jb 8b
.LWIDE_DONE:
	movq 784(%rsp), %rdi
	leaq 528(%rsp), %rsi
	movq 808(%rsp), %r8
	testl $512, 792(%rsp)
	jz 1f
	movq %rsp, %rsi
	movq 800(%rsp), %r8
1:	call .LWIDE_COPY
	addq $816, %rsp
	popq %r15
	popq %r14
	popq %r13
	popq %r12
	popq %r11
	popq %r9
	popq %r8
	popq %rdi
	popq %rsi
	popq %rbx
	popq %rbp
	ret
)";

} // namespace x86_wide
