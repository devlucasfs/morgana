// Made by gen.sh from half.c: do not edit.
#pragma once

namespace half_routines {

inline const char* xtensa = R"HALF(
	.literal_position
	.literal .Lhalf_C0, 2147483647
	.literal .Lhalf_C1, 31744
	.align	4
	.type	round_half$part$0, @function
round_half$part$0:
	entry	sp, 32
	extui	a2, a2, 0, 16
	bgei	a3, 1, .Lhalf_2
	addi.n	a3, a3, -1
	neg	a3, a3
	movi.n	a8, 0xc
	blt	a8, a3, .Lhalf_3
	add.n	a6, a6, a3
	movi.n	a3, 0
.Lhalf_2:
	l32r	a11, .Lhalf_C0
	movi.n	a10, -1
	xor	a10, a6, a10
	movi.n	a8, -1
	ssr	a10
	srl	a11, a11
	ssl	a6
	sll	a9, a8
	movi.n	a12, 0x20
	and	a14, a6, a12
	mov.n	a8, a9
	addi.n	a7, a6, -1
	or	a9, a11, a9
	add.n	a15, a5, a5
	movi.n	a11, 1
	movi.n	a13, 0
	ssl	a10
	sll	a15, a15
	movnez	a9, a8, a14
	ssl	a7
	sll	a11, a11
	ssr	a6
	srl	a10, a4
	and	a12, a7, a12
	or	a10, a15, a10
	movnez	a8, a13, a14
	mov.n	a15, a11
	and	a9, a9, a5
	ssr	a6
	srl	a6, a5
	and	a8, a8, a4
	moveqz	a15, a13, a12
	xor	a9, a9, a5
	movnez	a10, a6, a14
	xor	a8, a8, a4
	movnez	a11, a13, a12
	bltu	a15, a9, .Lhalf_4
	bne	a9, a15, .Lhalf_10
	bltu	a11, a8, .Lhalf_4
.Lhalf_10:
	bne	a8, a11, .Lhalf_6
	bne	a9, a15, .Lhalf_6
	bbci	a10, 0, .Lhalf_6
.Lhalf_4:
	addi.n	a10, a10, 1
.Lhalf_6:
	addi.n	a8, a3, -1
	slli	a8, a8, 10
	l32r	a9, .Lhalf_C1
	add.n	a8, a10, a8
	moveqz	a8, a10, a3
	minu	a8, a8, a9
	or	a8, a2, a8
	extui	a2, a8, 0, 16
.Lhalf_3:
	retw.n
	.size	round_half$part$0, .-round_half$part$0
	.literal_position
	.literal .Lhalf_C3, 2139095040
	.align	4
	.global	__carla_h2f
	.type	__carla_h2f, @function
__carla_h2f:
	entry	sp, 32
	mov.n	a8, a2
	slli	a2, a2, 16
	extui	a2, a2, 31, 1
	extui	a9, a8, 10, 5
	movi.n	a10, 0x1f
	ssl	a10
	sll	a2, a2
	extui	a8, a8, 0, 10
	bne	a9, a10, .Lhalf_18
	slli	a8, a8, 13
	or	a8, a8, a2
	l32r	a2, .Lhalf_C3
	or	a2, a8, a2
	j	.Lhalf_17
.Lhalf_18:
	bnez.n	a9, .Lhalf_20
	beqz.n	a8, .Lhalf_17
	movi	a9, 0x71
	movi	a11, 0x400
.Lhalf_21:
	mov.n	a10, a8
	add.n	a8, a8, a8
	addi.n	a9, a9, -1
	bnone	a8, a11, .Lhalf_21
	slli	a10, a10, 14
	slli	a9, a9, 23
	extui	a10, a10, 13, 10
	or	a9, a9, a2
	slli	a10, a10, 13
	or	a2, a9, a10
	j	.Lhalf_17
.Lhalf_20:
	addi	a9, a9, 112
	slli	a8, a8, 13
	slli	a9, a9, 23
	or	a8, a8, a2
	or	a2, a9, a8
.Lhalf_17:
	retw.n
	.size	__carla_h2f, .-__carla_h2f
	.literal_position
	.literal .Lhalf_C7, 31744
	.literal .Lhalf_C8, 8388608
	.align	4
	.global	__carla_f2h
	.type	__carla_f2h, @function
__carla_f2h:
	entry	sp, 32
	extui	a10, a2, 31, 1
	slli	a8, a2, 9
	movi	a9, 0xff
	extui	a2, a2, 23, 8
	slli	a10, a10, 15
	srli	a8, a8, 9
	bne	a2, a9, .Lhalf_28
	extui	a10, a10, 0, 16
	beqz.n	a8, .Lhalf_37
	srli	a8, a8, 13
	movi	a9, 0x200
	or	a8, a8, a9
	or	a10, a10, a8
	j	.Lhalf_37
.Lhalf_28:
	bnez.n	a2, .Lhalf_31
	j	.Lhalf_36
.Lhalf_31:
	addi	a11, a2, -112
	movi.n	a9, 0x1e
	bge	a9, a11, .Lhalf_32
.Lhalf_37:
	l32r	a8, .Lhalf_C7
	or	a10, a10, a8
.Lhalf_36:
	extui	a2, a10, 0, 16
	j	.Lhalf_30
.Lhalf_32:
	l32r	a12, .Lhalf_C8
	movi.n	a14, 0xd
	or	a12, a8, a12
	movi.n	a13, 0
	call8	round_half$part$0
	mov.n	a2, a10
.Lhalf_30:
	retw.n
	.size	__carla_f2h, .-__carla_f2h
	.literal_position
	.literal .Lhalf_C11, 31744
	.align	4
	.global	__carla_d2h
	.type	__carla_d2h, @function
__carla_d2h:
	entry	sp, 32
	extui	a10, a3, 31, 1
	slli	a13, a3, 12
	movi	a8, 0x7ff
	extui	a3, a3, 20, 11
	slli	a10, a10, 15
	srli	a13, a13, 12
	bne	a3, a8, .Lhalf_39
	or	a2, a2, a13
	extui	a10, a10, 0, 16
	beqz.n	a2, .Lhalf_40
	srli	a13, a13, 10
	movi	a8, 0x200
	or	a8, a8, a13
	or	a10, a10, a8
.Lhalf_40:
	l32r	a8, .Lhalf_C11
	or	a10, a10, a8
	extui	a2, a10, 0, 16
	j	.Lhalf_42
.Lhalf_39:
	bnez.n	a3, .Lhalf_43
	j	.Lhalf_51
.Lhalf_43:
	movi	a8, 0x3d6
	blt	a8, a3, .Lhalf_44
.Lhalf_51:
	extui	a2, a10, 0, 16
	j	.Lhalf_42
.Lhalf_44:
	movi	a8, 0x427
	bge	a8, a3, .Lhalf_45
	j	.Lhalf_50
.Lhalf_45:
	movi	a8, -0x3f0
	add.n	a11, a3, a8
	movi.n	a8, 0x1e
	bge	a8, a11, .Lhalf_46
.Lhalf_50:
	l32r	a8, .Lhalf_C11
	or	a8, a10, a8
	extui	a2, a8, 0, 16
	j	.Lhalf_42
.Lhalf_46:
	extui	a8, a2, 0, 11
	movi.n	a12, 1
	ssai	11
	src	a2, a13, a2
	moveqz	a12, a8, a8
	srli	a13, a13, 11
	movi	a8, 0x200
	or	a12, a12, a2
	movi.n	a14, 0x1f
	or	a13, a8, a13
	call8	round_half$part$0
	mov.n	a2, a10
.Lhalf_42:
	retw.n
	.size	__carla_d2h, .-__carla_d2h
)HALF";

inline const char* avr = R"HALF(
__SP_H__ = 0x3e
__SP_L__ = 0x3d
__SREG__ = 0x3f
__tmp_reg__ = 0
__zero_reg__ = 1
	.type	round_half.part.0, @function
round_half.part.0:
	push r2
	push r3
	push r4
	push r5
	push r6
	push r7
	push r8
	push r9
	push r10
	push r11
	push r12
	push r13
	push r14
	push r15
	push r16
	push r17
	push r28
	push r29
	in r28,__SP_L__
	in r29,__SP_H__
	sbiw r28,13
	in __tmp_reg__,__SREG__
	cli
	out __SP_H__,r29
	out __SREG__,__tmp_reg__
	out __SP_L__,r28
/* prologue: function */
/* frame size = 13 */
/* stack size = 31 */
.Lhalf___stack_usage = 31
	std Y+3,r22
	std Y+4,r23
	std Y+5,r24
	std Y+6,r25
	movw r8,r20
	mov r30,r16
	mov r31,r18
	mov r26,r19
	std Y+11,r10
	std Y+12,r11
	movw r24,r22
	cp __zero_reg__,r20
	cpc __zero_reg__,r21
	brlt .+2
	rjmp .Lhalf_17
.Lhalf_2:
	movw r18,r12
	movw r20,r14
	mov r7,r30
	mov r22,r30
	mov r23,r17
	mov r6,r31
	mov r24,r31
	mov r25,r26
	ldd r16,Y+11
	call __lshrdi3
	mov r31,r18
	std Y+1,r19
	std Y+2,r20
	mov r27,r21
	std Y+7,r22
	std Y+8,r23
	std Y+9,r24
	std Y+10,r25
	ldi r18,lo8(-1)
	ldi r19,lo8(-1)
	movw r20,r18
	movw r22,r18
	movw r24,r18
	call __ashldi3
	com r18
	com r19
	mov r11,r19
	com r20
	com r21
	com r22
	com r23
	mov r30,r24
	com r30
	com r25
	and r18,r12
	mov r10,r18
	and r11,r13
	and r20,r14
	mov r12,r20
	and r21,r15
	mov r13,r21
	mov r14,r7
	and r14,r22
	and r23,r17
	mov r15,r23
	and r30,r6
	and r26,r25
	ldd r24,Y+11
	ldd r25,Y+12
	sbiw r24,1
	std Y+11,r24
	std Y+12,r25
	mov r16,r24
	ldi r18,lo8(1)
	ldi r19,0
	ldi r20,0
	ldi r21,0
	movw r22,r20
	movw r24,r20
	call __ashldi3
	movw r2,r18
	movw r4,r20
	movw r6,r22
	std Y+13,r24
	std Y+11,r25
	mov r16,r30
	mov r17,r26
	call __cmpdi2
	brlo .+2
	rjmp .Lhalf_18
.Lhalf_4:
	mov r18,r31
	ldd r19,Y+1
	ldd r20,Y+2
	mov r21,r27
	ldd r22,Y+7
	ldd r23,Y+8
	ldd r24,Y+9
	ldd r25,Y+10
	ldi r26,lo8(1)
	call __adddi3_s8
	mov r31,r18
	std Y+1,r19
	std Y+2,r20
	mov r27,r21
.Lhalf_6:
	mov r24,r31
	ldd r25,Y+1
	ldd r26,Y+2
	cp r8,__zero_reg__
	cpc r9,r8
	breq .Lhalf_7
	ldi r18,1
	sub r8,r18
	sbc r9,__zero_reg__
	mov r11,__zero_reg__
	mov r10,r9
	mov r9,r8
	mov r8,__zero_reg__
	lsl r8
	rol r9
	rol r10
	rol r11
	lsl r8
	rol r9
	rol r10
	rol r11
	add r24,r8
	adc r25,r9
	adc r26,r10
	adc r27,r11
.Lhalf_7:
	cpi r24,1
	ldi r18,124
	cpc r25,r18
	cpc r26,__zero_reg__
	cpc r27,__zero_reg__
	brsh .Lhalf_19
.Lhalf_8:
	ldd r18,Y+3
	ldd r19,Y+4
	or r18,r24
	or r19,r25
	movw r24,r18
.Lhalf_1:
/* epilogue start */
	adiw r28,13
	in __tmp_reg__,__SREG__
	cli
	out __SP_H__,r29
	out __SREG__,__tmp_reg__
	out __SP_L__,r28
	pop r29
	pop r28
	pop r17
	pop r16
	pop r15
	pop r14
	pop r13
	pop r12
	pop r11
	pop r10
	pop r9
	pop r8
	pop r7
	pop r6
	pop r5
	pop r4
	pop r3
	pop r2
	ret
.Lhalf_19:
	ldi r24,0
	ldi r25,lo8(124)
	rjmp .Lhalf_8
.Lhalf_18:
	movw r18,r10
	movw r20,r12
	movw r22,r14
	mov r24,r30
	mov r25,r26
	movw r10,r2
	movw r12,r4
	movw r14,r6
	ldd r16,Y+13
	ldd r17,Y+11
	call __cmpdi2
	breq .+2
	rjmp .Lhalf_6
	mov r18,r31
	andi r18,1<<0
	ldi r19,0
	ldi r20,0
	ldi r21,0
	movw r22,r20
	movw r24,r20
	ldi r26,0
	call __cmpdi2_s8
	brne .+2
	rjmp .Lhalf_6
	rjmp .Lhalf_4
.Lhalf_17:
	cpi r20,-11
	ldi r18,-1
	cpc r21,r18
	brlt .Lhalf_1
	movw r24,r10
	sub r24,r20
	sbc r25,r21
	adiw r24,1
	std Y+11,r24
	std Y+12,r25
	mov r8,__zero_reg__
	mov r9,__zero_reg__
	rjmp .Lhalf_2
	.size	round_half.part.0, .-round_half.part.0
.global	__carla_h2f
	.type	__carla_h2f, @function
__carla_h2f:
	push r16
	push r17
	push r28
	push r29
/* prologue: function */
/* frame size = 0 */
/* stack size = 4 */
.Lhalf___stack_usage = 4
	ldi r28,0
	ldi r29,0
	ldi r30,0
	mov r31,r25
	andi r31,1<<7
	mov r18,r25
	lsr r18
	lsr r18
	andi r18,lo8(31)
	ldi r19,0
	andi r25,lo8(3)
	movw r20,r24
	cpi r18,31
	cpc r19,__zero_reg__
	brne .+2
	rjmp .Lhalf_31
	cpi r18,0
	cpc r19,r18
	breq .Lhalf_32
	movw r24,r18
	subi r24,-112
	sbci r25,-1
	lsr r25
	mov r27,r24
	clr r26
	ror r27
	ror r26
	ldi r23,0
	mov r22,r21
	mov r21,r20
	ldi r20,0
	andi r23,7
	ori r23,8
	1:
	lsl r20
	rol r21
	rol r22
	rol r23
	brcc 1b
	movw r28,r20
	mov r30,r22
	or r31,r23
	or r30,r26
	or r31,r27
.Lhalf_20:
	movw r22,r28
	movw r24,r30
/* epilogue start */
	pop r29
	pop r28
	pop r17
	pop r16
	ret
.Lhalf_32:
	sbiw r24,0
	breq .Lhalf_20
	movw r26,r28
.Lhalf_24:
	movw r16,r24
	mov r18,r26
	lsl r24
	rol r25
	rol r26
	rol r27
	sbrs r25,2
	rjmp .Lhalf_24
	ldi r26,1<<6
	mul r21,r26
	mov r25,r0
	mul r20,r26
	mov r24,r0
	or  r25,r1
	clr __zero_reg__
	ldi r22,0
	ldi r23,0
	call __clzsi2
	ldi r20,lo8(112)
	ldi r21,0
	sub r20,r24
	sbc r21,r25
	lsr r21
	mov r23,r20
	clr r22
	ror r23
	ror r22
	mov r19,r18
	mov r18,r17
	mov r17,r16
	ldi r16,0
	andi r19,3
	ori r19,4
	1:
	lsl r16
	rol r17
	rol r18
	rol r19
	brcc 1b
	andi r17,lo8(-32)
	andi r18,lo8(127)
	or r29,r17
	or r30,r18
	or r30,r22
	or r31,r23
	movw r22,r28
	movw r24,r30
/* epilogue start */
	pop r29
	pop r28
	pop r17
	pop r16
	ret
.Lhalf_31:
	ldi r23,0
	mov r22,r21
	mov r21,r24
	ldi r20,0
	andi r23,7
	ori r23,8
	1:
	lsl r20
	rol r21
	rol r22
	rol r23
	brcc 1b
	movw r28,r20
	mov r30,r22
	or r31,r23
	ori r30,lo8(-128)
	ori r31,lo8(127)
	movw r22,r28
	movw r24,r30
/* epilogue start */
	pop r29
	pop r28
	pop r17
	pop r16
	ret
	.size	__carla_h2f, .-__carla_h2f
.global	__carla_f2h
	.type	__carla_f2h, @function
__carla_f2h:
	push r10
	push r11
	push r12
	push r13
	push r14
	push r15
	push r16
	push r17
/* prologue: function */
/* frame size = 0 */
/* stack size = 8 */
.Lhalf___stack_usage = 8
	movw r16,r22
	movw r18,r24
	ldi r24,0
	mov r25,r19
	andi r25,1<<7
	ldi r26,0
	ldi r27,0
	bst r18,7
	mov r20,r19
	rol r20
	sbc r21,r21
	neg r21
	bld r20,0
	ldi r22,0
	ldi r23,0
	ldi r21,0
	andi r18,lo8(127)
	ldi r19,0
	cpi r20,-1
	cpc r21,__zero_reg__
	breq .Lhalf_43
	cpi r20,0
	cpc r21,r20
	breq .Lhalf_33
	subi r20,112
	sbci r21,0
	movw r30,r20
	cpi r20,31
	sbci r21,0
	brge .Lhalf_44
	ori r18,lo8(-128)
	ldi r20,lo8(13)
	mov r10,r20
	mov r11,__zero_reg__
	movw r12,r16
	movw r14,r18
	movw r16,r22
	ldi r18,0
	movw r20,r30
	movw r22,r24
	movw r24,r26
	call round_half.part.0
.Lhalf_33:
/* epilogue start */
	pop r17
	pop r16
	pop r15
	pop r14
	pop r13
	pop r12
	pop r11
	pop r10
	ret
.Lhalf_43:
	movw r20,r24
	cpi r16,0
	cpc r17,r16
	cpc r18,r16
	cpc r19,r16
	breq .Lhalf_35
	mov r16,r17
	mov r17,r18
	movw r18,r26
	andi r16,-32
	ori r16,16
	1:
	lsr r18
	ror r17
	ror r16
	brcc 1b
	ori r17,lo8(2)
	mov r20,r16
	or r21,r17
.Lhalf_35:
	movw r24,r20
	ori r25,lo8(124)
	rjmp .Lhalf_33
.Lhalf_44:
	ori r25,lo8(124)
	rjmp .Lhalf_33
	.size	__carla_f2h, .-__carla_f2h
.global	__carla_d2h
	.type	__carla_d2h, @function
__carla_d2h:
	push r2
	push r3
	push r4
	push r5
	push r6
	push r7
	push r8
	push r9
	push r10
	push r11
	push r12
	push r13
	push r14
	push r15
	push r16
	push r17
	push r28
	push r29
	rcall .
	rcall .
	rcall .
	push __tmp_reg__
	in r28,__SP_L__
	in r29,__SP_H__
/* prologue: function */
/* frame size = 7 */
/* stack size = 25 */
.Lhalf___stack_usage = 25
	std Y+7,r18
	std Y+4,r18
	mov r27,r19
	std Y+6,r20
	std Y+5,r20
	mov r6,r21
	std Y+1,r21
	mov r7,r22
	std Y+2,r22
	mov r31,r23
	std Y+3,r23
	mov r26,r24
	ldi r20,0
	ldi r21,0
	movw r22,r20
	movw r10,r20
	ldi r16,0
	mov r17,r25
	andi r17,1<<7
	movw r2,r16
	movw r4,r22
	ldd r18,Y+7
	ldd r20,Y+6
	mov r21,r6
	mov r22,r7
	mov r23,r31
	ldi r16,lo8(52)
	call __lshrdi3
	movw r30,r18
	andi r31,lo8(7)
	andi r26,lo8(15)
	mov r16,r26
	cpi r30,-1
	ldi r24,7
	cpc r31,r24
	brne .+2
	rjmp .Lhalf_56
	sbiw r30,0
	breq .Lhalf_55
	cpi r30,-41
	ldi r24,3
	cpc r31,r24
	brlt .Lhalf_55
	cpi r30,40
	ldi r24,4
	cpc r31,r24
	brlt .+2
	rjmp .Lhalf_54
	subi r30,-16
	sbci r31,3
	cpi r30,31
	cpc r31,__zero_reg__
	brlt .+2
	rjmp .Lhalf_54
	ldi r17,lo8(1)
	ldd r18,Y+4
	mov r19,r27
	andi r19,lo8(7)
	ldi r24,0
	ldi r26,0
	call __cmpdi2_s8
	brne .Lhalf_53
	ldi r17,0
.Lhalf_53:
	ldd r18,Y+4
	mov r19,r27
	ldd r20,Y+5
	ldd r21,Y+1
	ldd r22,Y+2
	ldd r23,Y+3
	mov r24,r16
	ldi r16,lo8(11)
	call __lshrdi3
	or r17,r18
	mov r12,r17
	ori r23,lo8(2)
	mov r17,r23
	ldi r18,lo8(31)
	mov r10,r18
	mov r13,r19
	movw r14,r20
	mov r16,r22
	movw r18,r24
	movw r20,r30
	movw r22,r2
	movw r24,r4
	call round_half.part.0
	rjmp .Lhalf_45
.Lhalf_55:
	movw r24,r2
.Lhalf_45:
/* epilogue start */
	adiw r28,7
	in __tmp_reg__,__SREG__
	cli
	out __SP_H__,r29
	out __SREG__,__tmp_reg__
	out __SP_L__,r28
	pop r29
	pop r28
	pop r17
	pop r16
	pop r15
	pop r14
	pop r13
	pop r12
	pop r11
	pop r10
	pop r9
	pop r8
	pop r7
	pop r6
	pop r5
	pop r4
	pop r3
	pop r2
	ret
.Lhalf_56:
	movw r30,r2
	ldd r18,Y+4
	mov r19,r27
	ldd r20,Y+5
	ldd r21,Y+1
	ldd r22,Y+2
	ldd r23,Y+3
	mov r24,r26
	ldi r26,0
	call __cmpdi2_s8
	breq .Lhalf_47
	ldi r16,lo8(42)
	call __lshrdi3
	movw r24,r18
	ori r25,lo8(2)
	mov r30,r24
	or r31,r25
.Lhalf_47:
	movw r24,r30
	ori r25,lo8(124)
	rjmp .Lhalf_45
.Lhalf_54:
	movw r24,r2
	ori r25,lo8(124)
	rjmp .Lhalf_45
	.size	__carla_d2h, .-__carla_d2h
)HALF";

inline const char* x86_64 = R"HALF(
	.p2align 4
.Lhalf_to_h2f:
	movl	%edi, %eax
	pushq	%rdi
	shrw	$10, %ax
	pushq	%rcx
	pushq	%rdx
	movl	%edi, %edx
	andl	$31, %eax
	andw	$1023, %di
	sall	$16, %edx
	andl	$-2147483648, %edx
	cmpw	$31, %ax
	jne	.Lhalf_2
	testw	%di, %di
	je	.Lhalf_2
	orw	$512, %di
	movzwl	%di, %ecx
.Lhalf_3:
	sall	$13, %ecx
	orl	%edx, %ecx
	orl	$2139095040, %ecx
	movl	%ecx, %edx
.Lhalf_1:
	movl	%edx, %eax
	popq	%rdx
	popq	%rcx
	popq	%rdi
	ret
	.p2align 4,,10
	.p2align 3
.Lhalf_2:
	movzwl	%di, %ecx
	cmpw	$31, %ax
	je	.Lhalf_3
	testw	%ax, %ax
	jne	.Lhalf_6
	testw	%di, %di
	je	.Lhalf_1
	movl	%ecx, %eax
	.p2align 3
	.p2align 4
	.p2align 3
.Lhalf_7:
	movl	%eax, %edi
	addl	%eax, %eax
	testb	$4, %ah
	je	.Lhalf_7
	sall	$22, %ecx
	sall	$14, %edi
	bsrl	%ecx, %ecx
	andl	$8380416, %edi
	leal	81(%rcx), %eax
	orl	%edx, %edi
	sall	$23, %eax
	orl	%edi, %eax
	movl	%eax, %edx
	movl	%edx, %eax
	popq	%rdx
	popq	%rcx
	popq	%rdi
	ret
	.p2align 4,,10
	.p2align 3
.Lhalf_6:
	addl	$112, %eax
	sall	$13, %ecx
	orl	%edx, %ecx
	sall	$23, %eax
	orl	%ecx, %eax
	movl	%eax, %edx
	movl	%edx, %eax
	popq	%rdx
	popq	%rcx
	popq	%rdi
	ret
	.p2align 4
.Lhalf_to_f2h:
	subq	$48, %rsp
	movl	%edi, %eax
	movq	%rdx, (%rsp)
	movl	%edi, %edx
	shrl	$23, %eax
	shrl	$16, %edx
	movq	%rbx, 16(%rsp)
	movzbl	%al, %eax
	movl	%edi, %ebx
	andl	$32768, %edx
	movq	%rcx, 8(%rsp)
	movl	%edi, %ecx
	andl	$8388607, %ebx
	movq	%rdi, 32(%rsp)
	movl	%edx, %edi
	cmpl	$255, %eax
	je	.Lhalf_47
	testl	%eax, %eax
	je	.Lhalf_21
	movq	%rsi, 24(%rsp)
	leal	-112(%rax), %esi
	cmpl	$30, %esi
	jg	.Lhalf_48
	testl	%esi, %esi
	jle	.Lhalf_27
	movl	%ebx, %edi
	andl	$8191, %ecx
	orl	$8388608, %edi
	shrq	$13, %rdi
	cmpq	$4096, %rcx
	jbe	.Lhalf_28
	addl	$1, %edi
.Lhalf_29:
	subl	$113, %eax
	sall	$10, %eax
	addl	%eax, %edi
.Lhalf_34:
	movq	24(%rsp), %rsi
	orl	%edx, %edi
.Lhalf_21:
	movl	%edi, %eax
	movq	(%rsp), %rdx
	movq	8(%rsp), %rcx
	movq	16(%rsp), %rbx
	movq	32(%rsp), %rdi
	addq	$48, %rsp
	ret
	.p2align 4,,10
	.p2align 3
.Lhalf_47:
	movl	%ebx, %eax
	shrl	$13, %eax
	orb	$2, %ah
	orl	%edx, %eax
	testl	%ebx, %ebx
	cmovne	%eax, %edi
	orw	$31744, %di
	jmp	.Lhalf_21
	.p2align 4,,10
	.p2align 3
.Lhalf_48:
	movq	24(%rsp), %rsi
	orw	$31744, %di
	jmp	.Lhalf_21
	.p2align 4,,10
	.p2align 3
.Lhalf_28:
	jne	.Lhalf_29
	leaq	1(%rdi), %rcx
	testb	$1, %dil
	cmovne	%ecx, %edi
	jmp	.Lhalf_29
	.p2align 4,,10
	.p2align 3
.Lhalf_27:
	cmpl	$-11, %esi
	jl	.Lhalf_45
	movl	$13, %ecx
	movl	$14, %edi
	movl	$1, %eax
	movq	%r8, 40(%rsp)
	subl	%esi, %ecx
	subl	%esi, %edi
	orl	$8388608, %ebx
	salq	%cl, %rax
	movl	%edi, %ecx
	movq	%rbx, %rsi
	movq	%rax, %r8
	movq	$-1, %rax
	shrq	%cl, %rsi
	salq	%cl, %rax
	leal	1(%rsi), %edi
	notq	%rax
	andq	%rbx, %rax
	cmpq	%rax, %r8
	jb	.Lhalf_46
	je	.Lhalf_33
	movq	40(%rsp), %r8
	movl	%esi, %edi
	jmp	.Lhalf_34
	.p2align 4,,10
	.p2align 3
.Lhalf_46:
	movq	40(%rsp), %r8
	jmp	.Lhalf_34
	.p2align 4,,10
	.p2align 3
.Lhalf_45:
	movq	24(%rsp), %rsi
	jmp	.Lhalf_21
	.p2align 4,,10
	.p2align 3
.Lhalf_33:
	leaq	1(%rsi), %rdi
	testb	$1, %sil
	movq	40(%rsp), %r8
	cmove	%esi, %edi
	jmp	.Lhalf_34
	.p2align 4
.Lhalf_to_d2h:
	movabsq	$4503599627370495, %rax
	subq	$64, %rsp
	movq	%rbx, 16(%rsp)
	movq	%rdi, %rbx
	movq	%rdx, (%rsp)
	movq	%rbx, %rdx
	andq	%rbx, %rax
	movq	%rdi, 32(%rsp)
	shrq	$48, %rdx
	shrq	$52, %rdi
	andl	$32768, %edx
	andl	$2047, %edi
	movq	%rsi, 24(%rsp)
	movq	%rax, %rsi
	movl	%edx, %eax
	cmpl	$2047, %edi
	je	.Lhalf_70
	cmpl	$982, %edi
	jle	.Lhalf_49
	cmpl	$1063, %edi
	jg	.Lhalf_69
	subl	$1008, %edi
	cmpl	$30, %edi
	jg	.Lhalf_69
	movq	%rcx, 8(%rsp)
	movq	%r8, 40(%rsp)
	movq	%r9, 48(%rsp)
	movq	%r10, 56(%rsp)
	testl	%edi, %edi
	jle	.Lhalf_71
	movl	$1073741824, %r10d
	movl	$2147483647, %r9d
	movl	$31, %r8d
.Lhalf_56:
	testl	$2047, %ebx
	movq	%rsi, %rax
	movl	%r8d, %ecx
	setne	%bl
	shrq	$11, %rax
	movzbl	%bl, %ebx
	orq	%rax, %rbx
	btsq	$41, %rbx
	movq	%rbx, %rax
	andq	%r9, %rbx
	shrq	%cl, %rax
	cmpq	%rbx, %r10
	jb	.Lhalf_58
	cmpq	%r10, %rbx
	je	.Lhalf_72
.Lhalf_60:
	leal	-1(%rdi), %ebx
	movq	8(%rsp), %rcx
	movq	40(%rsp), %r8
	sall	$10, %ebx
	movq	48(%rsp), %r9
	movq	56(%rsp), %r10
	addl	%eax, %ebx
	testl	%edi, %edi
	cmovne	%ebx, %eax
	orl	%edx, %eax
.Lhalf_49:
	movq	(%rsp), %rdx
	movq	16(%rsp), %rbx
	movq	24(%rsp), %rsi
	movq	32(%rsp), %rdi
	addq	$64, %rsp
	ret
	.p2align 4,,10
	.p2align 3
.Lhalf_70:
	movq	%rsi, %rbx
	shrq	$42, %rbx
	orb	$2, %bh
	orl	%ebx, %edx
	testq	%rsi, %rsi
	cmovne	%edx, %eax
	orb	$124, %ah
	jmp	.Lhalf_49
	.p2align 4,,10
	.p2align 3
.Lhalf_69:
	movl	%edx, %eax
	orb	$124, %ah
	jmp	.Lhalf_49
	.p2align 4,,10
	.p2align 3
.Lhalf_72:
	testb	$1, %al
	je	.Lhalf_60
	.p2align 4
	.p2align 3
.Lhalf_58:
	addq	$1, %rax
	jmp	.Lhalf_60
	.p2align 4,,10
	.p2align 3
.Lhalf_71:
	cmpl	$-11, %edi
	jl	.Lhalf_68
	movl	$32, %eax
	subl	%edi, %eax
	movl	%eax, %ecx
	movl	%eax, %r8d
	movq	$-1, %rax
	salq	%cl, %rax
	notq	%rax
	movq	%rax, %r9
	movl	$31, %eax
	subl	%edi, %eax
	xorl	%edi, %edi
	movl	%eax, %ecx
	movl	$1, %eax
	salq	%cl, %rax
	movq	%rax, %r10
	jmp	.Lhalf_56
	.p2align 4,,10
	.p2align 3
.Lhalf_68:
	movq	8(%rsp), %rcx
	movq	40(%rsp), %r8
	movq	48(%rsp), %r9
	movq	56(%rsp), %r10
	jmp	.Lhalf_49
.LVh2f:
	pushq	%rdi
	movq	%rax, %rdi
	call	.Lhalf_to_h2f
	popq	%rdi
	ret
.LVf2h:
	pushq	%rdi
	movq	%rax, %rdi
	call	.Lhalf_to_f2h
	popq	%rdi
	ret
.LVd2h:
	pushq	%rdi
	movq	%rax, %rdi
	call	.Lhalf_to_d2h
	popq	%rdi
	ret
)HALF";

}
