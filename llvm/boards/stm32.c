// Board support of the STM32 for Carla's programs (llvm@stm32f103, @stm32f205, @stm32f405): vector
// table, reset (copies .data, zeroes .bss, turns the FPU on), USART1 on PA9 at 115200 8N1 (the clock
// of reset: HSI) for write(), and a bump allocator from the end of .bss for alloc() (zeroed memory,
// as mmap's: the stdlib counts on it, and the RAM of a real chip wakes up with garbage).
// Built to IR by gen.sh with -DF1 or -DF2F4, -DUART=<base>, -DBRR=<divisor> and maybe -DFPU.
#include "mem.h"

#define REG(a) (*(volatile u32 *)(a))

extern u32 _sidata, _sdata, _edata, _sbss, _ebss, _estack, _heap_end;
int __carla_start(void);

volatile int __carla_exit_code;
static u8 *__carla_board_brk;

static void __carla_board_uart(void) {
#if defined(F1)
    REG(0x40021018) |= (1u << 2) | (1u << 14);                     // RCC_APB2ENR: IOPAEN, USART1EN
    REG(0x40010804) = (REG(0x40010804) & ~(0xFu << 4)) | (0xBu << 4); // GPIOA_CRH: PA9 AF push-pull
#else
    REG(0x40023830) |= 1u;                                          // RCC_AHB1ENR: GPIOAEN
    REG(0x40023844) |= 1u << 4;                                     // RCC_APB2ENR: USART1EN
    REG(0x40020000) = (REG(0x40020000) & ~(3u << 18)) | (2u << 18);  // GPIOA_MODER: PA9 alternate
    REG(0x40020024) = (REG(0x40020024) & ~(0xFu << 4)) | (7u << 4);  // GPIOA_AFRH: PA9 = AF7 (USART1)
#endif
    REG(UART + 0x08) = BRR;                                         // USART_BRR
    REG(UART + 0x0C) = (1u << 13) | (1u << 3);                      // USART_CR1: UE, TE
}

void __carla_board_write(const u8 *data, u32 n) {
    for( u32 i = 0; i < n; i++ ) {
        while( !(REG(UART) & (1u << 7)) ) {}                        // USART_SR: TXE
        REG(UART + 0x04) = data[i];                                 // USART_DR
    }
}

// From the end of .bss up to the stack's reserve (_heap_end); nothing is given back.
void *__carla_board_alloc(u64 size) {
    if( !__carla_board_brk ) __carla_board_brk = (u8 *)&_ebss;
    u8 *p = (u8 *)(((u32)__carla_board_brk + 7u) & ~7u);
    if( size > (u64)((u8 *)&_heap_end - p) ) return 0;
    __carla_board_brk = p + (u32)size;
    memset(p, 0, (u32)size);
    return p;
}

void __carla_board_free(void *p) { (void)p; }

// The unwind tables of the functions name these. Nothing unwinds in Carla: without them here, the
// link takes GCC's whole C++ unwinder from libgcc (20 KB of flash), which needs an abort() too.
__attribute__((weak)) void __aeabi_unwind_cpp_pr0(void) {}
__attribute__((weak)) void __aeabi_unwind_cpp_pr1(void) {}
__attribute__((weak)) void __aeabi_unwind_cpp_pr2(void) {}

__attribute__((noinline, noreturn)) void __carla_halt(void) {
    for( ;; ) __asm__ volatile("wfi");
}

__attribute__((noreturn)) void __carla_reset(void) {
    u32 *src = &_sidata, *dst = &_sdata;
    while( dst < &_edata ) *dst++ = *src++;
    for( dst = &_sbss; dst < &_ebss; ) *dst++ = 0;
#if defined(FPU)
    REG(0xE000ED88) |= 0xFu << 20;                                  // SCB_CPACR: CP10, CP11
    __asm__ volatile("dsb\n\tisb");
#endif
    __carla_board_uart();
    __carla_exit_code = __carla_start();
    __carla_halt();
}

__attribute__((noreturn)) void __carla_fault(void) { __carla_halt(); }

// The first 16 entries (the core's): the stack, reset, and the faults.
__attribute__((section(".isr_vector"), used))
void (*const __carla_vectors[16])(void) = {
    (void (*)(void))&_estack, __carla_reset,
    __carla_fault, __carla_fault, __carla_fault, __carla_fault, __carla_fault, 0, 0, 0, 0,
    __carla_fault, __carla_fault, 0, __carla_fault, __carla_fault,
};
