// memcpy & co. for machines without a libc (llc calls them for big copies). Weak: a libc wins.
// Volatile bytes, so that the optimizer can't turn these loops back into calls to themselves.
typedef unsigned int u32;
typedef unsigned char u8;
typedef unsigned long long u64;

#if !defined(CARLA_NO_MEM)   // a board with a libc (ESP-IDF's newlib) leaves them out

__attribute__((weak)) void *memcpy(void *d, const void *s, u32 n) {
    volatile u8 *a = d; const volatile u8 *b = s;
    for( u32 i = 0; i < n; i++ ) a[i] = b[i];
    return d;
}

__attribute__((weak)) void *memmove(void *d, const void *s, u32 n) {
    volatile u8 *a = d; const volatile u8 *b = s;
    if( a < b ) for( u32 i = 0; i < n; i++ ) a[i] = b[i];
    else        for( u32 i = n; i > 0; i-- ) a[i - 1] = b[i - 1];
    return d;
}

__attribute__((weak)) void *memset(void *d, int c, u32 n) {
    volatile u8 *a = d;
    for( u32 i = 0; i < n; i++ ) a[i] = (u8)c;
    return d;
}

__attribute__((weak)) int memcmp(const void *x, const void *y, u32 n) {
    const volatile u8 *a = x, *b = y;
    for( u32 i = 0; i < n; i++ ) if( a[i] != b[i] ) return a[i] < b[i] ? -1 : 1;
    return 0;
}

#if defined(__arm__)
// ARM EABI names of the same (note the order of __aeabi_memset: dest, size, value)
__attribute__((weak)) void __aeabi_memcpy(void *d, const void *s, u32 n)  { memcpy(d, s, n); }
__attribute__((weak)) void __aeabi_memcpy4(void *d, const void *s, u32 n) { memcpy(d, s, n); }
__attribute__((weak)) void __aeabi_memcpy8(void *d, const void *s, u32 n) { memcpy(d, s, n); }
__attribute__((weak)) void __aeabi_memmove(void *d, const void *s, u32 n)  { memmove(d, s, n); }
__attribute__((weak)) void __aeabi_memmove4(void *d, const void *s, u32 n) { memmove(d, s, n); }
__attribute__((weak)) void __aeabi_memmove8(void *d, const void *s, u32 n) { memmove(d, s, n); }
__attribute__((weak)) void __aeabi_memset(void *d, u32 n, int c)  { memset(d, c, n); }
__attribute__((weak)) void __aeabi_memset4(void *d, u32 n, int c) { memset(d, c, n); }
__attribute__((weak)) void __aeabi_memset8(void *d, u32 n, int c) { memset(d, c, n); }
__attribute__((weak)) void __aeabi_memclr(void *d, u32 n)  { memset(d, 0, n); }
__attribute__((weak)) void __aeabi_memclr4(void *d, u32 n) { memset(d, 0, n); }
__attribute__((weak)) void __aeabi_memclr8(void *d, u32 n) { memset(d, 0, n); }
#endif
#endif
