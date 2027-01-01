// IEEE half precision (f16) <-> single (f32) and double (f64) -> half, by bits, rounding to the
// nearest even. For the backends whose libgcc has no __extendhfsf2 / __truncsfhf2 (avr, xtensa):
// gen.sh compiles this with each target's gcc and pastes the assembly in half.hpp.
// (the compiler's own widths: an int is 16 bits on the avr)
typedef __UINT16_TYPE__ u16;
typedef __UINT32_TYPE__ u32;
typedef __UINT64_TYPE__ u64;

u32 __carla_h2f(u16 h) {
    u32 sign = (u32)(h & 0x8000u) << 16;
    u32 exp = (h >> 10) & 0x1Fu, man = h & 0x3FFu;
#ifdef __x86_64__
    if( exp == 0x1F && man ) man |= 0x200u;                              // as F16C does: a NaN is a quiet one
#endif
    if( exp == 0x1F ) return sign | 0x7F800000u | (man << 13);          // inf, NaN
    if( exp == 0 ) {
        if( man == 0 ) return sign;                                      // zero
        exp = 113;                                                       // subnormal: normalize
        while( !(man & 0x400u) ) { man <<= 1; exp--; }
        return sign | (exp << 23) | ((man & 0x3FFu) << 13);
    }
    return sign | ((exp + 112) << 23) | (man << 13);
}

// the magnitude `m` (with 1 + `extra` bits more than a half's mantissa, below `lead`) rounded
static u16 round_half(u32 sign, int exp, u64 man, int shift) {
    // man: the significand with its leading 1, `shift` bits more than the half's 11
    if( exp >= 31 ) return (u16)(sign | 0x7C00u);                        // too big: inf
    if( exp <= 0 ) {                                                     // subnormal or zero
        int more = 1 - exp;
        if( more > 12 ) return (u16)sign;
        shift += more;
        exp = 0;
    }
    u64 keep = man >> shift, rest = man & ((1ull << shift) - 1), half = 1ull << (shift - 1);
    if( rest > half || (rest == half && (keep & 1)) ) keep++;
    // a carry out of the mantissa moves to the exponent by itself
    u32 bits = exp ? ((u32)(exp - 1) << 10) + (u32)keep : (u32)keep;
    if( bits >= 0x7C00u ) bits = 0x7C00u;
    return (u16)(sign | bits);
}

u16 __carla_f2h(u32 f) {
    u32 sign = (f >> 16) & 0x8000u;
    int exp = (int)((f >> 23) & 0xFFu);
    u32 man = f & 0x7FFFFFu;
    if( exp == 0xFF ) return (u16)(sign | 0x7C00u | (man ? 0x200u | (man >> 13) : 0));
    if( exp == 0 ) return (u16)sign;                                     // f32 subnormals: far below
    return round_half(sign, exp - 112, (u64)(man | 0x800000u), 13);
}

u16 __carla_d2h(u64 d) {
    u32 sign = (u32)(d >> 48) & 0x8000u;
    int exp = (int)((d >> 52) & 0x7FFu);
    u64 man = d & 0xFFFFFFFFFFFFFull;
    if( exp == 0x7FF ) return (u16)(sign | 0x7C00u | (man ? 0x200u | (u32)(man >> 42) : 0));
    if( exp == 0 ) return (u16)sign;
    if( exp < 1023 - 40 ) return (u16)sign;                              // far below the halves
    if( exp > 1023 + 40 ) return (u16)(sign | 0x7C00u);
    // keep 11 + 30 bits: the rest only says "not exactly half", folded into the last one
    u64 m = (man | 0x10000000000000ull);
    u64 sticky = (m & ((1ull << 11) - 1)) != 0;
    m = (m >> 11) | sticky;
    return round_half(sign, exp - 1008, m, 31);
}
