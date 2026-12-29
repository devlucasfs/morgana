#pragma once

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <optional>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "src/codegen/interface.hpp"
#include "src/codegen/passes.hpp"
#include "llvm/boards.hpp"

/*
 * Emits textual LLVM IR (opaque pointers `ptr`) compatible with LLVM 15+ (`llc`).
 * The machine is the `--larch` of the build (`<arch>-<os>`, see `larch_t`), the host when there is none.
 * Data layout of Morgana's side (the same on every 64-bit larch):
 *   - int, uint, and ptr are 64-bit (i64 / ptr);
 *   - tuples map to LLVM struct types `{ ... }` with natural alignment;
 *   - tuple return values use `sret(<tuple_ty>)` in the first parameter;
 *   - tuple arguments are passed by pointer (`ptr`) and copied by the callee;
 *   - integers of more than 64 bits are an iN of LLVM, passed and returned like a tuple. Inside a
 *     tuple they are an array of words: LLVM would align an i128 to 16 bytes, and Morgana to 8;
 *   - floats are kept as the integer with their bits (f64: i64) and only are a `double`, `float` or
 *     `half` in signatures and operations.
 */
// fmod(x, y) of C, exact, by the bits of the doubles: musl's algorithm, as IR (clang -O2 of it),
// so `frem` needs no libm on the larches without x87. Tested against glibc's fmod (2M pairs).
inline constexpr const char* FMOD_IR = R"IR(
define internal double @__carla_fmod(double %0, double %1) {
  %3 = bitcast double %0 to i64
  %4 = lshr i64 %3, 52
  %5 = trunc nuw nsw i64 %4 to i32
  %6 = and i32 %5, 2047
  %7 = bitcast double %1 to i64
  %8 = lshr i64 %7, 52
  %9 = trunc nuw nsw i64 %8 to i32
  %10 = and i32 %9, 2047
  %11 = and i64 %3, -9223372036854775808
  %12 = shl i64 %7, 1
  %13 = icmp eq i64 %12, 0
  br i1 %13, label %20, label %14

14:                                               ; preds = %2
  %15 = tail call double @llvm.fabs.f64(double %1)
  %16 = bitcast double %15 to i64
  %17 = icmp samesign ugt i64 %16, 9218868437227405312
  %18 = icmp eq i32 %6, 2047
  %19 = select i1 %17, i1 true, i1 %18
  br i1 %19, label %20, label %23

20:                                               ; preds = %14, %2
  %21 = fmul double %0, %1
  %22 = fdiv double %21, %21
  br label %123

23:                                               ; preds = %14
  %24 = shl i64 %3, 1
  %25 = icmp ugt i64 %24, %12
  br i1 %25, label %30, label %26

26:                                               ; preds = %23
  %27 = icmp eq i64 %24, %12
  %28 = fmul double %0, 0.000000e+00
  %29 = select i1 %27, double %28, double %0
  br label %123

30:                                               ; preds = %23
  %31 = icmp eq i32 %6, 0
  br i1 %31, label %32, label %46

32:                                               ; preds = %30
  %33 = shl i64 %3, 12
  %34 = icmp sgt i64 %33, -1
  br i1 %34, label %35, label %41

35:                                               ; preds = %32, %35
  %36 = phi i64 [ %39, %35 ], [ %33, %32 ]
  %37 = phi i32 [ %38, %35 ], [ 0, %32 ]
  %38 = add nsw i32 %37, -1
  %39 = shl nuw i64 %36, 1
  %40 = icmp sgt i64 %39, -1
  br i1 %40, label %35, label %41

41:                                               ; preds = %35, %32
  %42 = phi i32 [ 0, %32 ], [ %38, %35 ]
  %43 = sub i32 1, %42
  %44 = zext nneg i32 %43 to i64
  %45 = shl i64 %3, %44
  br label %49

46:                                               ; preds = %30
  %47 = and i64 %3, 4503599627370495
  %48 = or disjoint i64 %47, 4503599627370496
  br label %49

49:                                               ; preds = %46, %41
  %50 = phi i32 [ %6, %46 ], [ %42, %41 ]
  %51 = phi i64 [ %48, %46 ], [ %45, %41 ]
  %52 = icmp eq i32 %10, 0
  br i1 %52, label %53, label %67

53:                                               ; preds = %49
  %54 = shl i64 %7, 12
  %55 = icmp sgt i64 %54, -1
  br i1 %55, label %56, label %62

56:                                               ; preds = %53, %56
  %57 = phi i64 [ %60, %56 ], [ %54, %53 ]
  %58 = phi i32 [ %59, %56 ], [ 0, %53 ]
  %59 = add nsw i32 %58, -1
  %60 = shl nuw i64 %57, 1
  %61 = icmp sgt i64 %60, -1
  br i1 %61, label %56, label %62

62:                                               ; preds = %56, %53
  %63 = phi i32 [ 0, %53 ], [ %59, %56 ]
  %64 = sub i32 1, %63
  %65 = zext nneg i32 %64 to i64
  %66 = shl i64 %7, %65
  br label %70

67:                                               ; preds = %49
  %68 = and i64 %7, 4503599627370495
  %69 = or disjoint i64 %68, 4503599627370496
  br label %70

70:                                               ; preds = %67, %62
  %71 = phi i64 [ %69, %67 ], [ %66, %62 ]
  %72 = phi i32 [ %10, %67 ], [ %63, %62 ]
  %73 = icmp sgt i32 %50, %72
  br i1 %73, label %74, label %88

74:                                               ; preds = %70, %83
  %75 = phi i64 [ %85, %83 ], [ %51, %70 ]
  %76 = phi i32 [ %86, %83 ], [ %50, %70 ]
  %77 = sub i64 %75, %71
  %78 = icmp sgt i64 %77, -1
  br i1 %78, label %79, label %83

79:                                               ; preds = %74
  %80 = icmp eq i64 %77, 0
  br i1 %80, label %81, label %83

81:                                               ; preds = %79
  %82 = fmul double %0, 0.000000e+00
  br label %123

83:                                               ; preds = %79, %74
  %84 = phi i64 [ %75, %74 ], [ %77, %79 ]
  %85 = shl i64 %84, 1
  %86 = add nsw i32 %76, -1
  %87 = icmp sgt i32 %86, %72
  br i1 %87, label %74, label %88

88:                                               ; preds = %83, %70
  %89 = phi i32 [ %50, %70 ], [ %72, %83 ]
  %90 = phi i64 [ %51, %70 ], [ %85, %83 ]
  %91 = sub i64 %90, %71
  %92 = icmp sgt i64 %91, -1
  br i1 %92, label %93, label %97

93:                                               ; preds = %88
  %94 = icmp eq i64 %91, 0
  br i1 %94, label %95, label %97

95:                                               ; preds = %93
  %96 = fmul double %0, 0.000000e+00
  br label %123

97:                                               ; preds = %93, %88
  %98 = phi i64 [ %90, %88 ], [ %91, %93 ]
  %99 = icmp ult i64 %98, 4503599627370496
  br i1 %99, label %100, label %106

100:                                              ; preds = %97, %100
  %101 = phi i64 [ %103, %100 ], [ %98, %97 ]
  %102 = phi i32 [ %104, %100 ], [ %89, %97 ]
  %103 = shl nuw nsw i64 %101, 1
  %104 = add nsw i32 %102, -1
  %105 = icmp samesign ult i64 %101, 2251799813685248
  br i1 %105, label %100, label %106

106:                                              ; preds = %100, %97
  %107 = phi i32 [ %89, %97 ], [ %104, %100 ]
  %108 = phi i64 [ %98, %97 ], [ %103, %100 ]
  %109 = icmp sgt i32 %107, 0
  br i1 %109, label %110, label %115

110:                                              ; preds = %106
  %111 = add i64 %108, -4503599627370496
  %112 = zext nneg i32 %107 to i64
  %113 = shl i64 %112, 52
  %114 = or i64 %111, %113
  br label %119

115:                                              ; preds = %106
  %116 = sub i32 1, %107
  %117 = zext nneg i32 %116 to i64
  %118 = lshr i64 %108, %117
  br label %119

119:                                              ; preds = %115, %110
  %120 = phi i64 [ %114, %110 ], [ %118, %115 ]
  %121 = or i64 %120, %11
  %122 = bitcast i64 %121 to double
  br label %123

123:                                              ; preds = %26, %119, %95, %81, %20
  %124 = phi double [ %22, %20 ], [ %29, %26 ], [ %122, %119 ], [ %82, %81 ], [ %96, %95 ]
  ret double %124
}

)IR";

// float16 <-> float/double by the bits (clang -O2 of C, round to nearest even). Where the machine
// has no instruction for halfs (x86_64 without F16C, riscv64 without Zfh) llc calls these routines
// of libgcc/compiler-rt, which a cross build rarely has: so no larch needs them. `weak`: they don't
// clash with a libgcc that is linked too (its archive member isn't even pulled).
// Tested against the conversions of clang on x86 (every float, 30M doubles, every half).
inline constexpr const char* F16_IR = R"IR(
define weak half @__truncsfhf2(float %0) {
  %2 = bitcast float %0 to i32
  %3 = lshr i32 %2, 16
  %4 = and i32 %3, 32768
  %5 = tail call float @llvm.fabs.f32(float %0)
  %6 = bitcast float %5 to i32
  %7 = icmp samesign ugt i32 %6, 2139095040
  br i1 %7, label %8, label %14

8:                                                ; preds = %1
  %9 = lshr i32 %2, 13
  %10 = and i32 %9, 511
  %11 = or disjoint i32 %4, %10
  %12 = trunc nuw i32 %11 to i16
  %13 = or disjoint i16 %12, 32256
  br label %65

14:                                               ; preds = %1
  %15 = icmp samesign ugt i32 %6, 1199570943
  br i1 %15, label %16, label %19

16:                                               ; preds = %14
  %17 = trunc nuw i32 %4 to i16
  %18 = or disjoint i16 %17, 31744
  br label %65

19:                                               ; preds = %14
  %20 = icmp samesign ugt i32 %6, 947912703
  br i1 %20, label %21, label %34

21:                                               ; preds = %19
  %22 = add nsw i32 %6, -939524096
  %23 = zext nneg i32 %22 to i64
  %24 = lshr i32 %22, 13
  %25 = and i64 %23, 8191
  %26 = icmp samesign ugt i64 %25, 4096
  %27 = and i64 %23, 16383
  %28 = icmp eq i64 %27, 12288
  %29 = or i1 %26, %28
  %30 = zext i1 %29 to i32
  %31 = add nuw nsw i32 %24, %30
  %32 = or i32 %31, %4
  %33 = trunc nuw i32 %32 to i16
  br label %65

34:                                               ; preds = %19
  %35 = icmp samesign ult i32 %6, 855638016
  br i1 %35, label %36, label %38

36:                                               ; preds = %34
  %37 = trunc nuw i32 %4 to i16
  br label %65

38:                                               ; preds = %34
  %39 = lshr i32 %6, 23
  %40 = and i32 %2, 8388607
  %41 = or disjoint i32 %40, 8388608
  %42 = zext nneg i32 %41 to i64
  %43 = sub nuw nsw i32 126, %39
  %44 = zext nneg i32 %43 to i64
  %45 = lshr i64 %42, %44
  %46 = shl nsw i64 -1, %44
  %47 = xor i64 %46, -1
  %48 = and i64 %47, %42
  %49 = sub nuw nsw i32 125, %39
  %50 = zext nneg i32 %49 to i64
  %51 = shl nuw nsw i64 1, %50
  %52 = icmp samesign ugt i64 %48, %51
  br i1 %52, label %58, label %53

53:                                               ; preds = %38
  %54 = icmp ne i64 %48, %51
  %55 = and i64 %45, 1
  %56 = icmp eq i64 %55, 0
  %57 = select i1 %54, i1 true, i1 %56
  br i1 %57, label %60, label %58

58:                                               ; preds = %53, %38
  %59 = add nuw nsw i64 %45, 1
  br label %60

60:                                               ; preds = %53, %58
  %61 = phi i64 [ %59, %58 ], [ %45, %53 ]
  %62 = trunc nuw nsw i64 %61 to i16
  %63 = trunc nuw i32 %4 to i16
  %64 = or i16 %62, %63
  br label %65

65:                                               ; preds = %60, %36, %21, %16, %8
  %66 = phi i16 [ %13, %8 ], [ %18, %16 ], [ %33, %21 ], [ %37, %36 ], [ %64, %60 ]
  %67 = bitcast i16 %66 to half
  ret half %67
}
define weak half @__truncdfhf2(double %0) {
  %2 = bitcast double %0 to i64
  %3 = tail call double @llvm.fabs.f64(double %0)
  %4 = bitcast double %3 to i64
  %5 = lshr i64 %2, 48
  %6 = trunc nuw i64 %5 to i16
  %7 = and i16 %6, -32768
  %8 = icmp samesign ugt i64 %4, 9218868437227405312
  br i1 %8, label %9, label %15

9:                                                ; preds = %1
  %10 = lshr i64 %2, 42
  %11 = trunc i64 %10 to i16
  %12 = and i16 %11, 511
  %13 = or disjoint i16 %7, %12
  %14 = or disjoint i16 %13, 32256
  br label %58

15:                                               ; preds = %1
  %16 = icmp samesign ugt i64 %4, 4679240012837945343
  br i1 %16, label %17, label %19

17:                                               ; preds = %15
  %18 = or disjoint i16 %7, 31744
  br label %58

19:                                               ; preds = %15
  %20 = icmp samesign ugt i64 %4, 4544132024016830463
  br i1 %20, label %21, label %33

21:                                               ; preds = %19
  %22 = add nuw nsw i64 %4, 72057594037927936
  %23 = lshr i64 %22, 42
  %24 = and i64 %4, 4398046511103
  %25 = icmp samesign ugt i64 %24, 2199023255552
  %26 = and i64 %4, 8796093022207
  %27 = icmp eq i64 %26, 6597069766656
  %28 = or i1 %25, %27
  %29 = zext i1 %28 to i64
  %30 = add nuw nsw i64 %23, %29
  %31 = trunc i64 %30 to i16
  %32 = or i16 %7, %31
  br label %58

33:                                               ; preds = %19
  %34 = icmp samesign ult i64 %4, 4494592428115755008
  br i1 %34, label %58, label %35

35:                                               ; preds = %33
  %36 = lshr i64 %4, 52
  %37 = and i64 %2, 4503599627370495
  %38 = or disjoint i64 %37, 4503599627370496
  %39 = sub nuw nsw i64 1051, %36
  %40 = lshr i64 %38, %39
  %41 = shl nsw i64 -1, %39
  %42 = xor i64 %41, -1
  %43 = and i64 %38, %42
  %44 = sub nuw nsw i64 1050, %36
  %45 = shl nuw nsw i64 1, %44
  %46 = icmp samesign ugt i64 %43, %45
  br i1 %46, label %52, label %47

47:                                               ; preds = %35
  %48 = icmp ne i64 %43, %45
  %49 = and i64 %40, 1
  %50 = icmp eq i64 %49, 0
  %51 = select i1 %48, i1 true, i1 %50
  br i1 %51, label %54, label %52

52:                                               ; preds = %47, %35
  %53 = add nuw nsw i64 %40, 1
  br label %54

54:                                               ; preds = %47, %52
  %55 = phi i64 [ %53, %52 ], [ %40, %47 ]
  %56 = trunc nuw nsw i64 %55 to i16
  %57 = or i16 %7, %56
  br label %58

58:                                               ; preds = %33, %54, %21, %17, %9
  %59 = phi i16 [ %14, %9 ], [ %18, %17 ], [ %32, %21 ], [ %57, %54 ], [ %7, %33 ]
  %60 = bitcast i16 %59 to half
  ret half %60
}
define weak float @__extendhfsf2(half %0) {
  %2 = bitcast half %0 to i16
  %3 = zext i16 %2 to i32
  %4 = sext i16 %2 to i32
  %5 = and i32 %4, -2147483648
  %6 = lshr i32 %3, 10
  %7 = and i32 %6, 31
  %8 = and i32 %3, 1023
  switch i32 %7, label %13 [
    i32 31, label %9
    i32 0, label %19
  ]

9:                                                ; preds = %1
  %10 = shl nuw nsw i32 %3, 13
  %11 = or disjoint i32 %5, %10
  %12 = or i32 %11, 2139095040
  br label %34

13:                                               ; preds = %1
  %14 = shl nuw nsw i32 %7, 23
  %15 = add nuw nsw i32 %14, 939524096
  %16 = shl nuw nsw i32 %8, 13
  %17 = or disjoint i32 %15, %16
  %18 = or disjoint i32 %17, %5
  br label %34

19:                                               ; preds = %1
  %20 = icmp eq i32 %8, 0
  br i1 %20, label %34, label %21

21:                                               ; preds = %19, %21
  %22 = phi i32 [ %24, %21 ], [ %8, %19 ]
  %23 = phi i32 [ %25, %21 ], [ 113, %19 ]
  %24 = shl i32 %22, 1
  %25 = add i32 %23, -1
  %26 = and i32 %22, 512
  %27 = icmp eq i32 %26, 0
  br i1 %27, label %21, label %28

28:                                               ; preds = %21
  %29 = shl i32 %25, 23
  %30 = shl i32 %22, 14
  %31 = and i32 %30, 8372224
  %32 = or disjoint i32 %31, %29
  %33 = or i32 %32, %5
  br label %34

34:                                               ; preds = %19, %28, %13, %9
  %35 = phi i32 [ %12, %9 ], [ %18, %13 ], [ %33, %28 ], [ %5, %19 ]
  %36 = bitcast i32 %35 to float
  ret float %36
}

)IR";

// The names that llc gives to the same routines on ARM (EABI). GCC's libgcc has none of them (only
// its own __gnu_d2h_ieee & co.; compiler-rt has them). The EABI passes the arguments in the integer
// registers even with hard float: arm_aapcscc.
inline constexpr const char* F16_ARM_IR = R"IR(
define weak arm_aapcscc i32 @__aeabi_d2h(double %0) {
  %2 = call half @__truncdfhf2(double %0)
  %3 = bitcast half %2 to i16
  %4 = zext i16 %3 to i32
  ret i32 %4
}
define weak arm_aapcscc i32 @__aeabi_f2h(float %0) {
  %2 = call half @__truncsfhf2(float %0)
  %3 = bitcast half %2 to i16
  %4 = zext i16 %3 to i32
  ret i32 %4
}
define weak arm_aapcscc float @__aeabi_h2f(i32 %0) {
  %2 = trunc i32 %0 to i16
  %3 = bitcast i16 %2 to half
  %4 = call float @__extendhfsf2(half %3)
  ret float %4
}

)IR";

// A bare-metal core of `llvm@<core>`: `<arch>[+<ext>...]`, as `armv7em+fp` or `riscv32imc`. It is
// all that the code needs (triple, llc's flags, the runtime's multilib), and it is the same for every
// vendor: an NXP, a TI or an ST Cortex-M4F are `armv7em+fp`. No os (`no_os`); int, uint and ptr
// have 4 bytes. The board (memories, boot, UART) is a chip's (`chip_t`), never the core's.
//   ARM:    armv6m (M0/M0+/M1), armv7m (M3), armv7em (M4/M7, DSP), armv8m.base (M23),
//           armv8m.main (M33/M35P/M52/M55...); +fp: single precision FPU, hard float (FPv4-SP on
//           v7E-M, FPv5-SP on v8-M Main), +fpdp: double precision too (FPv5-D16: M7, M55...),
//           +dsp: the DSP extension of v8-M Main (v7E-M always has it).
//   RISC-V: riscv32 + the letters of the ISA after i (or e): m, a, f, d, c (riscv32imc, riscv32imafc).
//           With f or d the ABI is ilp32f/ilp32d (floats in registers).
struct core_t {
    std::string name;       // as written, e.g. armv7em+fp
    std::string arch;       // Carla's name (constexpr.lua): armv6m, armv7m, armv7em, armv8m, riscv32, riscv32e
    std::string triple;
    std::string llc;        // what llc needs for the core
    std::string gcc;        // gcc's flags of the core, to find its libgcc among the multilibs
    bool arm = false;

    // nothing when `spec` isn't a core; an error when it is one with something wrong
    static std::optional<core_t> parse(const std::string& spec) {
        std::string base = spec.substr(0, spec.find('+'));
        std::vector<std::string> exts;
        for( std::size_t at = spec.find('+'); at != std::string::npos; ) {
            std::size_t next = spec.find('+', at + 1);
            exts.push_back(spec.substr(at + 1, next == std::string::npos ? std::string::npos : next - at - 1));
            at = next;
        }
        if( base.rfind("riscv32", 0) == 0 ) return riscv(spec, base.substr(7), exts);
        static const char* bases[] = { "armv6m", "armv7m", "armv7em", "armv8m.base", "armv8m.main" };
        if( std::find_if(std::begin(bases), std::end(bases), [&](const char* b) { return base == b; }) == std::end(bases) )
            return std::nullopt;
        return arm_core(spec, base, exts);
    }

    static std::string supported() {
        return "armv6m, armv7m, armv7em[+fp|+fpdp], armv8m.base, armv8m.main[+dsp][+fp|+fpdp], "
               "riscv32<letters> (e.g. riscv32imc, riscv32imafc)";
    }

private:
    [[noreturn]] static void bad(const std::string& spec, const std::string& why) {
        throw std::runtime_error("llvm: the core `" + spec + "` " + why + ". Cores: " + supported());
    }

    static core_t arm_core(const std::string& spec, const std::string& base, const std::vector<std::string>& exts) {
        bool fp = false, fpdp = false, dsp = false;
        for( const auto& e : exts ) {
            if( e == "fp" ) fp = true;
            else if( e == "fpdp" ) fpdp = true;
            else if( e == "dsp" ) dsp = true;
            else bad(spec, "has an unknown extension `+" + e + "`");
        }
        const bool v8main = base == "armv8m.main";
        if( (fp || fpdp) && base != "armv7em" && !v8main ) bad(spec, "has no FPU (only armv7em and armv8m.main have one)");
        if( fp && fpdp ) bad(spec, "has +fp and +fpdp: +fpdp already has single precision");
        if( dsp && !v8main ) bad(spec, base == "armv7em" ? "always has the DSP extension: leave +dsp out"
                                                         : "has no DSP extension (only armv8m.main)");

        core_t c;
        c.name = spec; c.arm = true;
        c.arch = base.rfind("armv8m", 0) == 0 ? "armv8m" : base;
        const bool hard = fp || fpdp;
        c.triple = "thumb" + std::string(base.substr(3)) + (hard ? "-none-eabihf" : "-none-eabi");
        // The cpus of LLVM have an FPU (and v8-M's the DSP) by default: what the core hasn't is taken out.
        std::string cpu, attrs, gcc_cpu, gcc_fpu;
        if( base == "armv6m" )      { cpu = "cortex-m0plus"; gcc_cpu = "cortex-m0plus"; }
        if( base == "armv7m" )      { cpu = "cortex-m3";     gcc_cpu = "cortex-m3"; }
        if( base == "armv8m.base" ) { cpu = "cortex-m23";    gcc_cpu = "cortex-m23"; }
        if( base == "armv7em" ) {
            cpu = fpdp ? "cortex-m7" : "cortex-m4";
            attrs = fp ? "+vfp4d16sp" : fpdp ? "" : "-fpregs";
            gcc_cpu = cpu; gcc_fpu = fp ? "fpv4-sp-d16" : fpdp ? "fpv5-d16" : "";
        }
        if( v8main ) {
            cpu = "cortex-m33";
            attrs = std::string(hard ? (fpdp ? "+fp-armv8d16" : "") : "-fpregs") + (dsp ? "" : ",-dsp");
            if( !attrs.empty() && attrs[0] == ',' ) attrs.erase(0, 1);
            gcc_cpu = dsp ? "cortex-m33" : "cortex-m33+nodsp";
            gcc_fpu = fp ? "fpv5-sp-d16" : fpdp ? "fpv5-d16" : "";
        }
        c.llc = "-mcpu=" + cpu + (attrs.empty() ? "" : " -mattr=" + attrs) + (hard ? " -float-abi=hard" : "");
        c.gcc = "-mthumb -mcpu=" + gcc_cpu + (hard ? " -mfloat-abi=hard -mfpu=" + gcc_fpu : " -mfloat-abi=soft");
        return c;
    }

    static core_t riscv(const std::string& spec, const std::string& letters, const std::vector<std::string>& exts) {
        if( !exts.empty() ) bad(spec, "takes its extensions as letters (riscv32imafc), not +");
        if( letters.empty() || (letters[0] != 'i' && letters[0] != 'e') )
            bad(spec, "needs its base after riscv32: i (or e), then the extensions");
        const std::string order = "macfd";   // any order is taken; the canonical one is m a f d c
        std::string attrs;
        for( std::size_t k = 1; k < letters.size(); k++ ) {
            char l = letters[k];
            if( order.find(l) == std::string::npos ) bad(spec, std::string("has an unknown extension `") + l + "`");
            if( letters.find(l, k + 1) != std::string::npos ) bad(spec, std::string("has `") + l + "` twice");
            attrs += std::string(attrs.empty() ? "+" : ",+") + l;
        }
        const bool e = letters[0] == 'e', f = letters.find('f') != std::string::npos, d = letters.find('d') != std::string::npos;
        if( d && !f ) bad(spec, "has d without f");
        if( e && (f || d) ) bad(spec, "is rv32e, which has no floating point ABI here");
        if( e ) attrs = "+e" + std::string(attrs.empty() ? "" : "," + attrs);

        core_t c;
        c.name = spec;
        c.arch = e ? "riscv32e" : "riscv32";
        c.triple = "riscv32-unknown-none-elf";
        const std::string abi = e ? "ilp32e" : d ? "ilp32d" : f ? "ilp32f" : "ilp32";
        c.llc = (attrs.empty() ? "" : "-mattr=" + attrs + " ") + "-target-abi=" + abi;
        // gcc's -march wants the canonical order (i/e, m, a, f, d, c)
        std::string march = "rv32" + std::string(1, letters[0]);
        for( char l : std::string("mafdc") ) if( letters.find(l, 1) != std::string::npos ) march += l;
        c.gcc = "-march=" + march + " -mabi=" + abi;
        return c;
    }
};

// A microcontroller of `llvm@<chip>`: a core and its board. The board support (boot, the UART of
// write(), alloc()) is IR from llvm/boards (boards.hpp, board_ir); the linker script is made by the
// behaviour from the memories here. `idf`: an ESP-IDF component instead (the IDF boots the chip).
struct chip_t {
    const char* name;
    const char* core;       // core_t's name
    std::uint32_t flash, flash_len, ram, ram_len;
    const char* idf;        // ESP-IDF's target, or nullptr
};

inline const chip_t* find_chip(const std::string& name) {
    static const chip_t chips[] = {
        { "stm32f103", "armv7m",     0x08000000, 64 << 10,   0x20000000, 20 << 10,  nullptr },
        { "stm32f205", "armv7m",     0x08000000, 128 << 10,  0x20000000, 64 << 10,  nullptr },
        { "stm32f405", "armv7em+fp", 0x08000000, 1024 << 10, 0x20000000, 128 << 10, nullptr },
        { "esp32c3",   "riscv32imc", 0, 0, 0, 0, "esp32c3" },
    };
    for( const auto& c : chips ) if( name == c.name ) return &c;
    return nullptr;
}

// The machine LLVM compiles to: `--larch` of Carla, `<arch>-<os>`, a core or a chip. It changes the
// triple, the size of int/uint/ptr (`word`), the syscalls (Linux), how the entry ends, `frem` and,
// on a chip, the board support; the rest of the IR is the same.
struct larch_t {
    std::string arch, os;
    std::optional<core_t> core;     // bare metal (a core, or a chip's): os `no_os`
    const chip_t* chip = nullptr;

    static larch_t host() {
#if defined(__aarch64__) || defined(_M_ARM64)
        std::string arch = "aarch64";
#elif defined(__riscv) && __riscv_xlen == 64
        std::string arch = "riscv64";
#else
        std::string arch = "x86_64";
#endif
#if defined(_WIN32)
        return { arch, "windows" };
#else
        return { arch, "linux" };
#endif
    }

    // `stm32f405`, `armv7em+fp` (or `armv7em+fp-none`), `aarch64-linux`, `aarch64` (os of the host)
    // or "" (host)
    static larch_t parse(const std::string& spec) {
        larch_t h = host();
        if( spec.empty() ) return h;
        if( const chip_t* c = find_chip(spec) ) {
            larch_t l{ "", "no_os", core_t::parse(c->core), c };
            l.arch = l.core->arch;
            return l;
        }
        std::string bare = spec;
        for( const char* os : { "-none", "-no_os" } )
            if( bare.size() > std::strlen(os) && bare.compare(bare.size() - std::strlen(os), std::string::npos, os) == 0 )
                bare.erase(bare.size() - std::strlen(os));
        if( auto core = core_t::parse(bare) ) return { core->arch, "no_os", core };
        larch_t l = spec.find('-') == std::string::npos ? larch_t{ spec, h.os } : larch_t{
            spec.substr(0, spec.find('-')), spec.substr(spec.find('-') + 1) };
        if( l.arch == "arm64" ) l.arch = "aarch64";
        if( l.arch == "amd64" ) l.arch = "x86_64";
        if( l.triple().empty() )
            throw std::runtime_error("llvm: the larch `" + spec + "` isn't supported. Supported: "
                                     + supported());
        return l;
    }

    static std::string supported() {
        return "x86_64-linux, aarch64-linux, riscv64-linux, x86_64-windows, aarch64-windows, "
               "the bare-metal cores " + core_t::supported() + ", "
               "and the chips stm32f103, stm32f205, stm32f405, esp32c3";
    }

    std::string name() const { return chip ? chip->name : core ? core->name : arch + "-" + os; }

    std::string triple() const {
        if( core ) return core->triple;
        static const std::unordered_map<std::string, std::string> triples = {
            { "x86_64-linux",    "x86_64-pc-linux-gnu" },
            { "aarch64-linux",   "aarch64-unknown-linux-gnu" },
            { "riscv64-linux",   "riscv64-unknown-linux-gnu" },
            { "x86_64-windows",  "x86_64-w64-windows-gnu" },
            { "aarch64-windows", "aarch64-w64-windows-gnu" },
        };
        auto it = triples.find(arch + "-" + os);
        return it == triples.end() ? "" : it->second;
    }

    // bytes of int, uint and ptr
    std::size_t word() const { return core ? 4 : 8; }

    std::string llc_flags() const {
        if( core ) return core->llc;
        if( arch == "riscv64" ) return "-mattr=+m,+a,+f,+d,+c -target-abi=lp64d";
        return "";
    }

    bool linux_os() const { return os == "linux"; }
};

// `libc=off` among the `;`-separated keys that Carla passes as the build's extra
inline std::string extra_key(const std::string& extra, const std::string& key) {
    std::size_t at = 0;
    while( at <= extra.size() ) {
        std::size_t end = extra.find(';', at);
        if( end == std::string::npos ) end = extra.size();
        std::string item = extra.substr(at, end - at);
        if( item.rfind(key + "=", 0) == 0 ) return item.substr(key.size() + 1);
        at = end + 1;
    }
    return "";
}

class llvm_ir : public codegen_interface_methods {
private:
    larch_t larch = larch_t::host();
    static inline std::size_t word = 8;     // bytes of int, uint and ptr (larch_t::word)
    bool fmod_used = false, fmod_emitted = false;

    bool header_emitted = false;
    std::string current;
    int func = 0;
    int tmp_id = 0;
    int fall_id = 0;
    bool block_terminated = false;

    std::string fn_header;
    std::string fn_allocas;
    std::string fn_body;

    struct Entry {
        Ty          type;
        std::string ptr;          // LLVM pointer register (%...) holding the stack slot
        bool        addr = false; // `ptr_to` result: evaluates to `ptr` itself
        std::size_t slot_bytes = 0;
    };

    std::unordered_map<std::string, Entry>       vars;
    std::unordered_map<std::string, std::string> fn_alias;
    std::unordered_set<std::string>              externs;
    std::unordered_map<std::string, int>         strings;
    int nstrings = 0;

    Ty                 fn_ret;
    bool               fn_sret = false;
    std::string        sret_ptr;
    std::string        exit_code_ptr;
    std::vector<Entry> param_slots;

    static std::size_t align_up(std::size_t v, std::size_t a) {
        return (v + a - 1) & ~(a - 1);
    }

    static std::size_t size_of(const Ty& t);
    static std::size_t align_of(const Ty& t);

    static std::size_t tuple_layout(const morgana_tuple& t, std::size_t* align = nullptr) {
        std::size_t off = 0, max_al = 1;
        for( const auto& el : t.elements ) {
            Ty e = make_ty(el.first, el.second);
            std::size_t a = align_of(e);
            off = align_up(off, a);
            off += size_of(e);
            max_al = std::max(max_al, a);
        }
        if( align ) *align = max_al;
        return align_up(off, max_al);
    }

    static bool is_signed_kind(morgana_type k) {
        #define X(m, str, sgn, size) if( k == morgana_type::m ) return int(sgn) == 1;
        TYPE_SET(X)
        #undef X
        return false;
    }

    static long long parse_lit(const std::string& s) {
        try { return std::stoll(s); }
        catch( ... ) { return static_cast<long long>(std::stoull(s)); }
    }

    static std::uint64_t width_mask(std::size_t bits) {
        return bits >= 64 ? ~0ULL : ((1ULL << bits) - 1);
    }

    static std::string llvm_ty(const Ty& t) {
        if( is_void(t) ) return "void";
        if( is_ptr(t) )  return "ptr";
        if( is_vec(t) )  return "<" + std::to_string(t.bits / 8) + " x i8>";
        if( is_tuple(t) ) {
            if( t.tuple.elements.empty() ) return "{}";
            std::string s = "{ ";
            for( std::size_t i = 0; i < t.tuple.elements.size(); i++ ) {
                if( i ) s += ", ";
                const Ty e = make_ty(t.tuple.elements[i].first, t.tuple.elements[i].second);
                s += is_wide(e) ? "[" + std::to_string(size_of(e) / 8) + " x i64]" : llvm_ty(e);
            }
            return s + " }";
        }
        return "i" + std::to_string(size_of(t) * 8);
    }

    // the type in signatures and in float operations
    static std::string abi_ty(const Ty& t) {
        switch( t.kind ) {
            case morgana_type::mf16: return "half";
            case morgana_type::mf32: return "float";
            case morgana_type::mf64: return "double";
            default:                 return llvm_ty(t);
        }
    }

    // Without `align`, LLVM takes the pointer of an sret(T) as aligned like T in its own ABI: 16 for an
    // i128 (a float128), so it writes there with movaps. Our slots have align_of(T) (8).
    std::string sret_param(const Ty& t) const {
        return "ptr sret(" + llvm_ty(t) + ") align " + std::to_string(align_of(t));
    }

    std::string from_bits(const std::string& v, const Ty& t) {
        if(! is_float(t) ) return v;
        std::string r = next_tmp();
        emit_inst(r + " = bitcast " + llvm_ty(t) + " " + v + " to " + abi_ty(t));
        return r;
    }

    std::string to_bits(const std::string& v, const Ty& t) {
        if(! is_float(t) ) return v;
        std::string r = next_tmp();
        emit_inst(r + " = bitcast " + abi_ty(t) + " " + v + " to " + llvm_ty(t));
        return r;
    }

    void save(const std::string& dst, const Ty& t, const std::string& bits) {
        Entry d = make_slot(t);
        emit_inst("store " + llvm_ty(t) + " " + bits + ", ptr " + d.ptr + ", align " + std::to_string(align_of(t)));
        vars[dst] = d;
    }

    static std::string llvm_ident(const std::string& name) {
        bool simple = !name.empty();
        for( unsigned char ch : name ) {
            if( !(std::isalnum(ch) || ch == '_' || ch == '.' || ch == '$') ) {
                simple = false;
                break;
            }
        }
        if( simple && !std::isdigit(static_cast<unsigned char>(name[0])) )
            return name;
        std::string q = "\"";
        for( unsigned char ch : name ) {
            if( ch == '"' || ch == '\\' ) {
                char buf[4];
                std::snprintf(buf, sizeof(buf), "\\%02X", ch);
                q += buf;
            } else {
                q += static_cast<char>(ch);
            }
        }
        return q + "\"";
    }

    void ensure_header() {
        if( header_emitted ) return;
        header_emitted = true;
        emit("target triple = \"%s\"\n"
             "declare void @llvm.memcpy.p0.p0.i64(ptr noalias writeonly, ptr noalias readonly, i64, i1 immarg)\n\n",
             larch.triple().c_str());
        emit("%s", F16_IR);
        if( larch.core && larch.core->triple.rfind("thumb", 0) == 0 ) emit("%s", F16_ARM_IR);
        // MinGW: llc calls __main (static constructors, from libgcc's crt) at the start of `main`.
        // Carla has none and starts at __carla_start without that crt.
        if( larch.os == "windows" ) emit("define weak void @__main() {\n\tret void\n}\n\n");
        if( larch.chip ) {
            const std::string ir = board_ir(larch.chip->name);
            emit("%s\n", ir.c_str());
            // what the board defines or declares is no `extern` of the program (no second `declare`)
            const std::string scan = "\n" + ir;
            for( const char* kw : { "\ndefine ", "\ndeclare " } )
                for( std::size_t at = scan.find(kw); at != std::string::npos; at = scan.find(kw, at + 1) ) {
                    std::size_t name = scan.find('@', at), end = scan.find('(', name);
                    if( name != std::string::npos && end != std::string::npos ) externs.insert(scan.substr(name + 1, end - name - 1));
                }
        }
    }

    std::string next_tmp() {
        return "%_t" + std::to_string(tmp_id++);
    }

    std::string label_name(const std::string& name) const {
        return "L_" + std::to_string(func) + "_" + name;
    }

    void ensure_open_block() {
        if( block_terminated ) {
            fn_body += "L_dead_" + std::to_string(fall_id++) + ":\n";
            block_terminated = false;
        }
    }

    void emit_inst(const std::string& line) {
        ensure_open_block();
        fn_body += "\t" + line + "\n";
    }

    Entry make_slot(const Ty& t) {
        Entry e;
        e.type = t;
        e.slot_bytes = size_of(t);
        std::size_t al = align_of(t);
        if( e.slot_bytes == 0 ) {
            // Zero-sized slot fallback
            e.ptr = next_tmp();
            fn_allocas += "\t" + e.ptr + " = alloca i8, align 1\n";
            return e;
        }
        e.ptr = next_tmp();
        fn_allocas += "\t" + e.ptr + " = alloca " + llvm_ty(t) + ", align " + std::to_string(al) + "\n";
        return e;
    }

    const Entry& var(const std::string& n) const {
        auto it = vars.find(n);
        if( it == vars.end() )
            throw std::runtime_error("codegen: unknown name '" + n + "' in " + current);
        return it->second;
    }

    std::string resolve(std::string name) const {
        for( auto it = fn_alias.find(name); it != fn_alias.end(); it = fn_alias.find(name) )
            name = it->second;
        return name;
    }

    std::string coerce(const std::string& val, const Ty& from, const Ty& to) {
        if( same_type(from, to) ) return val;

        std::string fty = llvm_ty(from);
        std::string tty = llvm_ty(to);
        if( fty == tty ) return val;

        if( is_ptr(from) && !is_ptr(to) ) {
            std::string r = next_tmp();
            emit_inst(r + " = ptrtoint ptr " + val + " to " + tty);
            return r;
        }
        if( !is_ptr(from) && is_ptr(to) ) {
            std::string r = next_tmp();
            emit_inst(r + " = inttoptr " + fty + " " + val + " to ptr");
            return r;
        }

        std::size_t fb = size_of(from) * 8;
        std::size_t tb = size_of(to) * 8;
        if( fb == tb ) return val;

        std::string r = next_tmp();
        if( fb > tb ) {
            emit_inst(r + " = trunc " + fty + " " + val + " to " + tty);
        } else {
            const char* op = is_signed_kind(from.kind) ? "sext" : "zext";
            emit_inst(r + " = " + std::string(op) + " " + fty + " " + val + " to " + tty);
        }
        return r;
    }

    std::string eval_operand(const Operand& op, const Ty& target_ty) {
        if( op.literal ) {
            if( is_wide(target_ty) ) return op.text;
            long long v = parse_lit(op.text);
            if( is_ptr(target_ty) ) {
                if( v == 0 ) return "null";
                std::string r = next_tmp();
                emit_inst(r + " = inttoptr i64 " + std::to_string(v) + " to ptr");
                return r;
            }
            return std::to_string(v);
        }

        const Entry& e = var(op.text);
        if( e.addr || is_tuple(e.type) ) {
            return coerce(e.ptr, make_ty(morgana_type::mptr), target_ty);
        }

        std::string r = next_tmp();
        emit_inst(r + " = load " + llvm_ty(e.type) + ", ptr " + e.ptr + ", align " + std::to_string(align_of(e.type)));
        return coerce(r, e.type, target_ty);
    }

    void emit_memcpy(const std::string& dst_ptr, const std::string& src_ptr, std::size_t bytes, bool forced = false) {
        if( bytes == 0 ) return;
        emit_inst("call void @llvm.memcpy.p0.p0.i64(ptr " + dst_ptr + ", ptr " + src_ptr
                  + ", i64 " + std::to_string(bytes) + (forced ? ", i1 true)" : ", i1 false)"));
    }

    void call_common(const std::string& dst, const Ty& ret, const std::vector<Operand>& args,
                     const std::vector<Ty>& types, bool sret, const std::string* direct, const Entry* target, bool target_lea) {
        Entry d;
        const bool has_ret = !is_void(ret);
        if( has_ret ) d = make_slot(ret);

        std::string callee_expr;
        if( direct ) {
            callee_expr = "@" + llvm_ident(resolve(*direct));
        } else {
            if( target_lea ) {
                callee_expr = target->ptr;
            } else {
                callee_expr = next_tmp();
                emit_inst(callee_expr + " = load ptr, ptr " + target->ptr + ", align " + std::to_string(word));
            }
        }

        std::vector<std::string> call_args;
        if( sret ) {
            call_args.push_back(sret_param(ret) + " " + d.ptr);
        }

        for( std::size_t k = 0; k < args.size(); k++ ) {
            const Operand& arg = args[k];
            if( is_float(types[k]) ) {
                call_args.push_back(abi_ty(types[k]) + " " + from_bits(eval_operand(arg, types[k]), types[k]));
            } else if( arg.literal && is_wide(types[k]) ) {
                save("#arg", types[k], arg.text);
                call_args.push_back("ptr " + var("#arg").ptr);
            } else if( !arg.literal ) {
                const Entry& ae = var(arg.text);
                if( by_ref(ae.type) && !ae.addr ) {
                    call_args.push_back("ptr " + ae.ptr);
                } else {
                    Ty aty = ae.addr ? make_ty(morgana_type::mptr) : ae.type;
                    std::string aval = eval_operand(arg, aty);
                    call_args.push_back(llvm_ty(aty) + " " + aval);
                }
            } else if( k < types.size() && (is_ptr(types[k]) || (is_integer(types[k].kind) && !is_wide(types[k]))) ) {
                // a literal takes the parameter's type: i32 for an `int` on a 32-bit larch
                call_args.push_back(llvm_ty(types[k]) + " " + eval_operand(arg, types[k]));
            } else {
                call_args.push_back("i64 " + std::to_string(parse_lit(arg.text)));
            }
        }

        std::string arg_str;
        for( std::size_t i = 0; i < call_args.size(); i++ ) {
            if( i ) arg_str += ", ";
            arg_str += call_args[i];
        }

        std::string ret_str = (has_ret && !sret) ? abi_ty(ret) : "void";
        if( has_ret && !sret ) {
            std::string res = next_tmp();
            emit_inst(res + " = call " + ret_str + " " + callee_expr + "(" + arg_str + ")");
            emit_inst("store " + ret_str + " " + res + ", ptr " + d.ptr + ", align " + std::to_string(align_of(ret)));
        } else {
            emit_inst("call void " + callee_expr + "(" + arg_str + ")");
        }

        if( !dst.empty() && has_ret ) vars[dst] = d;
    }

    static std::string reg_constraint(const std::string& name) {
        std::string n = name;
        if( !n.empty() && n[0] == '%' ) n.erase(0, 1);
        for( auto& ch : n ) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        return n;
    }

    std::string loc_read(const Loc& l) {
        Ty rty = unsigned_type(l.bits);
        std::string lty = llvm_ty(rty);

        switch( l.space ) {
            case Loc::Space::mem: {
                std::string p = next_tmp();
                std::string v = next_tmp();
                emit_inst(p + " = inttoptr i64 " + std::to_string(l.addr) + " to ptr");
                emit_inst(v + " = load volatile " + lty + ", ptr " + p + ", align " + std::to_string(l.bits / 8));
                return coerce(v, rty, make_ty(morgana_type::mu64));
            }
            case Loc::Space::reg: {
                std::string r = next_tmp();
                std::string reg = reg_constraint(l.name);
                emit_inst(r + " = call " + lty + " asm sideeffect \"\", \"={" + reg + "}\"()");
                return coerce(r, rty, make_ty(morgana_type::mu64));
            }
            case Loc::Space::io: {
                if( l.bits == 64 ) throw std::runtime_error("codegen: io_* can't be 64 bits on x86");
                std::string r = next_tmp();
                std::string mn = l.bits == 8 ? "inb %dx, %al" : l.bits == 16 ? "inw %dx, %ax" : "inl %dx, %eax";
                emit_inst(r + " = call " + lty + " asm sideeffect \"" + mn + "\", \"={ax},{dx}\"(i16 "
                          + std::to_string(l.addr) + ")");
                return coerce(r, rty, make_ty(morgana_type::mu64));
            }
            case Loc::Space::sreg:
            case Loc::Space::vreg:
                throw std::runtime_error("codegen: sreg/vreg loc_read not supported in llvm yet");
        }
        return "0";
    }

    void loc_write(const Loc& l, const std::string& val_i64) {
        Ty wty = unsigned_type(l.bits);
        std::string lty = llvm_ty(wty);
        std::string wval = coerce(val_i64, make_ty(morgana_type::mu64), wty);

        switch( l.space ) {
            case Loc::Space::mem: {
                std::string p = next_tmp();
                emit_inst(p + " = inttoptr i64 " + std::to_string(l.addr) + " to ptr");
                emit_inst("store volatile " + lty + " " + wval + ", ptr " + p + ", align " + std::to_string(l.bits / 8));
                break;
            }
            case Loc::Space::reg: {
                std::string reg = reg_constraint(l.name);
                emit_inst("call void asm sideeffect \"\", \"{" + reg + "}\"("+ lty + " " + wval + ")");
                break;
            }
            case Loc::Space::io: {
                if( l.bits == 64 ) throw std::runtime_error("codegen: io_* can't be 64 bits on x86");
                std::string mn = l.bits == 8 ? "outb %al, %dx" : l.bits == 16 ? "outw %ax, %dx" : "outl %eax, %dx";
                emit_inst("call void asm sideeffect \"" + mn + "\", \"{ax},{dx}\"("+ lty + " " + wval
                          + ", i16 " + std::to_string(l.addr) + ")");
                break;
            }
            case Loc::Space::sreg:
            case Loc::Space::vreg:
                throw std::runtime_error("codegen: sreg/vreg loc_write not supported in llvm yet");
        }
    }

public:
    using codegen_interface_methods::codegen_interface_methods;

    void configure(const std::string& spec) override {
        larch = larch_t::parse(spec);
        word = larch.word();
    }

    // The passes of src/codegen/passes.hpp. No `vsum`: LLVM makes its own vectors.
    void program(Ins& ins) override {
        // With glibc, crt1 calls `main` from outside: it stays, even when copied into the entry.
        for( auto& it : ins.set )
            if( auto* p = std::get_if<prologue_t>(&it); p && p->identifier == "main" ) p->exported = true;
        ir_passes::optimize_program(ins, entrypoint, [](const Ty& t) { return size_of(t); },
                                    ir_passes::Options{ .vector_sums = false, .selects = true });
    }

    void prologue(prologue_t prologue) override {
        ensure_header();

        current = prologue.identifier;
        vars.clear();
        param_slots.clear();
        fn_allocas.clear();
        fn_body.clear();
        tmp_id = 0;
        fall_id = 0;
        block_terminated = false;

        fn_ret = prologue.ret;
        fn_sret = by_ref(fn_ret);

        std::vector<std::string> sig_params;
        if( fn_sret ) {
            sret_ptr = "%__sret";
            sig_params.push_back(sret_param(fn_ret) + " " + sret_ptr);
        }

        for( std::size_t k = 0; k < prologue.params.size(); k++ ) {
            const auto& p = prologue.params[k];
            std::string arg_name = "%__arg" + std::to_string(k);
            sig_params.push_back((by_ref(p) ? "ptr " : abi_ty(p) + " ") + arg_name);

            Entry e = make_slot(p);
            if( by_ref(p) ) {
                emit_memcpy(e.ptr, arg_name, e.slot_bytes);
            } else {
                emit_inst("store " + abi_ty(p) + " " + arg_name + ", ptr " + e.ptr
                          + ", align " + std::to_string(align_of(p)));
            }
            param_slots.push_back(e);
        }

        if( current == entrypoint ) {
            exit_code_ptr = "%__exit_code";
            fn_allocas += "\t" + exit_code_ptr + " = alloca i64, align 8\n";
            emit_inst("store i64 0, ptr " + exit_code_ptr + ", align 8");
        }

        std::string pstr;
        for( std::size_t i = 0; i < sig_params.size(); i++ ) {
            if( i ) pstr += ", ";
            pstr += sig_params[i];
        }

        std::string ret_str = (is_void(fn_ret) || fn_sret) ? "void" : abi_ty(fn_ret);
        // Without a libc the entry is where the kernel jumps, with %rsp aligned to 16 and not as
        // after a `call` (16 + 8): realign it, or the first movaps on the stack faults.
        // nobuiltin: a function of the program named `labs` or `puts` isn't the C one that opt knows.
        const std::string attrs = std::string(" nobuiltin")
                                + (current == entrypoint && larch.arch == "x86_64" ? " alignstack(16)" : "");
        fn_header = "define " + ret_str + " @" + llvm_ident(current) + "(" + pstr + ")" + attrs + " {\nentry:\n";
    }

    void epilogue(epilogue_t) override {
        if( current == entrypoint ) {
            if( !block_terminated ) {
                emit_inst("br label %__epilogue");
            }
            fn_body += "__epilogue:\n";
            std::string ec = next_tmp();
            fn_body += "\t" + ec + " = load i64, ptr " + exit_code_ptr + ", align 8\n";
            if( larch.linux_os() ) {
                // Without a libc this is the process' entry (`ld -e`), there is nobody to return to:
                // exit_group(code). With glibc, crt1 calls `main` and this function is never called.
                fn_body += "\tcall " + syscall_asm(larch.arch == "x86_64" ? 231 : 94, { ec }, false) + "\n";
                fn_body += "\tunreachable\n";
            } else if( is_void(fn_ret) || fn_sret ) {
                fn_body += "\tret void\n";   // Windows: returning from the entry ends the process
            } else {
                block_terminated = false;
                std::string r = coerce(ec, make_ty(morgana_type::mi64), fn_ret);
                fn_body += "\tret " + abi_ty(fn_ret) + " " + r + "\n";
            }
        } else if( !block_terminated ) {
            if( is_void(fn_ret) || fn_sret ) {
                emit_inst("ret void");
            } else {
                std::string rty = abi_ty(fn_ret);
                emit_inst("ret " + rty + (is_ptr(fn_ret) ? " null" : is_float(fn_ret) ? " 0.0" : " 0"));
            }
        }

        into = false;
        emit("%s%s%s}\n\n", fn_header.c_str(), fn_allocas.c_str(), fn_body.c_str());
        func++;

        if( fmod_used && !fmod_emitted ) {
            fmod_emitted = true;
            emit("%s", FMOD_IR);
        }
    }

    void extern_op(extern_op_t op) override {
        ensure_header();
        if( !externs.insert(op.name).second ) return;

        bool sret = by_ref(op.ret);
        std::vector<std::string> params;
        if( sret ) params.push_back(sret_param(op.ret));
        for( const auto& p : op.params ) {
            params.push_back(by_ref(p) ? "ptr" : abi_ty(p));
        }

        std::string pstr;
        for( std::size_t i = 0; i < params.size(); i++ ) {
            if( i ) pstr += ", ";
            pstr += params[i];
        }

        std::string ret_str = (is_void(op.ret) || sret) ? "void" : abi_ty(op.ret);
        emit("declare %s @%s(%s)\n", ret_str.c_str(), llvm_ident(op.name).c_str(), pstr.c_str());
    }

    void unfold_op(unfold_op_t) override {}

    void destroyer_op(destroyer_op_t op) override {
        for( std::size_t k = 0; k < op.args.size() && k < param_slots.size(); k++ )
            vars[op.args[k].name] = param_slots[k];
    }

    void alloc_op(alloc_op_t op) override {
        vars[op.dst] = make_slot(op.type);
    }

    void ptr_to_op(ptr_to_op_t op) override {
        const Ty ptr = make_ty(morgana_type::mptr);

        if( op.function ) {
            std::string fn = resolve(op.target);
            Entry d = make_slot(ptr);
            emit_inst("store ptr @" + llvm_ident(fn) + ", ptr " + d.ptr + ", align " + std::to_string(word));
            vars[op.dst] = d;
            return;
        }

        Entry e = var(op.target);
        e.type = ptr;
        e.addr = true;
        vars[op.dst] = e;
    }

    void move_op(move_op_t op) override {
        auto it = vars.find(op.src);
        if( it != vars.end() ) { vars[op.dst] = it->second; return; }
        fn_alias[op.dst] = resolve(op.src);
    }

    // `load` doesn't copy: the name reads the same slot, as in the other backends (the optimizer
    // in src/codegen/passes.hpp counts on it)
    void load_op(load_op_t op) override {
        Entry e = var(op.src);
        e.addr = false;
        vars[op.dst] = e;
    }

    void pack_op(pack_op_t op) override {
        Entry d = make_slot(op.type);
        std::string tty = llvm_ty(op.type);

        for( std::size_t k = 0; k < op.elements.size(); k++ ) {
            const auto& decl = op.type.tuple.elements[k];
            Ty el = make_ty(decl.first, decl.second);
            const Entry& s = var(op.elements[k]);

            std::string gep = next_tmp();
            emit_inst(gep + " = getelementptr inbounds " + tty + ", ptr " + d.ptr
                      + ", i32 0, i32 " + std::to_string(k));

            if( s.addr ) {
                emit_inst("store ptr " + s.ptr + ", ptr " + gep + ", align " + std::to_string(word));
            } else if( is_tuple(el) ) {
                emit_memcpy(gep, s.ptr, size_of(el));
            } else {
                std::string el_ty = llvm_ty(el);
                std::string v = next_tmp();
                emit_inst(v + " = load " + el_ty + ", ptr " + s.ptr + ", align " + std::to_string(align_of(el)));
                emit_inst("store " + el_ty + " " + v + ", ptr " + gep + ", align " + std::to_string(align_of(el)));
            }
        }

        vars[op.dst] = d;
    }

    void deref_op(deref_op_t op) override {
        const Entry& src = var(op.src);
        std::string p;
        if( op.via_lea ) {
            p = src.ptr;
        } else {
            p = next_tmp();
            emit_inst(p + " = load ptr, ptr " + src.ptr + ", align " + std::to_string(word));
        }

        Entry d = make_slot(op.type);
        if( is_tuple(op.type) ) {
            emit_memcpy(d.ptr, p, d.slot_bytes, op.forced);
        } else {
            std::string lty = llvm_ty(op.type);
            std::string v = next_tmp();
            emit_inst(v + (op.forced ? " = load volatile " : " = load ") + lty + ", ptr " + p + ", align " + std::to_string(align_of(op.type)));
            emit_inst("store " + lty + " " + v + ", ptr " + d.ptr + ", align " + std::to_string(align_of(op.type)));
        }
        vars[op.dst] = d;
    }

    void store_op(store_op_t op) override {
        const Entry t = var(op.target);

        if( !op.value.literal ) {
            const Entry& s = var(op.value.text);
            if( is_tuple(s.type) && !s.addr ) {
                emit_memcpy(t.ptr, s.ptr, std::min(t.slot_bytes, size_of(s.type)));
                return;
            }
        }

        std::string v = eval_operand(op.value, t.type);
        emit_inst("store " + llvm_ty(t.type) + " " + v + ", ptr " + t.ptr
                  + ", align " + std::to_string(align_of(t.type)));
    }

    void storep_op(storep_op_t op) override {
        const Entry& p = var(op.ptr);
        std::string dst_p;
        if( op.via_lea ) {
            dst_p = p.ptr;
        } else {
            dst_p = next_tmp();
            emit_inst(dst_p + " = load ptr, ptr " + p.ptr + ", align " + std::to_string(word));
        }

        if( is_tuple(op.type) && !op.value.literal ) {
            const Entry& s = var(op.value.text);
            emit_memcpy(dst_p, s.ptr, size_of(op.type), op.forced);
            return;
        }

        std::string v = eval_operand(op.value, op.type);
        emit_inst((op.forced ? "store volatile " : "store ") + llvm_ty(op.type) + " " + v + ", ptr " + dst_p
                  + ", align " + std::to_string(align_of(op.type)));
    }

    void str_op(str_op_t op) override {
        ensure_header();
        auto it = strings.find(op.bytes);
        if( it == strings.end() ) {
            it = strings.emplace(op.bytes, nstrings++).first;

            std::string escaped;
            for( unsigned char ch : op.bytes ) {
                if( ch >= 32 && ch < 127 && ch != '"' && ch != '\\' ) {
                    escaped += static_cast<char>(ch);
                } else {
                    char buf[4];
                    std::snprintf(buf, sizeof(buf), "\\%02X", ch);
                    escaped += buf;
                }
            }

            std::size_t len = op.bytes.size();
            if( len == 0 ) {
                emit("@.LS%d = private unnamed_addr constant [0 x i8] zeroinitializer, align 1\n", it->second);
            } else {
                emit("@.LS%d = private unnamed_addr constant [%zu x i8] c\"%s\", align 1\n",
                     it->second, len, escaped.c_str());
            }
        }

        Entry d = make_slot(make_ty(morgana_type::mptr));
        emit_inst("store ptr @.LS" + std::to_string(it->second) + ", ptr " + d.ptr + ", align " + std::to_string(word));
        vars[op.dst] = d;
    }

    void call_op(call_op_t op) override {
        call_common(op.dst, op.ret, op.args, op.types, op.sret, &op.callee, nullptr, false);
    }

    void call_indirect_op(call_indirect_op_t op) override {
        Entry t = var(op.target);
        call_common(op.dst, op.ret, op.args, op.types, op.sret, nullptr, &t, op.via_lea);
    }

    void ret_op(ret_op_t op) override {
        if( current == entrypoint ) {
            if( !is_void(fn_ret) && !fn_sret && (!op.value.literal || !op.value.text.empty()) ) {
                std::string ec = eval_operand(op.value, make_ty(morgana_type::mi64));
                emit_inst("store i64 " + ec + ", ptr " + exit_code_ptr + ", align 8");
            }
            emit_inst("br label %__epilogue");
            block_terminated = true;
            return;
        }

        if( is_wide(fn_ret) ) {
            emit_inst("store " + llvm_ty(fn_ret) + " " + eval_operand(op.value, fn_ret) + ", ptr " + sret_ptr + ", align 8");
            emit_inst("ret void");
        } else if( fn_sret ) {
            if( op.value.literal )
                throw std::runtime_error("codegen: a tuple function can't return a literal");
            const Entry& s = var(op.value.text);
            emit_memcpy(sret_ptr, s.ptr, size_of(fn_ret));
            emit_inst("ret void");
        } else if( is_void(fn_ret) ) {
            emit_inst("ret void");
        } else {
            std::string v = from_bits(eval_operand(op.value, fn_ret), fn_ret);
            emit_inst("ret " + abi_ty(fn_ret) + " " + v);
        }
        block_terminated = true;
    }

    // `asm sideeffect` that does a Linux syscall on the larch: the number, then up to 6 args (i64).
    std::string syscall_asm(long number, const std::vector<std::string>& args, bool result) const {
        struct abi_t { const char* insn; const char* ret; const char* num; const char* regs[6]; const char* clob; };
        static const abi_t x86_64  { "syscall", "rax", "rax", { "rdi", "rsi", "rdx", "r10", "r8", "r9" }, ",~{rcx},~{r11}" };
        static const abi_t aarch64 { "svc #0", "x0", "x8", { "x0", "x1", "x2", "x3", "x4", "x5" }, "" };
        static const abi_t riscv64 { "ecall", "x10", "x17", { "x10", "x11", "x12", "x13", "x14", "x15" }, "" };
        if( !larch.linux_os() )
            throw std::runtime_error("codegen: syscall! has no meaning for the larch " + larch.arch + "-" + larch.os
                                     + " (only Linux)");
        const abi_t& a = larch.arch == "aarch64" ? aarch64 : larch.arch == "riscv64" ? riscv64 : x86_64;

        // The result shares its register with the 1st argument on aarch64/riscv64: tie them (`0`).
        std::string cons = result ? std::string("={") + a.ret + "}," : "";
        std::string list = "i64 " + std::to_string(number);
        cons += std::string("{") + a.num + "}";
        for( std::size_t k = 0; k < args.size() && k < 6; k++ ) {
            bool tied = result && std::string(a.regs[k]) == a.ret;
            cons += tied ? ",0" : std::string(",{") + a.regs[k] + "}";
            list += ", i64 " + args[k];
        }
        cons += std::string(a.clob) + ",~{memory}";
        return std::string(result ? "i64" : "void") + " asm sideeffect \"" + a.insn + "\", \"" + cons + "\"(" + list + ")";
    }

    void atomic_op(atomic_op_t op) override {
        if( op.op == "fence" ) { emit_inst("fence " + op.order); return; }
        if( op.op == "pause" ) {
            const char* hint = larch.arch == "x86_64" ? "pause" : larch.arch == "aarch64" ? "yield" : "nop";
            emit_inst(std::string("call void asm sideeffect \"") + hint + "\", \"\"()");
            return;
        }
        const std::size_t n = size_of(op.type);
        if( n > static_cast<std::size_t>(word) && larch.core && ! larch.linux_os() )
            throw std::runtime_error("codegen: this core has no atomic operations of more than 32 bits");

        const Ty type = make_ty(n == 1 ? morgana_type::mi8 : n == 2 ? morgana_type::mi16 : n == 4 ? morgana_type::mi32 : morgana_type::mi64);
        const std::string it = "i" + std::to_string(n * 8), align = ", align " + std::to_string(n);
        const std::string at = eval_operand(op.args[0], make_ty(morgana_type::mptr));
        std::vector<std::string> v;
        for( std::size_t k = 1; k < op.args.size(); k++ ) v.push_back(eval_operand(op.args[k], type));

        if( op.op == "store" ) { emit_inst("store atomic " + it + " " + v[0] + ", ptr " + at + " " + op.order + align); return; }

        std::string res = next_tmp();
        if( op.op == "load" ) emit_inst(res + " = load atomic " + it + ", ptr " + at + " " + op.order + align);
        else if( op.op == "cas" ) {
            const std::string fails = op.order == "release" ? "monotonic" : op.order == "acq_rel" ? "acquire" : op.order;
            emit_inst(res + " = cmpxchg ptr " + at + ", " + it + " " + v[0] + ", " + it + " " + v[1] + " " + op.order + " " + fails + align);
            const std::string old = next_tmp();
            emit_inst(old + " = extractvalue { " + it + ", i1 } " + res + ", 0");
            res = old;
        }
        else emit_inst(res + " = atomicrmw " + (op.op == "swap" ? "xchg" : op.op) + " ptr " + at + ", " + it + " " + v[0] + " " + op.order + align);

        if( op.dst.empty() ) return;
        Entry d = make_slot(op.type);
        emit_inst("store " + it + " " + res + ", ptr " + d.ptr + align);
        vars[op.dst] = d;
    }

    // LLVM chooses the registers. The ones that come out are first in its list, so they have other numbers there.
    void asm_op(asm_op_t op) override {
        const bool x86 = larch.arch == "x86_64", a64 = larch.arch == "aarch64", risc = larch.arch.rfind("riscv", 0) == 0;
        std::vector<std::size_t> number(op.parts.size()), outs;
        std::string cons, list, types;
        auto lty = [&](const AsmPart& p) { return p.reg == "reg" ? llvm_ty(p.type) : abi_ty(p.type); };
        auto where = [&](const AsmPart& p) -> std::string {
            if( p.reg == "reg" )  return "r";
            if( p.reg == "vreg" ) return x86 ? "x" : risc ? "f" : "w";
            return "{" + reg_constraint(p.reg) + "}";
        };
        auto comes_out = [](const AsmPart& p) { return p.place >= 0 || p.value < 0; };

        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            if(! comes_out(op.parts[k]) ) continue;
            cons  += (outs.empty() ? "=&" : ",=&") + where(op.parts[k]);
            types += (outs.empty() ? "" : ", ") + lty(op.parts[k]);
            number[k] = outs.size();
            outs.push_back(k);
        }
        std::size_t count = outs.size();
        for( std::size_t k = 0; k < op.parts.size(); k++ ) {
            const auto& p = op.parts[k];
            if( p.value < 0 ) continue;
            const std::string v = eval_operand(op.args[p.value], p.type);
            list += (list.empty() ? "" : ", ") + lty(p) + " " + (p.reg == "reg" ? v : from_bits(v, p.type));
            cons += (cons.empty() ? "" : ",") + (comes_out(p) ? std::to_string(number[k]) : where(p));
            if(! comes_out(p) ) number[k] = count;
            count++;
        }
        std::vector<std::string> lost{ "memory" };
        if( x86 ) lost.insert(lost.end(), { "dirflag", "fpsr", "flags" });
        else if(! risc ) lost.push_back("cc");
        for( const auto& r : op.clobbers ) if( const auto n = reg_constraint(r); n != "memory" && n != "flags" && n != "cc" ) lost.push_back(n);
        for( const auto& r : lost ) cons += (cons.empty() ? "~{" : ",~{") + r + "}";

        // a name of an operand gets in with a mark, because a `$` of the text is written twice
        const std::string text = asm_text(op, [&](std::size_t k, const std::string& form) {
            const auto& p = op.parts[k];
            const bool vector = is_float(p.type) ? p.reg != "reg" : p.reg == "vreg" || (x86 && p.reg.rfind("xmm", 0) == 0);
            const std::string bits = form.empty() ? std::to_string(8 * size_of(p.type)) : form;
            static const std::unordered_map<std::string, const char*> general{ { "8", "b" }, { "16", "w" }, { "32", "k" }, { "64", "q" } };
            static const std::unordered_map<std::string, const char*> arm{ { "32", "s" }, { "64", "d" }, { "128", "q" }, { "v", "v" } };
            std::string how;
            if( x86 && vector )       how = form.empty() || form == "128" ? "x" : form == "256" ? "t" : "?";
            else if( x86 )            how = general.count(bits) ? general.at(bits) : "?";
            else if( a64 && vector )  how = arm.count(bits) ? arm.at(bits) : "?";
            else if( a64 )            how = bits == "64" ? "x" : bits == "32" || form.empty() ? "w" : "?";
            else if(! form.empty() )  how = "?";
            if( how == "?" ) throw std::runtime_error("codegen: asm: `{" + std::to_string(k) + ":" + form + "}` isn't a form of an operand of " + larch.arch);
            return "\x01{" + std::to_string(number[k]) + (how.empty() ? "" : ":" + how) + "}";
        });
        std::string body;
        for( const char ch : text ) {
            const unsigned char u = static_cast<unsigned char>(ch);
            char hex[4];
            if( u == 1 )                                             body += "$";
            else if( u == '$' )                                      body += "$$";
            else if( u < 32 || u > 126 || u == '"' || u == '\\' )     { std::snprintf(hex, sizeof hex, "\\%02X", u); body += hex; }
            else                                                     body += ch;
        }

        const std::string ret = outs.empty() ? "void" : outs.size() == 1 ? types : "{ " + types + " }";
        const std::string all = outs.empty() ? "" : next_tmp();
        std::vector<std::string> to(op.parts.size());
        for( std::size_t k : outs ) if( op.parts[k].place >= 0 ) to[k] = eval_operand(op.args[op.parts[k].place], make_ty(morgana_type::mptr));
        emit_inst((outs.empty() ? "" : all + " = ") + "call " + ret + " asm sideeffect " + (x86 ? "inteldialect " : "") + "\"" + body + "\", \"" + cons + "\"(" + list + ")");
        for( std::size_t n = 0; n < outs.size(); n++ ) {
            const auto& p = op.parts[outs[n]];
            std::string v = all;
            if( outs.size() > 1 ) { v = next_tmp(); emit_inst(v + " = extractvalue " + ret + " " + all + ", " + std::to_string(n)); }
            if( p.reg != "reg" ) v = to_bits(v, p.type);
            if( p.place >= 0 ) emit_inst("store " + llvm_ty(p.type) + " " + v + ", ptr " + to[outs[n]] + ", align 1");
            else               save(op.dst, p.type, v);
        }
    }

    // clone and exit, as in x86_64-linux and aarch64-linux
    void thread_op(thread_op_t op) override {
        const bool x86 = larch.arch == "x86_64";
        if(! larch.linux_os() || (! x86 && larch.arch != "aarch64") ) { codegen_interface_methods::thread_op(op); return; }

        std::string list;
        for( std::size_t k = 0; k < op.args.size(); k++ )
            list += (k ? ", i64 " : "i64 ") + eval_operand(op.args[k], make_ty(morgana_type::mi64));

        if(! x86 && op.op == "start" ) list += ", i64 " + eval_operand(op.args[4], make_ty(morgana_type::mi64));

        // an `asm` leaves the registers of its inputs as they were
        if( op.op == "end" ) {
            emit_inst(std::string("call void asm sideeffect \"") + (x86
                ? "movl $$11, %eax\\0Asyscall\\0Axorl %edi, %edi\\0Amovl $$60, %eax\\0Asyscall\\0Aud2\", \"{rdi},{rsi},~{rax},~{rcx},~{r11},~{memory}"
                : "mov x8, #215\\0Asvc #0\\0Amov x0, xzr\\0Amov x8, #93\\0Asvc #0\", \"{x0},{x1},~{x8},~{memory}") + "\"(" + list + ")");
            return;
        }
        const std::string res = next_tmp();
        emit_inst(res + " = call i64 asm sideeffect \"" + (x86
            ? "movq %r8, -16(%rsi)\\0Amovq %r9, -8(%rsi)\\0Asubq $$16, %rsi\\0Amovq %rdx, %r10\\0A"
              "movl $$56, %eax\\0Asyscall\\0Atestq %rax, %rax\\0Ajnz 1f\\0Axorl %ebp, %ebp\\0Apopq %rax\\0Apopq %rdi\\0A"
              "call *%rax\\0Axorl %edi, %edi\\0Amovl $$60, %eax\\0Asyscall\\0A1: addq $$16, %rsi\", "
              "\"={rax},{r8},{r9},{rsi},{rdi},{rdx},~{rcx},~{r10},~{r11},~{memory}"
            : "stp x3, x5, [x1, #-16]!\\0Amov x8, #220\\0Asvc #0\\0Acbnz x0, 1f\\0A"
              "mov x29, xzr\\0Amov x30, xzr\\0Aldp x1, x0, [sp], #16\\0Ablr x1\\0Amov x0, xzr\\0Amov x8, #93\\0Asvc #0\\0A1: add x1, x1, #16\", "
              "\"={x0},{x3},{x5},{x1},0,{x2},{x4},~{x8},~{memory}") + "\"(" + list + ")");

        Entry d = make_slot(make_ty(morgana_type::mi64));
        emit_inst("store i64 " + res + ", ptr " + d.ptr + ", align 8");
        vars[op.dst] = d;
    }

    void syscall_op(syscall_op_t op) override {
        Ty i64_ty = make_ty(morgana_type::mi64);

        std::vector<std::string> args;
        for( std::size_t k = 0; k < op.args.size() && k < 6; k++ )
            args.push_back(eval_operand(op.args[k], i64_ty));

        std::string res = next_tmp();
        emit_inst(res + " = call " + syscall_asm(parse_lit(op.number), args, true));

        Entry d = make_slot(i64_ty);
        emit_inst("store i64 " + res + ", ptr " + d.ptr + ", align 8");
        vars[op.dst] = d;
    }

    // `frem` exact, like fmod in C, and without libm (the program has no libc): LLVM would call
    // fmod/fmodf. The x87 `fprem` loop, as in x86_64-linux. In double: the remainder of two halfs
    // or floats is exact, so it fits back in their own format.
    std::string exact_frem(const std::string& a, const std::string& b, const std::string& ft) {
        const Ty f64 = make_ty(morgana_type::mf64);
        auto widen = [&](const std::string& v) {
            if( ft == "double" ) return v;
            std::string r = next_tmp();
            emit_inst(r + " = fpext " + ft + " " + v + " to double");
            return r;
        };
        if( larch.arch != "x86_64" ) {
            // No x87 here: fmod by integers (FMOD_IR), defined once in this module.
            fmod_used = true;
            std::string r = next_tmp();
            emit_inst(r + " = call double @__carla_fmod(double " + widen(a) + ", double " + widen(b) + ")");
            if( ft == "double" ) return r;
            std::string n = next_tmp();
            emit_inst(n + " = fptrunc double " + r + " to " + ft);
            return n;
        }
        Entry x = make_slot(f64), y = make_slot(f64);
        emit_inst("store double " + widen(a) + ", ptr " + x.ptr + ", align 8");
        emit_inst("store double " + widen(b) + ", ptr " + y.ptr + ", align 8");
        emit_inst("call void asm sideeffect \"fldl ($1)\\0Afldl ($0)\\0A1:\\0Afprem\\0Afnstsw %ax\\0A"
                  "testb $$4, %ah\\0Ajnz 1b\\0Afstp %st(1)\\0Afstpl ($0)\", "
                  "\"r,r,~{ax},~{st},~{st(1)},~{fpsr},~{flags},~{memory}\"(ptr " + x.ptr + ", ptr " + y.ptr + ")");
        std::string r = next_tmp();
        emit_inst(r + " = load double, ptr " + x.ptr + ", align 8");
        if( ft == "double" ) return r;
        std::string n = next_tmp();
        emit_inst(n + " = fptrunc double " + r + " to " + ft);
        return n;
    }

    void float_op(const binary_op_t& op) {
        static const std::unordered_map<std::string, std::string> ops = {
            { "fadd", "fadd" }, { "fsub", "fsub" }, { "fmul", "fmul" }, { "fdiv", "fdiv" }, { "frem", "frem" },
            { "feq", "fcmp oeq" }, { "fne", "fcmp une" }, { "flt", "fcmp olt" },
            { "fle", "fcmp ole" }, { "fgt", "fcmp ogt" }, { "fge", "fcmp oge" },
        };
        const Ty& t = op.operand;
        std::string a = from_bits(eval_operand(op.a, t), t);
        std::string b = from_bits(eval_operand(op.b, t), t);
        if( op.op == "frem" ) { save(op.dst, t, to_bits(exact_frem(a, b, abi_ty(t)), t)); return; }
        std::string res = next_tmp();
        emit_inst(res + " = " + ops.at(op.op) + " " + abi_ty(t) + " " + a + ", " + b);

        if(! is_comparison_op(op.op) ) { save(op.dst, t, to_bits(res, t)); return; }
        std::string z = next_tmp();
        emit_inst(z + " = zext i1 " + res + " to " + llvm_ty(op.result));
        save(op.dst, op.result, z);
    }

    void float_cast(const cast_op_t& op) {
        std::string v = from_bits(eval_operand(Operand{ op.src, false }, op.from), op.from);
        const std::size_t from = size_of(op.from), to = size_of(op.to);
        std::string how;
        if( is_float(op.from) && is_float(op.to) ) how = from == to ? "bitcast" : from < to ? "fpext" : "fptrunc";
        else if( is_float(op.to) )                 how = is_signed_kind(op.from.kind) ? "sitofp" : "uitofp";
        else                                       how = is_signed_kind(op.to.kind)   ? "fptosi" : "fptoui";
        std::string r = next_tmp();
        emit_inst(r + " = " + how + " " + abi_ty(op.from) + " " + v + " to " + abi_ty(op.to));
        save(op.dst, op.to, to_bits(r, op.to));
    }

    void binary_op(binary_op_t op) override {
        if( is_float_op(op.op) ) { float_op(op); return; }

        Ty op_ty = is_ptr(op.operand) ? make_ty(morgana_type::mu64) : op.operand;
        std::string lty = llvm_ty(op_ty);

        std::string a = eval_operand(op.a, op_ty);
        std::string b = eval_operand(op.b, op_ty);
        const std::string& o = op.op;
        if( is_wide(op_ty) && (o == "shl" || o == "shr" || o == "sar") ) {      // like the processor does
            std::string amount = next_tmp();
            emit_inst(amount + " = and " + lty + " " + b + ", " + std::to_string(size_of(op_ty) * 8 - 1));
            b = amount;
        }
        std::string res = next_tmp();

        if( o == "add" || o == "sub" || o == "mul" || o == "and" || o == "or" || o == "xor"
            || o == "shl" || o == "sdiv" || o == "udiv" || o == "srem" || o == "urem" ) {
            emit_inst(res + " = " + o + " " + lty + " " + a + ", " + b);
        } else if( o == "shr" ) {
            emit_inst(res + " = lshr " + lty + " " + a + ", " + b);
        } else if( o == "sar" ) {
            emit_inst(res + " = ashr " + lty + " " + a + ", " + b);
        } else {
            static const std::unordered_map<std::string, std::string> cc = {
                { "eq",  "eq"  }, { "ne",  "ne"  },
                { "slt", "slt" }, { "sle", "sle" }, { "sgt", "sgt" }, { "sge", "sge" },
                { "ult", "ult" }, { "ule", "ule" }, { "ugt", "ugt" }, { "uge", "uge" },
            };
            auto it = cc.find(o);
            if( it == cc.end() )
                throw std::runtime_error("codegen: unknown binary operation '" + o + "'");

            std::string cmp = next_tmp();
            emit_inst(cmp + " = icmp " + it->second + " " + lty + " " + a + ", " + b);
            Ty rty = is_ptr(op.result) ? make_ty(morgana_type::mu64) : op.result;
            std::string r_lty = llvm_ty(rty);
            if( r_lty == "i1" ) {
                res = cmp;
            } else {
                emit_inst(res + " = zext i1 " + cmp + " to " + r_lty);
            }
            op_ty = rty;
        }

        std::string final_val = coerce(res, op_ty, op.result);
        Entry d = make_slot(op.result);
        emit_inst("store " + llvm_ty(op.result) + " " + final_val + ", ptr " + d.ptr
                  + ", align " + std::to_string(align_of(op.result)));
        vars[op.dst] = d;
    }

    // made by the optimizer: cond ? a : b, with no jump
    void select_op(select_op_t op) override {
        const Entry& c = var(op.cond);
        Ty cty = c.addr ? make_ty(morgana_type::mptr) : c.type;
        std::string cv = eval_operand(Operand{ op.cond, false }, cty);
        std::string test = next_tmp();
        emit_inst(test + " = icmp ne " + llvm_ty(cty) + " " + cv + ", " + (is_ptr(cty) ? "null" : "0"));
        std::string a = eval_operand(op.a, op.type);
        std::string b = eval_operand(op.b, op.type);
        std::string r = next_tmp(), lty = llvm_ty(op.type);
        emit_inst(r + " = select i1 " + test + ", " + lty + " " + a + ", " + lty + " " + b);
        Entry d = make_slot(op.type);
        emit_inst("store " + lty + " " + r + ", ptr " + d.ptr + ", align " + std::to_string(align_of(op.type)));
        vars[op.dst] = d;
    }

    void cast_op(cast_op_t op) override {
        if( is_float(op.from) || is_float(op.to) ) { float_cast(op); return; }

        const Entry& s = var(op.src);
        Ty src_ty = s.addr ? make_ty(morgana_type::mptr) : op.from;
        if( src_ty.kind == morgana_type::unknown ) src_ty = s.type;

        std::string val = eval_operand(Operand{ op.src, false }, src_ty);
        std::string casted = coerce(val, src_ty, op.to);

        Entry d = make_slot(op.to);
        emit_inst("store " + llvm_ty(op.to) + " " + casted + ", ptr " + d.ptr
                  + ", align " + std::to_string(align_of(op.to)));
        vars[op.dst] = d;
    }

    void label_op(label_op_t op) override {
        std::string lbl = label_name(op.name);
        if( !block_terminated ) {
            emit_inst("br label %" + lbl);
        }
        fn_body += lbl + ":\n";
        block_terminated = false;
    }

    void br_op(br_op_t op) override {
        if( !block_terminated ) {
            emit_inst("br label %" + label_name(op.target));
            block_terminated = true;
        }
    }

    void branch_op(branch_op_t op) override {
        const Entry& c = var(op.cond);
        Ty cty = c.addr ? make_ty(morgana_type::mptr) : c.type;
        std::string val = eval_operand(Operand{ op.cond, false }, cty);
        std::string cmp = next_tmp();
        std::string zero = is_ptr(cty) ? "null" : "0";
        emit_inst(cmp + " = icmp " + std::string(op.nonzero ? "ne " : "eq ") + llvm_ty(cty) + " " + val + ", " + zero);

        std::string fall = "L_fall_" + std::to_string(fall_id++);
        emit_inst("br i1 " + cmp + ", label %" + label_name(op.target) + ", label %" + fall);
        fn_body += fall + ":\n";
        block_terminated = false;
    }

    void loc_load_op(loc_load_op_t op) override {
        std::string v64 = loc_read(op.loc);
        Ty rty = unsigned_type(op.loc.bits);
        std::string val = coerce(v64, make_ty(morgana_type::mu64), rty);

        Entry d = make_slot(rty);
        emit_inst("store " + llvm_ty(rty) + " " + val + ", ptr " + d.ptr
                  + ", align " + std::to_string(align_of(rty)));
        vars[op.dst] = d;
    }

    void loc_store_op(loc_store_op_t op) override {
        std::string v64 = eval_operand(op.value, make_ty(morgana_type::mu64));
        loc_write(op.loc, v64);
    }

    void loc_get_op(loc_get_op_t op) override {
        std::string v64 = loc_read(op.loc);
        std::string cur = v64;

        if( op.lo ) {
            std::string sh = next_tmp();
            emit_inst(sh + " = lshr i64 " + cur + ", " + std::to_string(op.lo));
            cur = sh;
        }
        if( op.width < 64 ) {
            std::string mk = next_tmp();
            emit_inst(mk + " = and i64 " + cur + ", " + std::to_string(width_mask(op.width)));
            cur = mk;
        }

        std::string final_val = coerce(cur, make_ty(morgana_type::mu64), op.type);
        Entry d = make_slot(op.type);
        emit_inst("store " + llvm_ty(op.type) + " " + final_val + ", ptr " + d.ptr
                  + ", align " + std::to_string(align_of(op.type)));
        vars[op.dst] = d;
    }

    void loc_set_op(loc_set_op_t op) override {
        std::string v64 = eval_operand(op.value, make_ty(morgana_type::mu64));
        if( op.width < 64 ) {
            std::string mk = next_tmp();
            emit_inst(mk + " = and i64 " + v64 + ", " + std::to_string(width_mask(op.width)));
            v64 = mk;
        }
        if( op.lo ) {
            std::string sh = next_tmp();
            emit_inst(sh + " = shl i64 " + v64 + ", " + std::to_string(op.lo));
            v64 = sh;
        }

        std::string cur = loc_read(op.loc);
        std::uint64_t field = width_mask(op.width) << op.lo;
        std::uint64_t keep  = ~field & width_mask(op.loc.bits);

        std::string masked = next_tmp();
        emit_inst(masked + " = and i64 " + cur + ", " + std::to_string(keep));
        std::string merged = next_tmp();
        emit_inst(merged + " = or i64 " + masked + ", " + v64);

        loc_write(op.loc, merged);
    }

    void extract_op(extract_op_t op) override {
        const Entry& s = var(op.src);
        std::string gep = next_tmp();
        emit_inst(gep + " = getelementptr inbounds " + llvm_ty(s.type) + ", ptr " + s.ptr
                  + ", i32 0, i32 " + std::to_string(op.index));

        Entry d = make_slot(op.type);
        if( is_tuple(op.type) ) {
            emit_memcpy(d.ptr, gep, d.slot_bytes);
        } else {
            std::string lty = llvm_ty(op.type);
            std::string v = next_tmp();
            emit_inst(v + " = load " + lty + ", ptr " + gep + ", align " + std::to_string(align_of(op.type)));
            emit_inst("store " + lty + " " + v + ", ptr " + d.ptr + ", align " + std::to_string(align_of(op.type)));
        }
        vars[op.dst] = d;
    }
};

inline std::size_t llvm_ir::size_of(const Ty& t) {
    if( is_tuple(t) ) return tuple_layout(t.tuple);
    if( is_void(t) )  return 0;
    if( is_vec(t) )   return t.bits / 8;
    if( auto s = fixed_size(t.kind) ) return *s;
    return word; // int, uint, ptr: 8, or 4 on a 32-bit larch
}

inline std::size_t llvm_ir::align_of(const Ty& t) {
    if( is_tuple(t) ) {
        std::size_t a = 1;
        tuple_layout(t.tuple, &a);
        return a;
    }
    if( is_vec(t) ) return std::min<std::size_t>(t.bits / 8, 16);
    std::size_t s = size_of(t);
    return s == 0 ? 1 : std::min<std::size_t>(s, 8);
}
