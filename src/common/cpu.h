#pragma once

// runtime detection for the kernels that need more than the baseline
// instruction set. msvc accepts any intrinsic in any function, gcc and clang
// want the target named on the function that uses it

#if defined(_M_X64) || defined(_M_AMD64) || defined(__x86_64__)
#define HLTOOLS_AVX2_KERNELS 1
#endif

#ifdef _MSC_VER
#include <intrin.h>
#define HLTOOLS_TARGET_AVX2
#else
// avx2 without fma: a contracted multiply add rounds differently from the
// scalar code the kernels have to agree with
#define HLTOOLS_TARGET_AVX2 __attribute__((target("avx2")))
#endif

namespace cpu
{
    // the instructions and the operating system's support for the registers
    inline bool has_avx2()
    {
#if !defined(HLTOOLS_AVX2_KERNELS)
        return false;
#elif defined(_MSC_VER)
        int r[4];
        __cpuid(r, 0);
        if (r[0] < 7)
            return false;
        __cpuid(r, 1);
        const bool osxsave = (r[2] & (1 << 27)) != 0;
        const bool avx = (r[2] & (1 << 28)) != 0;
        if (!osxsave || !avx || (_xgetbv(0) & 6) != 6)
            return false;
        __cpuidex(r, 7, 0);
        return (r[1] & (1 << 5)) != 0;
#else
        return __builtin_cpu_supports("avx2");
#endif
    }

    // index of the lowest set bit; mask must not be 0
    inline int lowest_bit(unsigned mask)
    {
#ifdef _MSC_VER
        unsigned long index;
        _BitScanForward(&index, mask);
        return (int)index;
#else
        return __builtin_ctz(mask);
#endif
    }
}
