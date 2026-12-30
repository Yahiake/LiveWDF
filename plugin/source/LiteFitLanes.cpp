// The direct fit built again on eight double lanes in GCC/Clang vector types: AVX2 and FMA on x86, where fit() takes it as
// wdf::detail::runtimeKernels() takes its AVX2 kernels, and NEON on 64-bit ARM.
#include "wdf/RuntimeKernelsX86.h"
#if defined(LIVEWDF_HAS_AVX2_KERNELS) || defined(__aarch64__)
#define LITEFIT_LANES
#include "LiteFit.cpp"
#endif
