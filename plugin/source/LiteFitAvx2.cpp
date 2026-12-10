// The direct fit built again with AVX2 and FMA; fit() takes it where wdf::detail::runtimeKernels() takes its AVX2 kernels.
// Link LiteFit.cpp first: the inline and template code both objects emit then resolves to its baseline copy.
#include "wdf/RuntimeKernelsX86.h"
#if defined(LIVEWDF_HAS_AVX2_KERNELS)
#define LITEFIT_AVX2
#include "LiteFit.cpp"
#endif
