#pragma once

// Excludes ONE function from llvm-cov instrumentation. Used only for code that is
// intentionally never called by the product (each use carries its reason). GCC
// ignores the attribute; it only affects coverage, never behaviour.
#if defined(__clang__)
#define OMNI_NO_COVERAGE __attribute__((no_profile_instrument_function))
#else
#define OMNI_NO_COVERAGE
#endif
