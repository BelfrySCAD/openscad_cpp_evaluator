#pragma once
// OSCAD_ALWAYS(x) / OSCAD_NEVER(x): a check kept for safety whose other outcome no caller can
// produce -- SQLite's ALWAYS() and NEVER(), and for its reason: 100% branch coverage then means
// every branch that CAN go both ways has a test taking each.
//
// - Ordinary builds: just `x`, so the check still protects.
// - Builds without NDEBUG: asserts that x is what the mark claims. A mark is a claim about the
//   whole program; running the suite this way is what tests it (CLAUDE.md, "Branch coverage").
// - Coverage builds (-DOSCAD_COVERAGE=ON): a constant, which llvm-cov does not count.
//
// Not a way round a missing test: use one only where the reason it holds can be given in a few
// words beside it. A check that protects nothing should be deleted, not marked.
#include <cassert>

#if defined(OSCAD_COVERAGE)
#define OSCAD_ALWAYS(...) (true)
#define OSCAD_NEVER(...) (false)
#elif !defined(NDEBUG)
#define OSCAD_ALWAYS(...) ((__VA_ARGS__) ? true : (assert(!"OSCAD_ALWAYS was false: " #__VA_ARGS__), false))
#define OSCAD_NEVER(...) ((__VA_ARGS__) ? (assert(!"OSCAD_NEVER was true: " #__VA_ARGS__), true) : false)
#else
#define OSCAD_ALWAYS(...) (static_cast<bool>(__VA_ARGS__))
#define OSCAD_NEVER(...) (static_cast<bool>(__VA_ARGS__))
#endif
