#pragma once
// Assertions must stay active in optimized test executables.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
