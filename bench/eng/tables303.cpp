// SPDX-License-Identifier: GPL-3.0-only
// The 303's wave tables for the real build, ready made in the flash (eng_303.h, from gen303.cpp)
#include <cstdint>
#include "eng/eng_303.h"
const float* tb303_tables_at = (const float*)k303Tables;
#ifdef BRIBE_FM1
__attribute__((section(".pool")))
#endif
float tb303_silence[2052];
