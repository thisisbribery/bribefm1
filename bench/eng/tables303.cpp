// SPDX-License-Identifier: GPL-3.0-only
// The 303's wave tables for the real build, ready made in the flash (eng_303.h, from gen303.cpp)
#include <cstdint>
#include "eng/eng_303.h"
extern const float tb303_scale;
const float tb303_scale = k303Scale;
const int16_t* tb303_tables_at = k303Tables;
#ifdef BRIBE_FM1
__attribute__((section(".pool")))
#endif
int16_t tb303_silence[2052];
