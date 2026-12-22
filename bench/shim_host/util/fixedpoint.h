/* SPDX-License-Identifier: GPL-3.0-only -- the Mac's: the same portable path, real NEON */
#pragma once
#include <cstring>
#include "../../shim_filter/util/fixedpoint.h"
#include <arm_neon.h>
#include <limits>
static inline q31_t q31_from_float(float x) { return x >= 1.f ? 2147483647 : x < -1.f ? (-2147483647 - 1) : (q31_t)(x * 2147483648.f); }
static inline float q31_to_float(q31_t v) { return (float)v * (1.f / 2147483648.f); }
