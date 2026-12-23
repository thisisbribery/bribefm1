// What the DX7's sources take from the C library, for a compiler with none
#pragma once
#include <cstdint>
#include <cmath>
#include <algorithm>
#ifdef ENG_HOST
#include <cstring>
#else
#include "cstring"
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
extern "C" { int abs(int); double floor(double); }
using std::min; using std::max;
#endif
