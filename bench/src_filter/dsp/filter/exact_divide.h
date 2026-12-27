// Whole divides without the FM-1's software doubles (1.1 us each): the same number, but for one in a hundred million that the
// double rounds up to a whole one (harness/fm1voice/maths.cpp). The FM-1's alone: the Deluge has a double unit
#pragma once
#include <cstdint>
/// (int32_t)((double)top / (double)by), for top < 2^62
inline int32_t exactDivide(int64_t top, uint32_t by) {
	const float over = 1.f / (float)by, about = (float)top * over;
	if (!(top >= 0 && by >= (1u << 20) && about < 2147483000.f))
		return (int32_t)((double)top / (double)by);
	int32_t q = (int32_t)about;
	int64_t left = top - (int64_t)((uint64_t)(uint32_t)q * by);
	q += (int32_t)((float)left * over);
	left = top - (int64_t)((uint64_t)(uint32_t)q * by);
	while (left < 0)
		q--, left += by;
	while (left >= (int64_t)by)
		q++, left -= by;
	return q;
}
