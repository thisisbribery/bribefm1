// SPDX-License-Identifier: GPL-3.0-or-later
// exp2f() for the FM-1 in place of the library's, which is powf(2, x): 1.4 us a call, and the filters that move call it
// several times a voice and block. This is right to the last bit or the one before it (harness/fm1voice/maths.cpp)
#include <stdint.h>
extern "C" float exp2f(float x) {
	if (!(x > -126.f))
		return 0.f;
	if (x >= 128.f)
		return __builtin_inff();
	const int32_t whole = (int32_t)(x + (x < 0.f ? -0.5f : 0.5f));
	const float f = x - (float)whole; // -0.5 to 0.5, exact
	float p = 1.5252734e-5f;          // ln(2)^k / k!
	p = p * f + 1.5403530e-4f;
	p = p * f + 1.3333558e-3f;
	p = p * f + 9.6181291e-3f;
	p = p * f + 5.5504109e-2f;
	p = p * f + 2.4022651e-1f;
	p = p * f + 6.9314718e-1f;
	union {
		float f;
		int32_t i;
	} r;
	r.f = p * f + 1.f;
	r.i += (int32_t)((uint32_t)whole << 23);
	return r.f;
}
