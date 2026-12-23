// Freqlut::lookup as in the Deluge's dsp/dx/math_lut.cpp
#include "engine.h"
#include "math_lut.h"
#define SAMPLE_SHIFT (24 - FREQ_LG_N_SAMPLES)
#define MAX_LOGFREQ_INT 20
int32_t Freqlut::lookup(int32_t logfreq) {
	int ix = (logfreq & 0xffffff) >> SAMPLE_SHIFT;

	int32_t y0 = dxEngine->freq_lut[ix];
	int32_t y1 = dxEngine->freq_lut[ix + 1];
	int lowbits = logfreq & ((1 << SAMPLE_SHIFT) - 1);
	int32_t y = y0 + ((((int64_t)(y1 - y0) * (int64_t)lowbits)) >> SAMPLE_SHIFT);
	int hibits = logfreq >> 24;
	return y >> (MAX_LOGFREQ_INT - hibits);
}

