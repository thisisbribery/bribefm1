// Stands in for the Deluge's dsp/dx/engine.h (the speed test): the tables only looked up once a block stay in the flash
#pragma once
#include "EngineMkI.h"
#include "dx7note.h"
#define EXP2_LG_N_SAMPLES 10
#define EXP2_N_SAMPLES (1 << EXP2_LG_N_SAMPLES)
#define TANH_LG_N_SAMPLES 10
#define TANH_N_SAMPLES (1 << TANH_LG_N_SAMPLES)
#define SIN_DELTA
#define SIN_LG_N_SAMPLES 10
#define SIN_N_SAMPLES (1 << SIN_LG_N_SAMPLES)
#define FREQ_LG_N_SAMPLES 10
#define FREQ_N_SAMPLES (1 << FREQ_LG_N_SAMPLES)
struct DxEngine {
	const int32_t *exp2tab, *tanhtab, *freq_lut;
	int32_t sintab[SIN_N_SAMPLES << 1];
	EngineMkI engineMkI;
	FmCore engineModern;
};
extern DxEngine* dxEngine;
