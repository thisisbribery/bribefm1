// SPDX-License-Identifier: GPL-3.0-only
#include "chip.h"
#include "chip_tables.h"
#include <cstring>
#define IN_ __attribute__((always_inline)) inline
#define LAMBDA_ __attribute__((always_inline))
namespace fm1 {
namespace {
using chip::Step;
constexpr float kSyncFull = 2.f * 5931642.f, k2p29 = 536870912.f;
constexpr uint32_t kNoSync = 1u << 28, kUnsynced = 65536;
constexpr int32_t kChunk = 32;
enum Table : uint8_t { T_SID_TRI, T_SID_SAW, T_SID_ST, T_SID_PT, T_SID_PS, T_SID_PST, T_SMALL, T_NES_TRI = T_SMALL, T_WAVE_0, T_AY_SAW = T_WAVE_0 + 8, T_AY_SAW_UP, T_AY_TRI };
enum Kind : uint8_t { K_TABLE, K_PULSE, K_GATED, K_RING, K_BUZZ, K_NOISE, K_POLY };
enum Noise : uint8_t { N_SID, N_NES_LONG, N_NES_SHORT, N_GB_SHORT, N_AY };
enum Poly : uint8_t { P_4, P_54, P_5, P_PURE, P_9, P_17, P_517 };
struct WaveDef { uint8_t kind, param; };
struct ModelDef { uint8_t count, noise; WaveDef waves[10]; };
const ModelDef kModels[Chip::MODELS] = {
    {9, 8, {{K_TABLE, T_SID_TRI}, {K_TABLE, T_SID_SAW}, {K_TABLE, T_SID_ST}, {K_GATED, T_SID_PT}, {K_PULSE, 0}, {K_GATED, T_SID_PS}, {K_GATED, T_SID_PST}, {K_RING, T_SID_TRI}, {K_NOISE, N_SID}}},
    {4, 3, {{K_TABLE, T_NES_TRI}, {K_NOISE, N_NES_SHORT}, {K_PULSE, 1}, {K_NOISE, N_NES_LONG}}},
    {10, 9, {{K_TABLE, T_WAVE_0}, {K_TABLE, T_WAVE_0 + 1}, {K_TABLE, T_WAVE_0 + 2}, {K_TABLE, T_WAVE_0 + 3}, {K_TABLE, T_WAVE_0 + 4}, {K_TABLE, T_WAVE_0 + 5}, {K_TABLE, T_WAVE_0 + 6}, {K_TABLE, T_WAVE_0 + 7}, {K_NOISE, N_GB_SHORT}, {K_NOISE, N_NES_LONG}}},
    {7, 5, {{K_POLY, P_4}, {K_POLY, P_54}, {K_POLY, P_5}, {K_POLY, P_PURE}, {K_POLY, P_9}, {K_POLY, P_17}, {K_POLY, P_517}}},
    {6, 5, {{K_TABLE, T_AY_TRI}, {K_TABLE, T_AY_SAW_UP}, {K_TABLE, T_AY_SAW}, {K_PULSE, 0}, {K_BUZZ, T_AY_SAW}, {K_NOISE, N_AY}}},
};
struct MacroDef { int8_t semitones[12]; uint8_t length, loop; uint16_t noise; };
const MacroDef kMacro[Chip::kMacros] = {
    {{0}, 1, 0, 0}, {{0, 12}, 2, 0, 0}, {{0, 7}, 2, 0, 0}, {{0, 7, 12}, 3, 0, 0}, {{0, 4, 7}, 3, 0, 0}, {{0, 3, 7}, 3, 0, 0}, {{0, 5, 7}, 3, 0, 0},
    {{0, 4, 7, 11}, 4, 0, 0}, {{0, 3, 7, 10}, 4, 0, 0}, {{0, 3, 6}, 3, 0, 0},
    {{0, 0, -5, -10, -14, -18, -21, -24}, 8, 8, 1}, {{7, 0}, 2, 1, 2}, {{24, 19, 15, 12, 9, 7, 5, 3, 2, 1, 0}, 11, 11, 0},
};
struct NoiseDef { uint32_t clocks; float gain; };
const NoiseDef kNoises[] = {{16, 1.2f}, {32, 0.6f}, {93, 0.6f}, {127, 0.6f}, {32, 0.6f}};

template <class T> IN_ T least(T a, T b) { return a < b ? a : b; }
template <class T> IN_ T most(T a, T b) { return a > b ? a : b; }
template <class T> IN_ T held(T x, T lo, T hi) { return x < lo ? lo : x > hi ? hi : x; }
IN_ uint32_t bitsOf(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
IN_ float floatOf(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
IN_ uint32_t mulHighU(uint32_t a, uint32_t b) { return (uint32_t)(((uint64_t)a * b) >> 32); }
IN_ int32_t mulHigh(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 32); }
IN_ int32_t absolute(int32_t x) { return x < 0 ? (int32_t)(0u - (uint32_t)x) : x; }
/// 2^p (cubic fit, within 0.02 %)
float pow2(float p) {
	p = held(p, -126.f, 126.f);
	int32_t whole = (int32_t)p;
	whole -= p < (float)whole;
	const float f = p - (float)whole;
	return floatOf((uint32_t)(whole + 127) << 23) * (((0.0790204128f * f + 0.2241283727f) * f + 0.6968362422f) * f + 0.9998124567f);
}
/// The pulse's switch point: high from P to the end of the cycle
uint32_t pulseStart(uint32_t pulseWidth, bool nesDuties) {
	const uint32_t d = least<uint32_t>((int32_t)pulseWidth < 0 ? 0u - pulseWidth : pulseWidth, 0x7FFFFFFFu);
	if (nesDuties)
		return d < 715827883u ? 0x80000000u : d < 1431655766u ? 0xC0000000u : 0xE0000000u;
	return 0x80000000u + d - (d >> 5);
}
/// A step of a wave (k) and the wave's integral up to phase s in it: v s + c, as {v, c}
enum From { TRI, SID, SMALL, FLAT };
template <From kFrom> IN_ Step stepOf(int table, uint32_t k) {
	if (kFrom == TRI) {
		const bool up = k < 2048;
		const uint32_t v = up ? 2 * k : 2 * (4095 - k);
		return {v, (up ? k * (k - 1) : 8384512u - (4095 - k) * (4096 - k)) - k * v};
	}
	if (kFrom == SID) {
		const uint8_t* const w = chip::kSid[table - T_SID_ST];
		const uint32_t near = (k + 8) >> 4;
		uint32_t sum = chip::kSidSum[table - T_SID_ST][near];
		for (uint32_t i = near << 4; i < k; i++)
			sum += w[i];
		for (uint32_t i = near << 4; i > k;)
			sum -= w[--i];
		const uint32_t v = (uint32_t)w[k] << 4;
		return {v, (sum << 4) - k * v};
	}
	return chip::kSmall[table - T_SMALL][k];
}
struct Part { uint32_t* phase; uint32_t increment, synced, ratio16, pulseStart, reciprocal, scale; int32_t middle; };
IN_ uint32_t syncedPhase(uint32_t m, uint32_t ratio16) { return ratio16 == kUnsynced ? m : (uint32_t)(((uint64_t)m * ratio16) >> 16); }
uint32_t reciprocalOf(uint32_t x) { return (uint32_t)(4611686018427387904.f / (float)(x << __builtin_clz(x))); }
/// How much of a sample a stretch of phase is, the whole one being 2^30
struct Fraction {
	uint32_t shift, reciprocal;
	Fraction(uint32_t increment, uint32_t r) : shift((uint32_t)__builtin_clz(increment)), reciprocal(r) {}
	IN_ uint32_t of(uint32_t phase) const { return mulHighU(phase << shift, reciprocal); }
};
void renderSaw(int32_t* y, int32_t n, const Part& v) {
	uint32_t m = *v.phase;
	const uint32_t increment = v.increment, half = increment >> 1;
	const Fraction fraction(increment, v.reciprocal);
	do {
		const uint32_t next = m + increment;
		int32_t out = (int32_t)(next - half - 0x80000000u) >> 2;
		if (__builtin_expect(next < m, 0))
			out = ((int32_t)(next - half) >> 2) + (1 << 29) - (int32_t)fraction.of(next);
		*y++ = out;
		m = next;
	} while (--n);
	*v.phase = m;
}
void renderSyncedSaw(int32_t* y, int32_t n, const Part& v) {
	uint32_t m = *v.phase;
	const uint32_t increment = v.increment, synced = v.synced, half = synced >> 1;
	const Fraction fraction(synced, v.reciprocal);
	uint32_t s = syncedPhase(m, v.ratio16);
	do {
		const uint32_t next = m + increment;
		if (__builtin_expect(next < m, 0)) {
			const auto integral = [](uint32_t phase) { const float f = (float)phase * (1.f / 4294967296.f); return f * f - f; };
			s = (uint32_t)(((uint64_t)next * v.ratio16) >> 16);
			const float change = integral(v.ratio16 << 16) - integral((uint32_t)(((uint64_t)m * v.ratio16) >> 16)) + integral(s);
			*y++ = (int32_t)(change * 2305843009213693952.f / (float)synced);
		}
		else {
			s += synced;
			int32_t out = (int32_t)(s - half - 0x80000000u) >> 2;
			if (__builtin_expect(s < synced, 0))
				out = ((int32_t)(s - half) >> 2) + (1 << 29) - (int32_t)fraction.of(s);
			*y++ = out;
		}
		m = next;
	} while (--n);
	*v.phase = m;
}
void renderTriangle(int32_t* y, int32_t n, const Part& v) {
	uint32_t m = *v.phase - (v.increment >> 1);
	const uint32_t increment = v.increment;
	const Fraction fraction(increment, v.reciprocal);
	do {
		m += increment; // the middle of this sample
		const uint32_t folded = m ^ (uint32_t)((int32_t)m >> 31);
		int32_t out = (int32_t)(folded >> 1) - (1 << 29);
		if (__builtin_expect((m << 1) + increment < increment << 1, 0)) {
			const int32_t past = (int32_t)(increment - (uint32_t)absolute((int32_t)(m << 1)));
			const int32_t round = mulHigh(past, (int32_t)fraction.of((uint32_t)past)) >> 1;
			out += (m + 0x40000000u) < 0x80000000u ? round : -round;
		}
		*y++ = out;
	} while (--n);
	*v.phase = m + (increment >> 1);
}
void renderPulse(int32_t* y, int32_t n, const Part& v) {
	uint32_t m = *v.phase;
	const uint32_t increment = v.increment, p = v.pulseStart;
	const int32_t low = -(int32_t)((0u - p) >> 2), high = low + (1 << 30);
	const Fraction fraction(increment, v.reciprocal);
	do {
		const uint32_t next = m + increment;
		if (m >= p && next >= m)
			*y++ = high;
		else if (next >= m && next <= p)
			*y++ = low;
		else {
			const uint32_t from = most(m, p), to = most(next, p);
			*y++ = low + (int32_t)fraction.of(next < m ? to - p - from : to - from);
		}
		m = next;
	} while (--n);
	*v.phase = m;
}
IN_ uint32_t phaseDown(uint32_t synced) { return (uint32_t)most(0, 12 - __builtin_clz(synced)); }
IN_ uint32_t changeUp(uint32_t synced) { return (uint32_t)most(0, __builtin_clz(synced) - 12); }
/// A table wave (optionally gated by the pulse, or just the pulse: FLAT), box filtered: the change in its running integral
/// over each sample. With SYNC the integral follows the synced osc, which starts from 0 when the note's osc does
template <From kFrom, bool kGated> void renderIntegral(int32_t* y, int32_t n, const Part& v, int table) {
	constexpr uint32_t kShift = kFrom == SMALL ? 27 : 20;
	const uint32_t down = kFrom == FLAT ? 0u : phaseDown(v.synced);
	const uint32_t up = kFrom == FLAT ? (uint32_t)__builtin_clz(v.synced) : changeUp(v.synced);
	const uint32_t shiftFrom = kShift - down;
	uint32_t stepAt = 0xFFFFFFFFu;
	Step step{0, 0};
	const auto integral = [&](uint32_t s) LAMBDA_ -> uint32_t {
		if (kFrom == FLAT)
			return s;
		const uint32_t k = s >> kShift;
		if (k != stepAt)
			step = stepOf<kFrom>(table, k), stepAt = k;
		return step.value * (s >> down) + (step.from << shiftFrom);
	};
	const uint32_t p = kGated ? v.pulseStart : 0u, atP = kGated ? integral(p) : 0u;
	const uint32_t cycle = (kFrom == FLAT ? 0u : chip::kInfo[table].sum << shiftFrom) - atP;
	const auto gated = [&](uint32_t s) LAMBDA_ -> uint32_t {
		if (kFrom == FLAT)
			return most(s, p);
		return kGated && s < p ? atP : integral(s);
	};
	const uint32_t scale = v.scale, increment = v.increment, synced = v.synced;
	const int32_t middle = v.middle;
	uint32_t m = *v.phase, s = syncedPhase(m, v.ratio16), last = gated(s);
	const bool single = v.ratio16 == kUnsynced;
	do {
		const uint32_t next = m + increment;
		uint32_t change;
		if (__builtin_expect(!single && next < m, 0)) {
			// Out to where the synced osc is when the note's osc starts its cycle, then from 0 to where it is now
			const uint64_t end = (uint64_t)v.ratio16 << 16, from = ((uint64_t)m * v.ratio16) >> 16, to = ((uint64_t)next * v.ratio16) >> 16;
			change = gated((uint32_t)end) - gated((uint32_t)from) + cycle * (uint32_t)((end >> 32) - (from >> 32));
			s = (uint32_t)to;
			last = gated(s);
			change += last - atP + cycle * (uint32_t)(to >> 32);
		}
		else {
			const uint32_t moved = s + (single ? increment : synced);
			if (moved < s)
				last -= cycle;
			s = moved;
			const uint32_t now = gated(s);
			change = now - last;
			last = now;
		}
		*y++ = (int32_t)(mulHighU(change << up, scale) << 1) - middle;
		m = next;
	} while (--n);
	*v.phase = m;
}
/// RING: the triangle, its top bit flipped where the note's osc is in its first half. Four points a sample, averaged
void renderRing(int32_t* y, int32_t n, const Part& v) {
	const uint32_t quarter = v.increment >> 2, step = v.increment - 3 * quarter;
	const bool single = v.ratio16 == kUnsynced;
	uint32_t at = *v.phase + (v.increment >> 3);
	*v.phase += v.increment * (uint32_t)n;
	do {
		int32_t sum = 0;
		for (int k = 0; k < 4; k++) {
			const uint32_t s = single ? at : syncedPhase(at, v.ratio16);
			sum += (((1 << 30) - absolute((int32_t)s)) >> 3) ^ ((int32_t)at >> 31);
			at += k < 3 ? quarter : step;
		}
		*y++ = sum;
	} while (--n);
}
/// BUZZ's SQSW: the envelope's saw where the SYNC osc's square is high. Four points a sample, averaged
void renderBuzz(int32_t* y, int32_t n, const Part& v, int table) {
	const uint32_t quarter = v.increment >> 2, p = v.pulseStart, ratio16 = v.ratio16;
	uint32_t point = *v.phase + (v.increment >> 3);
	*v.phase += v.increment * (uint32_t)n;
	const chip::TableInfo& t = chip::kInfo[table];
	const float gain = t.gain * 2.5f;
	const int32_t scale = (int32_t)(gain * (2.f / 4095.f) * 0.25f * k2p29), middle = (int32_t)(gain * (t.mean * 0.5f) * (2.f / 4095.f) * k2p29);
	const Step* const steps = chip::kSmall[table - T_SMALL];
	do {
		int32_t sum = 0;
		for (int j = 0; j < 4; j++, point += quarter)
			if (syncedPhase(point, ratio16) >= p)
				sum += (int32_t)steps[point >> 27].value;
		*y++ = sum * scale - middle;
	} while (--n);
}
/// One clock of a noise register, and whether its output is high (SID: its 12 bits)
template <int kKind> IN_ uint32_t clockNoise(uint32_t& reg) {
	if (kKind == N_SID) {
		reg = ((reg << 1) | (((reg >> 22) ^ (reg >> 17)) & 1u)) & 0x7FFFFFu;
		return (((reg >> 22) & 1u) << 11) | (((reg >> 20) & 1u) << 10) | (((reg >> 16) & 1u) << 9) | (((reg >> 13) & 1u) << 8)
		       | (((reg >> 11) & 1u) << 7) | (((reg >> 7) & 1u) << 6) | (((reg >> 4) & 1u) << 5) | (((reg >> 2) & 1u) << 4);
	}
	if (kKind == N_NES_SHORT) {
		reg = (reg >> 1) | (((reg ^ (reg >> 6)) & 1u) << 14);
		return ~reg & 1u;
	}
	if (kKind == N_GB_SHORT) {
		const uint32_t feedback = (reg ^ (reg >> 1)) & 1u;
		reg = (((reg >> 1) | (feedback << 14)) & ~0x40u) | (feedback << 6);
		const uint32_t high = ~reg & 1u;
		if (!reg)
			reg = 1; // stuck at zero it would stay silent
		return high;
	}
	if (kKind == N_AY) {
		reg = (reg >> 1) | (((reg ^ (reg >> 3)) & 1u) << 16);
		return reg & 1u;
	}
	reg = (reg >> 1) | (((reg ^ (reg >> 1)) & 1u) << 14);
	return ~reg & 1u;
}
/// A value held from one clock to the next, box filtered on the samples clocks fall in. clock(): the next value
template <class C> IN_ void runClocks(int32_t* y, int32_t n, int32_t& value, uint32_t& position, uint32_t clocks, uint32_t reciprocal, const C& clock) {
	constexpr uint32_t kClock = 1u << 28;
	if (clocks > 4 * kClock) { // faster than this, one new value a sample sounds the same
		do
			*y++ = value = clock();
		while (--n);
		return;
	}
	const Fraction fraction(clocks, reciprocal);
	do {
		position += clocks;
		int32_t out = value;
		while (position >= kClock) {
			position -= kClock;
			const int32_t next = clock();
			out += (int32_t)((uint32_t)mulHigh(next - value, (int32_t)fraction.of(position)) << 2);
			value = next;
		}
		*y++ = out;
	} while (--n);
}
/// syncRatio() in whole numbers. 1 = 2^28
uint32_t syncRatio28(int32_t sync) {
	constexpr uint32_t kPerStep = (uint32_t)(3. * 9007199254740992. / (double)kSyncFull); // 2^53
	const uint64_t octaves = (uint64_t)(uint32_t)held<int32_t>(sync, 0, (int32_t)kSyncFull) * kPerStep;
	const uint32_t whole = (uint32_t)(octaves >> 53), f = (uint32_t)(octaves >> 21);
	constexpr uint32_t a = (uint32_t)(0.9998124567 * 1073741824.), b = (uint32_t)(0.6968362422 * 1073741824.), c = (uint32_t)(0.2241283727 * 1073741824.),
	                   d = (uint32_t)(0.0790204128 * 1073741824.);
	return most(((a + mulHighU(b + mulHighU(c + mulHighU(d, f), f), f)) >> 2) << whole, kNoSync);
}
} // namespace

int32_t Chip::stepLevel(int32_t level) {
	if (level <= 1)
		return 0;
	const float x = (float)((int32_t)bitsOf((float)level) - 0x3f800000) * (4.f / 8388608.f); // log2, in quarters
	return (int32_t)held(pow2((float)(int32_t)(x + 0.5f) * 0.25f), 0.f, 2147483520.f);
}
void Chip::start(uint32_t at) {
	phase = at;
	lfsr = 0x7FFFF8u, poly17 = 0x1FFFFu, clockFrac = 0;
	plan.mode = 0;
	noiseValue = 2048;
	frameLeft = 0, pos4 = pos5 = pos9 = 0, step = 0, pokeyOut = 0;
}
IN_ uint32_t Chip::clockPoly(uint32_t kind) {
	const uint32_t d4 = plan.d4, d5 = plan.d5, d9 = plan.d9;
	pos4 = (uint16_t)(pos4 + d4 >= 15u ? pos4 + d4 - 15u : pos4 + d4);
	pos5 = (uint16_t)(pos5 + d5 >= 31u ? pos5 + d5 - 31u : pos5 + d5);
	pos9 = (uint16_t)(pos9 + d9 >= 511u ? pos9 + d9 - 511u : pos9 + d9);
	const uint32_t p17 = poly17;
	poly17 = (p17 >> 1) | (((p17 ^ (p17 >> 3)) & 1u) << 16);
	const uint32_t b4 = (chip::kPoly4 >> pos4) & 1u, b5 = (chip::kPoly5 >> pos5) & 1u, b9 = (chip::kPoly9[pos9 >> 5] >> (pos9 & 31u)) & 1u, b17 = poly17 & 1u;
	uint32_t o = pokeyOut;
	switch (kind) {
	case P_PURE: o ^= 1u; break;
	case P_5: o ^= b5; break;
	case P_4: o = b4; break;
	case P_54: o = b5 ? b4 : o; break;
	case P_9: o = b9; break;
	case P_17: o = b17; break;
	default: o = b5 ? b17 : o; break;
	}
	pokeyOut = (uint8_t)o;
	return o;
}
void Chip::renderNoise(int32_t* y, int32_t n) {
	const bool poly = plan.kind == K_POLY;
	const uint32_t kind = plan.param, clocks = plan.clocks, reciprocal = plan.reciprocal;
	phase += plan.synced * (uint32_t)n;
	const float gain = poly ? 0.7f : kNoises[kind].gain;
	const int32_t scale = (int32_t)(gain * (2.f / 4095.f) * k2p29), low = -(int32_t)(gain * k2p29), high = 4095 * scale + low;
	int32_t value = (int32_t)noiseValue * scale + low;
	if (poly)
		runClocks(y, n, value, clockFrac, clocks, reciprocal, [&]() LAMBDA_ { return clockPoly(kind) ? high : low; });
	else {
		uint32_t reg = lfsr & (kind == N_SID ? 0x7FFFFFu : kind == N_AY ? 0x1FFFFu : 0x7FFFu);
		if (!reg)
			reg = 1;
		if (kind == N_SID) {
			uint32_t bits = noiseValue;
			runClocks(y, n, value, clockFrac, clocks, reciprocal, [&]() LAMBDA_ { bits = clockNoise<N_SID>(reg); return (int32_t)bits * scale + low; });
			noiseValue = (uint16_t)bits;
			lfsr = reg;
			return;
		}
		runClocks(y, n, value, clockFrac, clocks, reciprocal, [&]() LAMBDA_ {
			return (kind == N_NES_SHORT ? clockNoise<N_NES_SHORT>(reg) : kind == N_GB_SHORT ? clockNoise<N_GB_SHORT>(reg) : kind == N_AY ? clockNoise<N_AY>(reg) : clockNoise<N_NES_LONG>(reg)) ? high : low;
		});
		lfsr = reg;
	}
	noiseValue = value == high ? 4095 : value == low ? 0 : noiseValue; // (it's neither until the first clock)
}
/// All that doesn't follow the pitch
void Chip::planWave(const Settings& s, uint32_t mode) {
	const uint32_t newMode = mode ^ plan.mode, newWave = newMode | (uint32_t)(s.waveIndex ^ plan.waveIndex);
	if (newMode | (uint32_t)(s.sync ^ plan.sync)) {
		plan.sync = s.sync;
		plan.wantedRatio = s.sync <= 0 ? kNoSync : syncRatio28(s.sync);
	}
	if (!(newWave | (s.pulseWidth ^ plan.pulseWidth)))
		return;
	const uint32_t model = mode & 0xFFu, at = (mode >> 16) & 0xFFu;
	const MacroDef& macro = kMacro[(mode >> 8) & 0xFFu];
	if (newMode) {
		plan.mode = mode;
		plan.transpose = macro.semitones[at] ? pow2((float)macro.semitones[at] * (1.f / 12.f)) : 1.f;
	}
	if (newWave) {
		plan.waveIndex = s.waveIndex;
		const ModelDef& def = kModels[model];
		const float x = held(((float)s.waveIndex + 1073741824.f) * (1.f / 2147483648.f), 0.f, 1.f);
		const WaveDef& wave = def.waves[(macro.noise >> at) & 1u ? def.noise : least((int32_t)(x * (float)def.count), def.count - 1)];
		plan.kind = wave.kind, plan.param = wave.param;
	}
	plan.pulseWidth = s.pulseWidth;
	const uint32_t p = plan.pulseStart = pulseStart(s.pulseWidth, model == STEP);
	if (plan.kind == K_PULSE)
		plan.middle = (int32_t)((0u - p) >> 2);
	else if (plan.kind == K_TABLE || plan.kind == K_GATED) {
		const chip::TableInfo& t = chip::kInfo[plan.param];
		float mean = t.mean;
		if (plan.kind == K_GATED) { // what's left of the wave from P on
			const Step to = stepOf<SID>(plan.param, p >> 20);
			mean = ((float)t.sum - ((float)to.value * (float)p * (1.f / 1048576.f) + (float)(int32_t)to.from)) * (1.f / 4096.f);
		}
		plan.middle = (int32_t)(t.gain * mean * (2.f / 4095.f) * k2p29);
	}
}
/// What does
void Chip::planPitch(uint32_t phaseIncrement) {
	constexpr uint32_t kMaxIncrement = 2104533975u; // 0.49 of the sample rate
	plan.phaseIncrement = phaseIncrement;
	uint32_t increment = held<uint32_t>(phaseIncrement, 1u, kMaxIncrement);
	if (plan.transpose != 1.f)
		increment = (uint32_t)held((float)increment * plan.transpose, 1.f, (float)kMaxIncrement);
	uint32_t ratio16 = kUnsynced, synced = increment, clocked = increment, ratio28 = plan.wantedRatio;
	if (ratio28 != kNoSync) {
		if (increment > (kMaxIncrement >> 3) && (((uint64_t)increment * ratio28) >> 28) > kMaxIncrement) // held under Nyquist
			ratio28 = most(kNoSync, (uint32_t)((float)kMaxIncrement * 268435456.f / (float)increment));
		clocked = (uint32_t)(((uint64_t)increment * ratio28) >> 28);
		if (ratio28 >= 268972327u) { // 1.002
			ratio16 = ratio28 >> 12;
			synced = (uint32_t)(((uint64_t)increment * ratio16) >> 16);
		}
	}
	plan.increment = increment, plan.synced = synced, plan.ratio16 = ratio16;
	if (plan.kind == K_NOISE || plan.kind == K_POLY) {
		const uint64_t clocks = ((uint64_t)clocked * (plan.kind == K_POLY ? 2u : kNoises[plan.param].clocks)) >> 4;
		plan.clocks = (uint32_t)held<uint64_t>(clocks, 1u, 5u << 28);
		plan.reciprocal = reciprocalOf(plan.clocks);
		if (plan.kind == K_POLY) { // the chip clock's cycles between two edges, as each counter sees them
			const uint32_t cycles = (uint32_t)(1789773.f * 0.5f * 4294967296.f / 44100.f / (float)most<uint32_t>(clocked, 100u));
			plan.d4 = (uint16_t)(cycles % 15u), plan.d5 = (uint16_t)(cycles % 31u), plan.d9 = (uint16_t)(cycles % 511u);
		}
		return;
	}
	if ((plan.kind == K_TABLE && plan.param == T_SID_SAW) || (ratio16 == kUnsynced && (plan.kind == K_PULSE || (plan.kind == K_TABLE && plan.param == T_SID_TRI))))
		plan.reciprocal = reciprocalOf(synced);
	else if (plan.kind == K_PULSE)
		plan.scale = reciprocalOf(synced) >> 1;
	else if (plan.kind == K_TABLE || plan.kind == K_GATED) {
		const float change = (float)((synced >> phaseDown(synced)) << changeUp(synced)) * 4095.f;
		plan.scale = (uint32_t)(chip::kInfo[plan.param].gain * 2305843009213693952.f / change);
	}
}
void Chip::render(int32_t* y, int32_t left, const Settings& s) {
	const uint32_t model = least<uint32_t>(s.model, MODELS - 1), number = least<uint32_t>(s.macro, kMacros - 1);
	const MacroDef& macro = kMacro[number];
	const uint16_t frame = chip::kFrames[least<int32_t>(s.speed, kMaxSpeed)];
	if (!frameLeft || frameLeft > frame)
		frameLeft = frame;
	while (left > 0) {
		const int32_t n = least(left, (int32_t)frameLeft);
		const uint32_t mode = model | number << 8 | least<uint32_t>(step, macro.length - 1u) << 16 | 0x80000000u;
		const uint32_t moved = (mode ^ plan.mode) | (s.pulseWidth ^ plan.pulseWidth) | (uint32_t)(s.waveIndex ^ plan.waveIndex) | (uint32_t)(s.sync ^ plan.sync);
		if (moved)
			planWave(s, mode);
		if (moved | (s.increment ^ plan.phaseIncrement))
			planPitch(s.increment);
		const Part v{&phase, plan.increment, plan.synced, plan.ratio16, plan.pulseStart, plan.reciprocal, plan.scale, plan.middle};
		const bool synced = plan.ratio16 != kUnsynced;
		switch (plan.kind) {
		case K_TABLE:
			if (plan.param == T_SID_SAW)
				synced ? renderSyncedSaw(y, n, v) : renderSaw(y, n, v);
			else if (plan.param == T_SID_TRI)
				synced ? renderIntegral<TRI, false>(y, n, v, T_SID_TRI) : renderTriangle(y, n, v);
			else if (plan.param < T_SMALL)
				renderIntegral<SID, false>(y, n, v, plan.param);
			else
				renderIntegral<SMALL, false>(y, n, v, plan.param);
			break;
		case K_GATED: renderIntegral<SID, true>(y, n, v, plan.param); break;
		case K_PULSE: synced ? renderIntegral<FLAT, true>(y, n, v, 0) : renderPulse(y, n, v); break;
		case K_RING: renderRing(y, n, v); break;
		case K_BUZZ: renderBuzz(y, n, v, plan.param); break;
		default: renderNoise(y, n); break;
		}
		y += n, left -= n;
		frameLeft = (uint16_t)(frameLeft - n);
		if (!frameLeft) {
			frameLeft = frame;
			if (step + 1 < macro.length)
				step++;
			else if (macro.loop < macro.length)
				step = macro.loop;
		}
	}
}
} // namespace fm1
