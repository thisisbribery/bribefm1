// SPDX-License-Identifier: GPL-3.0-only
#include "saws.h"
namespace fm1 {
namespace {
constexpr float kOffsets[kMaxSaws] = {0.f, -0.236f, 0.214f, -0.471f, 0.441f, -0.741f, 0.709f, -1.f, 0.966f};
constexpr uint8_t kGroup[kMaxSaws] = {0, 1, 2, 2, 1, 1, 2, 2, 1};
constexpr float kTwoTo31 = 2147483648.f, kShiftFull = 2.f * 5931642.f;
inline float clampf(float x, float a, float b) { return x < a ? a : x > b ? b : x; }
float pow2(float p) {
	p = clampf(p, -126.f, 126.f);
	int32_t whole = (int32_t)p; whole -= p < (float)whole;
	const float f = p - (float)whole; union { uint32_t u; float f; } scale{(uint32_t)(whole + 127) << 23};
	return scale.f * (((0.0790204128f * f + 0.2241283727f) * f + 0.6968362422f) * f + 0.9998124567f);
}
/// Where a stack's sum starts, its slope, and what each sample's step has on top, for one side
struct Sum { float at = 0, slope = 0; float d[65 + 1]; };
constexpr float kUnit = 1.f / kTwoTo31;

/// A saw's wraps from sample `from` (its phase, 0 at the wrap, is q there) up to `to`, into the sums. Returns q at `to`
[[gnu::always_inline]] inline uint32_t wraps(uint32_t q, uint32_t inc, float inverse, int from, int to, float l, float r, Sum& a, Sum* b) {
	int i = from;
	const int64_t span = (int64_t)(uint32_t)inc * (uint32_t)(to - from);
	if (span + q < (1ll << 32)) return q + (uint32_t)span;
	for (;;) {
		int k = (int)((float)(~q) * inverse); // samples before the one it wraps on
		if (k > to - i) return q + inc * (uint32_t)(to - i);
		uint32_t next = q + inc * (uint32_t)(k + 1);
		if (next >= inc) { // the division was one out, either way
			if ((uint32_t)(next - inc) < inc && k > 0) k--, next -= inc; else k++, next += inc;
		}
		i += k + 1;
		if (i > to) return next - inc * (uint32_t)(i - to);
		const float f = (float)next * inverse * 2.f; // of the 2 it drops (2^32 as kUnit has it), what it's dropped by now
		a.d[i] -= l * f, a.d[i + 1] -= l * (2.f - f);
		if (b) b->d[i] -= r * f, b->d[i + 1] -= r * (2.f - f);
		q = next;
	}
}
/// One saw, free running, into the sums at gains l and r. start: its phase before the first sample
void saw(uint32_t start, uint32_t inc, float inverse, int n, float l, float r, Sum& a, Sum* b) {
	const float first = ((float)(int32_t)start - 0.5f * (float)inc) * kUnit, slope = (float)inc * kUnit;
	a.at += l * first, a.slope += l * slope;
	if (b) b->at += r * first, b->slope += r * slope;
	wraps(start + 0x80000000u, inc, inverse, 0, n, l, r, a, b);
}
/// One saw synced to a master at start / inc, ratio (16.16) times as fast; half: half a cycle on (SHAPE)
void synced(uint32_t start, uint32_t inc, float inverse, uint32_t ratio, uint32_t half, int n, float l, float r, Sum& a, Sum* b) {
	const uint32_t slave = (uint32_t)(((uint64_t)inc * ratio) >> 16);
	const float slaveInverse = 1.f / (float)slave, halfStep = 0.5f * (float)slave * kUnit;
	uint32_t m = start + 0x80000000u, q = (uint32_t)(((uint64_t)m * ratio) >> 16) + half; // (0 at the bottom of the ramp)
	const float first = (float)(int32_t)(q + 0x80000000u) * kUnit - halfStep, slope = (float)slave * kUnit;
	a.at += l * first, a.slope += l * slope;
	if (b) b->at += r * first, b->slope += r * slope;
	int i = 0;
	while (i < n) {
		int k = (int)((float)(~m) * inverse), at = n + 1; uint32_t next = 0;
		if (k <= n - i) {
			next = m + inc * (uint32_t)(k + 1);
			if (next >= inc) { if ((uint32_t)(next - inc) < inc && k > 0) k--, next -= inc; else k++, next += inc; }
			at = i + k + 1;
		}
		if (at > n) { wraps(q, slave, slaveInverse, i, n, l, r, a, b); break; }
		q = wraps(q, slave, slaveInverse, i, at - 1, l, r, a, b);
		// The restart: the plain ramp there, then the line again
		const uint32_t fresh = (uint32_t)(((uint64_t)next * ratio) >> 16) + half;
		const float jump = ((float)(int32_t)(fresh + 0x80000000u) - (float)(int32_t)(q + 0x80000000u)) * kUnit - slope; // the line's, past its own step
		a.d[at] += l * (jump + halfStep), a.d[at + 1] -= l * halfStep;
		if (b) b->d[at] += r * (jump + halfStep), b->d[at + 1] -= r * halfStep;
		q = fresh, m = next, i = at;
	}
}
uint32_t randomState = 0x9E3779B9u;
uint32_t nextRandom() { uint32_t x = randomState; x ^= x << 13, x ^= x >> 17, x ^= x << 5; return randomState = x; }
} // namespace

void Saws::start(uint32_t retrig) {
	const bool anywhere = retrig == 0xFFFFFFFFu;
	for (uint32_t& p : phase) p = anywhere ? nextRandom() : retrig;
	subPhase = anywhere ? nextRandom() : retrig, saws_ = 0;
}
void Saws::render(float* outL, float* outR, int numSamples, const SawSettings& s, int32_t amplitude, int32_t step) {
	const int saws = s.density < 1 ? 1 : s.density > kMaxSaws ? kMaxSaws : s.density;
	if (saws_ != saws || wave_ != s.waveIndex) {
		const float x = clampf(((float)s.waveIndex + 1073741824.f) * kUnit, 0.f, 1.f), x2 = x * x, x8 = (x2 * x2) * (x2 * x2);
		const float semitones = 2.f * x * (0.3f + 0.7f * x2) + 10.f * x8;
		for (int k = 0; k < saws; k++) pitch_[k] = pow2(kOffsets[k] * semitones * (1.f / 12.f));
		weight_ = 1.f / std::sqrt((float)saws), saws_ = saws, wave_ = s.waveIndex;
	}
	if (shift_ != s.shift) ratio_ = pow2(3.f * clampf((float)s.shift * (1.f / kShiftFull), 0.f, 1.f)), shift_ = s.shift;
	if (width_ != s.width) { const float w = (float)s.width / 50.f; near_ = std::sqrt(1.f + w), far_ = std::sqrt(1.f - w), width_ = s.width; }
	float shape = (float)(int32_t)s.pulseWidth * kUnit; shape = shape < 0 ? -shape : shape; if (shape < 1.f / 1024.f) shape = 0.f;
	const bool shifting = ratio_ > 1.002f, stereo = outR && s.width > 0;
	const float wl = stereo ? weight_ * s.left : weight_, wr = weight_ * s.right;
	const float gl[3] = {wl, wl * near_, wl * far_}, gr[3] = {wr, wr * far_, wr * near_};
	const uint32_t subInc = s.phaseIncrement >> 1; const float subGain = (float)s.subLevel / 50.f; const float subL = stereo ? subGain * s.left : subGain, subR = subGain * s.right;
	const bool sub = subGain > 0.f && subInc != 0 && subInc < 0x80000000u;
	float amp = (float)amplitude * 0.5f; const float ampStep = (float)step * 0.5f, pl = s.left, pr = s.right;
	for (int done = 0; done < numSamples; done += 64) {
		const int n = numSamples - done < 64 ? numSamples - done : 64;
		Sum sum[2]; Sum* const b = stereo ? &sum[1] : nullptr;
		for (int c = 0; c < 1 + stereo; c++) for (int i = 0; i < n + 2; i++) sum[c].d[i] = 0.f;
		for (int k = 0; k < saws; k++) {
			const float f = (float)s.phaseIncrement * pitch_[k];
			if (f < 1.f || f >= kTwoTo31) continue;
			const uint32_t inc = (uint32_t)f; const float inverse = 1.f / (float)inc; const int g = stereo ? kGroup[k] : 0;
			if (shifting) {
				const float most = 0.999f * kTwoTo31 / f; const uint32_t ratio = (uint32_t)((ratio_ < most ? ratio_ : most) * 65536.f);
				synced(phase[k], inc, inverse, ratio, 0, n, gl[g], gr[g], sum[0], b);
				if (shape > 0.f) synced(phase[k], inc, inverse, ratio, 0x80000000u, n, -shape * gl[g], -shape * gr[g], sum[0], b);
			}
			else {
				saw(phase[k], inc, inverse, n, gl[g], gr[g], sum[0], b);
				if (shape > 0.f) saw(phase[k] + 0x80000000u, inc, inverse, n, -shape * gl[g], -shape * gr[g], sum[0], b);
			}
			phase[k] += inc * (uint32_t)n;
		}
		if (sub) {
			const float inverse = 1.f / (float)subInc;
			saw(subPhase, subInc, inverse, n, subL, subR, sum[0], b);
			if (s.subSquare) saw(subPhase + 0x80000000u, subInc, inverse, n, -subL, -subR, sum[0], b);
			subPhase += subInc * (uint32_t)n;
		}
		float l = sum[0].at, a = amp; const float slope = sum[0].slope;
		if (stereo) {
			float r = sum[1].at; const float slopeR = sum[1].slope;
			for (int i = 0; i < n; i++) {
				a += ampStep, l += slope + sum[0].d[i + 1], r += slopeR + sum[1].d[i + 1];
				outL[done + i] += l * a, outR[done + i] += r * a;
			}
		}
		else if (outR) for (int i = 0; i < n; i++) { a += ampStep, l += slope + sum[0].d[i + 1]; const float v = l * a; outL[done + i] += v * pl, outR[done + i] += v * pr; }
		else for (int i = 0; i < n; i++) a += ampStep, l += slope + sum[0].d[i + 1], outL[done + i] += l * a;
		amp = a;
	}
}
} // namespace fm1
