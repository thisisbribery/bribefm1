/*
 * The TIA and IIA engines (DXIA and DIIA on the Deluge), from the XIA engine set for the Model:Cycles. See xia.h.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The arithmetic is the original's, step for step: 32-bit wrapping integer maths, and the ColdFire EMAC's signed
 * fractional multiply (mul()) wherever the original used it. Keep it that way: the tests compare every sample and every
 * word of state with the original.
 *
 */

#include "dsp/drum_synth/xia.h"
#include <algorithm>
#include <limits>

extern "C" {
extern const int32_t xiaRatioFm[8 * 129];
extern const int32_t xiaRatioAdditive[6 * 129];
extern const int32_t xiaAttackStep[64];
extern const int16_t xiaDecayCurve[129];
extern const int32_t xiaDecayCoef[960];
extern const int32_t xiaPitchExp[768];
extern const int16_t xiaSine[1024];
}

namespace deluge::dsp::drum_synth::xia {

namespace {

constexpr int32_t kMax = std::numeric_limits<int32_t>::max();
constexpr int32_t kKnobMax = 0x7F00;
/// A voice is done once its envelope is 60 dB down (q31)
constexpr int32_t kEndEnvelope = 0x200000;
constexpr int32_t kPitchMax = 0x870000;

/// The EMAC's signed fractional multiply-accumulate into a clear accumulator, then read with saturation
int32_t mul(int32_t a, int32_t b) {
	const int64_t p = (static_cast<int64_t>(a) * b) >> 31;
	return static_cast<int32_t>(std::clamp<int64_t>(p, std::numeric_limits<int32_t>::min(), kMax));
}

int32_t sine(uint32_t phase) {
	return xiaSine[phase >> 22];
}

/// 32-bit wrapping multiply, as the ColdFire's muls.l
uint32_t wrap(int32_t a, int32_t b) {
	return static_cast<uint32_t>(a) * static_cast<uint32_t>(b);
}

/// 32-bit wrapping add and subtract
int32_t add(int32_t a, int32_t b) {
	return static_cast<int32_t>(static_cast<uint32_t>(a) + static_cast<uint32_t>(b));
}

int32_t sub(int32_t a, int32_t b) {
	return static_cast<int32_t>(static_cast<uint32_t>(a) - static_cast<uint32_t>(b));
}

uint32_t increment(int32_t pitch);

} // namespace

uint32_t phaseIncrement(int32_t pitch) {
	return increment(pitch);
}

namespace {

/// 32-bit phase increment at 48 kHz for a pitch in 16.16 semitones
uint32_t increment(int32_t pitch) {
	if (pitch > kPitchMax) {
		pitch = kPitchMax;
	}
	uint32_t index = 0;
	uint32_t octave = 0;
	if (pitch >= 0) {
		index = static_cast<uint32_t>(pitch) >> 10;
		octave = index / 768;
		index %= 768;
	}
	const uint64_t p = static_cast<uint64_t>(static_cast<uint32_t>(xiaPitchExp[index])) * 0xB29A61Au;
	return static_cast<uint32_t>(p >> (38 - octave));
}

/// Index into xiaDecayCoef for a decay setting, interpolating xiaDecayCurve
int32_t decayIndex(int32_t decay) {
	if (decay < 0) {
		return xiaDecayCurve[0];
	}
	if (decay > 0x7FFF) {
		decay = 0x7FFF;
	}
	const int32_t i = decay >> 8;
	const int32_t a = xiaDecayCurve[i];
	return ((static_cast<int32_t>(decay & 0xFF) * 0x80 * (xiaDecayCurve[i + 1] - a)) >> 15) + a;
}

int32_t decayCoefficient(int32_t index) {
	return xiaDecayCoef[std::clamp<int32_t>(index, 0, 959)];
}

/// TIA's Freq knob: an offset in 16.16 semitones, gentle near the centre and +-24 at the ends
int32_t tiaFreqOffset(int32_t v) {
	if (v > kKnobMax) {
		return 0x180000;
	}
	if (v >= 0x4000) {
		const int32_t d = v - 0x4000;
		const int32_t s = d / 21;
		if (d <= 0x1514) {
			return s * s * 4;
		}
		if (d <= 0x2A14) {
			return (s - 0x100) * 0x800 + 0x40000;
		}
		return (s - 0x200) * 0xC00 + 0xC0000;
	}
	const int32_t s = (0x4000 - std::max<int32_t>(v, 0)) / 21;
	if (v < 0xEC) {
		return -0x180000;
	}
	if (v < 0x15EC) {
		return -((s - 0x200) * 0xC00 + 0xC0000);
	}
	if (v < 0x2AEC) {
		return -((s - 0x100) * 0x800 + 0x40000);
	}
	return -(s * s * 4);
}

constexpr float kOne = 1.f / 2147483648.f;

[[gnu::always_inline]] inline float within(float x, float most) {
	return __builtin_fmaxf(__builtin_fminf(x, most), -most);
}
template <typename F>
[[gnu::always_inline]] inline void inFours(F one) {
	for (int32_t left = kBlockSize / 4; left > 0; left--) {
		one();
		one();
		one();
		one();
	}
}
/// Whether two lots of settings are the same
template <class T>
bool same(const T& a, const T& b) {
	const auto* x = reinterpret_cast<const int32_t*>(&a);
	const auto* y = reinterpret_cast<const int32_t*>(&b);
	int32_t apart = 0;
	for (uint32_t i = 0; i < sizeof(T) / 4; i += 2) {
		apart |= (x[i] ^ y[i]) | (x[i + 1] ^ y[i + 1]);
	}
	return apart == 0;
}
static_assert(sizeof(TiaSettings) % 8 == 0 && sizeof(IiaSettings) % 8 == 0, "same() takes them two at a time");

/// The output stage both engines share: the drive folder and its saturator, then the level and Punch
Finish finishFor(int32_t drive, bool punch, int32_t hard) {
	Finish p{};
	p.saturate = static_cast<float>(hard) * (kOne / 256.f);
	p.hard = hard;
	p.limit = (hard != 0) ? 0x60000000 / hard : 0;
	p.punch = punch;
	if (drive <= 0xFD) {
		return p;
	}
	const int32_t d = std::min<int32_t>(drive, kKnobMax) / 0xFE;
	float mix = 0.f;
	if (drive < 0x5F40) {
		p.foldGain = (static_cast<int16_t>(d * d) * 0x3C00) / 0x2400 + 0x400;
	}
	else {
		p.foldGain = 0x4000;
		mix = (drive > 0x7EFF) ? 1.f : static_cast<float>(d - 0x60) * (0x4000000 * kOne);
	}
	// Folded, a sample goes mix of the way to 3/8 of its sign, less that much again
	p.foldKeep = (1.f - mix) * kOne;
	p.foldDrop = 0.75f * mix;
	p.foldBy = static_cast<float>(p.foldGain) * 131072.f;
	return p;
}

/// mul() where nothing can go over
[[gnu::always_inline]] inline int32_t times(int32_t a, int32_t b) {
	return static_cast<int32_t>((static_cast<int64_t>(a) * b) >> 31);
}

/// One pass from the oscillators' whole numbers to the voice's samples. kSaturate: 0 no, 1 in floats, 2 in the
/// original's own numbers, for a folder that jumps where it turns over: a clipped top lands right on that, and its last
/// bit says which side it comes out on
template <int kSaturate, bool kFold, bool kPunch>
[[gnu::noinline]] void finish(const Finish& p, const int32_t* __restrict in, float gain, float gainEnd,
                              float* __restrict out) {
	gain *= kFull;
	const float step = (gainEnd * kFull - gain) * (1.f / kBlockSize);
	const float saturate = p.saturate;
	const int32_t foldGain = p.foldGain;
	const float foldKeep = p.foldKeep;
	const float foldDrop = p.foldDrop;
	const float foldBy = p.foldBy;
	const int32_t hard = p.hard;
	const int32_t limit = p.limit;
	if (!kSaturate && !kFold) {
		gain *= kOne;
	}
	const float stepBy = (!kSaturate && !kFold) ? step * kOne : step;
	inFours([&]() __attribute__((always_inline)) {
		int32_t whole = *in++;
		float y;
		if (kSaturate == 2) {
			const int32_t x = std::max(std::min(whole >> 8, limit + 1), -limit - 2);
			const int32_t in4 = std::max(std::min((((whole & 0xFF) * hard) >> 8) + x * hard, 0x60000000), -0x60000000) >> 2;
			const int32_t cube = times(times(in4, in4) << 3, in4);
			whole = (in4 - times(cube * 8, 0x12F684BD)) * 4;
		}
		else if (kSaturate == 1) {
			// x - x^3 / 3-ish, harder as Weight rises and Alloy falls
			y = within(static_cast<float>(whole) * saturate, 0.75f);
			y -= y * y * y * (16.f / 27.f);
		}
		else if (!kFold) {
			y = static_cast<float>(whole);
		}
		if (kFold) {
			// Triangle fold: wrap the scaled signal and mirror every other half
			const uint32_t scaled = (kSaturate == 1) ? static_cast<uint32_t>(static_cast<int32_t>(y * foldBy)) << 4
			                                  : wrap(foldGain, whole >> 10);
			uint32_t u = scaled + 0x40000000u;
			u ^= static_cast<uint32_t>(static_cast<int32_t>(u) >> 31);
			const int32_t f = static_cast<int32_t>(u - 0x40000000u);
			y = static_cast<float>(f) * foldKeep;
			if (f < 0) {
				y -= foldDrop;
			}
		}
		y *= gain;
		gain += stepBy;
		if (kPunch) {
			y = within(y, 0.375f * kFull);
			y *= 2.f - (4.7407407f / (kFull * kFull)) * y * y;
		}
		*out++ = y;
	});
}

void finish(const Finish& p, const int32_t* in, int32_t gain, int32_t gainEnd, float* out) {
	const float from = static_cast<float>(gain) * kOne;
	const float to = static_cast<float>(gainEnd) * kOne;
	const bool fold = p.foldGain != 0;
	if (p.saturate != 0.f) {
		if (fold && p.foldDrop != 0.f) {
			(p.punch ? finish<2, true, true> : finish<2, true, false>)(p, in, from, to, out);
		}
		else if (fold) {
			(p.punch ? finish<1, true, true> : finish<1, true, false>)(p, in, from, to, out);
		}
		else {
			(p.punch ? finish<1, false, true> : finish<1, false, false>)(p, in, from, to, out);
		}
	}
	else if (fold) {
		(p.punch ? finish<0, true, true> : finish<0, true, false>)(p, in, from, to, out);
	}
	else {
		(p.punch ? finish<0, false, true> : finish<0, false, false>)(p, in, from, to, out);
	}
}

} // namespace

// TIA -----------------------------------------------------------------------------------------------------------------

void reset(TiaState& s) {
	s = TiaState{};
	s.declick = kMax;
}

namespace {

[[gnu::noinline]] void make(TiaMade& m, const TiaSettings& t) {
	m.from = t;
	m.known = true;
	const int32_t variant = (static_cast<uint32_t>(t.variant) > 2) ? 0 : t.variant;
	m.fall = decayCoefficient(decayIndex(t.decay) + (t.punch ? 0x20 : 0));
	for (int32_t i = 0; i < 3; i++) {
		m.inc[i] = increment(t.pitch + tiaFreqOffset(t.freq[i]));
	}
	m.inc[3] = increment(t.pitch);
	int32_t level[3];
	for (int32_t i = 0; i < 3; i++) {
		const int32_t x = std::clamp<int32_t>(t.blendex[i], 0, 0x7FFF);
		level[i] = 0x7FFF - x;
		m.depth[i] = static_cast<int32_t>((static_cast<int64_t>(x) * 0x26666) >> 15);
	}
	const int32_t sum = level[0] + level[1] + level[2] + ((variant == 2) ? 0 : 0x7FFF);
	const int32_t divisor = std::max<int32_t>(sum, 0x2000);
	m.level[3] = (variant == 2) ? 0 : static_cast<int16_t>(0x3FFF0001 / divisor);
	for (int32_t i = 0; i < 3; i++) {
		m.level[i] = static_cast<int16_t>((level[i] * 0x7FFF) / divisor);
	}
	m.finish = finishFor(t.drive, t.punch != 0, 0);
}

} // namespace

void render(TiaState& s, const TiaSettings& t, bool trigger, bool fadeOut, float* out) {
	const int32_t variant = (static_cast<uint32_t>(t.variant) > 2) ? 0 : t.variant;

	if (trigger) {
		std::fill(s.phase, s.phase + 4, 0);
		s.feedback = 0;
		s.envelope = kMax;
		s.declick = kMax;
		s.active = 1;
		s.held = t.gate;
		if (t.gate && t.release && !fadeOut) {
			s.held = 0;
		}
	}
	else {
		if (!t.gate || (t.release && !fadeOut)) {
			s.held = 0;
		}
		if (!s.active) {
			std::fill(out, out + kBlockSize, 0.f);
			return;
		}
	}

	if (!s.made.known || !same(s.made.from, t)) {
		make(s.made, t);
	}
	const TiaMade& m = s.made;

	// Amp envelope: one exponential step per block
	const int32_t envelope = s.envelope;
	int32_t newEnvelope = envelope;
	if (!s.held && t.decay < kKnobMax) {
		newEnvelope = mul(envelope, m.fall);
	}
	s.envelope = newEnvelope;
	const int32_t declick = s.declick;
	const int32_t newDeclick = fadeOut ? 0 : kMax;
	s.declick = newDeclick;

	int32_t buffer[kBlockSize];
	int32_t* to = buffer;
	uint32_t p0 = s.phase[0], p1 = s.phase[1], p2 = s.phase[2], pc = s.phase[3];
	const uint32_t i0 = m.inc[0], i1 = m.inc[1], i2 = m.inc[2], ic = m.inc[3];
	const int32_t l0 = m.level[0], l1 = m.level[1], l2 = m.level[2], lc = m.level[3];
	const int32_t d0 = m.depth[0], d1 = m.depth[1], d2 = m.depth[2];
	switch (variant) {
	case 0:
		inFours([&]() __attribute__((always_inline)) {
			p0 += i0;
			p1 += i1;
			p2 += i2;
			pc += ic;
			const int32_t a = sine(p0);
			uint32_t pm = pc + wrap(d0, a);
			uint32_t sum = wrap(a, l0);
			const int32_t b = sine(p1);
			pm += wrap(d1, b);
			sum += wrap(b, l1);
			const int32_t c = sine(p2);
			pm += wrap(d2, c);
			sum += wrap(c, l2);
			*to++ = static_cast<int32_t>(sum + wrap(sine(pm), lc));
		});
		break;
	case 1:
		inFours([&]() __attribute__((always_inline)) {
			p0 += i0;
			p1 += i1;
			p2 += i2;
			pc += ic;
			const int32_t a = sine(p0);
			uint32_t sum = wrap(a, l0);
			const int32_t b = sine(p1 + wrap(d0, a));
			sum += wrap(b, l1);
			const int32_t c = sine(p2 + wrap(d1, b));
			sum += wrap(c, l2);
			*to++ = static_cast<int32_t>(sum + wrap(sine(pc + wrap(d2, c)), lc));
		});
		break;
	default: {
		int32_t c = s.feedback;
		inFours([&]() __attribute__((always_inline)) {
			p0 += i0;
			p1 += i1;
			p2 += i2;
			const int32_t a = sine(p0 + wrap(d2, c));
			uint32_t sum = wrap(a, l0);
			const int32_t b = sine(p1 + wrap(d0, a));
			sum += wrap(b, l1);
			c = sine(p2 + wrap(d1, b));
			*to++ = static_cast<int32_t>(sum + wrap(c, l2));
		});
		s.feedback = c;
		pc += ic * static_cast<uint32_t>(kBlockSize);
		break;
	}
	}
	s.phase[0] = p0;
	s.phase[1] = p1;
	s.phase[2] = p2;
	s.phase[3] = pc;

	finish(m.finish, buffer, mul(envelope, declick), mul(newEnvelope, newDeclick), out);

	if (t.decay < kKnobMax && s.envelope < kEndEnvelope && !trigger && !s.held) {
		s.active = 0;
	}
}

// IIA -----------------------------------------------------------------------------------------------------------------

namespace {

/// A partial's ratio to the note, 16.16, interpolated across Weight
int32_t partialRatio(const int32_t* row, int32_t weightFraction) {
	const int32_t r0 = row[0];
	return static_cast<int32_t>((static_cast<int64_t>(row[1] - r0) * weightFraction) >> 15) + r0;
}

/// IIA's shape morph across its three regions: sine to triangle, triangle to square, square to saw. Values are q15.
enum Shape { SINE, TO_TRIANGLE, TO_SQUARE, TO_SAW };

template <int kShape>
[[gnu::always_inline]] inline int32_t shapeAt(uint32_t phase, int32_t morph) {
	if (kShape == SINE) {
		return sine(phase);
	}
	if (kShape == TO_SAW) {
		const int32_t sign = static_cast<int32_t>(phase) >> 31;
		const int32_t square = (0x7FFF ^ sign) - sign;
		return square + ((morph * ((static_cast<int32_t>(phase) >> 16) - square)) >> 15);
	}
	uint32_t u = phase + 0x40000000u;
	u ^= static_cast<uint32_t>(static_cast<int32_t>(u) >> 31);
	const int32_t tri = static_cast<int32_t>(u >> 15) - 0x8000;
	if (kShape == TO_TRIANGLE) {
		const int32_t s = sine(phase);
		return s + ((morph * (tri - s)) >> 15);
	}
	const int32_t sign = static_cast<int32_t>(phase) >> 31;
	return tri + ((morph * (((0x7FFF ^ sign) - sign) - tri)) >> 15);
}

/// The additive variants' partials, those that sound first
struct Partials {
	uint32_t phase[6], inc[6];
	int32_t gain[6];
	int32_t count;
};
/// Three sines at a time (their loop has the registers for three)
template <bool kFirst>
[[gnu::noinline]] void threeSines(const Partials& p, int32_t at, int32_t* __restrict to) {
	uint32_t a = p.phase[at], b = p.phase[at + 1], c = p.phase[at + 2];
	const uint32_t ia = p.inc[at], ib = p.inc[at + 1], ic = p.inc[at + 2];
	const int32_t ga = p.gain[at], gb = p.gain[at + 1], gc = p.gain[at + 2];
	inFours([&]() __attribute__((always_inline)) {
		a += ia;
		b += ib;
		c += ic;
		const int32_t sum = sine(a) * ga + sine(b) * gb + sine(c) * gc;
		*to = kFirst ? sum : *to + sum;
		to++;
	});
}
template <int kShape, bool kFirst>
[[gnu::noinline]] void twoShaped(const Partials& p, int32_t at, int32_t morph, int32_t* __restrict to) {
	uint32_t a = p.phase[at], b = p.phase[at + 1];
	const uint32_t ia = p.inc[at], ib = p.inc[at + 1];
	const int32_t ga = p.gain[at], gb = p.gain[at + 1];
	for (int32_t i = kBlockSize / 2; i > 0; i--) {
		a += ia;
		b += ib;
		int32_t sum = shapeAt<kShape>(a, morph) * ga + shapeAt<kShape>(b, morph) * gb;
		*to = kFirst ? sum : *to + sum;
		to++;
		a += ia;
		b += ib;
		sum = shapeAt<kShape>(a, morph) * ga + shapeAt<kShape>(b, morph) * gb;
		*to = kFirst ? sum : *to + sum;
		to++;
	}
}
template <int kShape>
void allShaped(const Partials& p, int32_t morph, int32_t* to) {
	twoShaped<kShape, true>(p, 0, morph, to);
	for (int32_t at = 2; at < p.count; at += 2) {
		twoShaped<kShape, false>(p, at, morph, to);
	}
}

/// Variant H's chain: n sines, each modulating the next, from (kFirst: nothing) and back into mod[]
template <int32_t kCount, bool kFirst>
[[gnu::noinline]] void chain(uint32_t* phases, const uint32_t* incs, int32_t top, int32_t depth, int32_t* __restrict mod) {
	uint32_t a = phases[top], b = phases[top - 1], c = phases[top - 2];
	uint32_t d = (kCount == 4) ? phases[top - 3] : 0;
	const uint32_t ia = incs[top], ib = incs[top - 1], ic = incs[top - 2];
	const uint32_t id = (kCount == 4) ? incs[top - 3] : 0;
	inFours([&]() __attribute__((always_inline)) {
		a += ia;
		b += ib;
		c += ic;
		int32_t x = kFirst ? sine(a) : sine(a + wrap(depth, *mod));
		x = sine(b + wrap(depth, x));
		x = sine(c + wrap(depth, x));
		if (kCount == 4) {
			d += id;
			x = sine(d + wrap(depth, x));
		}
		*mod++ = x;
	});
	phases[top] = a;
	phases[top - 1] = b;
	phases[top - 2] = c;
	if (kCount == 4) {
		phases[top - 3] = d;
	}
}
template <int kShape>
[[gnu::noinline]] void carrier(uint32_t phase, uint32_t inc, int32_t depth, int32_t morph, int32_t* mod) {
	inFours([&]() __attribute__((always_inline)) {
		phase += inc;
		*mod = shapeAt<kShape>(phase + wrap(depth, *mod), morph) * 0x8000;
		mod++;
	});
}

} // namespace

void reset(IiaState& s) {
	s = IiaState{};
	s.attack = kMax;
	s.noiseSeed = 0x3C6EF372;
	s.declick = kMax;
}

namespace {

[[gnu::noinline]] void make(IiaMade& m, const IiaSettings& t) {
	m.from = t;
	m.known = true;
	const int32_t variant = (static_cast<uint32_t>(t.variant) > 2) ? 0 : t.variant;

	// The attack setting does double duty: below 0x4000 it sets the strike level, above 0x4400 the attack time
	m.attackIndex = t.attack >> 8;
	m.strikeLevel = 0;
	m.slowAttack = false;
	if (t.attack < 0) {
		m.attackIndex = 0;
		m.strikeLevel = 0x7FFF;
	}
	else if (m.attackIndex < 0x40) {
		m.strikeLevel = (static_cast<int16_t>(0x40 - static_cast<int16_t>(t.attack >> 8)) * 0x7FFF) >> 6;
	}
	else if (m.attackIndex < 0x80) {
		m.slowAttack = m.attackIndex > 0x44;
	}
	else {
		m.attackIndex = 0x7F;
		m.slowAttack = true;
	}
	m.fall = decayCoefficient(decayIndex(std::clamp<int32_t>(t.decay, 0, 0x7FFF)) + (t.punch ? 0x20 : 0));
	m.strikeFall = xiaDecayCoef[((static_cast<int16_t>(m.strikeLevel) * 0xC0) >> 15) + 0x155];
	m.base = (variant == 1) ? 0 : increment(t.pitch);

	const int32_t weight = std::clamp<int32_t>(t.weight, 0, kKnobMax);
	const int32_t alloy = std::clamp<int32_t>(t.alloy, 0, kKnobMax);
	const int32_t weightFraction = (weight & 0xFF) << 7;
	const int32_t weightStep = weight >> 8;
	const int32_t* const ratios = (variant == 2) ? xiaRatioFm : xiaRatioAdditive;
	for (int32_t k = 0; k < ((variant == 2) ? 8 : 6); k++) {
		m.ratio[k] = partialRatio(&ratios[k * 129 + weightStep], weightFraction);
	}
	m.incFor = 0;
	std::fill(m.inc, m.inc + 8, 0);

	// Shape: three morph regions across the knob
	if (t.shape >= kKnobMax) {
		m.shape = TO_SAW;
		m.morph = 0x7FFF;
	}
	else {
		const int32_t raw = (t.shape < 0) ? 0 : (t.shape * 0x180) / kKnobMax;
		m.shape = std::min<int32_t>(raw >> 7, 2) + 1;
		m.morph = (raw - (m.shape - 1) * 0x80) * 0x100;
		if (raw == 0) {
			m.shape = SINE;
		}
	}

	if (variant == 2) {
		m.depth = (static_cast<int16_t>(alloy) * 0x50A) >> 8;
		m.depth += static_cast<int32_t>((static_cast<int64_t>(m.depth) * m.strikeLevel) >> 15);
	}
	else {
		// G and I: six partials added, their levels falling away more slowly as Alloy rises
		int32_t level[6];
		level[0] = 0x7FFF;
		int32_t a = ((((alloy * 0x1400) / kKnobMax) & 0xFFFF) << 5);
		int32_t ramp = 0x731B;
		int32_t sum = level[0];
		for (int32_t k = 1; k < 6; k++) {
			level[k] = (static_cast<int16_t>(std::clamp<int32_t>(a, 0, 0x7FFF)) * static_cast<int16_t>(ramp)) >> 15;
			sum += level[k];
			a -= 0x8000;
			ramp -= 0xCE4;
		}
		for (int32_t k = 0; k < 6; k++) {
			m.sounds[k] = level[k] != 0; // a silent partial doesn't even advance its phase
			m.level[k] = static_cast<int16_t>((level[k] * 0x7FFF) / sum);
		}
	}

	// Saturator, driven harder as Weight rises and Alloy falls
	int32_t hard = 0;
	if (t.weight > 0) {
		hard = (static_cast<int16_t>(static_cast<int16_t>((alloy * alloy) / -0xFE00) + kKnobMax)
		        * static_cast<int16_t>((weight * 0x700) / kKnobMax))
		           / kKnobMax
		       + 0x100;
	}
	m.finish = finishFor(t.drive, t.punch != 0, hard);
}

} // namespace

void render(IiaState& s, const IiaSettings& t, bool trigger, bool fadeOut, float* out) {
	const int32_t variant = (static_cast<uint32_t>(t.variant) > 2) ? 0 : t.variant;

	if (!s.made.known || !same(s.made.from, t)) {
		make(s.made, t);
	}
	IiaMade& m = s.made;

	if (trigger) {
		std::fill(s.phase, s.phase + 8, 0);
		s.envelope = kMax;
		s.attack = m.slowAttack ? 0 : kMax;
		s.strike = (variant == 0) ? m.strikeLevel << 15 : 0;
		s.pitchDrop = kMax;
		s.declick = kMax;
		s.active = 1;
		s.held = t.gate;
		if (t.gate && t.release && !fadeOut) {
			s.held = 0;
		}
	}
	else {
		if (!t.gate || (t.release && !fadeOut)) {
			s.held = 0;
		}
		if (!s.active) {
			std::fill(out, out + kBlockSize, 0.f);
			return;
		}
	}

	// Envelopes, one step per block
	const int32_t envelope = s.envelope;
	int32_t newEnvelope = envelope;
	if (!s.held) {
		newEnvelope = mul(envelope, m.fall);
	}
	s.envelope = newEnvelope;

	const int32_t attack = s.attack;
	int32_t newAttack = kMax;
	if (m.attackIndex >= 0x45) {
		// The ramp wraps past full scale, which counts as finished
		newAttack = add(xiaAttackStep[m.attackIndex - 0x40], attack);
		if (newAttack < 0) {
			newAttack = kMax;
		}
	}
	s.attack = newAttack;

	const int32_t declick = s.declick;
	const int32_t strike = s.strike;
	const int32_t newStrike = (strike == 0) ? 0 : mul(strike, m.strikeFall);
	s.strike = newStrike;
	const int32_t newDeclick = fadeOut ? 0 : kMax;
	s.declick = newDeclick;

	uint32_t base = m.base;
	if (variant == 1) {
		const int32_t drop = s.pitchDrop;
		const int64_t amount = static_cast<int64_t>(static_cast<int16_t>(m.strikeLevel) * 0x48 + 0xC0000) * drop;
		s.pitchDrop = mul(drop, xiaDecayCoef[374]);
		base = increment(add(t.pitch, static_cast<int32_t>(amount >> 31)));
	}
	if (base != m.incFor) {
		m.incFor = base;
		for (int32_t k = 0; k < ((variant == 2) ? 8 : 6); k++) {
			m.inc[k] =
			    static_cast<uint32_t>((static_cast<uint64_t>(static_cast<uint32_t>(m.ratio[k])) * base) >> 16);
		}
	}

	int32_t buffer[kBlockSize];
	if (variant == 2) {
		// H: seven sines in a phase modulation chain, modulator > 6 > 5 > ... > 1, into the shaped carrier
		const int32_t depth =
		    mul(m.depth, std::max<int32_t>(envelope, 0x1FFFFFFF)); // follows the amp decay, but never below a quarter
		if (depth == 0) {
			for (int32_t k = 1; k < 8; k++) {
				s.phase[k] += m.inc[k] * kBlockSize;
			}
			std::fill(buffer, buffer + kBlockSize, 0);
		}
		else {
			chain<4, true>(s.phase, m.inc, 7, depth, buffer);
			chain<3, false>(s.phase, m.inc, 3, depth, buffer);
		}
		(m.shape == SINE          ? carrier<SINE>
		 : m.shape == TO_TRIANGLE ? carrier<TO_TRIANGLE>
		 : m.shape == TO_SQUARE   ? carrier<TO_SQUARE>
		                          : carrier<TO_SAW>)(s.phase[0], m.inc[0], depth, m.morph, buffer);
		s.phase[0] += m.inc[0] * kBlockSize;
	}
	else {
		Partials p{};
		for (int32_t k = 0; k < 6; k++) {
			if (!m.sounds[k]) {
				continue;
			}
			const uint32_t inc = m.inc[k];
			if (inc <= 0x7D000000 && m.level[k] != 0) {
				p.phase[p.count] = s.phase[k];
				p.inc[p.count] = inc;
				p.gain[p.count++] = m.level[k];
			}
			s.phase[k] += inc * kBlockSize;
		}
		switch (m.shape) {
		case SINE:
			threeSines<true>(p, 0, buffer);
			if (p.count > 3) {
				threeSines<false>(p, 3, buffer);
			}
			break;
		case TO_TRIANGLE:
			allShaped<TO_TRIANGLE>(p, m.morph, buffer);
			break;
		case TO_SQUARE:
			allShaped<TO_SQUARE>(p, m.morph, buffer);
			break;
		default:
			allShaped<TO_SAW>(p, m.morph, buffer);
			break;
		}
	}

	// Gains for the block: amp decay x attack x declick, ramped across it
	const int32_t gain = mul(mul(envelope, attack), declick);
	const int32_t gainEnd = mul(mul(newEnvelope, newAttack), newDeclick);

	// The strike: a burst of noise on the attack
	uint32_t seed = s.noiseSeed;
	if (strike != 0) {
		int32_t step = newStrike - strike;
		step = (step < 0) ? (step + 0x1F) >> 5 : step >> 5;
		int32_t level = strike;
		for (int32_t i = 0; i < kBlockSize; i++) {
			if (level != 0) {
				seed = seed * 0x19660Du + 0x3C6EF35Fu;
				const int32_t noise = mul(static_cast<int32_t>(seed) >> 1, level);
				buffer[i] = std::clamp<int32_t>(add(buffer[i], noise), -0x3FFFFFFF, 0x3FFFFFFF);
				level += step;
			}
		}
	}

	finish(m.finish, buffer, gain, gainEnd, out);

	s.noiseSeed = seed;
	if (s.envelope < kEndEnvelope && s.strike < kEndEnvelope && !trigger && !s.held) {
		s.active = 0;
	}
}

} // namespace deluge::dsp::drum_synth::xia
