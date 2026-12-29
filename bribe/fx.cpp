// SPDX-License-Identifier: GPL-3.0-or-later
// fx.h. After the Deluge's ModControllableAudio (crush, bass and treble), dsp/crusher.h, dsp/drum_synth/bruno106_hpf.cpp,
// dsp/soft_ceiling.h and dsp/compressor (rms_feedback, br_ott), in float and a side at a time
#include "fx.h"
#include "util/functions.h"
#include <algorithm>
extern "C" float exp2f(float);
extern "C" float sqrtf(float);
namespace fm1 {
namespace {
#define INL [[gnu::always_inline]] inline
constexpr float k2p31 = 2147483648.f;
union Bits { float f; uint32_t u; int32_t i; };
INL uint32_t bitsOf(float f) { Bits b; b.f = f; return b.u; }
INL float floatOf(uint32_t u) { Bits b; b.u = u; return b.f; }
INL float size(float x) { return x < 0.f ? -x : x; }
INL float within(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }
INL int32_t whole(float x) { return (int32_t)within(x, -2147483520.f, 2147483520.f); }
INL float floorOf(float v) { const int32_t i = (int32_t)v; return (float)(i - (v < (float)i)); }
INL float log2Of(float x) { ///< (BrOtt::fastLog2(): within 0.0014)
	const uint32_t b = bitsOf(x);
	const float m = floatOf((b & 0x007FFFFFu) | 0x3F800000u);
	return (float)((int32_t)(b >> 23) - 127) + (((0.153924649f * m - 1.029558393f) * m + 3.010850996f) * m - 2.133886631f);
}
INL uint32_t next(uint32_t& r) { r ^= r << 13; r ^= r >> 17; r ^= r << 5; return r; }
INL float noise(uint32_t& r) { return (float)(int32_t)next(r) * (1.f / 2147483648.f); }
INL float u01(uint32_t& r) { return (float)(next(r) >> 8) * (1.f / 16777216.f); }

// --- Crush --------------------------------------------------------------------------------------------------------------

enum { CLASSIC, HARD, VINTAGE, ULAW, JITTER, DECAY }; ///< CrushType
struct Steps { float step, inverse, bias, in, out; };

template <int T> INL float shapeIn(float x) {
	if (T != VINTAGE)
		return x;
	x = within(x * 0.5f, -1.f, 1.f);
	return 2.f * (x - x * x * x * (1.f / 3.f));
}
template <int T> INL float quantise(const Steps& c, float x, float d) {
	if (T == ULAW) {
		constexpr float kScale = 8159.f;
		if (size(x) < 32.f * c.in) // (as little as the Deluge drops on its way here: there it's nothing, and anything at all would come out as an offset)
			return 0.f;
		const float a = std::min(size(x), 8.f) * kScale + c.bias;
		const uint32_t e = bitsOf(a) >> 23 & 0xFF;
		const float step = floatOf(e << 23) * c.step;
		const float q = std::max((floorOf(a * floatOf((254u - e) << 23) * c.inverse) + 0.5f) * step - c.bias, 0.f) * (1.f / kScale);
		return x < 0.f ? -q : q;
	}
	return floorOf(within(x, -64.f, 64.f) * c.inverse + 0.5f + d) * c.step;
}
/// One side. clock: the caller gives both sides the same, so they're grabbed together
template <int T> __attribute__((noinline)) void hold(const Fx& fx, const Steps& c, float* x, int32_t n, Fx::Side& side, Fx::Clock& clock) {
	const bool crush = T == VINTAGE || fx.on(FXF_CRUSH), decimate = fx.on(FXF_DECIMATE);
	const float period = fx.f[FX_CRUSH_B], pole = fx.f[FX_CRUSH_C];
	float held = side.held, lp = side.lp, countdown = clock.countdown;
	uint32_t rng = clock.rng;
	for (int32_t i = 0; i < n; i++) {
		bool grab = true;
		if (decimate) {
			countdown -= 1.f;
			grab = countdown <= 0.f;
			if (grab) {
				const float p = T == JITTER ? period * (1.f + 0.5f * noise(rng)) : period;
				countdown += p;
				if (countdown < 0.f)
					countdown = p;
			}
		}
		if (grab) {
			held = shapeIn<T>(x[i] * c.in);
			if (crush)
				held = quantise<T>(c, held, T == JITTER ? 0.4f * noise(rng) : 0.f);
		}
		if (T == VINTAGE && decimate) {
			lp += (held - lp) * pole;
			x[i] = lp * c.out;
		}
		else
			x[i] = held * c.out;
	}
	side.held = held, side.lp = lp;
	clock.countdown = countdown, clock.rng = rng;
}
/// DECAY's dropouts, once a sample (Crusher::decayDropouts())
__attribute__((noinline)) void dropout(float amount, Fx::Event& s, uint32_t& rng) {
	constexpr float kMs = 44.1f;
	if (s.state == 1) {
		if (s.chops > 1) {
			s.chops--, s.state = 2, s.target = 0.f;
			s.countdown = (uint32_t)((1.5f + 7.f * u01(rng)) * kMs);
		}
		else {
			s.chops = 0, s.state = 0, s.target = 0.f, s.sag = false, s.flicker = 0;
			const float u = u01(rng);
			s.countdown = (uint32_t)(700.f * kMs / (1.f + 14.f * amount * amount) * (0.08f + 1.84f * u * u));
		}
	}
	else if (s.state == 2) {
		s.state = 1;
		s.target = 0.7f + 0.3f * u01(rng);
		s.countdown = (uint32_t)((1.5f + 4.5f * u01(rng)) * kMs);
	}
	else {
		const float kind = u01(rng);
		s.state = 1;
		s.sag = kind >= 0.8f;
		if (kind < 0.45f) {
			s.chops = 1;
			s.target = 0.6f + 0.4f * u01(rng);
			s.countdown = (uint32_t)((2.f + 18.f * u01(rng)) * kMs);
		}
		else if (kind < 0.8f) {
			s.chops = 2 + (uint8_t)(u01(rng) * 4.99f);
			s.target = 0.7f + 0.3f * u01(rng);
			s.countdown = (uint32_t)((1.5f + 4.5f * u01(rng)) * kMs);
		}
		else {
			s.chops = 1;
			s.target = s.sagDepth = 0.3f + 0.3f * u01(rng);
			s.countdown = (uint32_t)((30.f + 90.f * u01(rng)) * kMs);
			s.flicker = (uint32_t)((2.f + 4.f * u01(rng)) * kMs);
		}
	}
}
__attribute__((noinline)) void decay(const Fx& fx, const Steps& c, float* x, int32_t n, Fx::Side& side, Fx::Clock& clock) {
	const float amount = fx.on(FXF_CRUSH) ? fx.f[FX_CRUSH_A] : 0.f, period = fx.f[FX_CRUSH_B], pole = fx.f[FX_CRUSH_C];
	const bool decimate = fx.on(FXF_DECIMATE);
	const float wet = amount * (2.f - amount), depth = wet * 0.999f, drive = amount * 2.2f, stepk = 0.002f + 0.12f * amount * amount * amount;
	const float clampk = 1.8f - amount * 0.2f, invStep = 1.f / stepk;
	constexpr float g = 0.0715f, kG = -(1.25f + g), kH = 1.f / (1.f + g * (g + 1.25f)), kPeakFall = 0.99894f;
	Fx::Side s = side;
	Fx::Event e = clock.event;
	for (int32_t i = 0; i < n; i++) {
		float in = x[i] * c.in;
		if (decimate) {
			clock.countdown -= 1.f;
			if (clock.countdown <= 0.f) {
				clock.countdown += period;
				if (clock.countdown < 0.f)
					clock.countdown = period;
				s.held = in;
			}
			s.lp += (s.held - s.lp) * pole;
			s.lp2 += (s.lp - s.lp2) * pole;
			in = s.lp2;
		}
		if (amount > 0.f) {
			if (e.countdown)
				e.countdown--;
			else
				dropout(amount, e, clock.rng);
			if (e.flicker && --e.flicker == 0 && e.state == 1 && e.sag) {
				const float u = u01(clock.rng);
				e.target = std::min(e.sagDepth * (0.3f + 0.7f * u) + (u01(clock.rng) < 0.25f ? 0.35f : 0.f), 1.f);
				e.flicker = (uint32_t)((2.f + 4.f * u01(clock.rng)) * 44.1f);
			}
			e.env += (e.target - e.env) * (e.sag ? 0.0128f : 0.042f);
			const float hp = (in + s.svf1 * kG - s.svf2) * kH, bp = s.svf1 + hp * g, lp = s.svf2 + bp * g;
			s.svf1 = 2.f * bp - s.svf1, s.svf2 = 2.f * lp - s.svf2;
			s.peak = std::max(size(in), s.peak * kPeakFall);
			float o = 0.f;
			if (s.peak > 1e-6f) {
				const float lim = clampk * s.peak, cl = within(in + drive * bp, -lim, lim), step = stepk * s.peak;
				o = step * (float)(int32_t)(cl * invStep / s.peak);
			}
			in = (1.f - depth * e.env) * (in + wet * (o - in));
		}
		x[i] = in * c.out;
	}
	side = s, clock.event = e;
}
/// The Deluge's own decimation: a line from each sample it kept to the next (processSRRAndBitcrushing() there, 2^22 is 1)
__attribute__((noinline)) void rate(const Fx& fx, float* x, int32_t n, Fx::Rate& side, uint32_t& lowAt, uint32_t& highAt) {
	const uint32_t mask = fx.on(FXF_CRUSH) ? 0xFFFFFFFFu << (fx.w[FX_CRUSH_A] - 1 & 31) : 0xFFFFFFFFu;
	const int32_t down = (int32_t)fx.w[FX_CRUSH_B], up = (int32_t)fx.w[FX_CRUSH_C];
	uint32_t low = lowAt, high = highAt;
	Fx::Rate s = side;
	for (int32_t i = 0; i < n; i++) {
		const int32_t in = whole(x[i]);
		if (low < 4194304u) {
			const int32_t b = (int32_t)low, a = 4194303 - b;
			s.lastGrabbed = s.grabbed;
			s.grabbed = (int32_t)((uint32_t)(multiply_32x32_rshift32_rounded(s.last, a << 9) + multiply_32x32_rshift32_rounded(in, b << 9)) & mask);
			low += (uint32_t)down;
			high = (uint32_t)multiply_32x32_rshift32_rounded((int32_t)(low & 4194303u), (int32_t)((uint32_t)up << 8)) << 2;
		}
		low -= 4194304u;
		s.last = in;
		const int32_t b = (int32_t)std::min<uint32_t>(high, 4194303u), a = 4194303 - b;
		x[i] = (float)(multiply_32x32_rshift32_rounded(s.lastGrabbed, a << 9) + multiply_32x32_rshift32_rounded(s.grabbed, b << 9)) * 4.f;
		high += (uint32_t)up;
	}
	side = s, lowAt = low, highAt = high;
}
/// BRUNO106's HPF slider (HpfState::run())
void highPass(Fx& fx, float* const* x, int sides, int32_t n) {
	static constexpr float kPole[4] = {0.f, 0.0042143f, 0.01653571f, 0.05102192f}, kMore[4] = {1.f, 1.1853541539f, 1.f, 1.f}, kLow[4] = {0.f, 2.1646433f, -1.f, -1.f};
	const int at = fx.w[FX_FLAGS] & FXF_HPF;
	const float pole = kPole[at], more = kMore[at], less = kLow[at];
	if (!fx.hpfWas)
		fx.hpf[0] = fx.hpf[1] = 0.f;
	fx.hpfWas = (uint8_t)at;
	for (int c = 0; c < sides; c++) {
		float s = fx.hpf[c], *const p = x[c];
		for (int32_t i = 0; i < n; i++) {
			const float step = (p[i] - s) * pole, low = s + step;
			s = low + step;
			p[i] = p[i] * more + low * less;
		}
		fx.hpf[c] = s;
	}
}
} // namespace

void Fx::clear() {
	memset(&crusher, 0, sizeof *this - __builtin_offsetof(Fx, crusher));
	ceiling = 1.f;
}
void Fx::two() {
	const int type = crushWas - 1;
	if (type == CLASSIC)
		rate.side[1] = rate.side[0];
	else if (type > CLASSIC)
		crusher.side[1] = crusher.side[0];
	hpf[1] = hpf[0], treble[1] = treble[0], bass[1] = bass[0];
	if (compWas == 1)
		classic.hpf[1] = classic.hpf[0], classic.was[1] = classic.was[0];
	else if (compWas == 2) {
		for (int k = 0; k < 2; k++)
			ott.a[k][1] = ott.a[k][0], ott.b[k][1] = ott.b[k][0];
		ott.upper[1] = ott.upper[0], ott.low[1] = ott.low[0], ott.in[1] = ott.in[0];
	}
}
void fxCrush(Fx& fx, float* const* x, int sides, int32_t n) {
	if (fx.on(FXF_HPF))
		highPass(fx, x, sides, n);
	else
		fx.hpfWas = 0;
	const int type = fx.w[FX_FLAGS] >> 4 & 7;
	if (!fx.on(FXF_CRUSH | FXF_DECIMATE)) {
		fx.crushWas = 0;
		return;
	}
	if (fx.crushWas != type + 1) {
		memset(&fx.crusher, 0, sizeof fx.crusher);
		if (type != CLASSIC)
			fx.crusher.clock.rng = 0x9E3779B9u;
		fx.crushWas = (uint8_t)(type + 1);
	}
	if (type == CLASSIC) {
		if (fx.on(FXF_KIT)) // (its filters' tails, as in quantise(): the least below nothing comes out as a whole step down)
			for (int c = 0; c < sides; c++)
				for (int32_t i = 0; i < n; i++)
					x[c][i] = size(x[c][i]) < 32.f ? 0.f : x[c][i];
		if (!fx.on(FXF_DECIMATE)) {
			const uint32_t mask = 0xFFFFFFFFu << (fx.w[FX_CRUSH_A] & 31);
			for (int c = 0; c < sides; c++)
				for (int32_t i = 0; i < n; i++)
					x[c][i] = (float)(int32_t)((uint32_t)whole(x[c][i]) & mask);
			return;
		}
		const uint32_t low = fx.rate.low, high = fx.rate.high;
		for (int c = 0; c < sides; c++) {
			fx.rate.low = low, fx.rate.high = high;
			rate(fx, x[c], n, fx.rate.side[c], fx.rate.low, fx.rate.high);
		}
		return;
	}
	const float unit = fx.on(FXF_KIT) ? 268435456.f : 67108864.f;
	const Steps steps{fx.f[FX_CRUSH_A], type == DECAY ? 0.f : 1.f / fx.f[FX_CRUSH_A], fx.f[FX_CRUSH_C], 1.f / unit, unit};
	const Fx::Clock clock = fx.crusher.clock;
	for (int c = 0; c < sides; c++) {
		fx.crusher.clock = clock;
		(type == HARD ? hold<HARD> : type == VINTAGE ? hold<VINTAGE> : type == ULAW ? hold<ULAW> : type == JITTER ? hold<JITTER> : decay)(fx, steps, x[c], n, fx.crusher.side[c], fx.crusher.clock);
	}
}
void fxEq(Fx& fx, float* const* x, int sides, int32_t n) {
	const bool doTreble = fx.on(FXF_TREBLE), doBass = fx.on(FXF_BASS);
	const uint8_t now = (uint8_t)(doTreble | doBass << 1);
	if (!now) {
		fx.eqWas = 0;
		return;
	}
	const float trebleAt = fx.f[FX_TREBLE_FREQ], bassAt = fx.f[FX_BASS_FREQ], treble = doTreble ? fx.f[FX_TREBLE] : 1.f, bass = doBass ? fx.f[FX_BASS] : 0.f;
	for (int c = 0; c < sides; c++) {
		float *const p = x[c];
		if (!(fx.eqWas & 1))
			fx.treble[c] = p[0]; // (from nothing it'd click, where it's one that was on already on the Deluge)
		if (!(fx.eqWas & 2))
			fx.bass[c] = p[0];
		float t = fx.treble[c], b = fx.bass[c];
		if (doTreble)
			for (int32_t i = 0; i < n; i++) {
				t += (p[i] - t) * trebleAt;
				b += (t - b) * bassAt;
				p[i] = t + (p[i] - t) * treble + b * bass;
			}
		else
			for (int32_t i = 0; i < n; i++) {
				b += (p[i] - b) * bassAt;
				p[i] += b * bass;
			}
		fx.treble[c] = t, fx.bass[c] = b;
	}
	fx.eqWas = now;
}
/// While the Deluge still does it: only what it remembers, which then carries on from there
void fxEqFollows(Fx& fx, const int32_t* const* x, int sides, int32_t n) {
	const uint8_t now = (uint8_t)(fx.on(FXF_TREBLE) | fx.on(FXF_BASS) << 1);
	if (now) {
		const float trebleAt = fx.on(FXF_TREBLE) ? fx.f[FX_TREBLE_FREQ] : 1.f, bassAt = fx.f[FX_BASS_FREQ];
		if (sides == 2 && fx.sidesWere == 1)
			fx.two();
		for (int c = 0; c < sides; c++) {
			const int32_t* const p = x[c];
			float t = fx.eqWas & 1 ? fx.treble[c] : (float)p[0], b = fx.eqWas & 2 ? fx.bass[c] : (float)p[0];
			for (int32_t i = 0; i < n; i++) {
				t += ((float)p[i] - t) * trebleAt;
				b += (t - b) * bassAt;
			}
			fx.treble[c] = t, fx.bass[c] = b;
		}
		fx.sidesWere = (uint8_t)sides;
	}
	fx.eqWas = now;
}

// --- The levels -----------------------------------------------------------------------------------------------------------

namespace {
/// dsp/soft_ceiling.h process(), with its limiter
__attribute__((noinline)) void ceiling(Fx& fx, float* const* x, int sides, int32_t n) {
	constexpr float kKnee = 0.6f, kTop = 0.9f, kSafety = 0.97f;
	constexpr int32_t kAttack = 16;
	const float clip = fx.f[FX_CLIP], knee = clip * kKnee, room = clip * (kTop - kKnee);
	float peak = 0.f;
	for (int c = 0; c < sides; c++)
		for (int32_t i = 0; i < n; i++)
			peak = std::max(peak, size(x[c][i]));
	const bool loud = peak > knee;
	const float from = fx.ceiling;
	if (!loud && from == 1.f)
		return;
	float target = 1.f;
	if (loud) {
		const float d = peak - knee;
		target = 1.f - d * d / ((d + room) * peak);
	}
	if (target < from) {
		const int32_t attack = std::min(n, kAttack);
		const float step = (target - from) / (float)attack, top = clip * kTop, over = clip * (kSafety - kTop);
		for (int c = 0; c < sides; c++) {
			float gain = from;
			for (int32_t i = 0; i < attack; i++) {
				gain += step;
				const float y = x[c][i] * gain, d = size(y) - top;
				x[c][i] = d <= 0.f ? y : y < 0.f ? y + d * d / (d + over) : y - d * d / (d + over);
			}
			for (int32_t i = attack; i < n; i++)
				x[c][i] *= target;
		}
		fx.ceiling = target;
		return;
	}
	float to = from + (target - from) * std::min((float)n * (1.f / 11025.f), 1.f);
	if (to > 0.9999f)
		to = 1.f;
	const float step = (to - from) / (float)n;
	for (int c = 0; c < sides; c++) {
		float gain = from;
		for (int32_t i = 0; i < n; i++)
			x[c][i] *= gain += step;
	}
	fx.ceiling = to;
}
} // namespace
void fxCompress(Fx& fx, float* const* x, int sides, int32_t n, float* work);
void fxLevel(Fx& fx, float* const* x, int sides, int32_t n, int32_t* send, float* work) {
	if (fx.on(FXF_CEILING))
		ceiling(fx, x, sides, n);
	// (the Deluge sends its levels every 128 frames at the most: they get there over as many)
	if (!fx.levelled)
		fx.levelled = true, fx.moving = 0, fx.vol[0] = fx.f[FX_VOL_L], fx.vol[1] = fx.f[FX_VOL_R], fx.send = fx.f[FX_SEND];
	const float to[3] = {fx.f[FX_VOL_L], fx.f[FX_VOL_R], fx.f[FX_SEND]}, now[3] = {fx.vol[0], fx.vol[1], fx.send};
	if (!fx.moving && (to[0] != now[0] || to[1] != now[1] || to[2] != now[2]))
		fx.moving = 128;
	const float part = fx.moving > n ? 1.f / (float)fx.moving : 1.f / (float)n;
	float step[3];
	for (int k = 0; k < 3; k++)
		step[k] = (to[k] - now[k]) * part;
	if (send && (now[2] != 0.f || to[2] != 0.f)) {
		float level = now[2];
		if (sides == 2)
			for (int32_t i = 0; i < n; i++)
				send[i] += (int32_t)((x[0][i] + x[1][i]) * (level += step[2]));
		else
			for (int32_t i = 0; i < n; i++)
				send[i] += (int32_t)(x[0][i] * (level += step[2]));
	}
	for (int c = 0; c < sides; c++) {
		float level = now[c];
		if (step[c] == 0.f)
			for (int32_t i = 0; i < n; i++)
				x[c][i] *= level;
		else
			for (int32_t i = 0; i < n; i++)
				x[c][i] *= level += step[c];
	}
	const bool there = fx.moving <= n;
	fx.moving = there ? 0 : (uint8_t)(fx.moving - n);
	fx.vol[0] = there ? to[0] : now[0] + step[0] * (float)n;
	fx.vol[1] = there ? to[1] : now[1] + step[1] * (float)n;
	fx.send = there ? to[2] : now[2] + step[2] * (float)n;
	if (fx.on(FXF_COMP))
		fxCompress(fx, x, sides, n, work);
	else
		fx.compWas = 0;
}

// --- Compressors ------------------------------------------------------------------------------------------------------------

#ifndef FX_COMP_PART
#define FX_COMP_PART 16 // frames
#endif
namespace {
constexpr float kE = 1.44269504f; ///< log2(e)
constexpr float kPerMs = -1000.f / 44100.f * kE;
INL float towards(float now, float to, float up, float down) { return to + (to > now ? up : down) * (now - to); }

/// RMSFeedbackCompressor::render()
__attribute__((noinline)) void classic(Fx& fx, float* const* x, int sides, int32_t n, float* work) {
	auto& s = fx.classic;
	constexpr int kAmount = 3;
	const float threshold = fx.f[FX_LOUD] * fx.f[FX_THRESHOLD], fraction = fx.f[FX_RATIO];
	const float up = exp2f(kPerMs * (float)n / fx.f[FX_ATTACK]), down = exp2f(kPerMs * (float)n / fx.f[FX_RELEASE]);
	const bool first = fx.compWas != 1;
	if (first) {
		memset(&s, 0, sizeof s);
		for (int c = 0; c < sides; c++)
			s.was[c] = (uint32_t)lshiftAndSaturateUnknown(whole(x[c][0]), kAmount) + 2147483648u;
		if (fx.seeded) {
			s.state = fx.f[FX_SEED], s.er = fx.f[FX_SEED + 1], s.rms = fx.f[FX_SEED + 2];
			const float level = exp2f(within(s.rms, 0.f, 24.f) * kE) * (1.f / k2p31);
			s.mean = level * level;
		}
	}
	s.er = towards(s.er, std::max((fx.f[FX_LOUD] - threshold - 1.f) * fraction, 0.f), up, down);
	s.state = towards(s.state, std::max(s.rms - threshold, 0.f), up, down);
	const float to = std::min(exp2f((1.35f + s.er - s.state * fraction) * kE), 31.f) * 0.25f;
	if (first) {
		s.vol = to;
		if (fx.seeded) // (in the middle of a sound: the sample before went through at that volume too)
			for (int c = 0; c < sides; c++)
				s.was[c] = (uint32_t)lshiftAndSaturateUnknown(whole(x[c][0] * to), kAmount) + 2147483648u;
	}
	const float step = (to - s.vol) / (float)n, wet = fx.f[FX_BLEND], dry = 1.f - wet, side = fx.f[FX_SIDE_HPF];
	float* const loud = work; // (the louder side of what comes out, less its lows)
	for (int c = 0; c < sides; c++) {
		float vol = s.vol, low = s.hpf[c], *const p = x[c];
		uint32_t was = s.was[c];
		for (int32_t i = 0; i < n; i++) {
			vol += step;
			float y = (float)getTanHAntialiased(whole(p[i] * vol), &was, kAmount);
			if (dry > 0.f)
				y = y * wet + p[i] * dry;
			p[i] = y;
			const float t = (y - low) * side, h = size(y - low - t);
			low += t + t;
			loud[i] = c && loud[i] > h ? loud[i] : h;
		}
		s.was[c] = was, s.hpf[c] = low;
	}
	s.vol = to;
	float sum = 0.f;
	for (int32_t i = 0; i < n; i++)
		sum += loud[i] * loud[i];
	const float ns = (float)(2 * n), mean = sum * (1.f / (4294967296.f * k2p31)) / ns;
	s.mean = (mean * ns + s.mean) / (1.f + ns);
	s.rms = log2Of(std::max(k2p31 * sqrtf(s.mean), 1.f)) * (1.f / kE);
}

/// BrOtt::process()
constexpr float kK = 2.f;
struct Split { float aA, aV, bA, bV, lA, lV, hA, hV; };
constexpr Split split(float a1, float a2, float a3) { return {2.f * a1 - 1.f, 2.f * a2, 2.f * a2, 2.f * a3, a2, a3, a2 + kK * a1, a3 + kK * a2 - 1.f}; }
constexpr Split kLow = split(0.9875788843f, 0.0061911516f, 0.0000388125f), kHigh = split(0.7181820629f, 0.1292741678f, 0.0232696016f);
constexpr float kUnit = 16777216.f, kPerOctave = 6.0205999f;
constexpr int kSub = 16;

__attribute__((noinline)) void brOtt(Fx& fx, float* const* x, int sides, int32_t n, float* work) {
	static constexpr float kDown[3] = {-16.f, -13.f, -18.f}, kUp[3] = {-11.f, -12.f, -11.f}, kMakeup[3] = {22.f, 18.f, 22.f};
	static constexpr float kAttackMs[3] = {3.f, 1.f, 0.5f}, kReleaseMs[3] = {25.f, 20.f, 15.f};
	auto& s = fx.ott;
	const bool first = fx.compWas != 2;
	if (first) {
		memset(&s, 0, sizeof s);
		for (float& g : s.gain)
			g = 1.f;
		if (fx.seeded) {
			for (int b = 0; b < 3; b++)
				s.envelope[b] = fx.f[FX_SEED + b];
			for (int c = 0; c < sides; c++) // (in the middle of a sound: as if it had been where it is for a while, not at nothing)
				s.b[0][c] = s.low[c] = s.in[c] = x[c][0];
		}
	}
	if (s.attackMs != fx.f[FX_ATTACK] || s.releaseMs != fx.f[FX_RELEASE]) {
		s.attackMs = fx.f[FX_ATTACK], s.releaseMs = fx.f[FX_RELEASE];
		for (int b = 0; b < 3; b++) {
			s.attack[b] = 1.f - exp2f(-kSub * kE / (std::max(kAttackMs[b] * s.attackMs * (1.f / 1.3108f), 0.05f) * 44.1f));
			s.release[b] = 1.f - exp2f(-kSub * kE / (std::max(kReleaseMs[b] * s.releaseMs * (1.f / 54.06f), 0.05f) * 44.1f));
		}
	}
	const float amount = fx.f[FX_THRESHOLD], upward = fx.f[FX_RATIO], wet = fx.f[FX_BLEND];
	// The volume CLASSIC would put on with no compression (e^1.35, times 2^27 / 2^29), and the drive into the clip
	const float volume = 3.8574255f * 0.25f * exp2f(18.f * amount * (1.f / kPerOctave));
	const float perSample = 1.f / (float)n;
	float (*const band)[2][kSub] = (float(*)[2][kSub])work; // low, middle, high, and what came in
	for (int32_t done = 0; done < n; done += kSub) {
		const int32_t count = std::min<int32_t>(kSub, n - done);
		float peak[3] = {0.f, 0.f, 0.f};
		for (int c = 0; c < sides; c++) {
			const float* const p = x[c] + done;
			float a1 = s.a[0][c], b1 = s.b[0][c], a2 = s.a[1][c], b2 = s.b[1][c], upper = s.upper[c], low = s.low[c], in = s.in[c];
			float most0 = peak[0], most1 = peak[1], most2 = peak[2];
			for (int32_t i = 0; i < count; i++) {
				// (the second runs on the last sample's upper band, as the Deluge's four lanes have it: a sample late)
				const float v1 = p[i] - b1, v2 = upper - b2;
				const float lowNow = b1 + kLow.lA * a1 + kLow.lV * v1;
				upper = kLow.hA * a1 + kLow.hV * v1;
				b1 += kLow.bA * a1 + kLow.bV * v1;
				a1 = kLow.aA * a1 + kLow.aV * v1;
				const float middle = b2 + kHigh.lA * a2 + kHigh.lV * v2, top = kHigh.hA * a2 + kHigh.hV * v2;
				b2 += kHigh.bA * a2 + kHigh.bV * v2;
				a2 = kHigh.aA * a2 + kHigh.aV * v2;
				band[0][c][i] = low, band[1][c][i] = middle, band[2][c][i] = top, band[3][c][i] = in;
				most0 = std::max(most0, size(low)), most1 = std::max(most1, size(middle)), most2 = std::max(most2, size(top));
				low = lowNow, in = p[i];
			}
			peak[0] = most0, peak[1] = most1, peak[2] = most2;
			s.a[0][c] = a1, s.b[0][c] = b1, s.a[1][c] = a2, s.b[1][c] = b2, s.upper[c] = upper, s.low[c] = low, s.in[c] = in;
		}
		float from[3], step[3];
		for (int b = 0; b < 3; b++) {
			const float at = peak[b] * (1.f / kUnit);
			float e = s.envelope[b];
			e += (at > e ? s.attack[b] : s.release[b]) * (at - e);
			s.envelope[b] = e = e >= 1e-9f ? e : 0.f;
			const float db = log2Of(std::max(e, 1e-9f)) * kPerOctave;
			const float down = std::min(kDown[b] - db, 0.f) * amount;
			const float lift = within((kUp[b] - db) * 0.85f, 0.f, 30.f) * within(8.5f + db * 0.1f, 0.f, 1.f);
			const float to = 1.f + wet * (exp2f((down + amount * (kMakeup[b] + upward * lift)) * (1.f / kPerOctave)) - 1.f);
			if (first && fx.seeded && !done)
				s.gain[b] = to;
			from[b] = s.gain[b], step[b] = (to - from[b]) / (float)count;
			s.gain[b] = to;
		}
		for (int c = 0; c < sides; c++) {
			float g0 = from[0], g1 = from[1], g2 = from[2], fade = (float)done * perSample, *const out = x[c] + done;
			const float *const b0 = band[0][c], *const b1 = band[1][c], *const b2 = band[2][c], *const in = band[3][c];
			for (int32_t i = 0; i < count; i++) {
				g0 += step[0], g1 += step[1], g2 += step[2];
				float y = b0[i] * g0 + b1[i] * g1 + b2[i] * g2;
				if (first && !fx.seeded)
					fade += perSample, y = in[i] + fade * (y - in[i]);
				y *= volume;
				constexpr float kKnee = 0.7f * kUnit, kRoom = 0.3f * kUnit;
				const float a = size(y);
				if (a > kKnee) {
					const float t = std::min((a - kKnee) * (1.f / kRoom), 1.5f), shaped = kKnee + kRoom * (t - t * t * t * (4.f / 27.f));
					y = y < 0.f ? -shaped : shaped;
				}
				out[i] = y;
			}
		}
	}
}
} // namespace
float fxLoud(int32_t volume) { return log2Of(std::max((float)(volume >> 3), 1.f)) * (1.f / kE); }
void fxCompress(Fx& fx, float* const* x, int sides, int32_t n, float* work) {
	const bool ott = fx.on(FXF_OTT);
	if (ott)
		brOtt(fx, x, sides, n, work);
	else // (it follows what it has put out itself, a block late: the Deluge's blocks are short ones mostly, so it's as quick as there)
		for (int32_t done = 0; done < n; done += FX_COMP_PART) {
			float* const part[2] = {x[0] + done, sides == 2 ? x[1] + done : nullptr};
			classic(fx, part, sides, std::min<int32_t>(FX_COMP_PART, n - done), work);
			fx.compWas = 1, fx.seeded = false;
		}
	fx.compWas = ott ? 2 : 1;
	fx.seeded = false;
}
} // namespace fm1
