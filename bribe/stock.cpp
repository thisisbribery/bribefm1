// SPDX-License-Identifier: GPL-3.0-only
#include "stock.h"
#include "stock_tables.h"
#define INLINE_LAMBDA_ __attribute__((always_inline))
namespace fm1 {
namespace {
constexpr float kCycle_ = 1.f / 4294967296.f;
constexpr float kLate = 3.5f;
/// The Deluge's band for an increment (getTableNumber())
int bandOf(uint32_t inc) {
	static const uint32_t most[19] = {1247086, 1764571, 2494173, 3526245, 4982560, 7040929, 9988296, 14035840, 19701684, 28256363,
	                                  40518559, 55063683, 79536431, 113025455, 165191049, 238609294, 306783378, 429496729, 715827882};
	int b = 0;
	while (b < 19 && inc > most[b])
		b++;
	return b;
}
/// A wave: ramps falling from jumps (each j (0.5 - the cycle since it)), a constant, and the smooth part
struct Shape {
	int jumps;
	uint32_t at[2];
	float j[2], dc;
	const Pair* table; ///< the smooth part: {value, difference} << (32 - shift) of a cycle
	int shift;
	float gain;
	bool triangle;
	INLINE_ float line(uint32_t p) const {
		float v = dc;
		for (int k = 0; k < jumps; k++)
			v += j[k] * (0.5f - (float)(p - at[k]) * kCycle_);
		return v;
	}
	INLINE_ float smooth(uint32_t p) const {
		if (triangle)
			return tri(p);
		return table ? read(p) * gain : 0.f;
	}
	INLINE_ float read(uint32_t p) const {
		const Pair e = table[p >> shift];
		return (float)((int32_t)e.v * 65536 + (int32_t)e.d * (int32_t)((p << (32 - shift)) >> 16)); // q31
	}
	static INLINE_ float tri(uint32_t p) {
		const int32_t q = (int32_t)p >> 31;
		return (float)(int32_t)(((p ^ (uint32_t)q) - (uint32_t)q) - 0x40000000u) * (1.f / 2147483648.f);
	}
};
struct Emit {
	SawSums& sums;
	float* tail;
	int n;
	float l, r;
	bool any;
	/// v at sample i of the running sum (over the block's end: the next one's)
	INLINE_ void put(int i, float v) {
		if (i < n) {
			sums.side[0].d[i + 1] += v * l;
			if (sums.stereo)
				sums.side[1].d[i + 1] += v * r;
		}
		else
			tail[i - n] += v, any = true;
	}
	/// A jump of j, a (0 to 1) of a sample before sample i
	SMALL_ void jump(int i, float a, float j) {
		if (i < 0) i = 0;
		if (i >= n) i = n - 1, a = 0.f;
		const float x = a * (float)kStepPhases;
		int k = (int)x;
		if (k >= kStepPhases) k = kStepPhases - 1;
		const float f = x - (float)k;
		const float *const w = kStep[k], *const w1 = kStep[k + 1];
		if (i + 8 <= n && !sums.stereo) {
			float* const d = sums.side[0].d + 1 + i;
			const float g = j * l, gf = g * f, g0 = g - gf;
			for (int m = 0; m < 8; m += 2)
				d[m] += w[m] * g0 + w1[m] * gf, d[m + 1] += w[m + 1] * g0 + w1[m + 1] * gf;
		}
		else
			for (int m = 0; m < 8; m++)
				put(i + m, j * (w[m] + (w1[m] - w[m]) * f));
	}
	/// ... at time t, in samples from the block's first
	INLINE_ void jumpAt(float t, float j) {
		const int i = (int)(t + 1.f);
		jump(i, (float)i - t, j);
	}
};
} // namespace

SMALL_ static void shapeOf(Shape& s, const StockSettings& set) {
	s.jumps = 0, s.dc = 0.f, s.table = nullptr, s.shift = 24, s.gain = 0.f, s.triangle = false;
	switch (set.wave) {
	case Wave::SAW:
		s.jumps = 1, s.at[0] = 0x80000000u, s.j[0] = -1.f;
		break;
	case Wave::SQUARE: {
		const uint32_t pw = (uint32_t)set.width + 0x80000000u;
		s.jumps = 2, s.at[0] = 0, s.at[1] = pw, s.j[0] = 1.f, s.j[1] = -1.f, s.dc = (float)(int32_t)(pw - 0x80000000u) * kCycle_;
		break;
	}
	case Wave::TRIANGLE:
		s.triangle = true;
		break;
	case Wave::SINE:
		s.table = kSine, s.gain = 0.5f / 2147483648.f;
		break;
	default: {
		const bool square = set.wave == Wave::ANALOG_SQUARE;
		const Analog& a = (square ? kAnalogSquare : kAnalogSaw)[bandOf(set.increment)];
		s.jumps = square ? 2 : 1;
		for (int k = 0; k < s.jumps; k++)
			s.at[k] = a.at[k], s.j[k] = a.j[k];
		s.table = a.rest, s.shift = 26, s.gain = kRestScale / 2147483648.f;
	}
	}
}
void StockOsc::add(SawSums& sums, SmoothOut& out, int n, const StockSettings& s, float amp) {
	Shape w;
	shapeOf(w, s);
	if (s.wave == Wave::SQUARE) { // the Deluge's tables are this much higher than its plain square for low notes, and with WIDTH it multiplies two (WAVEFOLDER hears that)
		constexpr uint32_t kPlainTo = 7040929;
		if (!s.width && s.increment > kPlainTo)
			amp *= 1.0192f;
		else if (s.width && s.increment > (uint32_t)(kPlainTo / 0.6f))
			amp *= 1.0375f;
	}
	uint32_t inc = s.increment, q = phase, master = 0, masterInc = 0, restart = s.retrig + (s.wave == Wave::SAW ? 0x80000000u : s.wave == Wave::SINE ? 0xC0000000u : 0u);
	bool synced = s.sync;
	if (synced)
		master = s.masterPhase, masterInc = s.masterIncrement;
	else {
		phase += inc * (uint32_t)n;
		if (s.width && s.wave != Wave::SQUARE) { // WIDTH: its own master, itself (1 + width) times as fast (or as slow)
			synced = true;
			masterInc = inc;
			master = q + (s.wave == Wave::SAW ? 0x80000000u : s.wave == Wave::SINE ? 0x40000000u : 0u);
			const uint32_t ratio = 0x80000000u + (s.width < 0 ? 0u - (uint32_t)s.width : (uint32_t)s.width); // 31 bits after the point
			if (s.wave == Wave::ANALOG_SQUARE) {
				const uint32_t slower = (uint32_t)(4294967296.f * (2147483648.f / (float)ratio) * 0.99999994f);
				q = (uint32_t)(((uint64_t)master * slower) >> 32);
				inc = (uint32_t)(((uint64_t)inc * slower) >> 32);
			}
			else {
				q = (uint32_t)(((uint64_t)master * ratio) >> 31);
				inc = (uint32_t)(((uint64_t)inc * ratio) >> 31);
			}
			q += restart;
		}
	}
	const float finc = (float)inc, inverse = inc ? 1.f / finc : 0.f, gl = amp * s.left, gr = amp * s.right;
	Emit e{sums, tail, n, gl, gr, false};
	// What's still to come from the block before
	float waiting = 0.f;
	if (tailed) {
		float was[7];
		for (int k = 0; k < 7; k++)
			was[k] = tail[k], waiting += tail[k], tail[k] = 0.f;
		for (int k = 0; k < 7; k++)
			e.put(k, was[k]);
	}
	if (w.jumps || waiting != 0.f) {
		float slope = 0.f;
		for (int k = 0; k < w.jumps; k++)
			slope -= w.j[k];
		slope *= finc * kCycle_;
		const float at = (w.jumps ? w.line(q) : 0.f) - kLate * slope - waiting;
		sums.side[0].at += at * gl, sums.side[0].slope += slope * gl;
		if (sums.stereo)
			sums.side[1].at += at * gr, sums.side[1].slope += slope * gr;
	}
	const bool smooth = w.triangle || w.table;
	if (smooth && !out.any) {
		for (int i = 0; i < n; i++)
			out.l[i] = 0.f;
		if (sums.stereo)
			for (int i = 0; i < n; i++)
				out.r[i] = 0.f;
		out.any = true;
	}
	if (!synced) {
		const uint64_t span = (uint64_t)inc * (uint32_t)n;
		for (int k = 0; k < w.jumps; k++)
			for (uint64_t d = (uint64_t)(uint32_t)(w.at[k] - q - 1u) + 1u; d <= span; d += 1ull << 32)
				e.jumpAt((float)d * inverse - 1.f, w.j[k]);
		if (w.triangle) { // its corners rounded (polyBLAMP), which only counts once they come often
			const float corner = finc * kCycle_ * (4.f / 6.f);
			float g = corner; // (at the bottom, then at the top)
			for (int k = 0; k < 2; k++, g = -g)
				for (uint64_t d = (uint64_t)(uint32_t)((k ? 0x80000000u : 0u) - q - 1u) + 1u; d <= span; d += 1ull << 32) {
					const float t = (float)d * inverse - 1.f + kLate;
					const int i = (int)t + 1;
					const float a = (float)i - t, b = 1.f - a, m1 = g * a * a * a, p0 = g * b * b * b;
					e.put(i - 1, m1), e.put(i, p0 - m1), e.put(i + 1, -p0);
				}
		}
		if (smooth) {
			uint32_t p = q - 3u * inc - (inc >> 1);
			float *const l = out.l, *const r = out.r;
			const float g = w.triangle ? 1.f / 2147483648.f : w.gain, a = g * gl, b = g * gr;
			const bool two = sums.stereo;
			int i = 0;
			if (carried) // (it was synced until now)
				for (carried = false; i < 3 && i < n; i++) {
					p += inc;
					l[i] += carry[i] * gl;
					if (two) r[i] += carry[i] * gr;
				}
			if (w.triangle)
				for (; i < n; i++) {
					p += inc;
					const uint32_t c = (uint32_t)((int32_t)p >> 31);
					const float v = (float)(int32_t)(((p ^ c) - c) - 0x40000000u);
					l[i] += v * a;
					if (two) r[i] += v * b;
				}
			else if (two)
				for (; i < n; i++) {
					p += inc;
					const float v = w.read(p);
					l[i] += v * a, r[i] += v * b;
				}
			else {
				const Pair* const t = w.table;
				const int down = w.shift, up = 32 - down;
				for (; i < n; i++) {
					p += inc;
					const Pair x = t[p >> down];
					l[i] += (float)((int32_t)x.v * 65536 + (int32_t)x.d * (int32_t)((p << up) >> 16)) * a;
				}
			}
		}
		tailed = e.any;
		return;
	}
	// Synced. From one restart to the next: the jumps up to it, then the one the restart itself makes
	const uint64_t masterSpan = (uint64_t)masterInc * (uint32_t)n;
	const float masterInverse = masterInc ? 1.f / (float)masterInc : 0.f;
	uint64_t next = (uint64_t)(0u - master - 1u) + 1u;
	float t = -1.f, buffer[64 + 3];
	int i = 0; // (the smooth part's next sample: half a sample before i, 3 later)
	if (smooth)
		for (int k = 0; k < 3; k++)
			buffer[k] = carried ? carry[k] : w.smooth(q + inc * (uint32_t)(k + 1) - 3u * inc - (inc >> 1));
	for (;;) {
		const bool last = next > masterSpan;
		const float to = last ? (float)(n - 1) : (float)next * masterInverse - 1.f;
		const float long_ = (to - t) * finc;
		const uint64_t span = long_ > 0.f ? (uint64_t)long_ : 0u;
		for (int k = 0; k < w.jumps; k++)
			for (uint64_t d = (uint64_t)(uint32_t)(w.at[k] - q - 1u) + 1u; d <= span; d += 1ull << 32)
				e.jumpAt(t + (float)d * inverse, w.j[k]);
		if (smooth) {
			uint32_t p = q + (uint32_t)(int32_t)(int64_t)(((float)i - 0.5f - t) * finc);
			for (; i < n && (last || (float)i - 0.5f < to); i++, p += inc)
				buffer[i + 3] = w.smooth(p);
		}
		q += (uint32_t)span;
		if (last)
			break;
		float j = w.jumps ? w.line(restart) - w.line(q) : 0.f;
		if (smooth) {
			const float s_ = w.smooth(restart) - w.smooth(q);
			j += s_;
			const float when = to + kLate;
			int at = (int)when;
			at += (float)at < when;
			e.put(at, -s_);
		}
		e.jumpAt(to, j);
		q = restart, t = to, next += 1ull << 32;
	}
	if (s.sync)
		phase = q;
	if (smooth) {
		for (int k = 0; k < n; k++)
			out.l[k] += buffer[k] * gl;
		if (sums.stereo)
			for (int k = 0; k < n; k++)
				out.r[k] += buffer[k] * gr;
		for (int k = 0; k < 3; k++)
			carry[k] = buffer[n + k];
	}
	carried = smooth;
	tailed = e.any;
}
void sumOut(const SawSums::Side& s, float* x, int n, bool any) {
	float v = s.at;
	const float slope = s.slope, *d = s.d + 1;
	if (any)
		for (int i = 0; i < n; i++)
			v += slope, v += d[i], x[i] += v;
	else
		for (int i = 0; i < n; i++)
			v += slope, v += d[i], x[i] = v;
}

// --- FM (Voice::renderSineWaveWithFeedback() and its two others there) -----------------------------------------------
namespace {
INLINE_ int32_t mul(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 32); }
INLINE_ int32_t mulAdd(int32_t to, int32_t a, int32_t b) { return (int32_t)((((int64_t)to << 32) + (int64_t)a * b + 0x80000000ll) >> 32); }
INLINE_ int32_t sine(uint32_t phase, uint32_t shift) {
	const uint32_t p = (phase >> 8) + shift;
	const Pair e = kSine[(p >> 16) & 255u];
	return (int32_t)((uint32_t)(int32_t)e.v << 16) + (int32_t)e.d * (int32_t)(p & 0xFFFFu);
}
INLINE_ uint32_t fed(int32_t last, int32_t by) {
	const int32_t f = mul(last, by), most = (1 << 21) - 1;
	return (uint32_t)(f > most ? most : f < -most - 1 ? -most - 1 : f);
}
} // namespace
void fmSine(FmOp& o, int32_t* to, int n, bool add) {
	uint32_t p = o.phase;
	const uint32_t inc = o.increment;
	int32_t level = o.level, last = o.last;
	const int32_t step = o.step, by = o.feedback;
	if (by)
		for (int i = 0; i < n; i++) {
			level += step;
			last = sine(p += inc, fed(last, by));
			to[i] = add ? mulAdd(to[i], last, level) : mul(last, level);
		}
	else if (add)
		for (int i = 0; i < n; i++)
			level += step, to[i] += mul(sine(p += inc, 0), level);
	else
		for (int i = 0; i < n; i++)
			level += step, to[i] = mul(sine(p += inc, 0), level);
	o.phase = p, o.last = by ? last : o.last, o.level = level;
}
void fmThrough(FmOp& o, int32_t* io, int n) {
	uint32_t p = o.phase;
	const uint32_t inc = o.increment;
	int32_t level = o.level, last = o.last;
	const int32_t step = o.step, by = o.feedback;
	if (by)
		for (int i = 0; i < n; i++) {
			level += step;
			last = sine(p += inc, (uint32_t)io[i] + fed(last, by));
			io[i] = mul(last, level);
		}
	else
		for (int i = 0; i < n; i++)
			level += step, io[i] = mul(sine(p += inc, (uint32_t)io[i]), level);
	o.phase = p, o.last = by ? last : o.last, o.level = level;
}
void fmAdd(FmOp& o, const int32_t* by_, int32_t* to, int n) {
	uint32_t p = o.phase;
	const uint32_t inc = o.increment;
	int32_t level = o.level, last = o.last;
	const int32_t step = o.step, by = o.feedback;
	if (by)
		for (int i = 0; i < n; i++) {
			level += step;
			last = sine(p += inc, (uint32_t)by_[i] + fed(last, by));
			to[i] = mulAdd(to[i], last, level);
		}
	else
		for (int i = 0; i < n; i++)
			level += step, to[i] += mul(sine(p += inc, (uint32_t)by_[i]), level);
	o.phase = p, o.last = by ? last : o.last, o.level = level;
}

void fold(float* x, int n, int32_t level) {
	// (in whole numbers: past 0.76 the Deluge's wraps round, which is half of its sound)
	const int64_t more = (int64_t)level + 214748364;
	const int32_t by = more > 0x7FFFFFFF ? 0x7FFFFFFF : (int32_t)more;
	const auto twice = [](int32_t v) INLINE_LAMBDA_ {
		const int32_t v2 = (int32_t)((uint32_t)mul(v, v) << 1), v3 = (int32_t)((uint32_t)mul(v2, v) << 1);
		return (int32_t)(((uint32_t)mul(1610612735, v) - (uint32_t)v3) << 3);
	};
	for (int i = 0; i < n; i++) {
		int32_t v = mul(by, (int32_t)x[i]);
		v = v > 0x7FFFFF ? 0x7FFFFFFF : v < -0x800000 ? (int32_t)0x80000000 : (int32_t)((uint32_t)v << 8);
		x[i] = (float)(twice(twice(v)) >> 7);
	}
}
static uint32_t noiseNow = 380116160u;
void seedNoise(uint32_t seed) { noiseNow = seed; }
void noiseAdd(float* x, int n, float amp) {
	uint32_t s = noiseNow;
	const float g = amp * kCycle_;
	for (int i = 0; i < n; i++)
		s = s * 69069u + 1234567u, x[i] += (float)(int32_t)s * g;
	noiseNow = s;
}
} // namespace fm1
