// SPDX-License-Identifier: GPL-3.0-only
// BRIBERING on the FM-1 (rings.h).
//
// Portions Copyright 2015 Emilie Gillet (Mutable Instruments Rings and stmlib, MIT licence):
// Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
// documentation files (the "Software"), to deal in the Software without restriction, including without limitation the
// rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to
// permit persons to whom the Software is furnished to do so, subject to the following conditions: The above copyright
// notice and this permission notice shall be included in all copies or substantial portions of the Software.
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE
// WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
// COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
// OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
#include "rings.h"
#include "rings_tables.h"
#include "tables.h"
#include "this_core.h"
#include <algorithm>
#include <cstring>
#ifndef RARE
#define RARE __attribute__((noinline))
#endif
namespace fm1 {
namespace {
constexpr float kPi = 3.14159265358979f, kSr = 44100.f;
constexpr float kScale = 8192.f, kBack = 1.f / kScale; ///< The strings' 16 bits: 4 is full scale
constexpr float kGain[Rings::MODELS] = {1.4f, 1.0f, 1.4f, 0.7f, 1.0f}; ///< Rings' models into its limiter
constexpr float kChords2[11][2] = {{0, -12}, {0, 2}, {0, 3}, {0, 4}, {0, 5}, {0, 7}, {0, 9}, {0, 10}, {0, 11}, {0, 12}, {-12, 12}};
constexpr float kChords[11][4] = {{-12, 0, 0.01f, 12}, {-12, 6.99f, 7, 12}, {-12, 5, 7, 12}, {-12, 3, 11.99f, 12}, {-12, 3, 10, 12}, {-12, 3, 10, 14},
                                  {-12, 3, 10, 17}, {-12, 2, 9, 16}, {-12, 4, 11, 14}, {-12, 4, 7, 11}, {-12, 4, 7, 12}};
inline float absOf(float x) { return x < 0.f ? -x : x; }
inline float clampTo(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }
/// 2^x, close to 1 as exact as a float is
RARE float exp2Of(float x) {
	x = clampTo(x, -126.f, 126.f);
	const int32_t k = (int32_t)(x + 127.5f) - 127;
	const float r = x - (float)k;
	const uint32_t bits = (uint32_t)(k + 127) << 23;
	float scale;
	memcpy(&scale, &bits, 4);
	return scale + scale * (r * (0.69314718f + r * (0.24022651f + r * (0.05550411f + r * (0.00961813f + r * (0.00133336f + r * 0.00015404f))))));
}
RARE float log2Of(float x) {
	uint32_t bits;
	memcpy(&bits, &x, 4);
	const int32_t e = (int32_t)((bits >> 23) & 0xFF) - 127;
	bits = (bits & 0x007FFFFFu) | 0x3F800000u;
	float m;
	memcpy(&m, &bits, 4);
	const float t = (m - 1.f) / (m + 1.f), t2 = t * t;
	return (float)e + t * (2.8853901f + t2 * (0.9617967f + t2 * (0.5770780f + t2 * 0.4121653f)));
}
inline float ratioOf(float semitones) { return exp2Of(semitones * (1.f / 12.f)); }
inline float tanDirty(float f) { return f * (kPi + 3.736e-01f * kPi * kPi * kPi * f * f); }
RARE float tanAccurate(float f) {
	constexpr float p3 = kPi * kPi * kPi, p5 = p3 * kPi * kPi, p7 = p5 * kPi * kPi, p9 = p7 * kPi * kPi, p11 = p9 * kPi * kPi;
	const float f2 = f * f;
	return f * (kPi + f2 * (3.333314036e-01f * p3 + f2 * (1.333923995e-01f * p5 + f2 * (5.33740603e-02f * p7 + f2 * (2.900525e-03f * p9 + f2 * 9.5168091e-03f * p11)))));
}
/// (1 + cos(2 pi phase)) / 2, phase 0 to 1
float hump(float phase) {
	const float x = phase - 0.5f, x2 = x * x, y = x * (3.1406f + x2 * (-5.1369f + x2 * 2.2998f));
	return y * y;
}
/// Rings' stiffness table: how the partials stretch for STRUCTURE
RARE float stiffnessOf(float g) {
	if (g < 0.25f)
		return (g - 0.25f) * 0.25f;
	if (g < 0.3f)
		return 0.f;
	if (g < 0.9f)
		return 0.01f * exp2Of((g - 0.3f) * (2.005f * 3.32192809f / 0.6f)) - 0.01f;
	g = (g - 0.9f) * 10.f;
	return 2.f - hump(g * g * 0.5f);
}
float squash(float x) {
	const bool under = x < 0.5f;
	x = under ? 2.f * x : 2.f - 2.f * x;
	x *= x, x *= x, x *= x, x *= x;
	return under ? x * 0.5f : 1.f - 0.5f * x;
}
/// sin for a phase with a cycle 2^32, 1 full scale
inline float sineOf(uint32_t phase) {
	const uint32_t at = phase >> 24;
	const float way = (float)((phase >> 8) & 0xFFFFu) * (1.f / 65536.f), a = (float)sineWaveSmall[at];
	return (a + ((float)sineWaveSmall[at + 1] - a) * way) * (1.f / 32768.f);
}
inline uint32_t cycles(float x) { return (uint32_t)(int32_t)(x * 1073741824.f) << 2; } ///< x -2 to 2
inline void put(int16_t* m, Rings::Line& l, float x) {
	const float want = x * kScale + l.err;
	int32_t v = (int32_t)(want + (want < 0.f ? -0.5f : 0.5f));
	v = v > 32767 ? 32767 : v < -32768 ? -32768 : v;
	const float e = want - (float)v;
	l.err = e > 0.5f || e < -0.5f ? 0.f : e;
	int16_t* const p = m + l.at;
	p[l.to] = (int16_t)v;
	if (l.to < 3)
		p[l.size + l.to] = (int16_t)v;
	if (++l.to == l.size)
		l.to = 0;
}
/// Where back samples ago is. back 1 is the last one put in
inline const int16_t* past(const int16_t* m, const Rings::Line& l, int32_t back) {
	int32_t i = (int32_t)l.to - back;
	return m + l.at + (i < 0 ? i + l.size : i);
}
} // namespace

void Rings::LowPass::set(float g, float r) {
	const float h = 1.f / (1.f + (r + g) * g);
	one = 2.f * (1.f - g * g) * h, two = -(1.f + (g - r) * g) * h, gain = g * g * h;
}
inline float Rings::LowPass::run(float x) {
	const float y = gain * (x + 2.f * x1 + x2) + one * y1 + two * y2;
	x2 = x1, x1 = x, y2 = y1, y1 = y;
	return y;
}
inline float Rings::noise() {
	rng = rng * 1664525u + 1013904223u;
	return (float)(int32_t)(rng ^ 0x80000000u) * (1.f / 2147483648.f);
}
RARE void Rings::reset(uint32_t seed) {
	memset(this, 0, sizeof *this);
	rng = seed, silent = true, model = MODELS;
}
RARE void Rings::begin(int m) { // Rings::startModel(): it sets its resonators up again
	const uint32_t seed = rng;
	const int32_t hold = holdoff;
	reset(seed);
	model = (uint8_t)m, holdoff = hold, silent = false;
	limiter = 0.5f, position = -1.f, fresh = true;
	if (m == FM)
		fm.keyDamping = -1.f;
}
void Rings::tuneExciter(const RingsSettings& s) {
	if (s.brightness == tunedBright && absOf(f0 - tunedTo) <= 0.004f * tunedTo)
		return;
	tunedBright = s.brightness, tunedTo = f0;
	const float c = s.brightness * (2.f - s.brightness);
	cutoff = std::min(f0 * ratioOf((c - 0.5f) * 96.f), 0.499f);
	exciter.set(tanDirty(cutoff), 1.f / 1.5f);
}
/// The bow's noise and a pulse through the excitation filter. False if that's silence
bool Rings::excite(float bow, float pulse, float* x, int n) {
	LowPass f = exciter;
	if (bow <= 0.f && pulse == 0.f && absOf(f.y1) + absOf(f.y2) < 1e-7f) {
		exciter.x1 = exciter.x2 = exciter.y1 = exciter.y2 = 0.f;
		return false;
	}
	for (int i = 0; i < n; i++) {
		x[i] = f.run((bow > 0.f ? noise() * bow : 0.f) + pulse);
		pulse = 0.f;
	}
	exciter = f;
	return true;
}

// --- The modes: each a band pass whose step (d) is kept beside where it is (y), so a low one stays in tune ----------------

__attribute__((noinline)) void ringing(Rings::Mode& m, float* out, int n) {
	float y = m.y, d = m.d;
	const float a2 = m.a2, w = m.k, g = m.gain;
	do {
		d = a2 * d - w * y, y += d;
		*out++ += y * g;
	} while (--n);
	m.y = y, m.d = d;
}
__attribute__((noinline)) void bowed(Rings::Mode& m, const float* dx, float* out, int n) {
	float y = m.y, d = m.d;
	const float a2 = m.a2, w = m.k, b0 = m.b0, g = m.gain;
	do {
		d = a2 * d - w * y + b0 * *dx++, y += d;
		*out++ += y * g;
	} while (--n);
	m.y = y, m.d = d;
}
void Rings::modal(const RingsSettings& s, bool strike, float* out, int n) {
	tuneExciter(s);
	const bool shaped = known && s.structure == was.structure && s.brightness == was.brightness && s.damping == was.damping;
	if (!shaped) { // the partials and how long each rings
		float stiffness = stiffnessOf(s.structure), harmonic = 1.f, stretch = 1.f;
		float q = 500.f * exp2Of(s.damping * (4.f * 3.32192809f));
		float less = 1.f - s.structure;
		less *= less, less *= less, less *= less;
		const float b = s.brightness * s.brightness * (1.f - 0.2f * less);
		float loss = b * (2.f - b) * 0.85f + 0.15f;
		const float more = s.structure * (2.f - s.structure) * 0.1f;
		for (Mode& m : mode) {
			m.partial = harmonic * stretch, m.q = q;
			stretch += stiffness;
			stiffness *= stiffness < 0.f ? 0.93f : 0.98f;
			loss += more * (1.f - loss);
			harmonic += 1.f;
			q *= loss;
		}
	}
	if (!shaped || f0 != modesAt) {
		modesAt = f0;
		int count = kModes;
		while (count > 0 && mode[count - 1].partial * f0 >= 0.49f)
			count--;
		for (int i = modes; i < count; i++)
			mode[i].y = mode[i].d = 0.f;
		if (count != modes)
			position = -1.f;
		modes = (uint8_t)count;
		constexpr float kA = 3.260e-01f * kPi * kPi * kPi, kB = 1.823e-01f * kPi * kPi * kPi * kPi * kPi;
		for (int i = 0; i < count; i++) {
			Mode& m = mode[i];
			const float f = m.partial * f0, f2 = f * f, g = f * (kPi + f2 * (kA + f2 * kB));
			const float q = 1.f + f * m.q, both = 1.f / (q + g * (1.f + g * q)), g2 = 2.f * g, gh2 = g2 * both * q;
			m.b0 = gh2 * 0.0625f;
			m.a2 = 1.f - g2 * both;  // d' = a2 d - k y + in; y' = y + d'
			m.k = gh2 * g2;
		}
	}
	float dx[64];
	const bool fed = excite(s.bow * s.bow * 0.5f, strike ? 0.25f * exp2Of(cutoff * cutoff * 2.f) / cutoff : 0.f, dx, n);
	if (fed)
		for (int i = 0; i < n; i++) { // (the band passes' x - x'')
			const float x = dx[i];
			dx[i] = x - in2;
			in2 = in1, in1 = x;
		}
	else
		in1 = in2 = 0.f;
	float step[kModes];
	const bool moves = s.position != position, jump = position < 0.f;
	if (moves) { // the pickup's gain on each mode, odd less even
		position = s.position;
		float f = s.position - 0.25f, sign = 16.f;
		if (f < 0.f)
			f = -f;
		else if (f > 0.5f)
			f -= 0.5f;
		else
			sign = -16.f;
		const float c = sign * f * (1.f - 2.f * f);
		float a = 0.5f, b = c * 0.25f;
		for (int i = 0; i < modes; i++) {
			const float to = i & 1 ? -0.5f - a : 0.5f + a;
			step[i] = jump ? 0.f : (to - mode[i].gain) / (float)n;
			if (jump)
				mode[i].gain = to;
			const float next = c * b - a;
			a = b, b = next;
		}
	}
	for (int i = 0; i < n; i++)
		out[i] = 0.f;
	for (int k = 0; k < modes; k++) {
		Mode& m = mode[k];
		if (!fed && absOf(m.y) + absOf(m.d) < 2e-6f) {
			m.y = m.d = 0.f;
			if (moves)
				m.gain += step[k] * (float)n;
			continue;
		}
		if (moves && !jump) {
			float y = m.y, d = m.d, g = m.gain;
			for (int i = 0; i < n; i++) {
				d = m.a2 * d - m.k * y + (fed ? m.b0 * dx[i] : 0.f), y += d;
				out[i] += y * (g += step[k]);
			}
			m.y = y, m.d = d, m.gain = g;
		}
		else if (fed)
			bowed(m, dx, out, n);
		else
			ringing(m, out, n);
	}
}

// --- The strings --------------------------------------------------------------------------------------------------------

/// What a string's damping makes of its settings at its pitch now
RARE void Rings::tuneString(String& g) {
	g.key = g.freq;
	const float d = g.damping, lf = d * (2.f - d);
	const float rt60 = 0.07f * kSr * exp2Of(lf * 8.f);
	float coefficient = ratioOf(std::max(-120.f * g.delay / rt60, -127.f)), bright = g.bright * g.bright;
	float semitones = std::min(24.f + d * d * 48.f + bright * 24.f, 84.f), f = std::min(g.freq * ratioOf(semitones), 0.499f);
	if (d >= 0.95f) { // on to ringing for ever
		const float to = 20.f * (d - 0.95f);
		coefficient += to * (1.f - coefficient), bright += to * (1.f - bright), f += to * (0.4999f - f), semitones += to * (128.f - semitones);
	}
	g.outer = (1.f - bright) * 0.25f * coefficient, g.middle = (1.f + bright) * 0.5f * coefficient;
	g.damp.set(tanAccurate(f), 2.f);
	const float x = ratioOf(-semitones); // Rings' table of the filter's delay: atan(x) / pi of the string's
	g.less = 1.f - x * (1.f - x * x * (0.33333333f - x * x * 0.2f)) * (1.f / kPi);
}
/// Each string's line as long as its lowest note needs, and what's over shared out: bends and glides have room
RARE void Rings::layOut(float lowest, int samples, int count) {
	const bool one = model == STRING;
	float need[kStrings], all = 0.f;
	for (int k = 0; k < count; k++) {
		String& g = string[k];
		g.octaveUp = false;
		need[k] = std::min(1.f / (g.ratio * lowest), 2044.f) * (one ? 1.5f : 1.f);
		all += need[k];
	}
	const float room = (float)(samples - kComb - 12 * (count + one));
	while (all * 1.02f > room) { // (a very low note: the longest string an octave up)
		int most = 0;
		for (int k = 1; k < count; k++)
			if (need[k] > need[most])
				most = k;
		all -= need[most] *= 0.5f;
		string[most].octaveUp = true;
	}
	const float more = std::min(room / all, 2.5f);
	int at = kComb;
	auto line = [&](Line& l, float size) {
		l.at = (uint16_t)at, l.size = (uint16_t)std::min((int32_t)size + 8, (int32_t)2060), l.to = 0, l.err = 0.f;
		at += l.size + 3;
	};
	for (int k = 0; k < count; k++)
		line(string[k].line, one ? need[k] * more * (1.f / 1.5f) : need[k] * more);
	if (one)
		line(stretch, need[0] * more * (0.5f / 1.5f));
	memset(this->room() + kComb, 0, (size_t)(at - kComb) * sizeof(int16_t));
}

// A string's passes over a run of samples. Each keeps few enough numbers for the registers
/// What comes round, between the samples (Hermite's four, a b d e), and what goes in
__attribute__((noinline)) void readRun(const int16_t* p, const float* in, float* y, int n, float a, float b, float d, float e) {
	float x2 = (float)p[0], x1 = (float)p[1], x0 = (float)p[2];
	p += 3;
	do {
		const float next = (float)*p++;
		*y++ = *in++ + next * a + x0 * b + x1 * d + x2 * e;
		x2 = x1, x1 = x0, x0 = next;
	} while (--n);
}
/// The damping: three samples' mean, then its low pass
__attribute__((noinline)) void dampRun(Rings::LowPass& f, float* y, int n, float outer, float middle, float& s1, float& s2) {
	const float one = f.one, two = f.two;
	outer *= f.gain, middle *= f.gain;
	float a = s1, b = s2, x1 = f.x1 * f.gain, x2 = f.x2 * f.gain, y1 = f.y1, y2 = f.y2;
	do {
		const float in = *y, x = middle * a + outer * (in + b);
		b = a, a = in;
		const float now = x + 2.f * x1 + x2 + one * y1 + two * y2;
		x2 = x1, x1 = x, y2 = y1, y1 = now;
		*y++ = now;
	} while (--n);
	const float back = f.gain > 1e-12f ? 1.f / f.gain : 0.f;
	s1 = a, s2 = b, f.x1 = x1 * back, f.x2 = x2 * back, f.y1 = y1, f.y2 = y2;
}
/// Into the line, what rounding leaves out of a sample into the next
__attribute__((noinline)) float writeRun(int16_t* to, const float* y, int n, float err) {
	do {
		const float want = *y++ * kScale + err;
		int32_t v = (int32_t)(want + (want < 0.f ? -0.5f : 0.5f));
		err = want - (float)v;
		if (v > 32767 || v < -32768)
			v = v < 0 ? -32768 : 32767, err = 0.f;
		*to++ = (int16_t)v;
	} while (--n);
	return err;
}
/// The string less its pickup, way of a sample further back than p[1]
__attribute__((noinline)) void pickRun(const int16_t* p, const float* y, float* out, int n, float way, float step) {
	way *= kBack, step *= kBack;
	float far = (float)*p++;
	do {
		const float near = (float)*p++;
		way += step;
		*out += *y++ - near * kBack - (far - near) * way;
		out++;
		far = near;
	} while (--n);
}

/// How far the curved bridge bends a string
inline float bridge(float s) { return s > 0.025f ? 2.f * (s - 0.025f) : s < -0.025f ? 3.f * (s + 0.025f) : 0.f; }

void Rings::strings(const RingsSettings& s, bool strike, float lowest, int samples, float* out, int n) {
	const int count = model == STRING ? 1 : s.strings >= 4 ? 4 : 2;
	const bool stale = !known || s.structure != was.structure || s.brightness != was.brightness || s.damping != was.damping || s.strings != was.strings;
	if (known && s.strings != was.strings)
		fresh = true;
	if (stale) { // what each string is tuned to and how it rings
		float offset[kStrings] = {};
		if (model == CHORD) { // STRUCTURE picks it, not at once where two meet
			const float c = s.structure * 10.f, h = c > (float)chord ? -0.1f : 0.1f;
			chord = (uint8_t)std::clamp<int32_t>((int32_t)(c + h + 0.5f), 0, 10);
			for (int k = 0; k < count; k++)
				offset[k] = count == 2 ? kChords2[chord][k] : kChords[chord][k];
		}
		else if (model == SYMPATHETIC) {
			constexpr float kNotes[9] = {0.f, -12.f, -7.01955f, 0.f, 7.01955f, 12.f, 19.01955f, 24.f, 24.f};
			float to = s.structure;
			for (int k = 1; k < std::min(count, 3); k++) {
				const float note = to * 7.f;
				to += (1.f - to) * 0.2f;
				const int32_t i = std::clamp<int32_t>((int32_t)note, 0, 7);
				offset[k] = kNotes[i] + (kNotes[i + 1] - kNotes[i]) * squash(note - (float)i);
			}
			offset[3] = 0.013f;
		}
		for (int k = 0; k < count; k++) {
			String& g = string[k];
			float b = s.brightness, d = s.damping;
			g.glide = 0.f;
			if (k) {
				b *= 2.f - b, b *= 2.f - b;
				d = 0.7f + s.damping * 0.27f;
				const float left = 1.f - ratioOf((b - 1.f) * 36.f);
				g.glide = left > 1e-6f ? log2Of(left) * (1.f / 24.f) : 0.f;
			}
			g.ratio = ratioOf(offset[k]), g.bright = b;
			g.damping = d + (float)k / (float)count * (0.95f - d);
		}
	}
	if (strike || fresh) { // the lines, if there are none this long
		bool fits = !fresh;
		for (int k = 0; k < count && fits; k++)
			fits = std::min(1.f / (string[k].ratio * std::min(lowest, f0)), 2044.f) * (string[k].octaveUp ? 0.5f : 1.f) <= (float)string[k].line.size - 5.f;
		if (!fits) {
			layOut(std::min(lowest, f0), samples, count);
			for (int k = 0; k < count; k++) {
				String& g = string[k];
				memset(&g.damp, 0, sizeof g.damp);
				g.s1 = g.s2 = 0.f;
				g.now = std::min(g.now, (float)(g.line.size - 4) * (model == STRING ? 1.5f : 1.f)), g.pickup = std::min(g.pickup, (float)(g.line.size - 4));
			}
			struck = 0.f, bent = 0.f;
		}
	}
	const bool still = !fresh;
	for (int k = 0; k < count; k++) {
		String& g = string[k];
		const float to = g.ratio * f0, off = to - g.freq;
		g.freq = !still || g.glide == 0.f || absOf(off) < 1e-5f * to ? to : g.freq + off * (1.f - exp2Of(g.glide * (float)n));
		g.delay = clampTo(1.f / g.freq, 4.f, 2044.f) * (g.octaveUp ? 0.5f : 1.f);
		if (stale || !still || absOf(g.freq - g.key) > 0.004f * g.key)
			tuneString(g);
		g.going = clampTo(g.delay * g.less - 1.f, 2.f, (float)(g.line.size - 4) * (model == STRING ? 1.5f : 1.f));
	}
	// What goes in: the bow, and the pluck, a burst of noise through a comb and a low pass
	tuneExciter(s);
	float x[64];
	bool fed = excite(s.bow * s.bow * 0.5f * (count == 1 ? 0.70710678f : count == 2 ? 0.5f : 0.35355339f), 0.f, x, n);
	int16_t* const m = room();
	if (strike) {
		const float ratio = s.position * 0.9f + 0.05f;
		float period = ratio / f0;
		pluckLeft = (int32_t)period;
		while (period >= 255.f)
			period *= 0.5f;
		pluckPeriod = std::max(period, 1.f), pluckGain = (1.f - s.position) * 0.8f;
		plucker.set(tanDirty(std::min(cutoff * 8.f, 0.499f)), 1.f);
		if (!plucks) {
			memset(m, 0, kComb * sizeof(int16_t));
			plucker.x1 = plucker.x2 = plucker.y1 = plucker.y2 = 0.f;
			plucks = true;
		}
	}
	if (plucks) {
		const int32_t di = (int32_t)pluckPeriod;
		const float df = pluckPeriod - (float)di, ga = pluckGain * (1.f - df) * (1.f / 4096.f), gb = pluckGain * df * (1.f / 4096.f);
		float most = 0.f;
		for (int i = 0; i < n; i++) {
			float y = pluckLeft > 0 ? noise() : 0.f;
			pluckLeft -= pluckLeft > 0;
			y += ga * (float)m[(pluckAt - di) & (kComb - 1)] + gb * (float)m[(pluckAt - di - 1) & (kComb - 1)];
			m[pluckAt] = (int16_t)std::clamp<int32_t>((int32_t)(y * 4096.f), -32767, 32767);
			pluckAt = (pluckAt + 1) & (kComb - 1);
			y = plucker.run(y) - pluckDc;
			pluckDc += y * (10.f / kSr);
			most = std::max(most, absOf(y));
			x[i] = fed ? x[i] + y : y;
		}
		fed = true;
		plucks = pluckLeft > 0 || most >= 2e-4f;
	}
	if (!fed)
		for (int i = 0; i < n; i++)
			x[i] = 0.f;
	// The inharmonic string's bridge, stiffness and noise
	float curving = 0.f, blocking = 0.f, noisy = 0.f, point = 0.f, all = 0.f, slow = 0.f, scale = 0.f;
	if (model == STRING) {
		const float d = s.structure < 0.24f ? (s.structure - 0.24f) * 4.166f : s.structure > 0.26f ? (s.structure - 0.26f) * 1.35135f : 0.f;
		if (d < -0.03f)
			blocking = -d, curving = d * d * 0.01f;
		if (d > 0.f)
			point = d * (2.f - d) * 0.475f, all = -0.618f * d / (0.15f + d);
		if (d > 0.75f)
			noisy = 16.f * (d - 0.75f) * (d - 0.75f) * 0.025f, slow = ratioOf((s.brightness - 1.f) * 48.f), scale = 1.f / (0.2f + slow);
		const float shortest = still ? std::min(string[0].now, string[0].going) : string[0].going;
		if (shortest * point < 4.f || shortest * (1.f - point) < 5.f || std::max(string[0].going, still ? string[0].now : 0.f) * point > (float)(stretch.size - 5))
			point = 0.f;
	}
	const float per = 1.f / (float)n, wobble = (0.5f - absOf(0.5f - s.position)) * 0.9f;
	constexpr float kLfo[kStrings] = {0.f, 0.35f / kSr, 0.211f / kSr, 0.171f / kSr};
	float struckBy[64];
	for (int k = 0; k < count; k++) {
		String& g = string[k];
		float place = s.position;
		if (k) {
			place += hump(g.lfo) * wobble;
			g.lfo += kLfo[k] * (float)n;
			if (g.lfo >= 1.f)
				g.lfo -= 1.f;
		}
		const float pickTo = clampTo(g.delay * (0.5f - 0.98f * absOf(place - 0.5f)), 1.f, (float)(g.line.size - 4)); // (a note bent far below where it began)
		if (!still)
			g.now = g.going, g.pickup = pickTo;
		float delay = g.now, pick = g.pickup;
		const float step = (g.going - delay) * per, pickStep = (pickTo - pick) * per;
		g.now = g.going, g.pickup = pickTo;
		Line l = g.line;
		LowPass f = g.damp;
		float s1 = g.s1, s2 = g.s2;
		const float outer = g.outer, middle = g.middle, most = (float)(l.size - 4);
		const bool plain = curving == 0.f && noisy == 0.f && point == 0.f;
		int i = 0;
		if (!k)
			memset(out, 0, (size_t)n * sizeof(float));
		if (plain && absOf(pickStep) < 0.02f && std::min(delay, g.going) >= 24.f && std::max(delay, g.going) <= most) {
			// As below, a pass for each part, in runs that hear nothing they have written themselves
			for (int c; i < n; i += c) {
				const int to = l.to, di = (int)std::min(delay, g.going), ci = (int)pick;
				int from = to - di - 2, tap = to - ci;
				from += from < 0 ? l.size : 0, tap += tap < 0 ? l.size : 0;
				c = std::min({n - i, di - 2, l.size - to, l.size - tap, to < 3 ? 3 - to : n});
				float y[64];
				if (step == 0.f) {
					c = std::min(c, l.size - from);
					const float fr = delay - (float)di, f2 = fr * fr, f3 = f2 * fr, a = (f2 - 0.5f * (fr + f3)) * kBack, b = (1.f - 2.5f * f2 + 1.5f * f3) * kBack,
					            d = (0.5f * fr + 2.f * f2 - 1.5f * f3) * kBack, e = 0.5f * (f3 - f2) * kBack;
					readRun(m + l.at + from, x + i, y, c, a, b, d, e);
				}
				else
					for (int j = 0; j < c; j++) {
						delay += step;
						const int32_t whole = (int32_t)delay;
						const float fr = delay - (float)whole;
						int32_t place = to + j - whole - 2;
						place += place < 0 ? l.size : 0;
						const int16_t* const t = m + l.at + place;
						const float x2 = (float)t[0], x1 = (float)t[1], x0 = (float)t[2], half = (x1 - (float)t[3]) * 0.5f, v = x0 - x1, w = half + v, a = w + v + (x2 - x0) * 0.5f;
						y[j] = ((((a * fr) - (w + a)) * fr + half) * fr + x0) * kBack + x[i + j];
					}
				dampRun(f, y, c, outer, middle, s1, s2);
				int16_t* const put = m + l.at + to;
				l.err = writeRun(put, y, c, l.err);
				for (int j = to; j < to + c && j < 3; j++)
					m[l.at + l.size + j] = m[l.at + j];
				pickRun(m + l.at + tap, y, out + i, c, pick - (float)ci, pickStep);
				if (!k)
					memcpy(struckBy + i, out + i, (size_t)c * sizeof(float));
				pick += pickStep * (float)c;
				l.to = (uint16_t)(to + c == l.size ? 0 : to + c);
			}
		}
		for (; i < n; i++) {
			delay += step;
			float at = delay, ap = 0.f;
			if (!plain) {
				if (noisy > 0.f)
					wander += slow * (noise() * scale - wander), at += at * wander * noisy;
				else if (curving > 0.f)
					at -= at * bent * curving;
				ap = at * point;
				at -= ap;
			}
			at = at < 2.f ? 2.f : at > most ? most : at;
			const int32_t di = (int32_t)at;
			const float fr = at - (float)di;
			const int16_t* const p = past(m, l, di + 2);
			const float x2 = (float)p[0], x1 = (float)p[1], x0 = (float)p[2], c = (x1 - (float)p[3]) * 0.5f, v = x0 - x1, w = c + v, a = w + v + (x2 - x0) * 0.5f;
			float y = ((((a * fr) - (w + a)) * fr + c) * fr + x0) * kBack;
			if (!plain) {
				if (point > 0.f) {
					const float read = (float)*past(m, stretch, std::clamp<int32_t>((int32_t)ap, 1, stretch.size - 1)) * kBack, write = y + read * all;
					put(m, stretch, write);
					y = read - write * all;
				}
				if (blocking > 0.f) {
					acLow += 20.f / kSr * (y - acLow);
					y -= acLow * blocking;
					bent = bridge(y);
				}
			}
			y += x[i];
			const float fir = middle * s1 + outer * (y + s2);
			s2 = s1, s1 = y;
			const float now = f.run(fir);
			put(m, l, now);
			pick += pickStep;
			const int32_t ci = (int32_t)pick;
			const int16_t* const q = past(m, l, ci + 1); // (the newest is one back)
			const float near = (float)q[1], sound = now - (near + ((float)q[0] - near) * (pick - (float)ci)) * kBack;
			if (k)
				out[i] += sound;
			else
				out[i] = struckBy[i] = sound;
		}
		g.line = l, g.damp = f, g.s1 = s1, g.s2 = s2;
		if (k == 0 && count > 1) { // the others hear the struck one, a sample late
			const float share = count == 4 ? 0.2f / 4.f : 0.2f / 2.f;
			float before = struck;
			for (int i = 0; i < n; i++) {
				x[i] = before;
				before = struckBy[i] * share;
			}
			struck = before;
		}
	}
	fresh = false;
}

// --- FM -----------------------------------------------------------------------------------------------------------------

void Rings::fmVoice(const RingsSettings& s, bool strike, float* out, int n) {
	auto& o = fm;
	if (strike)
		o.amp = o.bright = 1.f;
	if (s.damping != o.keyDamping || s.structure != o.keyStructure) {
		o.keyDamping = s.damping, o.keyStructure = s.structure;
		o.ampKeep = -9.965784f / (0.1f * kSr) * ratioOf(s.damping * -96.f); // log2, a sample
		o.brightKeep = -9.965784f / (0.1f * kSr) * ratioOf(s.damping * -84.f);
		const float x = std::min(s.structure, 0.9999f) * 128.f;
		const int32_t i = (int32_t)x;
		o.ratio = ratioOf(((float)kFmQuantizer[i] + (float)(kFmQuantizer[i + 1] - kFmQuantizer[i]) * (x - (float)i)) * 0.001f - 12.f);
	}
	const float reach = s.damping < 0.9f ? 1.f : (1.f - s.damping) * 10.f, b = s.brightness * s.brightness;
	const float lo = std::max(b * 2.f - 1.f, 0.f), hi = std::min(2.f * b, 1.f), slew = 0.005f + hi * 0.015f;
	const float pitch = std::min(f0 * o.ratio, 0.5f), turned = (s.position - 0.5f) * 2.f;
	const bool toPitch = s.position < 0.5f;
	const float fed = 0.25f * turned * turned * (toPitch ? 2.f * pitch : 1.f);
	const uint32_t carrierInc = cycles(f0), modInc = cycles(pitch);
	// Its envelopes, a step for all n: how they fall, and Rings' follower on the bow, whose noise it reads as 1.16 times as strong
	const float t = (float)n;
	if (s.bow > 0.f || o.follow > 1e-6f) {
		auto toward = [t](float& v, float to, float up, float down) { v += (to - v) * (1.f - exp2Of(t * (to > v ? up : down))); };
		toward(o.follow, 1.16031f * 0.5f * s.bow * s.bow, -0.0165451f, -0.0052030f);
		toward(o.centroid, s.bow > 0.f ? 0.90646f : 0.f, -0.0740011f, -0.0014434f);
		const float a = o.follow;
		toward(o.amp, a, -0.0740011f, o.ampKeep);
		toward(o.bright, o.centroid * 2.f * a * (2.f - a), -0.0145005f, o.brightKeep);
	}
	else
		o.amp *= exp2Of(t * o.ampKeep), o.bright *= exp2Of(t * o.brightKeep);
	const float target = (lo + hi * (0.5f + reach * (o.bright - 0.5f))) * 2.f, level = 1.f + reach * (o.amp - 1.f);
	const int part = strike || absOf(level - o.level) > 0.05f ? 8 : n; // a note's start bends: in shorter lines
	uint32_t carrier = o.carrier, modulator = o.modulator;
	float prev = o.prev;
	for (int at = 0; at < n; at += part) {
		const int count = std::min(part, n - at);
		const float per = 1.f / (float)count, from = o.amount;
		o.amount = from + clampTo(target - from, -slew * (float)count, slew * (float)count);
		const float left = exp2Of((float)count * log2Of(1.f - (0.005f + 0.0225f * (from + o.amount)))), was_ = o.level;
		o.level = level + left * (was_ - level);
		float amount = from, gain = was_;
		const float amountStep = (o.amount - from) * per, gainStep = (o.level - was_) * per;
		for (int i = at; i < at + count; i++) {
			const uint32_t feed = cycles(prev * fed);
			modulator += modInc + (toPitch ? feed : 0u);
			amount += amountStep;
			carrier += carrierInc;
			const float y = sineOf(carrier + cycles(clampTo(sineOf(toPitch ? modulator : modulator + feed) * amount, -1.9999f, 1.9999f)));
			prev += 0.1f * (y - prev);
			out[i] = y * (gain += gainStep);
		}
	}
	o.carrier = carrier, o.modulator = modulator, o.prev = prev;
}

/// Rings' limiter, then the drive
void Rings::finish(const RingsSettings& s, float* out, int n) {
	const float pre = kGain[model], d = s.drive, gain = 0.8f * (1.f + d * d * 15.f), makeup = 1.f / (1.f + d * 1.5f);
	float highest = 0.f;
	for (int at = 0; at < n; at += 8) {
		const int end = std::min(at + 8, n);
		float peak = 0.f;
		for (int i = at; i < end; i++)
			peak = std::max(peak, absOf(out[i]));
		peak *= pre;
		highest = std::max(highest, peak);
		limiter += (peak - limiter) * (peak > limiter ? 0.33657776f : 1.59981e-4f);
		const float limit = limiter > 1.f ? 1.f / limiter : 1.f, by = pre * gain * limit, top = peak * gain * limit;
		if (top < 0.875f) { // x (27 + x^2) / (27 + 9 x^2), as it is that far up
			const float t2 = top * top, one = by * makeup * (1.f - t2 * t2 * (0.03035f - 0.01156f * t2)), three = makeup * by * by * by * (-0.2963f + t2 * (0.1221f - 0.0341f * t2));
			for (int i = at; i < end; i++) {
				const float x = out[i];
				out[i] = x * (one + three * x * x);
			}
		}
		else
			for (int i = at; i < end; i++) {
				const float x = clampTo(out[i] * by, -3.f, 3.f), x2 = x * x;
				out[i] = x * (27.f + x2) / (27.f + 9.f * x2) * makeup;
			}
	}
	// 128 samples at a time, as the Deluge looks: a low note's swings are further apart than 64
	heard = std::max(heard, highest), heardFor += n;
	if (heardFor >= 128) {
		level = std::max(heard, level * exp2Of((float)heardFor * (-1.f / 32.f)));
		heard = 0.f, heardFor = 0;
	}
}

bool Rings::render(const RingsSettings& s, float* out, int n, float pitch, float lowest, int samples) {
	const bool strike = strikes;
	if (s.model != model)
		begin(s.model);
	strikes = false;
	if (strike)
		holdoff = 4410, ended = false, silent = false;
	const bool bowed = s.bow > 0.f;
	if (silent && !bowed) {
		for (int i = 0; i < n; i++)
			out[i] = 0.f;
		ended = true;
		return false;
	}
	silent = false;
	f0 = clampTo(pitch, 1.f / 2048.f, 0.45f);
	if (model == MODAL)
		modal(s, strike, out, n);
	else if (model == FM)
		fmVoice(s, strike, out, n);
	else
		strings(s, strike, std::max(lowest, 1.f / 2048.f), samples, out, n);
	was = s, known = true;
	finish(s, out, n);
	if (!(level < 1000.f)) { // a resonator thrown about the whole range has run away: it starts again
		begin(model);
		for (int i = 0; i < n; i++)
			out[i] = 0.f;
		return true;
	}
	if (holdoff > 0)
		holdoff -= n;
	else if (heardFor == 0)
		ended = level < 3.75e-3f && !bowed, silent = level < 1.25e-6f && !bowed;
	return !ended;
}
} // namespace fm1
