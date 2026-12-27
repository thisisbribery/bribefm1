#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# After eng_fm1_through.py: BROOG's and BRASH101's oscillators as straight lines and edges (bribe/edges.h) while nothing
# moves them inside a block, and one sample at a time otherwise: this machine has no NEON, only a shim for it.
from pathlib import Path
R = Path(__file__).resolve().parent.parent / "bench" / "src_eng" / "dsp" / "drum_synth"
def sub(f, a, b, n=1):
    p = R / f; s = p.read_text(); assert s.count(a) == n, (f, a, s.count(a)); p.write_text(s.replace(a, b))
def cut(f, a, z, b):
    """from a up to z (kept) becomes b"""
    p = R / f; s = p.read_text(); assert s.count(a) == 1, (f, a); i = s.index(a); j = s.index(z, i); p.write_text(s[:i] + b + s[j:])
B, H = "broog.cpp", "brash101.cpp"

# BROOG ------------------------------------------------------------------------------------------------------------------
sub(B, "namespace deluge::dsp::drum_synth::broog {\n", '#include "edges.h"\nnamespace deluge::dsp::drum_synth::broog {\n')
sub(B, "constexpr TriTable kTri{};\n", """constexpr TriTable kTri{};
/// The same lines as a + b x (phase / 2): two loads, a multiply and a sum
struct TriLines {
	float ab[kTriPoints][2];
	constexpr TriLines() : ab{} {
		for (int32_t i = 0; i < kTriPoints; i++) {
			const double rise = static_cast<double>(kTri.v[i + 1]) - kTri.v[i];
			ab[i][0] = static_cast<float>(kTri.v[i] - rise * i);
			ab[i][1] = static_cast<float>(rise * kTriPoints / 2147483648.0);
		}
	}
};
constexpr TriLines kTriLines{};
""")
# (the NEON four at a time, and its test, go: what's left is oscLoop()'s own one at a time)
cut(B, "/// Whether four samples from phase p0 on", "/// One oscillator over a buffer: added into out", "")
cut(B, "	const uint32_t inc = o.inc;\n	const bool fast = incs == nullptr", "	phaseRef = phase;\n}\n\nvoid oscPass(", """	const uint32_t inc = o.inc;
	for (int32_t i = 0; i < n; i++) {
		phase += (incs != nullptr) ? incs[i] : inc;
		const float w = shapeAt<S>(o, phase);
		gain += dGain;
		out[i] += gain * w;
		if (raw != nullptr) {
			raw[i] = w;
		}
	}
""")
sub(B, "/// Scratch for one render: oscillator 3's samples", """/// An oscillator with nothing moving it: its lines and edges into e, and a triangle's table into out. False: too high
bool straight(fm1::Edges& e, const OscRun& o, uint32_t& phaseRef, float gain, float* out, int32_t n, bool& any) {
	const uint32_t p0 = phaseRef, inc = o.inc;
	if (inc >= (1u << 29)) {
		return false;
	}
	phaseRef = p0 + inc * static_cast<uint32_t>(n);
	const float p = static_cast<float>(p0) * kInvCycle, invInc = 1.f / static_cast<float>(inc);
	auto saw = [&](float g) {
		e.at += g * (1.f - 2.f * p);
		e.slope -= 2.f * g * o.dt;
	};
	if (o.shape == Shape::SAW || o.shape == Shape::REVERSE) {
		const float g = o.shape == Shape::SAW ? gain : -gain, h = 2.f * g;
		saw(g);
		fm1::Edges::each(p0, inc, invInc, n, [&](int32_t i, float a) { e.step(i, a, h, h); });
		return true;
	}
	if (o.shape == Shape::RECT) {
		const float h = 2.f * gain * o.level;
		e.at += gain * (o.level * kSign[p0 < o.duty] - o.centre);
		fm1::Edges::each(p0, inc, invInc, n, [&](int32_t i, float a) { e.step(i, a, h, h); });
		fm1::Edges::each(p0 - o.duty, inc, invInc, n, [&](int32_t i, float a) { e.step(i, a, -h, -h); });
		return true;
	}
	// The triangle, and the shark tooth: a triangle and a sawtooth
	const bool shark = o.shape == Shape::SHARK;
	const float tri = shark ? gain * kSharkTri : gain, jump = shark ? 2.f * gain * kSharkSaw : 0.f, h = jump + tri * kTriJump;
	if (shark) {
		saw(gain * kSharkSaw);
	}
	const float bend = tri * kTriResetSlope * o.dt * (1.f / 6.f);
	fm1::Edges::each(p0, inc, invInc, n, [&](int32_t i, float a) {
		const float b = 1.f - a;
		e.step(i, a, jump, h);
		e.corner(i, bend * a * a * a, bend * b * b * b);
	});
	if (o.corner) {
		const float turn = tri * kTriCornerSlope * o.dt * (1.f / 6.f);
		fm1::Edges::each(p0 - kCornerPhase, inc, invInc, n, [&](int32_t i, float a) {
			const float b = 1.f - a;
			e.corner(i, turn * a * a * a, turn * b * b * b);
		});
	}
	uint32_t phase = p0;
	if (any) {
		for (int32_t i = 0; i < n; i++) {
			phase += inc;
			const float* const ab = kTriLines.ab[phase >> 25];
			out[i] += (ab[0] + ab[1] * static_cast<float>(static_cast<int32_t>(phase >> 1))) * tri;
		}
	}
	else {
		for (int32_t i = 0; i < n; i++) {
			phase += inc;
			const float* const ab = kTriLines.ab[phase >> 25];
			out[i] = (ab[0] + ab[1] * static_cast<float>(static_cast<int32_t>(phase >> 1))) * tri;
		}
		any = true;
	}
	return true;
}

/// Scratch for one render: oscillator 3's samples""")
sub(B, "void renderChunk(Voice& v, const Settings& s, const OscRun& o1", """/// The noise into out (overwriting), its level times scale: kKind 0 white in its band, 1 pink in its (red for the
/// modulation), 2 white, with pink for the modulation
template <int kKind>
void noise(Voice& v, float* out, int32_t n, Scratch& sc, float dg, float scale) {
	constexpr float lpA = kKind == 1 ? kPinkLp : kWhiteLp, hpA = kKind == 1 ? kPinkHp : kWhiteHp;
	uint32_t seed = v.seed;
	float pk0 = v.pink[0], pk1 = v.pink[1], pk2 = v.pink[2], red = v.red, band = v.band, bandHp = v.bandHp;
	float g = v.noiseGain * (scale * hpA);
	dg *= scale * hpA;
	for (int32_t i = 0; i < n; i++) {
		seed ^= seed << 13;
		seed ^= seed >> 17;
		seed ^= seed << 5;
		const float w = static_cast<float>(static_cast<int32_t>(seed)) * (kWhiteScale / 2147483648.f);
		float src = w;
		if constexpr (kKind != 0) {
			pk0 = kPinkPoles[0] * pk0 + w * kPinkGains[0];
			pk1 = kPinkPoles[1] * pk1 + w * kPinkGains[1];
			pk2 = kPinkPoles[2] * pk2 + w * kPinkGains[2];
			const float pink = 0.25f * (pk0 + pk1 + pk2 + w * 0.1848f);
			red = kRed[0] * red + kRed[1] * pink;
			sc.modNoise[i] = kKind == 1 ? red : pink;
			if constexpr (kKind == 1) {
				src = pink;
			}
		}
		band += (src - band) * lpA;
		const float d = band - bandHp;
		bandHp += (1.f - hpA) * d;
		g += dg;
		out[i] = g * d;
	}
	v.seed = seed;
	v.pink = {pk0, pk1, pk2};
	v.red = red;
	v.band = band;
	v.bandHp = bandHp;
}

void renderChunk(Voice& v, const Settings& s, const OscRun& o1""")
sub(B, "	std::fill_n(out, n, 0.f);\n\n	// Oscillator 3 first", """	constexpr float kTake = 2.f * kCouplingG, kOut = 1.f - kCouplingG;
	const bool hear1 = above0(target[0]) || above0(v.gain[0]);
	const bool hear2 = above0(target[1]) || above0(v.gain[1]);
	const auto still = [](float x) { return (std::bit_cast<uint32_t>(x) << 1) == 0; };
	if (!modulating && !fmOn && !(s.sync && hear2) && still(step[0]) && still(step[1]) && still(step[2])
	    && o1.inc < (1u << 29) && o2.inc < (1u << 29) && o3.inc < (1u << 29)) {
		fm1::Edges e;
		e.clear(n);
		bool any = false;
		if (noiseHeard) {
			s.pink ? noise<1>(v, out, n, sc, step[3], kOut) : noise<0>(v, out, n, sc, step[3], kOut);
			any = true;
		}
		const OscRun* const o[3] = {&o1, &o2, &o3};
		const bool hear[3] = {hear1, hear2, run3};
		for (int32_t k = 0; k < 3; k++) {
			if (hear[k]) {
				straight(e, *o[k], v.osc[k].phase, v.gain[k] * kOut, out, n, any);
			}
			else if (k < 2) { // (3 stops when it isn't heard)
				v.osc[k].phase += k == 0 ? o1.inc * static_cast<uint32_t>(n) : 0u;
			}
		}
		v.osc3 = run3 ? naive(o3, v.osc[2].phase) : 0.f;
		v.noiseGain += step[3] * n;
		float hp = v.hp * kOut;
		any ? e.run<true>(out, n, hp, kTake) : e.run<false>(out, n, hp, kTake);
		v.hp = hp * (1.f / kOut);
		return;
	}
	// The noise, and what the modulation takes of it: pink (white selected) or red (pink)
	if (noiseHeard || modNoise) {
		s.pink ? noise<1>(v, out, n, sc, step[3], 1.f)
		: modNoise ? noise<2>(v, out, n, sc, step[3], 1.f) : noise<0>(v, out, n, sc, step[3], 1.f);
	}
	else {
		std::fill_n(out, n, 0.f);
	}

	// Oscillator 3 first""")
cut(B, "	// The noise: white in its band, or pink in its;", "	// The modulation, from oscillator 3's sample before each one", "")
sub(B, "	const bool hear1 = above0(target[0]) || above0(v.gain[0]);\n	const bool hear2 = above0(target[1]) || above0(v.gain[1]);\n	const uint32_t phase1", "	const uint32_t phase1")
sub(B, "	constexpr float kKeep = 1.f - 2.f * kCouplingG, kTake = 2.f * kCouplingG, kOut = 1.f - kCouplingG;\n	float hp = v.hp;", "	float hp = v.hp;")
cut(B, "	int32_t i = 0;\n	for (; i + 4 <= n; i += 4) {\n		const float x0 = out[i], x1", "	v.hp = hp;\n}", """	for (int32_t i = 0; i < n; i++) {
		const float y = out[i] - hp;
		hp += kTake * y;
		out[i] = y * kOut;
	}
""")

# BRASH101 ---------------------------------------------------------------------------------------------------------------
sub(H, "namespace deluge::dsp::drum_synth::brash101 {\n", '#include "edges.h"\nnamespace deluge::dsp::drum_synth::brash101 {\n')
sub(H, """	uint32_t phase = v.phase, count = v.count, pwPhase = v.pwPhase;
	float aPulse = v.pulse, aSaw = v.saw, aSub = v.sub;
""", """	uint32_t phase = v.phase, count = v.count, pwPhase = v.pwPhase;
	float aPulse = v.pulse, aSaw = v.saw, aSub = v.sub;
	const bool noisy = bitsOf(noiseT) != 0u || bitsOf(v.noise) != 0u;
	if (((bitsOf(dPulse) | bitsOf(dSaw) | bitsOf(dSub)) << 1) == 0u && inc < (1u << 29) && n <= fm1::Edges::kMax
	    && dPw < static_cast<int32_t>(inc >> 1) && dPw > -static_cast<int32_t>(inc >> 1)) {
		// Nothing's level moves: the VCO as lines and edges, through the coupling cap in the same pass
		constexpr float kTake = 2.f * kDcG, kOut = 1.f - kDcG;
		aPulse *= kOut, aSaw *= kOut, aSub *= kOut;
		fm1::Edges e;
		e.clear(n);
		const float pos = static_cast<float>(phase) * (1.f / 4294967296.f);
		e.at = aSaw * (2.f * pos - 1.f) + aPulse * kSign[phase >= pwPhase] + aSub * sub[count & 3u];
		e.slope = 2.f * aSaw * cps;
		const float rise = 2.f * (aPulse - aSaw);
		uint32_t c = count;
		if (phase < inc) {
			c--; // (that edge is the last block's: its count was taken there)
		}
		fm1::Edges::each(phase, inc, invDt * (1.f / 4294967296.f), n, [&](int32_t i, float a) {
			const float h = rise + aSub * (sub[(c + 1u) & 3u] - sub[c & 3u]);
			c++;
			e.step(i, a, h, h);
			if (i < n) {
				count = c;
			}
		});
		if (bitsOf(aPulse) << 1) {
			const float r = static_cast<float>(static_cast<int32_t>(inc) - dPw) * (invDt * (1.f / 4294967296.f)), h = -2.f * aPulse;
			const uint32_t step = inc - static_cast<uint32_t>(dPw);
			// (a: how far past, by the oscillator's own step, as its polyBLEP has it)
			fm1::Edges::each(phase - pwPhase, step, 1.f / static_cast<float>(step), n,
			                 [&](int32_t i, float a) { e.stepMoving(i, a * r, r, h, h); });
		}
		phase += inc * static_cast<uint32_t>(n);
		float dc = v.dc * kOut;
		uint32_t seed = v.seed;
		if (noisy) {
			float a = v.noise * (kOut / 2147483648.f);
			const float da = dNoise * (kOut / 2147483648.f);
			for (int32_t i = 0; i < n; i++) {
				a += da;
				seed = seed * 196314165u + 907633515u;
				out[i] = static_cast<float>(static_cast<int32_t>(seed)) * a;
			}
			e.run<true>(out, n, dc, kTake);
		}
		else {
			e.run<false>(out, n, dc, kTake);
		}
		v.phase = phase;
		v.count = count & 3u;
		v.pwPhase = pwTarget;
		v.noise = noiseT;
		v.dc = dc * (1.f / kOut);
		v.seed = seed;
		return;
	}
""")
