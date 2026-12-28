// SPDX-License-Identifier: GPL-3.0-only
// (dsp/dx/{dx7note,env,pitchenv,fm_core,fm_op_kernel,EngineMkI}.cpp there, which are msfa's, copyright 2012 Google Inc.,
// and Dexed's, 2013-2017 Pascal Gauthier, Apache 2.0)
#include "dx.h"
#include "dx_tables.h"
#include <cmath>
#define IN_ __attribute__((always_inline)) inline
namespace fm1 {
namespace {
using namespace dx;
template <class T> IN_ T least(T a, T b) { return a < b ? a : b; }
template <class T> IN_ T most(T a, T b) { return a > b ? a : b; }
IN_ int32_t mul(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 32); }
constexpr int32_t kLfoUnit = 571, kAudible = 1120, kEnvMax = 1 << 14, kPitchUnit = (int32_t)(16777216.0 / (21.3 * 44100.0) + 0.5);
constexpr uint32_t kHz = (uint32_t)(4294967296.0 / 44100.0 * 32768.0 + 0.5);

/// 2 to the x (24 bits after the point) in 30 bits after the point, x's whole part left out
IN_ int32_t expOf(int32_t x) {
	const int32_t* const e = kExp + ((x >> 14) & 1023);
	return e[0] + (int32_t)(((int64_t)(e[1] - e[0]) * (x & 16383)) >> 14);
}
int32_t scaled(int level) { return level >= 20 ? 28 + level : kLevel[level]; }
int32_t valueOf(uint32_t phase, int wave) {
	const int32_t at = (int32_t)phase;
	switch (wave) {
	case 1:
		return (int32_t)(~phase ^ 0x80000000u) >> 8;
	case 2:
		return (int32_t)(phase ^ 0x80000000u) >> 8;
	case 3:
		return ((~at) >> 7) & (1 << 24);
	case 0: // (the triangle too, there)
	case 4: {
		const Line e = kSin[phase >> 23];
		const int32_t sine = (int32_t)((uint32_t)(int32_t)e.v << 16) + e.d * (int32_t)((phase >> 7) & 0xFFFFu);
		return (1 << 23) + (sine >> 8);
	}
	default:
		return 1 << 23;
	}
}
int32_t curved(int group, int depth, int curve) {
	const int32_t scale = curve == 0 || curve == 3 ? (group * depth * 329) >> 12 : (kCurve[least(group, 32)] * depth * 329) >> 15;
	return curve < 2 ? -scale : scale;
}

// --- The operators ---------------------------------------------------------------------------------------------------

/// Where they are: 32 bits a cycle. What modulates them has 24
struct Run { uint32_t phase, step; int32_t gain, rise; };
enum From { NOTHING, BUS, ITSELF };
template <From from, bool add> __attribute__((noinline)) void modern(Run r, const int32_t* by, int32_t* to, int32_t n, int32_t* last, int shift) {
	const Line* const t = kSin;
	int32_t before = 0, y = 0;
	if (from == ITSELF)
		before = last[0], y = last[1];
	int32_t gain = r.gain * 2;
	const int32_t rise = r.rise * 2;
	for (int32_t* const end = to + n; to != end; to++) {
		uint32_t p = r.phase;
		if (from == BUS)
			p += (uint32_t)*by++ << 8;
		if (from == ITSELF) {
			p += (uint32_t)((before + y) >> shift) << 8;
			before = y;
		}
		gain += rise;
		const Line e = t[p >> 23];
		y = mul((int32_t)((uint32_t)(int32_t)e.v << 16) + e.d * (int32_t)((p >> 7) & 0xFFFFu), gain);
		*to = add ? *to + y : y;
		r.phase += r.step;
	}
	if (from == ITSELF)
		last[0] = before, last[1] = y;
}
/// MARK I's sine: the chip's log sine and exponential
IN_ int32_t chipSine(uint32_t p, int32_t env) {
	uint32_t at = (p >> 20) & 2047u;
	at = at < 1024 ? at : 2047 - at;
	const uint32_t sum = kSinLog[at] + ((p >> 16) & 0x8000u) + (uint32_t)env;
	const uint32_t sign = (uint32_t)((int32_t)(sum << 16) >> 31);
	const uint32_t y = (uint32_t)kSinExp[sum & 1023u] >> ((sum >> 10) & 31u);
	return (int32_t)((y ^ sign) << 13);
}
template <From from, bool add> __attribute__((noinline)) void markOne(Run r, const int32_t* by, int32_t* to, int32_t n, int32_t* last, int shift) {
	int32_t before = 0, y = 0;
	if (from == ITSELF)
		before = last[0], y = last[1];
	for (int32_t* const end = to + n; to != end; to++) {
		uint32_t p = r.phase;
		if (from == BUS)
			p += (uint32_t)*by++ << 8;
		if (from == ITSELF) {
			p += (uint32_t)((before + y) >> shift) << 8;
			before = y;
		}
		r.gain += r.rise;
		y = chipSine(p, r.gain);
		*to = add ? *to + y : y;
		r.phase += r.step;
	}
	if (from == ITSELF)
		last[0] = before, last[1] = y;
}
/// Two or three operators in one loop of feedback (algorithms 6 and 4)
__attribute__((noinline)) void markLoop(Run* r, int count, int32_t* to, int32_t n, int32_t* last, int shift) {
	int32_t before = last[0], y = last[1];
	for (int32_t i = 0; i < n; i++) {
		uint32_t by = (uint32_t)((before + y) >> shift) << 8;
		before = y;
		for (int k = 0; k < count; k++) {
			r[k].gain += r[k].rise;
			y = chipSine(r[k].phase + by, r[k].gain);
			r[k].phase += r[k].step;
			by = (uint32_t)y << 8;
		}
		to[i] = y;
	}
	last[0] = before, last[1] = y;
}
} // namespace

// --- A sound's -------------------------------------------------------------------------------------------------------

void DxPatch::run(int32_t n) {
	const int rate = p[RATE];
	int32_t by = rate == 0 ? 1 : (165 * rate) >> 6;
	by *= by < 160 ? 11 : 11 + ((by - 160) >> 4);
	lfoPhase += (uint32_t)(n * kLfoUnit * by);
}
int32_t DxPatch::lfo() const { return valueOf(lfoPhase, p[WAVE]); }

// --- A voice's -------------------------------------------------------------------------------------------------------

void Dx::stageOf(const DxPatch& patch, int k, int stage) {
	Op& o = op[k];
	const uint8_t* const p = patch.p + 21 * k;
	o.stage = (uint8_t)stage;
	if (stage >= 4)
		return;
	const int newLevel = p[4 + stage];
	o.target = most(((scaled(newLevel) >> 1) << 6) + o.most - 4256, 16) * 65536;
	o.rising = o.target > o.level;
	const int rate = least(((p[stage] * 41) >> 6) + o.scaling, 63);
	const bool silentStart = stage == 0 && newLevel == 0;
	if (o.target == o.level || silentStart) {
		const int still = least(p[stage] + o.scaling, 99);
		o.still = still < 77 ? kStatic[still] : 20 * (99 - still);
		if (still < 77 && silentStart)
			o.still /= 20;
	}
	else
		o.still = 0;
	o.rate = (4 + (rate & 3)) * (1 << (2 + (rate >> 2)));
}
void Dx::pitchStageOf(const DxPatch& patch, int stage) {
	pitchStage = (uint8_t)stage;
	if (stage >= 4)
		return;
	const uint8_t* const p = patch.p + 126;
	pitchTarget = (int32_t)kPitch[least<int>(p[4 + stage], 99)] * (1 << 19);
	pitchRising = pitchTarget > pitch;
	pitchRate = kPitchRate[least<int>(p[stage], 99)] * kPitchUnit;
}
/// Each operator's place above the note, or its own frequency
void Dx::tune(const DxPatch& patch) {
	const float at = (float)(50857777 + ((1 << 24) / 12) * note);
	const float ratio = 0.0209f * std::exp(-0.396f * (at / 16777216.f)) / 7.f;
	for (int k = 0; k < 6; k++) {
		const uint8_t* const p = patch.p + 21 * k;
		const int fine = p[19], detune = p[20];
		if (p[17]) {
			op[k].base = (4458616 * ((p[18] & 3) * 100 + fine)) >> 3;
			op[k].base += detune > 7 ? 13457 * (detune - 7) : 0;
			continue;
		}
		const int chance = ((int)op[k].detune * patch.p[DxPatch::RANDOM]) >> 17;
		int32_t base = (int32_t)(ratio * at * (float)(detune - 7 + chance));
		base += kCoarse[p[18] & 31];
		if (fine)
			base += (int32_t)std::floor(24204406.323123f * std::log(1.f + 0.01f * (float)fine) + 0.5f);
		op[k].base = base;
	}
}
void Dx::levels(const DxPatch& patch, int k) {
	const uint8_t* const p = patch.p + 21 * k;
	const int offset = note - p[8] - 17;
	int level = scaled(p[16]) + (offset >= 0 ? curved((offset + 1) / 3, p[10], p[12]) : curved(-(offset - 1) / 3, p[9], p[11]));
	level = least(127, level) * 32;
	level += ((p[15] * (kVelocity[least<int>(velocity, 127) >> 1] - 239) + 7) >> 3) * 16;
	op[k].most = (int16_t)most(0, level);
	op[k].scaling = (int8_t)((p[13] * least(31, most(0, note / 3 - 7))) >> 3);
}
void Dx::start(DxPatch& patch, int n, int v, int32_t (*chance)()) {
	note = (uint8_t)n, velocity = (uint8_t)v, edition = patch.edition;
	for (int k = 0; k < 6; k++) {
		levels(patch, k);
		op[k].level = 0;
		stageOf(patch, k, 0);
		op[k].detune = (int16_t)(chance() >> 16);
		op[k].gain = 0;
	}
	tune(patch);
	down = true;
	pitch = (int32_t)kPitch[least<int>(patch.p[126 + 7], 99)] * (1 << 19);
	pitchStageOf(patch, 0);
	if (patch.p[DxPatch::KEY_SYNC])
		patch.lfoPhase = 0x7FFFFFFFu;
	for (Op& o : op)
		o.phase = patch.p[DxPatch::SYNC] ? 0 : (uint32_t)chance() << 8;
	delay = 0;
}
void Dx::release(const DxPatch& patch) {
	if (!down)
		return;
	down = false;
	for (int k = 0; k < 6; k++)
		stageOf(patch, k, 3);
	pitchStageOf(patch, 3);
}
/// The numbers have changed under a note
void Dx::update(const DxPatch& patch) {
	edition = patch.edition;
	tune(patch);
	for (int k = 0; k < 6; k++) {
		levels(patch, k);
		if (down) // (as there: it goes on from its third stage)
			stageOf(patch, k, 2);
	}
}

bool Dx::render(const DxPatch& patch, int32_t* out, int32_t* room, int32_t n, uint32_t increment, int32_t ampMod) {
	const uint8_t* const p = patch.p;
	if (edition != patch.edition)
		update(patch);
	// The LFO's delay
	int32_t faded = 1 << 24;
	{
		const int d = 99 - p[DxPatch::DELAY];
		int32_t a = (16 + (d & 15)) << (1 + (d >> 4));
		if (delay >= 0x80000000u)
			a = most(0x80, a & 0xFF80);
		const uint64_t to = (uint64_t)delay + (d == 99 ? ~0u : (uint32_t)(kLfoUnit * a)) * (uint32_t)n;
		if (to <= ~0u)
			delay = (uint32_t)to, faded = delay < 0x80000000u ? 0 : (int32_t)((delay >> 7) & 0xFFFFFFu);
	}
	const int32_t lfo = patch.lfo();
	// Its pitch: envelope and LFO
	static const uint8_t kPitchSense[8] = {0, 10, 20, 33, 55, 92, 153, 255};
	const uint32_t depth = (uint32_t)((p[DxPatch::PITCH_DEPTH] * 165) >> 6) * (uint32_t)faded;
	const int32_t swing = (int32_t)((uint32_t)kPitchSense[p[DxPatch::PITCH_SENSE] & 7] * (uint32_t)(lfo - (1 << 23))); // (round and round, as there)
	int32_t bend = (int32_t)(((int64_t)depth * swing) >> 39);
	bend = bend < 0 ? -bend : bend;
	bend = swing < 0 ? -bend : bend;
	if (pitchStage < 3 || (pitchStage < 4 && !down)) {
		pitch += pitchRising ? n * pitchRate : -n * pitchRate;
		if (pitchRising ? pitch >= pitchTarget : pitch <= pitchTarget) {
			pitch = pitchTarget;
			pitchStageOf(patch, pitchStage + 1);
		}
	}
	bend += pitch;
	// Its tremolo
	uint32_t tremolo = (uint32_t)(((int64_t)((p[DxPatch::AMP_DEPTH] * 165) >> 6) * faded) >> 8);
	tremolo = (uint32_t)(((int64_t)tremolo * ((1 << 24) - lfo)) >> 24);

	int32_t level[6];
	uint32_t step[6];
	for (int k = 0; k < 6; k++) {
		Op& o = op[k];
		const uint8_t* const own = p + 21 * k;
		if (o.still) {
			o.still -= n;
			if (o.still <= 0) {
				o.still = 0;
				stageOf(patch, k, o.stage + 1);
			}
		}
		if ((o.stage < 3 || (o.stage < 4 && !down)) && !o.still) {
			if (o.rising) {
				if (o.level < (1716 << 16))
					o.level = 1716 << 16;
				o.level += (((17 << 24) - o.level) >> 24) * o.rate * n;
			}
			else
				o.level -= o.rate * n;
			if (o.rising ? o.level >= o.target : o.level <= o.target) {
				o.level = o.target;
				stageOf(patch, k, o.stage + 1);
			}
		}
		if (!((p[DxPatch::SWITCHES] >> k) & 1)) {
			level[k] = 0, step[k] = 0;
			continue;
		}
		const int32_t up = own[17] ? o.base : o.base + bend;
		const int32_t whole = up >> 24, part = expOf(up);
#ifdef DX_EXACT // (the comparison with the Deluge's own code: a frequency in its 24 bits)
		step[k] = (uint32_t)DX_EXACT(own[17] ? o.base : o.base + bend + DX_EXACT_AT) << 8;
		(void)part, (void)whole;
#else
		if (own[17]) // (a frequency, in Hz)
			step[k] = (uint32_t)(((uint64_t)(uint32_t)part * kHz) >> 32) >> least(31, most(0, 13 - whole));
		else
			step[k] = (uint32_t)(((uint64_t)increment * (uint32_t)part) >> least(63, most(0, 30 - whole)));
#endif
		int32_t now = o.level;
		static const int32_t kAmpSense[4] = {0, 4342338, 7171437, 16777216};
		if (const int32_t sense = kAmpSense[own[14] & 3]) {
			const uint32_t by = (uint32_t)(((uint64_t)tremolo * (uint32_t)sense) >> 24);
			const uint32_t to = (uint32_t)std::exp((float)by / 262144.f * 0.07f + 12.2f);
			now -= (int32_t)(uint32_t)(((uint64_t)now * ((uint64_t)to << 4)) >> 28);
			now += (sense >> 16) * ampMod;
		}
		level[k] = now;
	}

	// The operators
	const int algorithm = p[DxPatch::ALGORITHM] & 31, feedback = p[DxPatch::FEEDBACK] & 7;
	const bool mark = p[DxPatch::MODE] == 2 || (p[DxPatch::MODE] == 0 && feedback && (algorithm == 3 || algorithm == 5));
	const int shift = feedback ? 8 - feedback : 16;
	const uint8_t* const flags = kAlgorithm + 6 * algorithm;
	bool filled[3] = {true, false, false};
	const int32_t inverse = (1 << 30) / n;
	bool sounds = false;
	for (int k = 0; k < 6; k++) {
		const int flag = mark && k == 0 && feedback && (algorithm == 3 || algorithm == 5) ? 0xC4 : flags[k];
		bool add = flag & 4;
		const int in = (flag >> 4) & 3, bus = flag & 3;
		int32_t* const to = bus ? room + (bus - 1) * n : out;
		const auto runOf = [&](int i) __attribute__((always_inline)) {
			Op& o = op[i];
			Run r{o.phase, step[i], o.gain, 0};
			if (mark) {
				r.gain = o.gain ? o.gain : kEnvMax - 1;
				o.gain = kEnvMax - (level[i] >> 14);
			}
			else {
				const int32_t x = level[i] - (14 << 24), e = expOf(x), down_ = 6 - (x >> 24);
				o.gain = down_ > 31 ? 0 : e >> down_;
			}
			return r;
		};
		Run r = runOf(k);
		const int32_t next = op[k].gain;
		r.rise = (int32_t)(((int64_t)(next - r.gain + (n >> 1)) * inverse) >> 30);
		sounds |= next >= kAudible;
		op[k].phase += step[k] * (uint32_t)n;
		if (mark ? r.gain <= kEnvMax - 100 || next <= kEnvMax - 100 : r.gain >= kAudible || next >= kAudible) {
			if (!filled[bus])
				add = false;
			const int32_t* const by = room + (in - 1) * n;
			if (in && filled[in]) {
				if (mark)
					add ? markOne<BUS, true>(r, by, to, n, nullptr, 0) : markOne<BUS, false>(r, by, to, n, nullptr, 0);
				else
					add ? modern<BUS, true>(r, by, to, n, nullptr, 0) : modern<BUS, false>(r, by, to, n, nullptr, 0);
			}
			else if ((flag & 0xC0) == 0xC0 && feedback) {
				if (mark && (algorithm == 3 || algorithm == 5)) {
					Run loop[3] = {r};
					const int count = algorithm == 3 ? 3 : 2;
					for (int i = 1; i < count; i++) {
						loop[i] = runOf(k + i);
						const int32_t to2 = op[k + i].gain, from = to2 == 0 ? kEnvMax - 1 : to2; // (as there: no slope)
						loop[i].gain = from, loop[i].rise = to2 - from;
						sounds |= to2 >= kAudible;
						op[k + i].phase += step[k + i] * (uint32_t)n;
					}
					markLoop(loop, count, to, n, last, least(shift + 2, 16) + 1);
					k += count - 1;
				}
				else if (mark) {
					const int own = (algorithm == 31 ? least(shift + 2, 16) : shift) + 1;
					add ? markOne<ITSELF, true>(r, nullptr, to, n, last, own) : markOne<ITSELF, false>(r, nullptr, to, n, last, own);
				}
				else
					add ? modern<ITSELF, true>(r, nullptr, to, n, last, shift + 1) : modern<ITSELF, false>(r, nullptr, to, n, last, shift + 1);
			}
			else if (mark)
				add ? markOne<NOTHING, true>(r, nullptr, to, n, nullptr, 0) : markOne<NOTHING, false>(r, nullptr, to, n, nullptr, 0);
			else
				add ? modern<NOTHING, true>(r, nullptr, to, n, nullptr, 0) : modern<NOTHING, false>(r, nullptr, to, n, nullptr, 0);
			filled[bus] = true;
		}
		else if (!add)
			filled[bus] = false;
	}
	return down || sounds;
}
} // namespace fm1
