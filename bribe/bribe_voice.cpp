// SPDX-License-Identifier: GPL-3.0-or-later
// Bribe Link: the Deluge's BRUNO106 synth voice on the FM-1. The Bribeluge firmware's own voice code (Voice::render and
// what it calls: envelopes, LFOs, patch cables, the BRUNO106 oscillator and filter), cut down to what a BRUNO track
// uses, so a track sounds the same here as on the Deluge. Built on the Synthstrom Audible Deluge Firmware and its
// community fork; the oscillator and filter are after Ultramaster KR-106. C++17 at most: the FM-1's compiler is clang 4.
//
// The Deluge sends a track's settings (SETUP), then its knobs, notes and clock as events with the Deluge's sample time.
// bribe_rx() takes them a byte at a time from the USB interrupt; bribe_render() plays them in the audio interrupt.
// Integers only cross to the C side (this file is built for the float unit, that one isn't).
#include "bribe.h"
#include "tables.h"
#include "saws.h"
#include "chip.h"
#include "dx.h"
#include "drive.h"
#include "rings.h"
#include "stock.h"
#include "bribe_float_filter.h" // (first: it opens the filters' private parts) the Deluge's filters
#include "dsp/drum_synth/broog.h"
#include "dsp/drum_synth/bruno106.h"
#include "filters_into.h"
#define private public
#include "dsp/drum_synth/drum_synth.h"
#undef private
#include "dsp/drum_synth/tribe.h"
#include "dsp/filter/bruno106_core.h"
#include "dsp/palm_feel.h"
#include "dsp/tb303/open303.h"
#include "fx.h"
#include <algorithm>
#include <cmath>
namespace dsynth = deluge::dsp::drum_synth;
namespace acid = deluge::dsp::tb303;
namespace osc = deluge::dsp::drum_synth::bruno106;
namespace ir = deluge::dsp::filter::bruno106;
extern "C" void* memset(void*, int, __SIZE_TYPE__);

#ifdef BRIBE_FM1
#define BIG __attribute__((section(".pool"))) /* zeroed at boot, as .bss */
#define RARE __attribute__((noinline, section(".rare_text.bribe"))) /* runs from the flash: the RAM for code is full */
#define LOW __attribute__((section(".pool.low"))) /* the same, at the bottom of the RAM (app_bribe.ld) */
#define LATE __attribute__((section(".noinit.late"))) /* above the stacks, NOT zeroed at boot: there are 14 KB */
#if BRIBE_NANLOG
extern "C" { uint32_t bribe_nan[28]; }
#endif
#else
#define RARE
#define BIG
#define LOW
#define LATE
#endif
#define INLINE __attribute__((always_inline)) inline
inline void* operator new(__SIZE_TYPE__, void* p, int) noexcept { return p; }
static void fxLeave(int owner); ///< Whatever effects it had (below)
uint32_t eng_epoch = 1;  ///< moves with every setup: an engine looks at its patch again (tools/eng_fm1_settings.py)
bool eng_reseed = false;

#ifdef TRIBE_PROF // (FM-1 speed work) where a running kit's time goes: console tribeprof
extern "C" uint32_t bribe_ticks(void);
extern "C" uint32_t tribe_prof_prepare[2];
extern "C" uint32_t tribe_prof[8][2], tribe_prof_block[2], tribe_prof_sound[2], tribe_prof_mix;
extern "C" uint32_t tribe_prof_event[3][3]; ///< note on, note off, other: ticks, count, most
uint32_t tribe_prof_event[3][3];
extern "C" uint32_t tribe_prof_voice; ///< renderVoice, whole
uint32_t tribe_prof_voice;
extern "C" uint32_t tribe_prof_upkeep[2]; ///< the rows' upkeep loop, the zeroing
uint32_t tribe_prof_upkeep[2];
extern "C" uint32_t tribe_prof_on[6]; ///< note on parts: start, lfos, patchAll, envs, setPitch, the rest
uint32_t tribe_prof_on[6];
extern "C" uint32_t tribe_prof_knob[3]; ///< knob conversion: first pass, warm second pass, count
uint32_t tribe_prof_knob[3];
extern "C" uint32_t tribe_prof_loop[3]; ///< the event loops, the row loops, the job's start
uint32_t tribe_prof_loop[3];
uint32_t tribe_prof[8][2], tribe_prof_block[2], tribe_prof_sound[2], tribe_prof_mix;
#endif
namespace {

constexpr int32_t kMin = -2147483647 - 1, kMax = 2147483647;
constexpr int kTracks = BRIBE_TRACKS; ///< Synths and 303s. The synths share the voices and oscillators, as each needs them (feed())
constexpr int kRows = 32;       ///< Of all the kits, at most
constexpr int kOwnRows = 16;    ///< Those that always have their memory. The others' is the synths' oscillators' too (Shed)
constexpr int kKits = BRIBE_KITS;
constexpr int kSlots = 32;      ///< The voices they share, the ones fading out counted
constexpr int kStartSlots = 10; ///< What a track has to begin with
constexpr int kPlaying = 8;     ///< asDeluge: voices before the oldest makes way
constexpr int kOpenFrom = 6;    ///< A sound's Max Voices from here up (the presets' 6 and 8) is no limit here: the load is. Below, it's somebody's choice
constexpr int kOscs = 56;       ///< One per voice, or per unison part (the Deluge gives us no more than fit: share_link.cpp there)
constexpr int kUnison = 8;
constexpr uint8_t kStarved = 5;
constexpr int kBlock = 64;      ///< Frames a voice renders at a time
constexpr int kCables = 32;

// --- The Deluge's fixed point ----------------------------------------------------------------------------------------

INLINE int32_t mul(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 32); }
/// A kit row's sound straight into the kit (bribe_kit_job()): what renderVoice()'s out loop, renderSound()'s right copy
/// and pan and rowMix() do to it, in one pass with the same sums. Set up by the kit job (the row's levels) and
/// renderSound() (its pan); used says the voice took it
struct KitSink {
	int32_t *l, *r, *s;
	int32_t vol, volStep, sendVol, panL, panR;
	bool pan, used;
};
INLINE int32_t mulR(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b + 0x80000000ll) >> 32); }
INLINE int32_t addSat(int32_t a, int32_t b) {
	const int64_t s = (int64_t)a + b;
	return s > kMax ? kMax : s < kMin ? kMin : (int32_t)s;
}
INLINE int32_t satBits(int32_t v, int bits) {
	const int32_t top = (int32_t)((1u << (bits - 1)) - 1u);
	return v > top ? top : v < -top - 1 ? -top - 1 : v;
}
INLINE int32_t shlSat(int32_t v, int n) { return (int32_t)((uint32_t)satBits(v, 32 - n) << n); }
INLINE int32_t clamp64(int64_t v) { return v > kMax ? kMax : v < kMin ? kMin : (int32_t)v; }

int32_t table16(uint32_t input, int bits, const uint16_t* table) { // interpolateTable(), 256 steps
	const uint32_t which = input >> (bits - 8);
	const int shift = bits - 15 - 8;
	const uint32_t shifted = shift >= 0 ? input >> shift : input << -shift;
	const int32_t s2 = shifted & 32767, s1 = 32768 - s2;
	return (int32_t)((uint32_t)table[which] * (uint32_t)s1 + (uint32_t)table[which + 1] * (uint32_t)s2);
}
uint32_t tableInverse(int32_t valueBig, int bits, const uint16_t* table) { // interpolateTableInverse()
	const int32_t value = valueBig >> 15;
	const int32_t dir = (table[0] < table[256]) ? 1 : -1;
	if ((value - table[0]) * dir <= 0)
		return 0;
	if ((value - table[256]) * dir >= 0)
		return (1u << bits) - 1;
	int32_t lo = 0, hi = 256;
	while (lo + 1 < hi) {
		const int32_t at = (lo + hi) >> 1;
		if ((value - table[at]) * dir >= 0)
			lo = at;
		else
			hi = at;
	}
	uint32_t out = (uint32_t)lo << (bits - 8);
	// As it's written there. On a falling table both sides wrap, so it's a whole step every time: kept, to sound the same
	out += (uint32_t)((uint64_t)(int64_t)(valueBig - ((int32_t)table[lo] << 15)) * (1u << (bits - 8))
	                  / (uint64_t)(int64_t)(((int32_t)table[lo + 1] - (int32_t)table[lo]) * 32768));
	return out;
}
int32_t sine(uint32_t phase, int bits = 32) {
	const uint32_t which = phase >> (bits - 8);
	const int shift = bits - 16 - 8;
	const uint32_t shifted = shift >= 0 ? phase >> shift : phase << -shift;
	const int32_t s2 = shifted & 65535, s1 = 65536 - s2;
	return (int32_t)sineWaveSmall[which] * s1 + (int32_t)sineWaveSmall[which + 1] * s2;
}
int32_t lerp31(const int32_t* t, int32_t further) {
	return (int32_t)((uint32_t)(mul(t[1], further) + mul(t[0], kMax - further)) << 1);
}
int32_t expOf(int32_t preset, int32_t adjustment) { // getExp()
	const int32_t up = (adjustment >> 26) + 2;
	const int32_t v = mul(preset, table16((uint32_t)adjustment & 67108863u, 26, expTableSmall));
	if (up > 0)
		return shlSat(v, up > 31 ? 31 : up);
	return v >> (-up > 31 ? 31 : -up);
}
int32_t releaseRate(int32_t input) { // lookupReleaseRate()
	const int32_t which = (input >> 24) + 32;
	if (which < 0)
		return releaseRateTable64[0];
	if (which >= 64)
		return releaseRateTable64[64];
	return lerp31(&releaseRateTable64[which], (int32_t)(((uint32_t)input << 7) & 2147483647u));
}
int32_t tanOf(int32_t input) { // instantTan()
	return lerp31(&tanTable[input >> 25], (int32_t)(((uint32_t)input << 6) & 2147483647u));
}
INLINE int32_t detune(int32_t increment, int32_t multiplier) { return (int32_t)((uint32_t)mul(increment, multiplier) << 2); }

#define noiseState jcong ///< (the Deluge's one, which its filters read too)
INLINE int32_t noise() { return (int32_t)(noiseState = 69069u * noiseState + 1234567u); }

// --- Params and sources: the Deluge's numbers (share_link.cpp there checks them) --------------------------------------

enum {
	OSC_A_VOLUME, OSC_B_VOLUME, VOLUME, NOISE_VOLUME, MOD0_VOLUME, MOD1_VOLUME, FOLD,
	FIRST_LINEAR, MOD0_FEEDBACK = FIRST_LINEAR, MOD1_FEEDBACK, CARRIER0_FEEDBACK, CARRIER1_FEEDBACK, LPF_RES, HPF_RES,
	ENV_SUSTAIN, LPF_MORPH = ENV_SUSTAIN + 4, HPF_MORPH, VOICE_FEEDBACK,
	FIRST_HYBRID, A_WIDTH = FIRST_HYBRID, B_WIDTH, A_WAVE, B_WAVE, PAN, A_START, B_START,
	FIRST_EXP, LPF_FREQ = FIRST_EXP, PITCH, A_PITCH, B_PITCH, MOD0_PITCH, MOD1_PITCH, HPF_FREQ, LFO_RATE_L1, LFO_RATE_L2,
	ENV_ATTACK, ENV_DECAY = ENV_ATTACK + 4, ENV_RELEASE = ENV_DECAY + 4,
	LOCALS = ENV_RELEASE + 4,
	DRIVE = LOCALS + 3, ///< (in the place of the Deluge's mod FX depth, which stays there)
	LFO_RATE_G1 = LOCALS + 7, LFO_RATE_G2, PARAMS
};
enum { LFO_G1, LFO_G2, SIDECHAIN, ENV_0, LFO_L1 = ENV_0 + 4, LFO_L2, SRC_X, SRC_Y, AFTERTOUCH, VELOCITY, NOTE, RANDOM, SOURCES };
enum { ATTACK, HOLD, DECAY, SUSTAIN, RELEASE, FAST_RELEASE, OFF };
enum { SINE, TRIANGLE, SQUARE, SAW, SAMPLE_HOLD, WALK, WARBLE, SENT };
enum { AUTO, POLY, MONO, LEGATO, CHOKE };
constexpr uint32_t kSoftCull = 65536;
constexpr int32_t kUnityPitch = 1 << 24;
constexpr int32_t kOne = 536870912;

int32_t rangeOf(int p) {
	if (p >= ENV_ATTACK && p < ENV_ATTACK + 4)
		return 805306368;
	if (p >= PITCH && p <= MOD1_PITCH)
		return 536870912;
	if (p == LPF_FREQ)
		return 751619276;
	return 1073741824;
}
int32_t neutralOf(int p) {
	if (p <= NOISE_VOLUME)
		return 134217728;
	if (p <= MOD1_VOLUME)
		return 33554432;
	if (p >= ENV_SUSTAIN && p < ENV_SUSTAIN + 4)
		return 1073741824;
	if (p >= MOD0_FEEDBACK && p <= CARRIER1_FEEDBACK)
		return 5931642;
	if (p == FOLD || p == LPF_RES || p == HPF_RES || p == LPF_MORPH || p == HPF_MORPH)
		return 25 * 10737418;
	if (p >= PITCH && p <= MOD1_PITCH)
		return kUnityPitch;
	if (p == VOICE_FEEDBACK)
		return 268435456;
	if (p == LPF_FREQ)
		return 2000000;
	if (p == HPF_FREQ)
		return 2672947;
	if (p == LFO_RATE_L1 || p == LFO_RATE_L2 || p == LFO_RATE_G1 || p == LFO_RATE_G2)
		return 121739;
	if (p >= ENV_ATTACK && p < ENV_ATTACK + 4)
		return 4096;
	if (p >= ENV_DECAY && p < ENV_DECAY + 4)
		return 70 << 9;
	if (p >= ENV_RELEASE && p < ENV_RELEASE + 4)
		return 140 << 9;
	return 0;
}
int32_t finalOf(int p, int32_t combination) {
	const int32_t neutral = neutralOf(p);
	if (p < FIRST_LINEAR) {
		int32_t v = combination + kOne;
		v = (v >> 16) * (v >> 15);
		return shlSat(mul(v, neutral), 5);
	}
	if (p < FIRST_HYBRID)
		return shlSat(mul(combination + kOne, neutral), 3);
	if (p < FIRST_EXP)
		return (int32_t)((uint32_t)satBits((neutral >> 2) + (combination >> 1), 29) << 2);
	if (p >= ENV_DECAY && p < ENV_RELEASE + 4)
		return mul(neutral, releaseRate(combination));
	if (p >= ENV_ATTACK && p < ENV_ATTACK + 4)
		combination = (int32_t)(0u - (uint32_t)combination);
	return expOf(neutral, combination);
}

// --- The sound: its settings and knobs, for every voice ---------------------------------------------------------------

struct Lfo {
	uint32_t phase;
	int32_t hold, target, speed;
};
struct LfoShape {
	uint8_t wave, syncType, syncLevel;
};
struct Cable {
	uint32_t to; ///< ParamDescriptor: the param, then the source whose depth this moves, or 0xFF
	int32_t amount;
	uint8_t from, bipolar, range;
};
struct Group { ///< Cables to one place
	uint32_t to;
	uint32_t sources;
	uint8_t first, end;
};
/// A BRIBERSAW osc's settings, as its menu has them. density 0: osc 2 isn't one
struct SawOsc {
	uint8_t density, width, sub, square;
	uint32_t retrig; ///< RETRIG PHASE, or 0xFFFFFFFF: every saw anywhere
};
/// The Deluge's own synths (SUBTRACTIVE, FM, RING MOD): what they have beside a Patch's, in place of an engine's settings
struct StockSet {
	enum Mode : uint8_t { SUBTRACTIVE, FM, RING } mode;
	bool sync, chained;       ///< osc 2 to osc 1; modulator 2 into modulator 1
	uint8_t wave[2];          ///< fm1::Wave, or one of these
	enum : uint8_t { BRIBERSAW = 6, CHIP = 7, DX7 = 8, NONE = 127 };
	uint32_t retrig[2];       ///< (a BRIBERSAW's in its sawOsc too)
	int16_t modTranspose[2];
	int32_t modTune[2];
	uint32_t modRetrig[2];
	struct { uint8_t model, macro, speed; bool steps; } chip[2]; ///< CHIP's MODEL, MACRO, SPEED and VOL STEPS
	INLINE bool late(int k) const { return wave[k] < CHIP; } ///< Comes 3.5 samples late (stock.h)
};
struct Patch {
	bool saw, pulse, snappy, lpf, filters, tails, arp;
	uint8_t unison, unisonSpread, spread, spreadMode, polyphony, maxVoices;
	int16_t transpose, oscTranspose;
	int32_t oscTune, tune;
	int32_t unisonTune[8], unisonPan[8];
	int32_t unisonLevel;
	LfoShape lfo[4];
	uint8_t cables, groups, ranges;
	uint32_t sourcesUsed;
	bool panCabled, cutoffCabled;
	uint8_t kind, crush; ///< A kit row's TRIBE voice, and its crush
	bool punch;
	bool engine;         ///< Played by drumBytes' engine (dsynth::Voice), not BRUNO106's or TRIBE's own loop here
	bool drum;           ///< It's a drum engine: the voice ends when its own sound does
	bool env2;           ///< BROPHET: its poly mod hears envelope 2, patched or not
	bool hpfCabled;
	bool saws;           ///< BRIBERSAW, on engine's way through the filters: osc 1, and osc 2 if it's one too
	bool stock;          ///< The Deluge's own oscillators, FM or RING MOD (stockBlock()): the rest in stockSet()
	bool wide;           ///< Its voices have a left and a right of their own: unison spread, or the saws' WIDTH
	SawOsc sawOsc[2];
	int16_t oscTranspose2;
	int32_t oscTune2;
	uint8_t lpfMode, hpfMode, route; ///< The Deluge's FilterMode and FilterRoute
	uint8_t kindOf;      ///< dsynth::Engine
	bool rings() const { return engine && kindOf == (uint8_t)dsynth::Engine::RINGS; } ///< BRIBERING (fm1::Rings), its settings in drumBytes too
	uint8_t drive;       ///< Saturation: its type, plus one. How much is in value[DRIVE]
	uint8_t drumBytes[dsynth::Patch::NUM_PARAMS]; ///< The engine's settings, as the Deluge saves them
	int8_t drumGroup[14]; ///< The cable group each engine control's param has, or -1 (control())
};

uint32_t tickInverse;
uint32_t stateCount; ///< nextVoiceState
uint32_t slopSeed;

// --- Voices ----------------------------------------------------------------------------------------------------------

struct Env {
	uint32_t pos;
	int32_t last, lastBefore, sustainNow;
	uint32_t entered, fastRate;
	uint8_t state;
	bool ignoredOff;

	void enter(int s) {
		state = (uint8_t)s;
		entered = stateCount++;
	}
	void release(int kind = RELEASE, uint32_t rate = kSoftCull) {
		fastRate = rate;
		if (state != kind) {
			enter(kind);
			pos = 0;
			lastBefore = last;
		}
	}
	int32_t on(bool straightToDecay, int32_t sustain) {
		sustainNow = sustain;
		ignoredOff = false;
		pos = 0;
		enter(straightToDecay ? DECAY : ATTACK);
		last = straightToDecay ? kMax : 0;
		return (int32_t)((uint32_t)(last - 1073741824) << 1);
	}
	void smooth(int32_t sustain, int32_t n) {
		sustainNow = addSat(sustainNow, (int32_t)((uint32_t)n * (uint32_t)((sustain - sustainNow) >> 9)));
	}
	static int32_t steeper(int32_t c) { return (int32_t)((uint32_t)mul(c, c) << 1); }
	int32_t render(int32_t n, uint32_t attack, uint32_t decay, int32_t sustain, uint32_t rel, bool snappy) {
		for (;;) {
			switch (state) {
			case ATTACK:
				pos += attack * (uint32_t)n;
				if (pos >= 8388608) {
					pos = 0;
					enter(DECAY);
					continue;
				}
				last = kMax - table16(pos, 23, decayTableSmall4);
				last = std::max(last, (int32_t)1);
				break;
			case DECAY: {
				smooth(sustain, n);
				int32_t c = table16(pos, 23, decayTableSmall8);
				if (snappy)
					c = steeper(c);
				last = sustainNow + mul(c, kMax - sustainNow) * 2;
				pos += decay * (uint32_t)n;
				if (pos >= 8388608)
					enter(SUSTAIN);
				break;
			}
			case SUSTAIN:
				smooth(sustain, n);
				last = sustainNow;
				if (sustain == 0)
					enter(OFF);
				else if (ignoredOff)
					release();
				break;
			case RELEASE: {
				pos += rel * (uint32_t)n;
				if (pos >= 8388608) {
					enter(OFF);
					last = 0;
					return kMin;
				}
				int32_t c = table16(pos, 23, decayTableSmall8);
				if (snappy)
					c = steeper(c);
				last = (int32_t)((uint32_t)mul(c, lastBefore) << 1);
				break;
			}
			case FAST_RELEASE:
				if (fastRate < 2 * rel)
					fastRate = 2 * rel;
				pos += fastRate * (uint32_t)n;
				if (pos >= 8388608) {
					enter(OFF);
					return kMin;
				}
				last = (int32_t)((uint32_t)mul((sine(pos + 4194304u, 24) >> 1) + 1073741824, lastBefore) << 1);
				break;
			default:
				return kMin;
			}
			return (int32_t)((uint32_t)(last - 1073741824) << 1);
		}
	}
};

struct Channel {
	ir::State l, r;
	ir::Fixed fixed;
	ir::ResCache res;
	float g1, invDen, g1To, invDenTo, inGain, outGain, dry;
	int32_t lastFreq, lastRes, lastMorph;
	bool primed, cached, wasOff; ///< wasOff: the filter was off on the block before
};

struct SawPair { ///< In place of an engine's voice
	fm1::Saws osc[2];
	uint32_t increment2; ///< Osc 2's note. 0 too high to play
};
/// ... and for the Deluge's own synths
struct StockPair {
	uint32_t increment2, modIncrement[2]; ///< Osc 2's note and FM's modulators'. 0 too high to play
	uint32_t pos;                         ///< Osc 1's phase, for osc 2 to be synced to
	bool chipNew[2];                      ///< A CHIP that's still to go back to where the other osc is
	uint32_t modPhase[2];
	int32_t last[4];                      ///< FM's feedback: the modulators', the carriers'
	int32_t modLevel[2];                  ///< (in a voice's first: for all of unison)
	union Src {
		fm1::StockOsc stock;
		fm1::Saws saws;
		fm1::Chip chip;
		fm1::Dx dx;
		Src() {}
	} src[2];
};
struct Osc {
	osc::Voice v;       ///< BRUNO106's own loop here
	uint32_t increment; ///< The note's, before bends
	bool trigger, playing;
	uint8_t made; ///< What engine[] holds from the note before: 0 nothing, 1 a synth engine's voice, 2 saws, 3 the Deluge's own
	alignas(8) uint8_t engine[sizeof(dsynth::Voice)]; ///< The others
	dsynth::Voice& e() { return *(dsynth::Voice*)engine; }
	static_assert(sizeof(SawPair) <= sizeof engine);
	SawPair& saws() { return *(SawPair*)engine; }
	static_assert(sizeof(StockPair) <= sizeof engine);
	StockPair& stock() { return *(StockPair*)engine; }
	static_assert(sizeof(fm1::Rings) <= sizeof engine);
	fm1::Rings& rings() { return *(fm1::Rings*)engine; } ///< (its strings go on over the oscillators after it: takeSlot())
	/// What's left for them, in samples
	static int ringsRoom(int oscs);
};
int Osc::ringsRoom(int oscs) { return oscs < 2 ? 0 : (oscs * (int)sizeof(Osc) - (int)__builtin_offsetof(Osc, engine) - (int)sizeof(fm1::Rings)) / 2; }
/// The oscillators' memory a voice of BRIBERING takes: MODAL and FM have no strings
constexpr int ringsOscs(int model, bool four) {
	return model == fm1::Rings::MODAL || model == fm1::Rings::FM ? 1 : four && model != fm1::Rings::STRING ? 8 : 6;
}
/// The Deluge's own filters for a voice (FilterSet): the ladders, SVF and HPF with their sample loops in float, the
/// engines' filters as they are. All zeroes is its reset state
struct Filters {
	alignas(8) uint8_t set[sizeof(deluge::dsp::filter::FilterSet)];
	bribe_filter::State l, r; ///< the float loops' memory
	int32_t key[8];           ///< the settings it has: set again only when they change
	bool keyed;
	bool takeOver;            ///< The note played on from BRUNO106's own loop: its filter's memory is the voice's Channel's
	deluge::dsp::filter::FilterSet& fs() { return *(deluge::dsp::filter::FilterSet*)set; }
};

struct Voice {
	bool used, started;       ///< started: has rendered
	bool created;             ///< (matching the Deluge: its first block is silent)
	bool ignoredOff, filtersWere;
	uint8_t note;
	uint8_t from, envFrom;    ///< How far into the block being made its sound is, and its envelopes are (Snd::at)
	int16_t noteCode;
	uint16_t pluck;           ///< PALM's snap at the front of a note, 65534 all of it. Its last bit: the palm's nearly silenced it (rating())
	uint32_t smoothing, jumped; ///< Expression on its way, and there
	uint32_t order;
	int32_t source[SOURCES];
	int32_t final[LOCALS];
	Env env[4];
	Lfo lfo[2];
	int32_t spreadPan;
	uint32_t portaPos;
	int32_t portaMax;
	int32_t oscLevel, oscLevel2, level, gainWas;
	Channel filter;
};

uint32_t orderCount;
bool asDeluge = false; ///< For the comparison with the Deluge's own code: its first block and its pitch
#ifdef BRIBE_FM1
constexpr bool sawsLean() { return true; }
#else
extern "C" { int bribe_lean = 0; } ///< (the comparison: 1 the ladder as here, its slow noise moving every 8 samples)
bool sawsLean() { return !asDeluge || bribe_lean; }
#endif
#if defined(BRIBE_FM1) && BRIBE_PROFILE
extern "C" uint32_t bribe_ticks(void);
uint32_t spent[6], laps, mostEvent, mostHalf, onSpent[6], onFrom, onCount; ///< (onSpent: a note's start: finding its voice, LFOs and filters, cables, envelopes, pitch, the engine)
#define LAP_START uint32_t lapAt = bribe_ticks()
#define LAP(k) do { const uint32_t t_ = bribe_ticks(); spent[k] += t_ - lapAt; lapAt = t_; } while (0)
#elif defined(BRIBE_FM1) && defined(TRIBE_PROF) // (the kit's rows only: tribe_lap, console tribeprof)
extern "C" uint32_t tribe_lap[6];
uint32_t tribe_lap[6];
#define LAP_START uint32_t lapAt = kTribe ? bribe_ticks() : 0
#define LAP(k) do { if constexpr (kTribe) { const uint32_t t_ = bribe_ticks(); tribe_lap[k] += t_ - lapAt; lapAt = t_; } } while (0)
#else
#define LAP_START
#define LAP(k)
#endif
// The Deluge sends a moving knob's value every few ms. The last one's reached over the time since the one before, so it
// moves smoothly; a value on its own (a p-lock, a preset) counts at once
constexpr uint32_t kGlideMost = 1323; ///< Samples. Values further apart than this aren't one movement
constexpr int kGlides = 6;
/// Whether the synths' core has the time for another voice (bribe_render() keeps count), so notes make way for new ones
/// before the sound breaks up
bool roomFor(int core, uint32_t ticks);
volatile uint32_t cutSynth, cutKit; ///< Notes let go early to keep up, on each core (the Deluge says it's full)
bool crowded(int core); ///< So little left that what's fading must go within a block
struct Glide {
	int32_t to;
	uint32_t left; ///< Samples to go, 0 unused
	uint8_t param;
};
namespace tribe = deluge::dsp::drum_synth::tribe;
/// A kit row's oscillator: the Deluge's TRIBE drum voice, or another of its drum engines (a row has one voice)
struct TribeOsc {
	tribe::Voice v;
	uint32_t increment;
	bool trigger, playing;
	bool knobsKnown;     ///< knobWas holds rawWas's knobs
	int32_t rawWas[12];  ///< The knobs' params with their cables, last block
	float knobWas[12];   ///< As TRIBE takes them: 0 to 1
	alignas(8) uint8_t engine[sizeof(dsynth::Voice)];
	dsynth::Voice& e() { return *(dsynth::Voice*)engine; }
	StockPair& stock() { return *(StockPair*)engine; }
};
constexpr float kRate = 24000000.f / 544.f; ///< Our sample rate
/// The params the drum controls live on (drum_synth_params.h there), TRIBE's twelve knobs
constexpr uint8_t kDrumParams[14] = {MOD0_VOLUME, MOD1_VOLUME, MOD0_FEEDBACK, MOD1_FEEDBACK, CARRIER0_FEEDBACK, CARRIER1_FEEDBACK,
                                     MOD0_PITCH,  MOD1_PITCH,  A_WIDTH,       A_WAVE,        B_WAVE,            A_START,
                                     B_WIDTH,     B_START};
uint32_t kitStrikes; ///< Hits so far
struct KitCount {
	uint32_t prepares;                  ///< TRIBE settings that may still be worked out afresh this half, for a moving knob
	uint32_t starts, prepared, blocks;  ///< In the half being made (console kitstat: the worst half's)
} kitCount[2];                          ///< A core's own
/// A knob's value has come: at once, or over the time since the one before
template <class Set> void glideTo(Glide (&glides)[kGlides], uint32_t* knobAt, int p, int32_t to, uint32_t eventTime, Set set) {
	const uint32_t since = eventTime - knobAt[p];
	knobAt[p] = eventTime;
	Glide* g = nullptr;
	for (Glide& one : glides)
		if (one.left && one.param == p)
			g = &one;
	if (asDeluge || since == 0 || since > kGlideMost) {
		if (g)
			g->left = 0;
		set(p, to);
		return;
	}
	for (Glide& one : glides)
		if (!g && !one.left)
			g = &one;
	if (!g) {
		set(p, to);
		return;
	}
	g->param = (uint8_t)p;
	g->to = to;
	g->left = std::max<uint32_t>(since, kBlock);
}
template <class Get, class Set> void glideOn(Glide (&glides)[kGlides], uint32_t n, Get get, Set set) {
	for (Glide& g : glides) {
		if (!g.left)
			continue;
		if (g.left <= n) {
			g.left = 0;
			set(g.param, g.to);
			continue;
		}
		const int32_t from = get(g.param);
		set(g.param, from + (int32_t)(((float)g.to - (float)from) * ((float)n / (float)g.left)));
		g.left -= n;
	}
}
template <bool B, class T, class F> struct Pick { using type = T; };
template <class T, class F> struct Pick<false, T, F> { using type = F; };

int32_t plains[kTracks][LOCALS]; ///< Each synth track's finals with no cables: what a new voice starts from, so a note works out only its cables

// --- A sound: a track, or a kit row ----------------------------------------------------------------------------------

#ifdef SYN_PROF
uint32_t synNow[20]; // the half: ticks in blocks of 16, 32, 48, 64, first ones; their numbers; blocks sounding, let go; ticks of note offs, ons, knobs, setups; their numbers
#endif
/// What a voice's block is worked out in: a track or a row points at those of the core it's on
struct Work {
	float *oscOut, *chunk, *dryOut, *scratch;
	int32_t* blockIn;
	fm1::SawSums* sawSums;
	uint8_t core;
};
/// What there is to say of a track whatever it plays: the rest of its memory is a synth's (Snd) or a 303's (Acid)
struct Head : Work {
	uint8_t self;             ///< Which track it is
	bool is303;
	bool loaded;              ///< A synth's settings are in (a 303 has its own)
	uint8_t loadedGeneration;
	uint8_t oscEach;          ///< A synth's oscillators a voice
	bool oneRun;              ///< ... and they lie one after the other
	uint8_t hungry;           ///< A note's waiting for a voice from the other tracks: for how many halves. kStarved: there's none, its own oldest goes
	uint8_t place, placeNext; ///< A track's first channel of the stream (bribe.h). It moves between halves
	bool monoOut;             ///< The stream has one channel for it: the Deluge does its pan
	uint8_t palm;             ///< What PALM has to do with it (PALM_LIVE and on). 0 nothing
	int slotsHere;            ///< How many voices are its own
	uint32_t unheard;         ///< What the notes begun inside the last half didn't cost it yet, about (ticks)
	uint32_t voiceTicks;      ///< What one of its voices takes a half, about (ticks). 0 not known yet
};

// --- PALM -------------------------------------------------------------------------------------------------------------
// The Deluge's (dsp/palm.h there), its sums once a voice's block: a level on top of the note's own envelope that falls from
// each pick on, and a cutoff that's pulled down with it, the voice's own or one filter's for the whole track
enum : uint8_t {
	PALM_LIVE = 1,   ///< It's down, or was since the track was last silent
	PALM_VOICES = 2, ///< The voices' own cutoffs do the dulling, till there's silence
	PALM_TRACK = 4,  ///< ... or one filter on all of them
	PALM_LPF = 8,    ///< The voice being made has its LPF in for it
	PALM_PRIME = 16, ///< The track's filter comes in on a note that's sounding
};
constexpr int32_t kPalmOpen = 0x7FFFFFD2; ///< The param from here up: off
constexpr float kPalmDull = 21.92f, kPalmDullOverNote = 17.313f, kPalmWide = 25.98f, kPalmLowest = 18.f; ///< Cutoffs, log2 of LPF_FREQ's final (palm.cpp there)
constexpr int32_t kPalmWideFreq = 66184956;
constexpr int16_t kPalmAnew = 1; ///< palmDark: none yet, so it's where it should be at once
constexpr float kDarkUnit = 2048.f;
struct PalmTrack {
	int32_t param;
	float dark; ///< Its filter's, in octaves
} palmTracks[kTracks];
LATE float palmOctaves[kSlots]; ///< A voice's level under the palm, in doublings: 0 at the pick
LATE int16_t palmDark[kSlots];  ///< How far its cutoff's pulled down, in 1/2048 octave
LATE float palmLadders[kTracks][2][4];
inline float palmLog2(float x) { // (within 0.01 octave)
	uint32_t bits;
	memcpy(&bits, &x, 4);
	const uint32_t frac = (bits & 0x007FFFFFu) | 0x3F800000u;
	float m;
	memcpy(&m, &frac, 4);
	return (float)((int32_t)(bits >> 23) - 127) + (-0.33582878f * m + 2.f) * m - 1.65871022f;
}
/// How far the palm pulls a cutoff (log2) down, in octaves (0 or less)
float palmDarkness(const deluge::dsp::PalmFeel& feel, float patch, float octaves, float pluck, int note) {
	const float dull = std::max(kPalmDull, (float)note * (1.f / 12.f) + kPalmDullOverNote);
	const float pull = feel.weight * (1.f - feel.pluck * pluck);
	const float cutoff = patch - pull * std::max(patch - dull, 0.f) + deluge::dsp::PalmFeel::kDarkening * feel.weight * octaves;
	return std::max(cutoff, std::min(patch, kPalmLowest)) - patch;
}
/// A track's filter: the Deluge's 24 dB ladder with no resonance, which is four of the same lowpass
__attribute__((noinline)) void palmLadder(float* s, int32_t* x, int32_t n, float m) {
	float s0 = s[0], s1 = s[1], s2 = s[2], s3 = s[3];
	for (int32_t i = 0; i < n; i++) {
		const float a = ((float)x[i] - s0) * m, b = a + s0;
		s0 = b + a;
		const float c = (b - s1) * m, d = c + s1;
		s1 = d + c;
		const float e = (d - s2) * m, f = e + s2;
		s2 = f + e;
		const float g = (f - s3) * m, h = g + s3;
		s3 = h + g;
		x[i] = (int32_t)h;
	}
	s[0] = s0, s[1] = s1, s[2] = s2, s[3] = s3;
}

/// A track's voices, or a row's one. (A track's are apart from it: how many depends on its place, and the code is the same)
template <bool kTribe> struct Snd;
using Bruno = Snd<false>;
void slotsFor(Bruno& track, int unison);
/// A block of a voice on the Deluge's own oscillators, whichever core's: one copy of the code for both
struct StockJob {
	const StockSet* set;
	const int32_t *final, *pan, *from, *to, *steps; ///< The voice's params; unison's places; the sources' levels
	const SawOsc* sawOsc;
	const fm1::DxPatch* dx[2];
	StockPair* pair[8];
	uint32_t increment[8]; ///< Osc 1's. 0 too high to play
	fm1::SawSums* sums;
	float *l, *r, *part;   ///< Out (r: if wide), and room for two sources
	int32_t* whole;        ///< Room for FM's whole numbers
	int32_t pitch, gain, n, unison;
	bool up[2];            ///< Each source's volume isn't at nothing
	bool filters, wide, pans, atLevel;
	bool summed, smooth;   ///< What comes back: there's a running sum to add, and something's in l and r already
	bool ended;            ///< ... and a DX7 has died away: so does the voice
};
static INLINE void panTo(int32_t pan, int32_t& l, int32_t& r) {
	pan = std::clamp<int32_t>(pan, -1073741824, 1073741824);
	r = pan >= 0 ? 1073741823 : 1073741824 + pan;
	l = pan <= 0 ? 1073741823 : 1073741824 - pan;
}
/// False if it's too high to play
static INLINE bool bend(uint32_t& increment, int32_t by) {
	if (by != kUnityPitch) {
		const int32_t out = mulR((int32_t)increment, by);
		if (out >= (1 << 23))
			return false;
		increment = (uint32_t)out << 8;
	}
	return true;
}


/// An oscillator's note as it is this block: bends, its own pitch knob, our rate. 0 too high
INLINE uint32_t bent(uint32_t inc, int32_t pitch, int32_t own) {
	if (!inc || !bend(inc, pitch) || !bend(inc, own))
		return 0;
	return asDeluge ? inc : (uint32_t)(((uint64_t)inc * 4293249309u) >> 32);
}
void clearTwo(float* l, float* r, int32_t n) {
	for (int32_t i = 0; i < n; i++)
		l[i] = 0.f;
	if (r)
		for (int32_t i = 0; i < n; i++)
			r[i] = 0.f;
}
INLINE void placeOf(const StockJob& j, int u, float& left, float& right) {
	left = right = 1.f;
	if (j.pans) {
		int32_t l, r;
		panTo(j.pan[u], l, r);
		left = (float)l * (1.f / 1073741824.f), right = (float)r * (1.f / 1073741824.f);
	}
}
/// One source of one of unison into the sums, and what's smooth of it into `to`
__attribute__((noinline)) void stockSource(StockJob& j, int k, int u, uint32_t inc, uint32_t master, uint32_t masterInc, fm1::SmoothOut& to, float amp, bool placed) {
	const StockSet& set = *j.set;
	float left = 1.f, right = 1.f;
	if (placed)
		placeOf(j, u, left, right);
	const int32_t width = shlSat(j.final[A_WIDTH + k], 1);
	if (set.wave[k] == StockSet::BRIBERSAW) {
		const SawOsc& own = j.sawOsc[k];
		fm1::SawSettings s;
		s.waveIndex = j.final[A_WAVE + k], s.pulseWidth = (uint32_t)width, s.shift = j.final[CARRIER0_FEEDBACK + k];
		s.density = own.density, s.width = placed && j.wide ? own.width : 0, s.subLevel = own.sub, s.subSquare = own.square;
		s.phaseIncrement = inc, s.left = left, s.right = right;
		j.pair[u]->src[k].saws.add(*j.sums, j.n, s, amp * 0.5f);
		return;
	}
	if (set.wave[k] >= StockSet::CHIP) { // (whole numbers, from a loop of their own)
		float unit = 1.f / 1073741824.f;
		if (set.wave[k] == StockSet::DX7) {
			for (int32_t i = 0; i < j.n; i++)
				j.whole[i] = 0;
			if (!j.pair[u]->src[k].dx.render(*j.dx[k], j.whole, j.whole + kBlock, j.n, inc, j.final[A_WIDTH + k] >> 13)) {
				j.ended = true;
				return;
			}
			unit = 1.f / 67108864.f;
		}
		else {
			fm1::Chip& chip = j.pair[u]->src[k].chip;
			if (j.pair[u]->chipNew[k]) {
				j.pair[u]->chipNew[k] = false;
				if (set.late(1 - k) && (set.mode == StockSet::RING || j.up[1 - k]))
					chip.back((inc >> 1) * 7u);
			}
			const fm1::Chip::Settings s{inc, j.final[A_WAVE + k], (uint32_t)width, j.final[CARRIER0_FEEDBACK + k], set.chip[k].model, set.chip[k].macro, set.chip[k].speed};
			chip.render(j.whole, j.n, s);
		}
		left *= amp * unit, right *= amp * unit;
		const bool more = to.any;
		for (int32_t i = 0; i < j.n; i++)
			to.l[i] = more ? to.l[i] + (float)j.whole[i] * left : (float)j.whole[i] * left;
		if (j.sums->stereo)
			for (int32_t i = 0; i < j.n; i++)
				to.r[i] = more ? to.r[i] + (float)j.whole[i] * right : (float)j.whole[i] * right;
		to.any = true;
		return;
	}
	const fm1::StockSettings s{(fm1::Wave)set.wave[k], inc, width, set.retrig[k], masterInc != 0, master, masterInc, left, right};
	j.pair[u]->src[k].stock.add(*j.sums, to, j.n, s, amp);
}
/// SUBTRACTIVE's and RING MOD's, as Voice::render() there has them
bool stockVoice(StockJob& j) {
	const StockSet& set = *j.set;
	const int32_t n = j.n, *const f = j.final;
	const bool ring = set.mode == StockSet::RING, still = !j.steps[0] && !j.steps[1] && !ring, wide = j.wide;
	const bool sync = set.sync && (ring || j.up[1]);
	float *const l = j.l, *const r = j.r;
	fm1::SmoothOut out{l, r, false};
	bool any = false;
	if (f[NOISE_VOLUME] || !still)
		clearTwo(l, wide ? r : nullptr, n), out.any = true;
	if (f[NOISE_VOLUME]) {
		int32_t level = f[NOISE_VOLUME] >> 1;
		if (j.filters)
			level = (int32_t)((uint32_t)mul(level, j.gain) << 4);
		const float amp = (float)(std::min(level, 268435455) >> 2);
		fm1::noiseAdd(l, n, amp);
		if (wide && j.pans)
			fm1::noiseAdd(r, n, amp);
		else if (wide)
			for (int32_t i = 0; i < n; i++)
				r[i] = l[i];
		any = true;
	}
	if (still)
		j.sums->clear(wide, n);
	float* const part[2] = {j.part, j.part + kBlock};
	float level = 0.f;
	if (ring) { // each at a steady level, one times the other. The Deluge's sines and triangles are twice as big in it, its saws made up for
		static const uint8_t kSize[8] = {2, 2, 1, 1, 2, 2, 2, 2};
		int32_t whole = 1 << 27;
		if (j.filters)
			whole = (int32_t)((uint32_t)mulR(whole, j.gain) << 4);
		level = (float)whole * 0.25f * (float)(kSize[set.wave[0] & 7] * kSize[set.wave[1] & 7]);
	}
	uint32_t incs[2][8], master[8];
	for (int u = 0; u < j.unison; u++) {
		incs[0][u] = bent(j.increment[u], j.pitch, f[A_PITCH]);
		incs[1][u] = bent(j.pair[u]->increment2, j.pitch, f[B_PITCH]);
		master[u] = j.pair[u]->pos;
		j.pair[u]->pos += incs[0][u] * (uint32_t)n;
	}
	for (int k = 0; k < 2; k++) {
		if (ring ? k : !j.up[k] || set.wave[k] == StockSet::NONE)
			continue;
		fm1::SmoothOut alone{part[0], part[1], false};
		if (!still && !ring)
			j.sums->clear(wide, n);
		for (int u = 0; u < j.unison; u++) {
			if (!incs[k][u] || (ring && !incs[1][u]))
				continue;
			any = true;
			if (!ring) {
				stockSource(j, k, u, incs[k][u], master[u], sync && k ? incs[0][u] : 0, still ? out : alone, still ? (float)j.from[k] : 1.f, true);
				continue;
			}
			for (int c = 0; c < 2; c++) {
				fm1::SmoothOut to{part[c], part[c], false};
				j.sums->clear(false, n);
				stockSource(j, c, u, incs[c][u], master[u], sync && c ? incs[0][u] : 0, to, 1.f, false);
				fm1::sumOut(j.sums->side[0], part[c], n, to.any);
			}
			float left, right;
			placeOf(j, u, left, right);
			left *= level, right *= level;
			for (int32_t i = 0; i < n; i++) {
				const float x = part[0][i] * part[1][i];
				l[i] += x * left;
				if (wide)
					r[i] += x * right;
			}
		}
		if (!still && !ring)
			for (int c = 0; c < 1 + wide; c++) {
				fm1::sumOut(j.sums->side[c], part[c], n, alone.any);
				float amp = (float)j.from[k];
				const float step = (float)j.steps[k];
				float* const to = c ? r : l;
				for (int32_t i = 0; i < n; i++)
					amp += step, to[i] += part[c][i] * amp;
			}
	}
	j.summed = still, j.smooth = out.any;
	return any;
}
/// FM, in the Deluge's whole numbers. Its voice's level is in the carriers' already
bool fmVoice(StockJob& j) {
	const StockSet& set = *j.set;
	const int32_t n = j.n, *const f = j.final;
	const bool wide = j.wide;
	int32_t *const x = j.whole, *const mods = x + 2 * kBlock, *const carriers = wide ? (int32_t*)j.part : x;
	for (int32_t i = 0; i < (wide ? 2 * n : n); i++)
		x[i] = 0;
	int32_t* const modLevel = j.pair[0]->modLevel;
	bool heard[2];
	int32_t modStep[2], modFrom[2];
	for (int m = 0; m < 2; m++) {
		const int32_t level = f[MOD0_VOLUME + m];
		if (j.atLevel)
			modLevel[m] = level;
		heard[m] = level || modLevel[m];
		modFrom[m] = modLevel[m];
		modStep[m] = (level - modLevel[m]) / n;
		modLevel[m] = level;
	}
	for (int u = 0; u < j.unison; u++) {
		StockPair& pair = *j.pair[u];
		fm1::FmOp op[4]; // modulators 1 and 2, carriers 1 and 2
		for (int m = 0; m < 2; m++) {
			const uint32_t inc = heard[m] ? bent(pair.modIncrement[m], j.pitch, f[MOD0_PITCH + m]) : 0;
			op[m] = {pair.modPhase[m], inc, f[MOD0_FEEDBACK + m], pair.last[m], modFrom[m], modStep[m], inc != 0};
			const uint32_t own = bent(m ? pair.increment2 : j.increment[u], j.pitch, f[A_PITCH + m]);
			op[2 + m] = {pair.src[m].stock.phase, own, f[CARRIER0_FEEDBACK + m], pair.last[2 + m], j.from[m], j.steps[m], own && (j.to[m] || j.from[m])};
		}
		if (wide)
			for (int32_t i = 0; i < n; i++)
				carriers[i] = 0;
		bool modulated = false;
		if (op[1].on) {
			if (!set.chained || op[0].on) {
				modulated = true;
				fm1::fmSine(op[1], mods, n, false);
				if (set.chained)
					fm1::fmThrough(op[0], mods, n);
				else if (op[0].on)
					fm1::fmSine(op[0], mods, n, true);
			}
		}
		else if (op[0].on)
			modulated = true, fm1::fmSine(op[0], mods, n, false);
		for (int k = 2; k < 4; k++)
			if (op[k].on)
				modulated ? fm1::fmAdd(op[k], mods, carriers, n) : fm1::fmSine(op[k], carriers, n, true);
		for (int m = 0; m < 2; m++) {
			pair.modPhase[m] = op[m].phase, pair.last[m] = op[m].last;
			pair.src[m].stock.phase = op[2 + m].phase, pair.last[2 + m] = op[2 + m].last;
		}
		if (wide) {
			int32_t gl = 1073741824, gr = 1073741824;
			if (j.pans)
				panTo(j.pan[u], gl, gr);
			for (int32_t i = 0; i < n; i++) {
				x[2 * i] += (int32_t)((uint32_t)mul(carriers[i], gl) << 2);
				x[2 * i + 1] += (int32_t)((uint32_t)mul(carriers[i], gr) << 2);
			}
		}
	}
	for (int32_t i = 0; i < n; i++) {
		j.l[i] = (float)x[wide ? 2 * i : i];
		if (wide)
			j.r[i] = (float)x[2 * i + 1];
	}
	j.summed = false, j.smooth = true;
	return true;
}
template <bool kTribe> struct Snd : Head {
	using OscT = typename Pick<kTribe, TribeOsc, Osc>::type;
	Patch P;
	Cable cable[kCables];
	Group group[kCables];
	int32_t rangeNow[kCables + 1];
	int32_t value[PARAMS]; ///< The knobs, as the Deluge's params
	int32_t portamento;
	int32_t monoExpression[3];
	int32_t bendRange;
	Lfo globalLfo[2];
	int32_t globalSource[3];
	uint32_t globalChanged;
	uint32_t expressionChanged;
	int32_t lastNote;
	uint8_t spreadCounter;
	uint32_t held[4];
	uint8_t lastVelocity;
	bool plainKnown; ///< The uncabled finals are current (knobTo() keeps them; setup(), reset() not): a kit row's in its one voice, a synth's in plains
	bool leaving; ///< A kit row the Deluge took back: its notes ring out, then it's unloaded
	typename Pick<kTribe, Voice[1], Voice*>::type voices;
	typename Pick<kTribe, OscT[1], OscT*>::type oscs;
	typename Pick<kTribe, Filters[1], Filters*>::type filters;
	typename Pick<kTribe, uint8_t[1], uint8_t[kSlots]>::type slotAt; ///< A track's voices: the numbers they and their filters have
	uint8_t (*oscAt)[kUnison]; ///< Each voice's oscillators
	INLINE OscT& osc(int slot, int u) {
		if constexpr (kTribe)
			return oscs[slot];
		else
			return oscs[oscAt[slot][u]];
	}
	INLINE int slots() const { return kTribe ? 1 : slotsHere; }
	INLINE int slot(int k) const {
		if constexpr (kTribe)
			return 0;
		else
			return slotAt[k];
	}
	template <class S, class V> struct All { ///< Its voices, for a for
		S* of;
		int k;
		INLINE V& operator*() const { return of->voices[of->slot(k)]; }
		INLINE void operator++() { k++; }
		INLINE bool operator!=(const All& o) const { return k != o.k; }
		INLINE All begin() const { return *this; }
		INLINE All end() const { return {of, of->slots()}; }
	};
	INLINE All<Snd, Voice> all() { return {this, 0}; }
	INLINE All<const Snd, const Voice> all() const { return {this, 0}; }
	uint32_t struck; ///< A kit row's: when its last hit came, in hits of the kit
	// Only for the block being made: the tracks have the same ones, and so do the rows (a core each)
	alignas(8) uint8_t drumPatch[sizeof(dsynth::Patch)]; ///< P.drumBytes as the engines take them
	static_assert(sizeof(StockSet) <= sizeof(dsynth::Patch));
	const StockSet& stockSet() const { return *(const StockSet*)drumPatch; }
	/// A DX7's patch, for either osc: at the end of the cables' and their groups' room, which a sound with one may not
	/// use all of (setup())
	static constexpr int kDxCables = (int)(sizeof(fm1::DxPatch) / sizeof(Cable));
	static_assert(sizeof(Cable) == sizeof(Group) && kDxCables * sizeof(Cable) == sizeof(fm1::DxPatch));
	fm1::DxPatch& dxPatch(int k) { return *(fm1::DxPatch*)(k ? (void*)(group + kCables - kDxCables) : (void*)(cable + kCables - kDxCables)); }
	/// ... and the saturation's settings, before the first's
	static constexpr int kDriveCables = (int)((sizeof(fm1::Drive) + sizeof(Cable) - 1) / sizeof(Cable));
	fm1::Drive& driveSettings() { return *(fm1::Drive*)(cable + kCables - (isDx(0) ? kDxCables : 0) - kDriveCables); }
	/// A voice's, where BRUNO106's own loop has its filter (a sound with drive isn't played by that)
	static_assert(sizeof(fm1::DriveState) <= sizeof(Channel));
	static fm1::DriveState& driveOf(Voice& v) { return *(fm1::DriveState*)&v.filter; }
	bool isDx(int k) const { return P.stock && stockSet().mode == StockSet::SUBTRACTIVE && stockSet().wave[k] == StockSet::DX7; }
	Glide glides[kGlides];
	uint32_t knobAt[PARAMS];
	uint32_t eventTime; ///< The event being run's, on the Deluge's clock
	// A note in the middle of a block is only its own voice's business: the others render the block whole (each piece of
	// one costs a voice about 12 us, however short). at: where the event being run is, a multiple of 16. A new voice starts
	// there; one that's struck again or changes its pitch renders as far as that first; a let go one's envelopes do
	int32_t at;
	int32_t *blockL, *blockR; ///< Where the block goes
	bool early;               ///< A voice has rendered some of it already

/// A voice's envelopes as far as the event
void envelopesTo(Voice& v) {
	const int32_t n = at - v.envFrom;
	if (n <= 0)
		return;
	for (int e = 0; e < 4; e++)
		if (hearsEnvelope(e))
			v.env[e].render(n, (uint32_t)v.final[ENV_ATTACK + e], (uint32_t)v.final[ENV_DECAY + e], v.final[ENV_SUSTAIN + e],
			                (uint32_t)v.final[ENV_RELEASE + e], e == 0 && P.snappy);
	v.envFrom = (uint8_t)at;
}
INLINE bool hearsEnvelope(int e) const { return !e || (P.sourcesUsed & (1u << (ENV_0 + e))) || (e == 1 && P.env2); }
void fade(Voice& v) {
	envelopesTo(v);
	v.env[0].release(FAST_RELEASE);
}
/// A voice's sound as far as the event
__attribute__((noinline)) void soundTo(int slot) {
	Voice& v = voices[slot];
	if constexpr (!kTribe)
		if (v.used && at > v.from) {
			early = true;
			if (!renderVoice(v, slot, blockL + v.from, blockR + v.from, at - v.from, P.panCabled || P.spread || P.wide))
				v.used = false;
			v.from = v.envFrom = (uint8_t)at;
		}
}


// Patch cables

static INLINE int32_t polar(const Cable& c, int32_t v) {
	if (c.from == AFTERTOUCH)
		return c.bipolar ? (int32_t)((uint32_t)(v - kMax / 2) * 2u) : v;
	if (c.from == SRC_Y || c.bipolar)
		return v;
	return v / 2 + kMax / 2;
}
INLINE int32_t ranged(const Cable& c, int32_t v) { return (int32_t)((uint32_t)satBits(mul(v, rangeNow[c.range]), 27) << 3); }
static INLINE int32_t linearStep(int32_t total, int32_t scaled) { return shlSat(mul(total, scaled + kOne), 3); }
static int32_t cableAmount(const Cable& c, int p) { // getModifiedPatchCableAmount()
	if (p < PITCH || p > MOD1_PITCH)
		return c.amount;
	int32_t out = (c.amount >> 15) * (c.amount >> 16);
	if (c.amount < 0)
		out = -out;
	if (p == PITCH)
		out = (int32_t)((uint32_t)mulR(out, c.from == VELOCITY ? 1431655765 : 1518500250) << 1);
	return out;
}
int32_t combine(const Voice& v, int p, const Group* g) {
	if (p < FIRST_HYBRID) {
		int32_t total = linearStep(kOne, mul(value[p], rangeOf(p)));
		if (g)
			for (int c = g->first; c < g->end; c++)
				total = linearStep(total, ranged(cable[c], mul(polar(cable[c], v.source[cable[c].from]), cable[c].amount)));
		return total - kOne;
	}
	int32_t total = 0;
	if (g) {
		for (int c = g->first; c < g->end; c++)
			total = addSat(total, ranged(cable[c], mul(polar(cable[c], v.source[cable[c].from]), cableAmount(cable[c], p))));
		if (p == A_WAVE || p == B_WAVE)
			total = shlSat(total, 1);
	}
	return addSat(total, mul(value[p], rangeOf(p)));
}
void rangesFor(const Voice& v) { // the depths other cables move: worked out afresh for each voice
	for (int i = 0; i < P.ranges; i++) {
		int32_t total = kOne;
		for (int c = group[i].first; c < group[i].end; c++) {
			int32_t s = v.source[cable[c].from];
			s = (cable[c].from == AFTERTOUCH) ? (int32_t)((uint32_t)(s - 1073741824) << 1) : polar(cable[c], s);
			total = linearStep(total, mul(s, cable[c].amount));
		}
		rangeNow[i] = shlSat(mul(total, kOne), 3);
	}
}
/// A param nothing here reads
INLINE bool unread(int p) const {
	if (P.stock)
		return p == A_START || p == B_START;
	if (P.saws && (p == OSC_B_VOLUME || p == CARRIER0_FEEDBACK || p == CARRIER1_FEEDBACK || (p >= A_WIDTH && p < PAN) || p == B_PITCH))
		return false;
	return (p >= MOD0_VOLUME && p < LPF_RES) || p == OSC_B_VOLUME || p == NOISE_VOLUME || (p >= A_WIDTH && p < PAN)
	       || p == A_START || p == B_START || (p >= B_PITCH && p < HPF_FREQ)
	       || (!P.engine && !kTribe && (p == HPF_RES || p == HPF_MORPH || p == VOICE_FEEDBACK || p == HPF_FREQ));
}
void patchAll(Voice& v) {
	// A kit row's one voice has its uncabled params from knobTo() already (a hit needs only its cables worked out again)
	if (!plainKnown)
		for (int p = 0; p < LOCALS; p++)
			if (!unread(p))
				(kTribe ? v.final : plains[self])[p] = finalOf(p, combine(v, p, nullptr));
	plainKnown = true;
	if constexpr (!kTribe)
		__builtin_memcpy(v.final, plains[self], sizeof v.final);
	rangesFor(v);
	for (int i = P.ranges; i < P.groups; i++) {
		const int p = group[i].to & 0xFF;
		if (!unread(p))
			v.final[p] = finalOf(p, combine(v, p, &group[i]));
	}
}
void patch(Voice& v, uint32_t changed) {
	changed &= P.sourcesUsed;
	if (!changed)
		return;
	if (P.ranges)
		rangesFor(v);
	for (int i = P.ranges; i < P.groups; i++) {
		const int p = group[i].to & 0xFF;
		if ((group[i].sources & changed) && !unread(p))
			v.final[p] = finalOf(p, combine(v, p, &group[i]));
	}
}
/// A control the BRUNO engine reads straight from its param, with any cables to it
int32_t controlIn(const Voice& v, int i, int p) { ///< (control(), its cables in group i)
	int64_t total = value[p];
	for (int c = group[i].first; c < group[i].end; c++)
		total += (int64_t)ranged(cable[c], mul(polar(cable[c], v.source[cable[c].from]), cable[c].amount)) << 2;
	return clamp64(total);
}
int32_t control(const Voice& v, int p) {
	for (int i = P.ranges; i < P.groups; i++)
		if ((int)(group[i].to & 0xFF) == p)
			return controlIn(v, i, p);
	return value[p];
}
static int32_t toKnob(int32_t raw) {
	const int64_t scale = raw < 0 ? 0x4000 : 0x3F00;
	return 0x4000 + (int32_t)(((int64_t)raw * scale + (1ll << 30)) >> 31);
}
static float knob(int32_t raw) { return (float)std::clamp<int32_t>(toKnob(raw), 0, 0x7F00) / (float)0x7F00; }
/// A switch on a param: its option, or -1 to follow the patch
static int32_t switchOf(int32_t raw) {
	const int32_t v = std::clamp<int32_t>((toKnob(raw) + 0x80) >> 8, 0, 127);
	return v <= 0 ? -1 : std::min<int32_t>(((v - 1) * 2) / 127, 1);
}


osc::Settings common;  ///< From the knobs alone
bool commonStale;
uint32_t cabledControls; ///< By control: those with a cable, which each voice has its own value for
static constexpr uint8_t kControls[6] = {CARRIER0_FEEDBACK, CARRIER1_FEEDBACK, MOD0_VOLUME, MOD1_VOLUME, MOD0_FEEDBACK, MOD1_FEEDBACK};
void controlTo(osc::Settings& set, int which, int32_t raw) {
	switch (which) {
	case 0: {
		const int32_t on = switchOf(raw);
		set.pulseOn = on < 0 ? P.pulse : on != 0;
		break;
	}
	case 1: {
		const int32_t on = switchOf(raw);
		set.sawOn = on < 0 ? P.saw : on != 0;
		break;
	}
	case 2:
		set.pw = knob(raw);
		break;
	case 3:
		set.sub = osc::subLevel(knob(raw));
		break;
	case 4:
		set.noise = osc::noiseLevel(knob(raw));
		break;
	}
}
osc::Settings settingsFor(const Voice& v) {
	if (commonStale) {
		commonStale = false;
		cabledControls = 0;
		for (int k = 0; k < 6; k++) {
			controlTo(common, k, value[kControls[k]]);
			for (int i = P.ranges; i < P.groups; i++)
				cabledControls |= (uint32_t)((group[i].to & 0xFF) == kControls[k]) << k;
		}
	}
	osc::Settings set = common;
	for (int k = 0; cabledControls >> k; k++)
		if ((cabledControls >> k) & 1u)
			controlTo(set, k, control(v, kControls[k]));
	return set;
}

// LFOs

static uint32_t lfoStart(int wave) { return wave == SAW ? 2147483648u : wave == SINE ? 3221225472u : 0u; }
static int32_t lfoRender(Lfo& l, int wave, uint32_t increment, int32_t n) {
	int32_t v = 0;
	const uint32_t move = increment * (uint32_t)n;
	switch (wave) {
	case SAW:
		v = (int32_t)l.phase;
		break;
	case SQUARE:
		v = l.phase >= 2147483648u ? kMin : kMax;
		break;
	case SINE:
		v = sine(l.phase);
		break;
	case TRIANGLE:
		v = (int32_t)(l.phase >= 0x80000000u ? 0u - 2u * l.phase + 0x7FFFFFFFu : 2u * l.phase + 0x80000000u);
		break;
	case SAMPLE_HOLD:
		if (l.phase == 0 || l.phase + move < l.phase)
			l.hold = noise();
		v = l.hold;
		break;
	case WALK: {
		const uint32_t range = 4294967295u / 20;
		if (l.phase == 0)
			l.hold = (int32_t)(range / 2 - (uint32_t)noise() % range);
		else if (l.phase + move < l.phase)
			l.hold = addSat((int32_t)((uint32_t)(l.hold / -16) + range / 2 - (uint32_t)noise() % range), l.hold);
		v = l.hold;
		break;
	}
	case WARBLE: {
		increment *= 2;
		const uint32_t twice = increment * (uint32_t)n;
		if (l.phase + twice < l.phase) {
			l.target = noise();
			l.speed = 0;
		}
		const int32_t to = (int32_t)((uint32_t)l.target - (uint32_t)l.hold);
		l.speed = (int32_t)((uint32_t)l.speed + (uint32_t)n * (uint32_t)mul(to, (int32_t)(increment >> 8)));
		l.hold = addSat(l.hold, l.speed);
		l.phase += twice;
		return l.hold;
	}
	}
	l.phase += move;
	return v;
}
static uint32_t lfoIncrement(const LfoShape& s, int32_t rate) {
	if (s.syncLevel == 0)
		return (uint32_t)rate;
	uint32_t inc = tickInverse >> (9 - std::min<int>(s.syncLevel, 9));
	if (s.syncType == 10)
		inc = inc * 3 / 2;
	else if (s.syncType == 19)
		inc = inc * 2 / 3;
	return inc;
}

// Filter: FilterSet with only the BRUNO106 LPF, see bruno106.cpp there

static float atanOf(float x) {
	const bool big = x > 1.f;
	const float t = big ? 1.f / x : x;
	const float t2 = t * t;
	const float a = t * (0.9998660f + t2 * (-0.3302995f + t2 * (0.1801410f + t2 * (-0.0851330f + t2 * 0.0208351f))));
	return big ? 1.5707963f - a : a;
}
#if BRIBE_NANLOG // (hunting a fault) the first number that isn't one, and what made it: console nanlog
static INLINE bool badF(float x) {
	union { float f; uint32_t u; } b;
	b.f = x;
	return (b.u & 0x7F800000u) == 0x7F800000u;
}
static void nanLog(uint32_t stage, uint32_t slot, uint32_t at, const float* f, int n) {
	if (bribe_nan[0]++)
		return;
	bribe_nan[1] = stage, bribe_nan[2] = slot, bribe_nan[3] = at;
	for (int i = 0; i < n; i++)
		__builtin_memcpy(&bribe_nan[4 + i], f + i, 4);
}
#endif
static void filterConfig(Channel& f, int32_t freq, int32_t res, int32_t morph) {
	f.fixed.noise = ir::noiseFor(f.l);
	const bool resMoved = !f.cached || res != f.lastRes;
	const bool morphMoved = !f.cached || morph != f.lastMorph;
	if (!resMoved && !morphMoved && freq == f.lastFreq) {
		f.g1 = f.g1To;
		f.invDen = f.invDenTo;
		return;
	}
	f.cached = true;
	f.lastFreq = freq;
	f.lastRes = res;
	f.lastMorph = morph;
	if (resMoved)
		f.res = ir::resCache(std::clamp((float)res * (1.f / 536870912.f), 0.f, 1.f));
	const float g = std::max((float)tanOf(shlSat(freq, 5)) * (1.f / 268435456.f), 0.f);
	const float frq = atanOf(g) * (2.f / 3.14159265f);
	const float quiet = f.fixed.noise;
	f.g1To = ir::freqCoefs(frq, g, f.res, f.fixed, f.invDenTo, false);
	f.fixed.noise = quiet;
	if (!f.primed) {
		f.g1 = f.g1To;
		f.invDen = f.invDenTo;
		f.primed = true;
	}
	if (morphMoved) {
		const float drive = std::clamp((float)morph * (1.f / 2147483648.f), 0.f, 1.f);
		f.inGain = exp2f(3.f * drive) * 0.6f / 134217728.f;
		f.outGain = 134217728.f / 0.6f / (ir::kDirectGain * ir::kOutGain) * exp2f(-2.f * drive);
	}
}
static INLINE uint32_t bitsOf(float x) {
	union {
		float f;
		uint32_t u;
	} b;
	b.f = x;
	return b.u;
}
/// One channel through the filter: tickPar()'s sums in an order with fewer of them, as this FPU does one at a time
static INLINE void filterRunOne(ir::State& st, float* s, int32_t m, int32_t stride, float g1, float invDen, const ir::Fixed& f, float in,
                         float out) {
	float s0 = st.s0, s1 = st.s1, s2 = st.s2, s3 = st.s3;
	uint32_t seed = st.seed;
	const float h = 1.f - g1, c2 = h * g1, c1 = c2 * g1, c0 = c1 * g1;
	const float inD = ir::kDirectGain * invDen, otaD = f.k * f.invKFb * invDen;
	const float inFb = f.inRatio * f.kFb, kFb = f.kFb, hiss = f.noise, hiss3 = 3.f * f.noise;
	for (int32_t i = 0; i < m; i++, s += stride) {
		seed = seed * 196314165u + 907633515u;
		union {
			uint32_t u;
			float fl;
		} n;
		n.u = (seed >> 9) | 0x40000000u;
		const float x = *s * in + (n.fl * hiss - hiss3);
		const float S = (c0 * s0 + c1 * s1) + (c2 * s2 + h * s3);
		float dd = x * inFb - S * kFb;
		if (__builtin_expect((bitsOf(dd) & 0x7FFFFFFFu) > 0x40400000u, 0)) // past +-3
			dd = dd > 0.f ? 3.f : -3.f;
		const float dd2 = dd * dd;
		const float u = x * inD + otaD * (dd * (27.f + dd2) / (27.f + 9.f * dd2));
		const float d0 = g1 * (u - s0), y1 = s0 + d0;
		s0 = y1 + d0;
		const float d1 = g1 * (y1 - s1), y2 = s1 + d1;
		s1 = y2 + d1;
		const float d2 = g1 * (y2 - s2), y3 = s2 + d2;
		s2 = y3 + d2;
		const float d3 = g1 * (y3 - s3), y4 = s3 + d3;
		s3 = y4 + d3;
		*s = y4 * out;
	}
	st.s0 = s0, st.s1 = s1, st.s2 = s2, st.s3 = s3;
	st.seed = seed;
}
static void filterRun(Channel& f, float* s, int32_t n, bool stereo) {
	const float inv = 1.f / (float)n;
	const float dg = (f.g1To - f.g1) * inv, dd = (f.invDenTo - f.invDen) * inv;
	const float in = f.inGain, out = f.outGain * ir::kOutGain;
	const int32_t run = (dg != 0.f || dd != 0.f) ? ir::kParRun : n, stride = stereo ? 2 : 1;
	f.l.s0 += 1e-20f;
	f.r.s0 += 1e-20f;
	for (int32_t done = 0; done < n; done += run) {
		const int32_t m = std::min(run, n - done);
		const float mid = (float)done + 0.5f * (float)(m + 1);
		const float g1 = f.g1 + dg * mid, invDen = f.invDen + dd * mid;
		filterRunOne(f.l, s + done * stride, m, stride, g1, invDen, f.fixed, in, out);
		if (stereo)
			filterRunOne(f.r, s + done * stride + 1, m, stride, g1, invDen, f.fixed, in, out);
	}
	f.g1 = f.g1To;
	f.invDen = f.invDenTo;
}
/// An oscillator's samples s through its level, the filter, the voice's level and into the mix, in one pass: filterRunOne()
/// with the loops either side of it. This chip takes 2 cycles for a sum, 2 for a load and about 7 for a turn of a loop, so
/// the constants are folded together until few are left, and two samples go through a turn. OUT: 1 l only, 2 both alike,
/// 3 by gl and gr. amp moves by its step every sample, before it
template <int OUT>
static INLINE void filterIntoRun(ir::State& st, const float* s, int32_t m, float g, float invDen, const ir::Fixed& f, float level,
                                 float amp, float ampStep, float gl, float gr, int32_t* l, int32_t* r) {
	float s0 = st.s0, s1 = st.s1, s2 = st.s2, s3 = st.s3;
	uint32_t seed = st.seed ^ 0x80000000u; // (the same run of numbers, read as signed: -1 to 1 with no sum)
	const float inFb = f.inRatio * f.kFb, ota = f.k * f.invKFb * invDen;
	const float hiss = f.noise * inFb * (1.f / 2147483648.f), feed = (1.f - g) * f.kFb;
	const float direct = ir::kDirectGain * invDen / inFb, soft = ota * (1.f / 9.f), knee = ota * (8.f / 3.f);
	level *= inFb;
	const auto one = [&](int32_t i) __attribute__((always_inline)) {
		seed = seed * 196314165u + 907633515u;
		const float x = s[i] * level + (float)(int32_t)seed * hiss;
		const float dd = __builtin_fmaxf(__builtin_fminf(x - (((s0 * g + s1) * g + s2) * g + s3) * feed, 3.f), -3.f);
		const float u = x * direct + dd * (soft + knee / (3.f + dd * dd)); // dd (27 + dd dd) / (27 + 9 dd dd)
		const float d0 = g * (u - s0), y1 = s0 + d0;
		s0 = y1 + d0;
		const float d1 = g * (y1 - s1), y2 = s1 + d1;
		s1 = y2 + d1;
		const float d2 = g * (y2 - s2), y3 = s2 + d2;
		s2 = y3 + d2;
		const float d3 = g * (y3 - s3), y4 = s3 + d3;
		s3 = y4 + d3;
		amp += ampStep;
		const float y = y4 * amp;
		if (OUT == 3) {
			l[i] += (int32_t)(y * gl);
			r[i] += (int32_t)(y * gr);
		}
		else {
			const int32_t v = (int32_t)y;
			l[i] += v;
			if (OUT == 2)
				r[i] += v;
		}
	};
	for (; m >= 2; m -= 2, s += 2, l += 2, r += 2) {
		one(0);
		one(1);
	}
	if (m)
		one(0);
	st.s0 = s0, st.s1 = s1, st.s2 = s2, st.s3 = s3;
	st.seed = seed ^ 0x80000000u;
}
template <int OUT>
static void filterInto(Channel& f, float* s, int32_t n, float level, float levelStep, float amp, float ampStep, float gl,
                       float gr, int32_t* l, int32_t* r) {
	const float inv = 1.f / (float)n, out = f.outGain * ir::kOutGain;
	const float dg = (f.g1To - f.g1) * inv, dd = (f.invDenTo - f.invDen) * inv;
	const int32_t run = (dg != 0.f || dd != 0.f) ? ir::kParRun : n;
	if (levelStep != 0.f) { // (seldom)
		for (int32_t i = 0; i < n; i++)
			s[i] *= level += levelStep;
		level = 1.f;
	}
	level *= f.inGain, amp *= out, ampStep *= out;
	f.l.s0 += 1e-20f;
	for (int32_t done = 0; done < n; done += run) {
		const int32_t m = std::min(run, n - done);
		const float mid = (float)done + 0.5f * (float)(m + 1);
		const float g1 = f.g1 + dg * mid, invDen = f.invDen + dd * mid, at = (float)done;
		filterIntoRun<OUT>(f.l, s + done, m, g1, invDen, f.fixed, level, amp + ampStep * at, ampStep, gl, gr, l + done, r + done);
	}
	f.g1 = f.g1To;
	f.invDen = f.invDenTo;
}
void filterBlock(Channel& f, float* s, int32_t n, bool stereo) {
	if (f.dry < 0.001f) {
		filterRun(f, s, n, stereo);
		return;
	}
	const int32_t count = stereo ? 2 * n : n; // coming on in a held note: fade from dry over about 500 samples
	for (int32_t i = 0; i < count; i++)
		dryOut[i] = s[i];
	filterRun(f, s, n, stereo);
	for (int32_t i = 0; i < count; i++) {
		s[i] = s[i] * (1.f - f.dry) + dryOut[i] * f.dry;
		f.dry *= 0.99f;
	}
}

// Notes

/// An oscillator's note, before unison's detune. 0 too high to play
int32_t pitchOf(const Voice& v, int32_t transpose, int32_t tune) const {
	const int32_t n = v.noteCode + P.transpose + transpose;
	const int32_t shift = 20 - (n + 120 - 4) / 12;
	return shift < 0 ? 0 : detune(detune(noteFrequencyTable[(uint16_t)(n + 240 - 4) % 12] >> shift, tune), P.tune);
}
void setPitch(Voice& v, int slot) {
	const int32_t n = v.noteCode + P.transpose + P.oscTranspose;
	const int32_t within = (int32_t)((uint16_t)(n + 240 - 4) % 12);
	const int32_t shift = 20 - (n + 120 - 4) / 12;
	if (P.stock) {
		const StockSet& set = stockSet();
		const int32_t second = pitchOf(v, P.oscTranspose2, P.oscTune2);
		const bool fm = set.mode == StockSet::FM;
		const int32_t mod[2] = {fm ? pitchOf(v, set.modTranspose[0], set.modTune[0]) : 0, fm ? pitchOf(v, set.modTranspose[1], set.modTune[1]) : 0};
		for (int u = 0; u < P.unison; u++) {
			StockPair& o = osc(slot, u).stock();
			const auto tuned = [&](int32_t inc) { return (uint32_t)(P.unison > 1 && inc ? detune(inc, P.unisonTune[u]) : inc); };
			o.increment2 = tuned(second);
			for (int m = 0; m < 2; m++)
				o.modIncrement[m] = tuned(mod[m]);
		}
	}
	if constexpr (!kTribe)
		if (P.saws) {
			const int32_t second = pitchOf(v, P.oscTranspose2, P.oscTune2);
			for (int u = 0; u < P.unison; u++)
				osc(slot, u).saws().increment2 = (uint32_t)(P.unison > 1 ? detune(second, P.unisonTune[u]) : second);
		}
	for (int u = 0; u < P.unison; u++) {
		OscT& o = osc(slot, u);
		if (shift < 0) {
			o.playing = false;
			continue;
		}
		int32_t inc = detune(detune(noteFrequencyTable[within] >> shift, P.oscTune), P.tune);
		if (P.unison > 1)
			inc = detune(inc, P.unisonTune[u]);
		o.increment = (uint32_t)inc;
	}
}
void glideFrom(Voice& v) { // setupPorta()
	v.portaPos = 0;
	const int32_t semis = lastNote - v.noteCode + 120;
	const int32_t shift = 16 - semis / 12;
	v.portaMax = (shift >= 0 ? noteIntervalTable[semis % 12] >> shift : kMax) - kUnityPitch;
}
static bool hasReleaseStage(const Voice& v) { return v.final[ENV_RELEASE] <= 18359; }
bool sustains(int e) { // envelopeHasSustainCurrently()
	return value[ENV_SUSTAIN + e] != kMin || value[ENV_DECAY + e] > value[ENV_RELEASE + e];
}
int32_t expressionNow(int i) { return shlSat(monoExpression[i] >> 1, 1); }

#if defined(TRIBE_PROF)
#define ON_LAP(k) if constexpr (kTribe) { const uint32_t t = bribe_ticks(); tribe_prof_on[k] += t - onAt; onAt = t; }
#elif defined(BRIBE_FM1) && BRIBE_PROFILE
#define ON_LAP(k) if constexpr (!kTribe) { const uint32_t t = bribe_ticks(); onSpent[k] += t - onAt; onAt = t; }
#else
#define ON_LAP(k)
#endif
/// The Deluge's own oscillators at a note's start: where they're retriggered to, or on from where they are (a voice from
/// silence: anywhere). VoiceUnisonPartSource::noteOn() there
void startStock(int slot, bool fresh) {
	const StockSet& set = stockSet();
	const bool fm = set.mode == StockSet::FM;
	for (int u = 0; u < P.unison; u++) {
		auto& o = osc(slot, u);
		StockPair& pair = o.stock();
		bool anew = fresh;
		if constexpr (!kTribe)
			anew |= o.made != 3, o.made = 3;
		if (anew)
			memset(&pair, 0, sizeof pair);
		for (int k = 0; k < 2; k++) {
			const uint32_t retrig = set.retrig[k];
			if (!fm && set.wave[k] == StockSet::BRIBERSAW) {
				if (anew || retrig != 0xFFFFFFFFu)
					pair.src[k].saws.start(retrig);
				continue;
			}
			if (!fm && set.wave[k] == StockSet::CHIP) {
				pair.src[k].chip.start(retrig != 0xFFFFFFFFu ? retrig : (uint32_t)noise());
				pair.chipNew[k] = true;
				continue;
			}
			if (!fm && set.wave[k] == StockSet::DX7) {
				pair.src[k].dx.start(dxPatch(k), voices[slot].noteCode, (voices[slot].source[VELOCITY] >> 25) + 64, noise);
				continue;
			}
			fm1::StockOsc& one = pair.src[k].stock;
			if (retrig != 0xFFFFFFFFu)
				one.phase = retrig + (!fm && set.wave[k] == (uint8_t)fm1::Wave::TRIANGLE ? 1073741824u : 0u);
			else if (anew)
				one.phase = (uint32_t)noise();
			if (anew && !k)
				pair.pos = one.phase;
			if (!k && retrig != 0xFFFFFFFFu)
				pair.pos = one.phase;
			if (fm) {
				if (set.modRetrig[k] != 0xFFFFFFFFu)
					pair.modPhase[k] = set.modRetrig[k];
				else if (anew)
					pair.modPhase[k] = (uint32_t)noise();
				pair.last[k] = pair.last[2 + k] = 0;
			}
		}
	}
}
/// PALM's knob: at once, so a step's own lands on its note
RARE void palmFrom(const uint8_t* b) {
	if (b[0] != BRIBE_PALM)
		return;
	const int32_t to = (int32_t)get32(b + 1);
	palmTracks[this->self].param = to;
	if (this->palm || to >= kPalmOpen)
		return;
	this->palm = PALM_LIVE;
	for (Voice& v : all())
		v.pluck = 0;
}
/// A new pick of a string that's sounding: at full level again. (A new voice has pluck 0, which underPalm() takes as that)
RARE void palmPick(int slot) {
	if (!voices[slot].pluck)
		return; // (not heard yet: it's still to start)
	voices[slot].pluck = 65534;
	palmOctaves[slot] = 0.f;
}
/// A note's coming, on the voice of the last one or (-1) a new one. After silence, where the dulling's done is open again
RARE void palmNote(int slot) {
	if (slot < 0) {
		int n = 0;
		for (const Voice& v : all())
			n += v.used;
		if (!n)
			this->palm = palmTracks[this->self].param < kPalmOpen ? PALM_LIVE : 0;
		return;
	}
	Env& e = voices[slot].env[0]; // (its attack picks up from what was heard)
	if (voices[slot].pluck)
		e.last = (int32_t)((float)e.last * deluge::dsp::palmPow2(palmOctaves[slot]));
	palmPick(slot);
}
/// A voice's block under the palm, after its cables and before its filters: its level, and its cutoff in final[LPF_FREQ]
/// (renderVoice() puts that back)
RARE int32_t underPalm(Voice& v, int slot, int32_t n, int32_t level) {
	using Feel = deluge::dsp::PalmFeel;
	uint8_t& palm = this->palm;
	palm &= ~PALM_LPF;
	const int32_t param = palmTracks[this->self].param;
	const bool open = param >= kPalmOpen;
	if (!v.pluck)
		v.pluck = 65534, palmOctaves[slot] = 0.f, palmDark[slot] = kPalmAnew;
	float octaves = palmOctaves[slot];
	if (open && octaves == 0.f && palmDark[slot] >= 0)
		return level;
	const Feel feel = open ? Feel{} : Feel::of(Feel::weightOf(param));
	if (!open && v.env[0].state != ATTACK) // (a slow sound swells in first)
		octaves -= (float)n * feel.rate;
	palmOctaves[slot] = octaves;
	const float pluck = (float)(v.pluck & 65534) * (1.f - std::min((float)n * Feel::kPluckFade, 1.f));
	v.pluck = (uint16_t)(std::max((uint32_t)pluck & 65534u, 2u) | (octaves < -6.6f));
	if (!(palm & (PALM_VOICES | PALM_TRACK))) {
		// A sound with no filters, or its LPF open, gets one for the whole track. Not with drive: that comes after a
		// voice's filter, and what's dulled before it still has its bite
		FilterMode lpf, hpf;
		filterModes(v, slot, lpf, hpf);
		const bool out = P.engine ? lpf == FilterMode::OFF : !lpfOn();
		if (!P.filters || (out && !P.drive)) {
			palm |= v.started ? PALM_TRACK | PALM_PRIME : PALM_TRACK;
			palmTracks[this->self].dark = v.started ? 0.f : -99.f;
			memset(palmLadders[this->self], 0, sizeof palmLadders[0]);
		}
		else
			palm |= PALM_VOICES;
	}
	if (palm & PALM_VOICES) {
		const int32_t f = std::max(v.final[LPF_FREQ], (int32_t)1);
		const float target = palmDarkness(feel, std::min(palmLog2((float)f), kPalmWide), octaves, pluck * (1.f / 65534.f), v.noteCode + P.transpose);
		float dark = target;
		if (palmDark[slot] != kPalmAnew) {
			dark = (float)palmDark[slot] * (1.f / kDarkUnit);
			dark += (target - dark) * std::min((float)n * Feel::kSmoothing, 1.f);
			if (open && dark > -0.01f)
				dark = 0.f; // off the string: the cutoff's its own again
		}
		palmDark[slot] = (int16_t)(std::max(dark, -15.f) * kDarkUnit);
		palm |= PALM_LPF;
		if (dark < 0.f)
			v.final[LPF_FREQ] = (int32_t)((float)std::min(f, kPalmWideFreq) * deluge::dsp::palmPow2(dark));
	}
	if (!open && v.env[1].state == DECAY && hearsEnvelope(1)) { // envelope 2 dies with the string: 69 dB in its 2^23
		const uint32_t rate = (uint32_t)(feel.rate * (8388608.f / 11.5f)), own = (uint32_t)v.final[ENV_DECAY + 1];
		if (rate > own)
			v.env[1].pos = std::min(v.env[1].pos + (rate - own) * (uint32_t)n, (uint32_t)8388607);
	}
	if (octaves < -13.3f) // 80 dB down
		v.env[0].enter(OFF);
	return (int32_t)((float)level * deluge::dsp::palmPow2(octaves));
}
/// The track's own filter, if that's where the dulling is: for the loudest string, the highest of those picked together
RARE void palmTone(int32_t* l, int32_t* r, int32_t n) {
	using Feel = deluge::dsp::PalmFeel;
	PalmTrack& own = palmTracks[this->self];
	const Voice* top = nullptr;
	float octaves = 0.f;
	for (int k = 0; k < slots(); k++) {
		const Voice& v = voices[slot(k)];
		const float its = palmOctaves[slot(k)];
		if (v.used && v.pluck && (!top || its > octaves || (its == octaves && v.noteCode > top->noteCode)))
			top = &v, octaves = its;
	}
	if (top) {
		const Feel feel = own.param >= kPalmOpen ? Feel{} : Feel::of(Feel::weightOf(own.param));
		const float target = palmDarkness(feel, kPalmWide, octaves, (float)(top->pluck & 65534) * (1.f / 65534.f), top->noteCode + P.transpose);
		own.dark = target > own.dark ? target // a pick: bright at once, over what's left of the notes before
		                             : own.dark + (target - own.dark) * std::min((float)n * Feel::kSmoothing, 1.f);
	}
	else if (own.dark < -50.f)
		return;
	const float tanned = (float)instantTan(shlSat((int32_t)deluge::dsp::palmPow2(kPalmWide + own.dark), 5)); // (curveFrequency())
	const float m = std::max(tanned / (268435456.f + tanned), 4317840.f / 2147483648.f);
	auto& s = palmLadders[this->self];
	if (this->palm & PALM_PRIME) {
		this->palm &= ~PALM_PRIME;
		for (int i = 0; i < 4; i++)
			s[0][i] = (float)l[0], s[1][i] = r ? (float)r[0] : 0.f;
	}
	palmLadder(s[0], l, n, m);
	if (r)
		palmLadder(s[1], r, n, m);
}
void startNote(Voice& v, int slot, int note, int velocity, bool fresh) {
#if defined(TRIBE_PROF)
	uint32_t onAt = kTribe ? bribe_ticks() : 0;
#elif defined(BRIBE_FM1) && BRIBE_PROFILE
	uint32_t onAt = bribe_ticks();
	if (!kTribe)
		onSpent[0] += onAt - onFrom, onCount++;
#endif
	v.note = (uint8_t)note;
	v.noteCode = (int16_t)note;
	v.order = orderCount++;
	v.source[NOTE] = note <= 0 ? kMin : (note - 64) * 33554432;
	for (int i = 0; i < 2; i++) {
		v.lfo[i] = Lfo{};
		const int wave = P.lfo[i == 0 ? 1 : 3].wave;
		v.lfo[i].phase = lfoStart(wave);
		v.source[LFO_L1 + i] = lfoRender(v.lfo[i], wave, 0, 0);
	}
	ON_LAP(1)
	v.source[VELOCITY] = (velocity - 64) * 33554432;
	v.source[RANDOM] = noise();
	for (int i = 0; i < 3; i++)
		v.source[SRC_X + i] = expressionNow(i);
	if (fresh) {
		v.oscLevel = v.oscLevel2 = v.level = 0;
		v.started = false;
		if (P.engine || kTribe)
			memset(&filters[slot], 0, sizeof filters[slot]);
		else
			memset(&v.filter, 0, sizeof v.filter);
		v.filter.wasOff = false;
		if (P.drive)
			driveOf(v).clear();
	}
	if (P.polyphony != LEGATO && portamento != kMin && lastNote != kMin)
		glideFrom(v);
	else
		v.portaPos = 0xFFFFFFFFu;
	for (int i = 0; i < 3; i++)
		v.source[i] = globalSource[i];
	ON_LAP(0)
	patchAll(v);
	ON_LAP(2)
	for (int e = 0; e < 4; e++)
		v.source[ENV_0 + e] = v.env[e].on(v.final[ENV_ATTACK + e] > 245632, v.final[ENV_SUSTAIN + e]);
	ON_LAP(3)
	if constexpr (!kTribe)
		for (int k = 0; P.saws && k < 2 && P.sawOsc[k].density; k++)
			for (int u = 0; u < P.unison; u++) {
				SawPair& pair = osc(slot, u).saws();
				if (osc(slot, u).made != 2) {
					new (&pair, 0) SawPair{};
					osc(slot, u).made = 2;
				}
				pair.osc[k].start(P.sawOsc[k].retrig); // (its detuning stays worked out)
			}
	if (P.stock)
		startStock(slot, fresh);
	for (int u = 0; u < P.unison; u++) {
		if (P.saws || P.stock || P.rings())
			;
		else if (P.engine) { // (the Deluge's voice gets a newly built one too. Here it keeps what it worked out for its settings)
			auto& o = osc(slot, u);
			if constexpr (kTribe)
				new (o.engine, 0) dsynth::Voice{};
			else {
				if (o.made == 1 && !P.drum)
					o.e().again();
				else
					new (o.engine, 0) dsynth::Voice{};
				o.made = !P.drum;
			}
		}
		else if constexpr (kTribe) { // a hit always starts from silence: the Deluge's row gives back its drum voice and
			// takes a newly built one (reset()), even when it strikes the same voice again. Here the hit (start()) sets
			// up every other part of it anew, so only its noise must go back to the first seed; what it worked out for
			// its settings (prepare(), the slow part) stays, for the next hit to use if nothing has moved
			oscs[slot].v.s_.rng = 0;
		}
		else
			memset(&osc(slot, u).v, 0, sizeof(OscT::v)); // (a voice that's used again gets a new one there too)
		osc(slot, u).playing = true;
		osc(slot, u).trigger = true;
	}
	ON_LAP(5)
	setPitch(v, slot);
	ON_LAP(4)
	v.ignoredOff = false;
	v.smoothing = 0;
	v.gainWas = 0;
}
static bool fading(const Voice& v) { return v.env[0].state >= FAST_RELEASE && v.env[0].fastRate >= kSoftCull; }
static uint32_t rating(const Voice& v) { return ((uint32_t)std::max<int32_t>(v.env[0].state, (v.pluck & 1) * RELEASE) << 24) + ((0u - v.env[0].entered) & 0xFFFFFFu); } ///< (one the palm's nearly silenced: as let go)
/// The voices it may have at once, one fading out besides
int limitOf(int slots) const { return std::max(1, std::min(mostVoicesOf(), slots - 1)); }
int mostVoicesOf() const { return asDeluge ? std::min<int>(P.maxVoices, kPlaying) : P.maxVoices >= kOpenFrom ? kSlots : P.maxVoices; }
int playingNow() const {
	int n = 0;
	for (const Voice& v : all())
		n += v.used && !fading(v);
	return n;
}
bool oneNote() const { return P.polyphony == MONO || P.polyphony == LEGATO; }
/// The voices it has a use for. One note at a time: that, and the same struck again
int mostSlots() const { return oneNote() ? 2 : std::min(mostVoicesOf() + 2, kSlots); }
/// Whether its next note needs a voice it hasn't got, and may get
bool wantsSlot() const {
	if (!loaded || hungry >= kStarved) // (its settings lost on the way: the note goes, or it would wait here for ever, and the ring with it)
		return false;
	return slotsHere < 2 || (!oneNote() && slotsHere < std::min(mostVoicesOf() + 1, kSlots) && playingNow() >= slotsHere - 1);
}

int32_t placeInStereo(int note) { // nextVoiceSpreadPan()
	constexpr int32_t kFull = 1073741824;
	static const int8_t places[8] = {-7, 7, -3, 3, -5, 5, -1, 1};
	switch (P.spreadMode) {
	case 1:
		return std::clamp<int32_t>(note - 60, -30, 30) * (kFull / 30);
	case 2:
		return ((int32_t)((uint32_t)noise() >> 24) - 128) * (kFull >> 7);
	case 3:
		spreadCounter ^= 1;
		return (spreadCounter & 1) ? -kFull : kFull;
	default: {
		const int32_t at = places[spreadCounter & 7];
		spreadCounter = (spreadCounter + 1) & 7;
		return at * (kFull / 7);
	}
	}
}
/// A chord on a core that's nearly full: the notes furthest gone go within a block, as many as are coming, so that the old
/// chord and the new one don't both have to fit in this half. Returns how many went
RARE int makeWay(int coming) {
	const int playing = playingNow(), limit = limitOf(slots());
	int gone = 0;
	for (int go = std::min(playing + coming - std::min(limit, playing), playing); go > 0; go--) {
		Voice* worst = nullptr;
		for (Voice& v : all())
			if (v.used && !fading(v) && v.env[0].state >= RELEASE && (!worst || rating(*worst) < rating(v)))
				worst = &v;
		if (!worst)
			break; // (held notes: acquire()'s to choose)
		worst->env[0].release(FAST_RELEASE);
		gone++;
	}
	hurry();
	return gone;
}
/// The ones fading out: one block, 1.5 ms, a ramp to nothing
RARE void hurry() {
	for (Voice& v : all())
		if (v.used && fading(v))
			v.env[0].fastRate = 2 * kSoftCull;
}
bool roomHere(uint32_t ticks) {
	if constexpr (kTribe)
		return true;
	else
		return roomFor(this->core, ticks);
}
void leavingHere();
static Voice* tailHere(int core, int over);
bool crowdedHere() {
	if constexpr (kTribe)
		return false;
	else
		return crowded(this->core);
}
int acquire() {
	const int limit = limitOf(slots()), playing = playingNow();
	if (playing >= limit || (playing && !kTribe && !roomHere(voiceTicks))) {
		Voice* worst = tail(ATTACK);
		if (playing < limit && worst->env[0].state < RELEASE) {
			if constexpr (!kTribe)
				if (Voice* const other = tailHere(this->core, 0)) // another track's tail, before a note that's held
					worst = other;
			if (worst->env[0].state < RELEASE)
				cutSynth = cutSynth + 1;
		}
		if (worst->started)
			fade(*worst);
		else
			worst->used = false;
		if constexpr (!kTribe)
			leavingHere();
		if (!kTribe && crowdedHere()) // a new chord on a dear sound: the old one's voices and the new one's don't fit in a half
			hurry();
	}
	int best = -1;
	for (int k = 0; k < slots(); k++) {
		const int s = slot(k);
		if (!voices[s].used)
			return s;
		if (best < 0 || rating(voices[best]) < rating(voices[s]))
			best = s;
	}
	return best; // more fading than there's room for: the furthest gone makes way
}

void noteOnNow(int note, int velocity) { // Sound::noteOnPostArpeggiator()
#if defined(BRIBE_FM1) && BRIBE_PROFILE
	onFrom = bribe_ticks();
#endif
	if (!kTribe && !slots())
		return; // (no voices to be had)
	int reuse = -1, legato = -1;
	if (P.polyphony != POLY || kTribe) // (a kit row on a drum engine: one voice, struck again)
		for (int k = 0; k < slots(); k++) {
			const int s = slot(k);
			Voice& v = voices[s];
			if (!v.used)
				continue;
			if (!kTribe && P.polyphony != MONO && v.env[0].state < RELEASE && P.tails) {
				legato = s;
				break;
			}
			soundTo(s);
			if (!v.used)
				continue; // (that was its end)
			if (reuse >= 0)
				v.used = false;
			else
				reuse = s;
		}
	if (!kTribe && this->palm)
		palmNote(P.polyphony == LEGATO && legato >= 0 ? legato : reuse);
	if (P.polyphony == LEGATO && legato >= 0) {
		soundTo(legato);
		Voice& v = voices[legato];
		v.note = (uint8_t)note;
		v.noteCode = (int16_t)note;
		v.smoothing = 7;
		if (portamento != kMin)
			glideFrom(v);
		setPitch(v, legato);
	}
	else if (reuse >= 0) {
		Voice& v = voices[reuse];
		int32_t was[4];
		for (int e = 0; e < 4; e++)
			was[e] = v.env[e].last;
		startNote(v, reuse, note, velocity, false);
		for (int e = 0; e < 4; e++)
			if (v.env[e].state == ATTACK)
				v.env[e].pos = tableInverse(kMax - was[e], 23, decayTableSmall4);
	}
	else {
		const int s = acquire();
		soundTo(s); // (one that's still fading)
		Voice& v = voices[s];
		if (kTribe && plainKnown) { // (its finals kept: see patchAll())
			const uint32_t at = (uint32_t)((char*)v.final - (char*)&v), after = at + (uint32_t)sizeof v.final;
			memset(&v, 0, at);
			memset((char*)&v + after, 0, sizeof v - after);
		}
		else
			memset(&v, 0, sizeof v);
		v.used = true;
		v.from = v.envFrom = (uint8_t)at;
		v.spreadPan = P.spread ? placeInStereo(note) : 0;
		for (int u = 0; u < P.unison; u++) {
			noise(), noise(); // (the Deluge starts its other oscillators' phases here)
		}
		startNote(v, s, note, velocity, true);
	}
	lastNote = note;
}
void letGo(Voice& v) { // Voice::noteOff()
	for (int k = 0; k < 2; k++)
		if (isDx(k))
			for (int u = 0; u < P.unison; u++)
				osc((int)(&v - &voices[0]), u).stock().src[k].dx.release(dxPatch(k));
	if (!P.tails) {
		v.ignoredOff = true;
		return;
	}
	envelopesTo(v);
	if (!hasReleaseStage(v)) {
		v.env[0].release(FAST_RELEASE);
		return;
	}
	for (int e = 0; e < 2; e++) {
		if (e == 1 && v.final[ENV_RELEASE + 1] < 9)
			break;
		if (!sustains(e))
			v.env[e].ignoredOff = true;
		else if (v.env[e].state < RELEASE)
			v.env[e].release();
	}
}
void noteOffNow(int note) { // Sound::noteOffPostArpeggiator()
	for (int k = 0; k < slots(); k++) {
		const int s = slot(k);
		Voice& v = voices[s];
		if (!v.used || v.note != note || v.env[0].state >= RELEASE)
			continue;
		if (!P.arp && P.tails && (P.polyphony == LEGATO || P.polyphony == MONO)) {
			int back = 127;
			while (back >= 0 && !((held[back >> 5] >> (back & 31)) & 1u))
				back--;
			if (back >= 0) { // another key's still down: back to it
				if (P.polyphony == MONO) {
					noteOnNow(back, lastVelocity);
					return;
				}
				soundTo(s);
				v.note = (uint8_t)back;
				v.noteCode = (int16_t)back;
				v.smoothing = 7;
				if (!kTribe && this->palm)
					palmPick(s);
				if (portamento != kMin)
					glideFrom(v);
				setPitch(v, s);
				lastNote = back;
				continue;
			}
		}
		letGo(v);
	}
}
/// Every note let go, as their note offs would (a kit row going back to the Deluge: its tails stay ours)
RARE void letRing() {
	for (Voice& v : all())
		if (v.used && v.started)
			letGo(v);
		else
			v.used = false;
	for (uint32_t& h : held)
		h = 0;
}
void silence() {
	for (Voice& v : all())
		v.used = false;
	for (uint32_t& h : held)
		h = 0;
}

// Rendering

/// Whether a filter's in, and which, for this block (Voice::render(), Sound::render() there)
deluge::dsp::filter::FilterSet& filterModes(const Voice& v, int slot, FilterMode& lpf, FilterMode& hpf) {
	deluge::dsp::filter::FilterSet& fs = filters[slot].fs();
	lpf = P.filters && ((!kTribe && (this->palm & PALM_LPF)) || P.lpfMode == (uint8_t)FilterMode::TRANSISTOR_24DB_DRIVE || P.cutoffCabled || value[LPF_FREQ] < 0x7FFFFFD2
	                    || value[LPF_MORPH] > kMin)
	          ? (FilterMode)P.lpfMode : FilterMode::OFF;
	hpf = P.filters && (P.hpfCabled || value[HPF_FREQ] != kMin || value[HPF_MORPH] > kMin) ? (FilterMode)P.hpfMode : FilterMode::OFF;
	if (lpf == FilterMode::TRANSISTOR_24DB && !fs.LPFOn && v.final[LPF_MORPH] <= 0 && v.final[LPF_RES] <= 268435456
	    && v.final[VOICE_FEEDBACK] <= 0) { // an open one's skipped
		static int32_t openAt;
		if (!openAt)
			openAt = finalOf(LPF_FREQ, mul(0x7FFFFFD2, rangeOf(LPF_FREQ)));
		if (v.final[LPF_FREQ] >= openAt)
			lpf = FilterMode::OFF;
	}
	return fs;
}
static INLINE bool engineFilter(FilterMode m) { return m >= FilterMode::BROPHET && m <= FilterMode::BRASH101; }
/// The filters' settings for this block. Returns what it does to the level (setConfig())
int32_t filterGain(const Voice& v, int slot) {
	const int32_t neutral = (int32_t)((uint32_t)P.unisonLevel << 1);
	FilterMode lpf, hpf;
	deluge::dsp::filter::FilterSet& fs = filterModes(v, slot, lpf, hpf);
	Filters& f = filters[slot];
	if (lpf == FilterMode::OFF && hpf == FilterMode::OFF) {
		fs.LPFOn = fs.HPFOn = false;
		fs.lastLPFMode_ = fs.lastHPFMode_ = FilterMode::OFF;
		f.keyed = false;
		return (int32_t)((uint32_t)mul(neutral, 1720000000) << 1);
	}
	const int32_t key[8] = {(int32_t)lpf | (int32_t)hpf << 8 | (int32_t)P.route << 16, v.final[LPF_FREQ], v.final[LPF_RES], v.final[LPF_MORPH],
	                        v.final[HPF_FREQ], v.final[HPF_RES], v.final[HPF_MORPH], 0};
	bool same = f.keyed && !engineFilter(lpf); // (the engines' filters step towards theirs every block)
	for (int k = 0; k < 7 && same; k++)
		same = f.key[k] == key[k];
	if (!same) {
		const FilterMode was = f.keyed ? fs.lastLPFMode_ : FilterMode::OFF, wasH = f.keyed ? fs.lastHPFMode_ : FilterMode::OFF;
		f.key[7] = fs.setConfig(key[1], key[2], lpf, key[3], key[4], key[5], hpf, key[6], neutral, (FilterRoute)P.route, false, nullptr);
		if (!f.keyed || was != lpf) // another filter: its memory's as it resets it
			f.l.s[0] = f.l.s[1] = f.l.s[2] = f.l.s[3] = f.r.s[0] = f.r.s[1] = f.r.s[2] = f.r.s[3] = f.l.low = f.l.band = f.r.low = f.r.band = 0.f;
		if (!f.keyed || wasH != hpf)
			for (int k = 0; k < 3; k++)
				f.l.h[k] = f.r.h[k] = 0.f;
		if (f.takeOver && lpf == FilterMode::BRUNO106 && fs.LPFOn) {
			auto& bruno106 = fs.lpfilter.bruno106;
			bruno106.l = v.filter.l;
			bruno106.r = v.filter.r;
		}
		f.takeOver = false;
		for (int k = 0; k < 7; k++)
			f.key[k] = key[k];
		f.keyed = true;
	}
	return f.key[7];
}
INLINE bool filtersOn(int slot) { return filters[slot].fs().LPFOn || filters[slot].fs().HPFOn; }
/// One channel, a block of q31 at level (amp, += step) through the float loops into oscOut
void filterFloat(int slot, const int32_t* in, int32_t n, float amp, float step) {
	deluge::dsp::filter::FilterSet& fs = filters[slot].fs();
	for (int32_t i = 0; i < n; i++) {
		amp += step;
		oscOut[i] = (float)in[i] * amp;
	}
	bribe_filter::render(fs, filters[slot].l, oscOut, n, scratch, dryOut);
}
/// A voice's oscillators through FEEDBACK and its filters: x, q31 and interleaved if wide, into oscOut
void throughFilters(Voice& v, int slot, int32_t* x, int32_t n, bool wide) {
	// FEEDBACK as Voice::render() has it: the knob squared
	const int32_t fbParam = v.final[VOICE_FEEDBACK];
	const int32_t feedback = fbParam > 0 ? shlSat(mul(fbParam, fbParam), 3) : 0;
	deluge::dsp::filter::FilterSet& fs = filters[slot].fs();
	if (feedback || (fs.LPFOn && engineFilter(fs.lpfMode_))) {
		// (a row's only CHIP's: with another it stays with the Deluge, canPlayRow())
		if (wide)
			fs.renderLongStereo(x, x + 2 * n, feedback);
		else
			fs.renderLong(x, x + n, n, 1, feedback);
		if constexpr (!kTribe) // (the synths' core's own)
			dsynth::broog::filterFmHere().numSamples = 0;
	}
	else if (filtersOn(slot)) {
		if (!wide) {
			filterFloat(slot, x, n, 1.f, 0.f);
			return;
		}
		// Each side through the float loops, both from the same fade
		const float fadeL = fs.lpfilter.ladder.dryFade, fadeH = fs.hpfilter.ladder.dryFade;
		for (int c = 0; c < 2; c++) {
			if (c)
				fs.lpfilter.ladder.dryFade = fadeL, fs.hpfilter.ladder.dryFade = fadeH;
			for (int32_t i = 0; i < n; i++)
				chunk[i] = (float)x[2 * i + c];
			bribe_filter::render(fs, c ? filters[slot].r : filters[slot].l, chunk, n, scratch, dryOut);
			for (int32_t i = 0; i < n; i++)
				oscOut[2 * i + c] = chunk[i];
		}
		return;
	}
	if constexpr (!kTribe)
		dsynth::broog::filterFmHere().numSamples = 0;
	for (int32_t i = 0; i < (wide ? 2 * n : n); i++)
		oscOut[i] = (float)x[i];
}
/// BRIBERSAW: osc 1's saws, and osc 2's if it's one too, then the filters, as engineBlock()
bool sawBlock(Voice& v, int slot, int32_t pitch, const int32_t (&from)[2], const int32_t (&steps)[2], int32_t n, bool wide, int& through) {
	LAP_START;
	float *const l = chunk, *const r = scratch;
	bool any = false;
	const bool still = !steps[0] && !steps[1]; // (nearly always: then both oscillators are one running sum)
	fm1::SawSums& sums = *this->sawSums;
	sums.clear(wide, n);
	if (!still)
		for (int32_t i = 0; i < n; i++)
			l[i] = r[i] = 0.f;
	for (int k = 0; k < 2 && P.sawOsc[k].density; k++) {
		if (value[OSC_A_VOLUME + k] == kMin)
			continue;
		const SawOsc& set = P.sawOsc[k];
		fm1::SawSettings s;
		s.waveIndex = v.final[A_WAVE + k];
		s.pulseWidth = (uint32_t)shlSat(v.final[A_WIDTH + k], 1);
		s.shift = v.final[CARRIER0_FEEDBACK + k];
		s.density = set.density, s.width = wide ? set.width : 0, s.subLevel = set.sub, s.subSquare = set.square;
		for (int u = 0; u < P.unison; u++) {
			OscT& o = osc(slot, u);
			uint32_t inc = k ? o.saws().increment2 : o.playing ? o.increment : 0;
			if (!inc || !bend(inc, pitch) || !bend(inc, v.final[A_PITCH + k]))
				continue;
			if (!asDeluge)
				inc = (uint32_t)(((uint64_t)inc * 4293249309u) >> 32);
			s.phaseIncrement = inc;
			any = true;
			if (P.unisonSpread && P.unison > 1) {
				int32_t gl, gr;
				panTo(P.unisonPan[u], gl, gr);
				s.left = (float)gl * (1.f / 1073741824.f), s.right = (float)gr * (1.f / 1073741824.f);
			}
			if (still)
				o.saws().osc[k].add(sums, n, s, (float)from[k] * 0.5f);
			else
				o.saws().osc[k].render(l, wide ? r : nullptr, n, s, from[k], steps[k]);
		}
	}
	LAP(2);
	if (!any)
		return false;
	sumsThrough(v, slot, sums, still, false, 0, n, wide, through);
	LAP(4); // (and all of it once more in 3)
	return true;
}
/// Oscillators in chunk (and scratch, the other side), their running sum too if there is one (summed), WAVEFOLDER, then the
/// filters: all of them into oscOut, or as far as renderVoice() has the rest in one pass (through)
void sumsThrough(Voice& v, int slot, fm1::SawSums& sums, bool summed, bool smooth, int32_t folded, int32_t n, bool wide, int& through) {
	float *const l = chunk, *const r = scratch;
	deluge::dsp::filter::FilterSet& fs = filters[slot].fs();
	const bool lean = sawsLean() && !((kTribe || P.drive) && wide) && filtersOn(slot) && v.final[VOICE_FEEDBACK] <= 0 && bribe_filter::coldLpf(fs)
	                  && (!fs.HPFOn || bribe_filter::leanHpfFits(fs));
	bool hpf = lean && fs.HPFOn;
	if (summed)
		for (int c = 0; c < 1 + wide; c++) {
			const auto& sum = sums.side[c];
			if (hpf && !smooth && !folded)
				bribe_filter::sumHpf(fs.hpfilter.ladder, c ? filters[slot].r : filters[slot].l, sum.at, sum.slope, sum.d + 1, c ? r : l, n);
			else
				fm1::sumOut(sum, c ? r : l, n, smooth);
		}
	if (folded)
		for (int c = 0; c < 1 + wide; c++)
			fm1::fold(c ? r : l, n, folded);
	if (hpf && (!summed || smooth || folded)) {
		bribe_filter::leanHpf(fs.hpfilter.ladder, filters[slot].l, l, n);
		if (wide)
			bribe_filter::leanHpf(fs.hpfilter.ladder, filters[slot].r, r, n);
	}
	if (lean && !kTribe && !P.drive) // (renderVoice() has the ladder and the voice's level still to do)
		through = 7;
	else if (lean) {
		bribe_filter::leanLadder(fs, filters[slot].l, l, oscOut, n, 1.f, 0.f);
	}
	else if (!wide && !filtersOn(slot) && v.final[VOICE_FEEDBACK] <= 0)
		for (int32_t i = 0; i < n; i++)
			oscOut[i] = l[i];
	else {
		int32_t* const x = blockIn;
		for (int32_t i = 0; i < n; i++) {
			if (wide)
				x[2 * i] = (int32_t)l[i], x[2 * i + 1] = (int32_t)r[i];
			else
				x[i] = (int32_t)l[i];
		}
		throughFilters(v, slot, x, n, wide);
	}
}
/// SUBTRACTIVE's and RING MOD's oscillators and noise, or FM's operators, then the filters
bool stockBlock(Voice& v, int slot, int32_t pitch, const int32_t* from, const int32_t* to, const int32_t* steps, int32_t gain, bool atLevel, int32_t n, bool wide, bool& ended, int& through) {
	StockJob j;
	j.ended = false, j.dx[0] = &dxPatch(0), j.dx[1] = &dxPatch(1);
	j.set = &stockSet(), j.final = v.final, j.sawOsc = P.sawOsc, j.pan = P.unisonPan;
	j.from = from, j.to = to, j.steps = steps;
	j.sums = sawSums, j.l = chunk, j.r = scratch, j.part = oscOut, j.whole = blockIn;
	j.pitch = pitch, j.gain = gain, j.n = n, j.unison = P.unison;
	j.filters = P.filters, j.wide = wide, j.pans = P.unisonSpread && P.unison > 1, j.atLevel = atLevel;
	for (int k = 0; k < 2; k++)
		j.up[k] = value[OSC_A_VOLUME + k] != kMin;
	for (int u = 0; u < P.unison; u++) {
		auto& o = osc(slot, u);
		j.pair[u] = &o.stock(), j.increment[u] = o.playing ? o.increment : 0;
	}
	const bool any = j.set->mode == StockSet::FM ? fmVoice(j) : stockVoice(j);
	ended = j.ended;
	if (!any || ended)
		return false;
	sumsThrough(v, slot, *this->sawSums, j.summed, j.smooth, std::max<int32_t>(v.final[FOLD], 0), n, wide, through);
	return true;
}
/// BRIBERING: its samples as they come. False if it made nothing
bool ringsBlock(Voice& v, int slot, int32_t pitch, int32_t n, float* to, bool& ended) {
	OscT& o = osc(slot, 0);
	uint32_t inc = o.increment;
	if (!o.playing || !bend(inc, pitch) || !bend(inc, v.final[A_PITCH]))
		return false;
	fm1::Rings& voice = o.rings();
	if (o.trigger) {
		o.trigger = false;
		static uint32_t seed = 0x2545F491u; // (the Deluge's own)
		voice.reset(seed);
		seed = seed * 2891336453u + 0x9E3779B9u;
		voice.strike();
	}
	auto at = [&](int k) {
		const int g = P.drumGroup[k];
		return knob(g < 0 ? value[kDrumParams[k]] : controlIn(v, g, kDrumParams[k]));
	};
	using C = dsynth::DrumControls;
	constexpr float kMost = 0.9995f;
	const auto& patch = ((const dsynth::Patch*)drumPatch)->bytes();
	const float turns = (asDeluge ? 1.f : 0.99957275f) / 4294967296.f;
	const fm1::RingsSettings set{std::min(at(C::RINGS_STRUCTURE), kMost), at(C::RINGS_BRIGHTNESS), std::min(at(C::RINGS_DAMPING), kMost),
	                             std::min(at(C::RINGS_POSITION), kMost), at(C::RINGS_BOW), at(C::RINGS_DRIVE),
	                             patch[dsynth::Patch::RINGS_MODEL], (uint8_t)(patch[dsynth::Patch::RINGS_POLY] ? 4 : 2)};
	ended = !voice.render(set, to, n, (float)inc * turns, (float)std::min(inc, o.increment) * turns, Osc::ringsRoom(oscEach));
	return true;
}
/// An engine's voice (dsynth::Voice), filters included: a block into oscOut, stereo if wide. False if it made nothing
bool engineBlock(Voice& v, int slot, int32_t pitch, int32_t oscStep, int32_t n, bool wide, bool& ended, int* through) {
	if (value[OSC_A_VOLUME] == kMin)
		return false;
	// A synth engine's samples as they come, in chunk, when what's left can go in one pass (or the ladder's)
	int whole = 0;
	if constexpr (!kTribe) {
		const deluge::dsp::filter::FilterSet& fs = filters[slot].fs();
		const auto kind = (dsynth::Engine)((const dsynth::Patch*)drumPatch)->bytes()[dsynth::Patch::ENGINE];
		if (!wide && v.final[VOICE_FEEDBACK] <= 0 && (P.rings() || dsynth::isBrophet(kind) || dsynth::isBroog(kind) || dsynth::isBrash101(kind)))
			whole = !filtersOn(slot) ? 3 : bribe_filter::coldLadderFits(fs) ? 4 : fs.LPFOn && !fs.HPFOn && fs.lpfMode_ == FilterMode::BROPHET && fs.lpfilter.brophet.plain() ? 2
			        : bribe_filter::broogFits(fs) ? 5 : bribe_filter::sh101Fits(fs) ? 6 : 0;
		if (P.drive && whole != 4)
			whole = 0;
	}
	else {
		const auto kind = (dsynth::Engine)((const dsynth::Patch*)drumPatch)->bytes()[dsynth::Patch::ENGINE];
		if (!wide && P.unison == 1 && v.final[VOICE_FEEDBACK] <= 0 && (dsynth::isLxr(kind) || dsynth::isCyc(kind) || dsynth::isGin(kind) || dsynth::isUltrakik(kind) || dsynth::isXia(kind)))
			whole = bribe_filter::coldLadderFits(filters[slot].fs()) ? 4 : 3;
	}
	int32_t* const x = blockIn;
	int32_t* const part = x + 2 * kBlock;
	const int32_t count = whole ? 0 : wide ? 2 * n : n;
	for (int32_t i = 0; i < count; i++)
		x[i] = 0;
	dsynth::DrumControls controls;
	const dsynth::Patch& patch = *(const dsynth::Patch*)drumPatch;
	bool any = false;
	if constexpr (!kTribe)
		if (P.rings()) {
			any = ringsBlock(v, slot, pitch, n, chunk, ended);
			if (any && !whole) {
				float amp = (float)v.oscLevel;
				for (int32_t i = 0; i < n; i++)
					x[i] = (int32_t)std::clamp(chunk[i] * (amp += (float)oscStep), -2147483520.f, 2147483520.f);
				if (wide)
					for (int32_t i = n - 1; i >= 0; i--)
						x[2 * i] = x[2 * i + 1] = x[i];
			}
		}
	for (int k = 0; k < 14 && !P.rings(); k++) {
		const int g = P.drumGroup[k];
		controls.values[k] = g < 0 ? value[kDrumParams[k]] : controlIn(v, g, kDrumParams[k]);
	}
	for (int u = 0; u < P.unison && !P.rings(); u++) {
		OscT& o = osc(slot, u);
		uint32_t inc = o.increment;
		if (!o.playing || !bend(inc, pitch) || !bend(inc, v.final[A_PITCH]))
			continue;
		if (!asDeluge)
			inc = (uint32_t)(((uint64_t)inc * 4293249309u) >> 32);
		dsynth::Voice& e = o.e();
		if (o.trigger) {
			o.trigger = false;
			e.trigger(patch);
		}
		e.setPolyModEnvelope(v.source[ENV_0 + 1]);
		if (wide) {
			any = true;
			int32_t l, r;
			panTo(P.unisonPan[u], l, r);
			for (int32_t i = 0; i < n; i++)
				part[i] = 0;
			e.render(patch, controls, part, n, inc, v.oscLevel, oscStep);
			for (int32_t i = 0; i < n; i++) {
				x[2 * i] += (int32_t)((uint32_t)mul(part[i], l) << 2);
				x[2 * i + 1] += (int32_t)((uint32_t)mul(part[i], r) << 2);
			}
		}
		else {
			const bool more = !kTribe && whole && any; // (unison's others, added up as they come)
			any = true;
			if (whole)
				e.rawTo(more ? scratch : chunk);
#ifdef TRIBE_PROF
			const uint32_t engAt = bribe_ticks();
#endif
			e.render(patch, controls, x, n, inc, v.oscLevel, oscStep);
			if (more)
				for (int32_t i = 0; i < n; i++)
					chunk[i] += scratch[i];
#ifdef TRIBE_PROF
			{ // by engine, wrapped: 0 to 2 the LXR's, 5 on (Cycles) 5, 6, 7, 0, ...
				const uint32_t k = patch.bytes()[dsynth::Patch::ENGINE] & 7u;
				tribe_prof[k][0] += bribe_ticks() - engAt, tribe_prof[k][1] += (uint32_t)n;
			}
#endif
		}
		if (P.drum && e.finished())
			ended = true;
	}
	if (!any) {
		if constexpr (!kTribe)
			dsynth::broog::filterFmHere().numSamples = 0;
		return false;
	}
	if (whole) {
#ifdef TRIBE_PROF
		const uint32_t wholeAt = bribe_ticks();
#endif
		if (whole == 4)
			bribe_filter::leanLadder(filters[slot].fs(), filters[slot].l, chunk, oscOut, n, (float)v.oscLevel, (float)oscStep);
		else if constexpr (kTribe) {
			float amp = (float)v.oscLevel;
			const float step = (float)oscStep;
			for (int32_t i = 0; i < n; i++)
				oscOut[i] = chunk[i] * (amp += step);
			if (filtersOn(slot))
				bribe_filter::render(filters[slot].fs(), filters[slot].l, oscOut, n, scratch, dryOut);
		}
		else
			*through = whole;
#ifdef TRIBE_PROF
		if constexpr (kTribe)
			tribe_prof_block[0] += bribe_ticks() - wholeAt, tribe_prof_block[1] += (uint32_t)n;
#endif
		if constexpr (!kTribe)
			if (whole != 5) // (broogInto() takes it)
				dsynth::broog::filterFmHere().numSamples = 0;
		return true;
	}
#ifdef TRIBE_PROF
	const uint32_t filterAt = bribe_ticks();
#endif
	throughFilters(v, slot, x, n, wide);
#ifdef TRIBE_PROF
	if constexpr (kTribe)
		tribe_prof_block[0] += bribe_ticks() - filterAt, tribe_prof_block[1] += (uint32_t)n;
#endif
	return true;
}
/// A kit row's drum voice: a block into oscOut at the voice's level, as the Deluge's drum synth adds it (q30, << 2).
/// False if it made nothing
bool drumBlock(Voice& v, int slot, int32_t pitch, int32_t oscStep, int32_t n, bool& ended, uint32_t changed,
               KitSink* sink, float level, float levelStep) {
	TribeOsc& o = oscs[slot];
	uint32_t inc = o.increment;
	if (value[OSC_A_VOLUME] == kMin || !o.playing || !bend(inc, pitch) || !bend(inc, v.final[A_PITCH]))
		return false;
	if (!asDeluge)
		inc = (uint32_t)(((uint64_t)inc * 4293249309u) >> 32); // in tune, and its times the same, at our rate
	tribe::Settings set;
#ifdef TRIBE_PROF
	const uint32_t knobAt = bribe_ticks();
#endif
	// The controls with their cables (modulatedDrumControls() there): each knob worked out again only when its param or
	// its cables' sum has moved (the same value gives the same knob). A cabled one's sum moves only with its sources
	// (changed: as patch() has it, knob moves and cable depths included) or a new note's velocity, note and random
	const bool fresh = o.trigger || !o.knobsKnown;
	for (int k = 0; k < tribe::NUM_KNOBS; k++) {
		const int g = P.drumGroup[k];
		const int p = kDrumParams[k];
		const int32_t raw = g < 0 ? value[p] : fresh || (group[g].sources & changed) ? controlIn(v, g, p) : o.rawWas[k];
		if (!o.knobsKnown || raw != o.rawWas[k]) {
			o.rawWas[k] = raw;
			o.knobWas[k] = (float)std::clamp<int32_t>(toKnob(raw), 0, 0x7F00) / (float)0x7F00;
		}
		set.knob[k] = o.knobWas[k];
	}
	o.knobsKnown = true;
#ifdef TRIBE_PROF
	tribe_prof_knob[0] += bribe_ticks() - knobAt, tribe_prof_knob[2]++;
#endif
	set.crush = (float)P.crush / 127.f;
	set.punch = P.punch;
	if (o.trigger) { // a hit always gets its own settings (the accent moves its attack)
		o.trigger = false;
		o.v.trigger();
		kitCount[core].starts++;
		kitCount[core].prepared += !(set == o.v.p_.settings);
	}
	else if (!(set == o.v.p_.settings)) { // a knob moving: a few rows a half, or the kit runs late
		if (kitCount[core].prepares)
			kitCount[core].prepares--, kitCount[core].prepared++;
		else
			set = o.v.p_.settings;
	}
	LOW static int32_t outs[2][kBlock]; // (off the stack: the second core's is small, and TRIBE's settings take 3 KB of it)
	int32_t* const out = outs[core];
#ifdef TRIBE_PROF
	const uint32_t profAt = bribe_ticks(), prepWas = tribe_prof_prepare[0];
#endif
	o.v.render((tribe::Kind)P.kind, set, inc, asDeluge ? 44100.f : kRate, out, n);
#ifdef TRIBE_PROF
	{ // render ticks without prepare, its samples, per kind
		const uint32_t k = (uint32_t)P.kind & 7;
		tribe_prof[k][0] += bribe_ticks() - profAt - (tribe_prof_prepare[0] - prepWas);
		tribe_prof[k][1] += (uint32_t)n;
	}
#endif
	constexpr float kQ = 1.f / 536870912.f;
	if (filtersOn(slot)) {
		ended = o.v.finished();
		filterFloat(slot, out, n, (float)v.oscLevel * kQ, (float)oscStep * kQ);
		return true;
	}
	ended = o.v.finished();
	float amp = (float)v.oscLevel;
	const float step = (float)oscStep;
	if (sink) { // (the one pass, as the passes below and in renderVoice(), renderSound(), rowMix() do it)
		sink->used = true;
		sink->sendVol ? sinkBlock<true>(*sink, out, n, amp, step, level, levelStep)
		              : sinkBlock<false>(*sink, out, n, amp, step, level, levelStep);
		return true;
	}
	for (int32_t i = 0; i < n; i++) {
		amp += step;
		oscOut[i] = (float)out[i] * amp * kQ;
	}
	return true;
}
/// By what a row has: a reverb send, a pan, a volume on the move (kStill: not, as nearly always)
template <bool kSend, bool kFromOsc = false>
static void sinkBlock(KitSink& k, const int32_t* out, int32_t n, float amp, float step, float level, float levelStep,
                      const float* oscIn = nullptr) {
	if (k.volStep)
		sinkRun<kSend, kFromOsc, true, false>(k, out, n, amp, step, level, levelStep, oscIn);
	else if (k.pan)
		sinkRun<kSend, kFromOsc, true, true>(k, out, n, amp, step, level, levelStep, oscIn);
	else
		sinkRun<kSend, kFromOsc, false, true>(k, out, n, amp, step, level, levelStep, oscIn);
}
template <bool kSend, bool kFromOsc, bool kPan, bool kStill>
INLINE static void sinkRun(KitSink& k, const int32_t* out, int32_t n, float amp, float step, float level, float levelStep,
                           const float* oscIn) {
	// drumBlock(): oscOut, or a filter's; renderVoice(): the row's level; renderSound(): its pan; rowMix(). Gains multiplied out
	constexpr float kQ = 1.f / 536870912.f, kMix = 1.f / 134217728.f; // (>> 32 << 5)
	const float panL = k.pan ? (float)k.panL * (1.f / 1073741824.f) : 1.f, panR = k.pan ? (float)k.panR * (1.f / 1073741824.f) : 1.f;
	const float send = (float)k.sendVol * (1.f / 2147483648.f) * (panL + panR), volStep = (float)k.volStep * kMix;
	float vol = (float)k.vol * kMix;
	int32_t *l = k.l, *r = k.r, *s = k.s;
	amp *= kQ, step *= kQ;
	const float outL = kStill ? panL * vol : panL, outR = kStill ? panR * vol : panR;
	const auto one = [&](int32_t i) __attribute__((always_inline)) {
		float x;
		level += levelStep;
		if (kFromOsc)
			x = oscIn[i] * level;
		else {
			amp += step;
			x = (float)out[i] * amp * level;
		}
		if (kSend)
			s[i] += (int32_t)(x * send);
		if (!kStill) {
			vol += volStep;
			x *= vol;
		}
		const int32_t y = (int32_t)(x * outL);
		l[i] += y;
		r[i] += kPan ? (int32_t)(x * outR) : y;
	};
	int32_t i = 0;
	for (; i + 2 <= n; i += 2) {
		one(i);
		one(i + 1);
	}
	if (i < n)
		one(i);
}
/// Adds n frames of a voice. False once it's over
bool renderVoice(Voice& v, int slot, int32_t* outL, int32_t* outR, int32_t n, bool stereo, KitSink* sink = nullptr) {
	if (asDeluge && !v.created) {
		v.created = true;
		return true;
	}
	LAP_START;
	uint32_t changed = globalChanged;
	if (v.ignoredOff && P.tails) {
		v.ignoredOff = false;
		letGo(v);
	}
	const int32_t envN = n - (v.envFrom - v.from);
	for (int e = 0; e < 4; e++) {
		if (!hearsEnvelope(e))
			continue;
		const int32_t was = v.source[ENV_0 + e];
		v.source[ENV_0 + e] = v.env[e].render(envN, (uint32_t)v.final[ENV_ATTACK + e], (uint32_t)v.final[ENV_DECAY + e],
		                                      v.final[ENV_SUSTAIN + e], (uint32_t)v.final[ENV_RELEASE + e], e == 0 && P.snappy);
		changed |= (uint32_t)(was != v.source[ENV_0 + e]) << (ENV_0 + e);
	}
	const bool over = v.env[0].state == OFF || (v.env[0].state > DECAY && v.source[ENV_0] == kMin);
	for (int i = 0; i < 2; i++) {
		if (!(P.sourcesUsed & (1u << (LFO_L1 + i))))
			continue;
		const LfoShape& shape = P.lfo[i == 0 ? 1 : 3];
		const int32_t was = v.source[LFO_L1 + i];
		v.source[LFO_L1 + i] = lfoRender(v.lfo[i], shape.wave, lfoIncrement(shape, v.final[LFO_RATE_L1 + i]), n);
		changed |= (uint32_t)(was != v.source[LFO_L1 + i]) << (LFO_L1 + i);
	}
	v.smoothing |= expressionChanged;
	if (v.smoothing) {
		v.jumped |= v.smoothing;
		for (int i = 0; i < 3; i++) {
			if (!(v.smoothing & (1u << i)))
				continue;
			const int32_t diff = (expressionNow(i) >> 8) - (v.source[SRC_X + i] >> 8);
			if (diff == 0)
				v.smoothing &= ~(1u << i);
			else
				v.source[SRC_X + i] += (int32_t)((uint32_t)diff * (uint32_t)n) / 4;
		}
	}
	changed |= v.jumped << SRC_X;
	v.jumped = 0;
	if (changed) {
		for (int i = 0; i < 3; i++)
			v.source[i] = globalSource[i];
		patch(v, changed);
	}

	LAP(0); // envelopes, LFOs, cables
	int32_t pitch = expOf(v.final[PITCH], (int32_t)((monoExpression[0] / 192) * bendRange) >> 1);
	if (v.portaPos < 8388608) {
		const int32_t here = kUnityPitch + (int32_t)((uint32_t)mulR(table16(v.portaPos, 23, decayTableSmall4), v.portaMax) << 1);
		pitch = (int32_t)((uint32_t)std::min<int32_t>(mulR(pitch, here), 8388607) << 8);
		v.portaPos += (uint32_t)(releaseRate(portamento >> 2) >> 13) * (uint32_t)n;
	}

	const bool startAtLevel = !v.started && v.final[ENV_ATTACK] > 245632;
	int32_t level = shlSat(mul(v.final[VOLUME], (v.source[ENV_0] >> 1) + 1073741824), 2);
	const int32_t cutoffWas = v.final[LPF_FREQ];
	if (!kTribe && this->palm)
		level = underPalm(v, slot, n, level);
	const bool ownFilter = !P.engine && !kTribe; ///< BRUNO106's loop with its filter's (filterBlock())
	const bool lpf = ownFilter && lpfOn();
	if (lpf) {
		if (!v.filtersWere) { // as FilterSet and Filter::reset() start it: from a note's beginning at once, else faded in
			const bool fade = v.filter.wasOff;
			v.filter.l = ir::State{0.f, 0.f, 0.f, 0.f, 123456789u};
			v.filter.r = ir::State{0.f, 0.f, 0.f, 0.f, 987654321u};
			v.filter.primed = v.filter.cached = false;
			v.filter.dry = fade ? 1.f : 0.f;
		}
		filterConfig(v.filter, v.final[LPF_FREQ], v.final[LPF_RES], shlSat(v.final[LPF_MORPH], 2));
	}
	else
		v.filter.wasOff = true;
	v.filtersWere = lpf;
	const int32_t gain = ownFilter ? (int32_t)((uint32_t)mul(P.unisonLevel << 1, 1720000000) << 1) : filterGain(v, slot);
	if (!kTribe && this->palm)
		v.final[LPF_FREQ] = cutoffWas;
	const bool fm = P.stock && stockSet().mode == StockSet::FM;
	int32_t oscLevel = P.filters ? mulR(v.final[OSC_A_VOLUME], gain) : v.final[OSC_A_VOLUME] >> 4;
	int32_t oscLevel2 = !P.saws && !P.stock ? 0 : P.filters ? mulR(v.final[OSC_B_VOLUME], gain) : v.final[OSC_B_VOLUME] >> 4;
	if (fm) { // (the voice's level is in its carriers')
		const int32_t all = (int32_t)((uint32_t)mulR(level, P.unisonLevel) << 3);
		oscLevel = std::min(mul(v.final[OSC_A_VOLUME], all), 134217727), oscLevel2 = std::min(mul(v.final[OSC_B_VOLUME], all), 134217727);
	}
	if (v.started ? v.gainWas != gain : startAtLevel)
		v.oscLevel = oscLevel, v.oscLevel2 = oscLevel2;
	if (startAtLevel)
		v.level = level;
	if (P.stock && !fm)
		for (int k = 0; k < 2; k++) // VOL STEPS: the level, envelope and all, moves once a frame in 1.5 dB steps; a rise is followed at once
			if (stockSet().wave[k] == StockSet::CHIP && stockSet().chip[k].steps) {
				const int32_t stepped = fm1::Chip::stepLevel(level);
				level = !v.started || stepped > v.level || osc(slot, 0).stock().src[k].chip.frameEndsWithin(n) ? stepped : v.level;
				break;
			}
	v.gainWas = gain;
	v.started = true;
	const int32_t oscStep = (oscLevel - v.oscLevel) / n, step = (level - v.level) / n;

	const bool wide = P.wide;
	LAP(1); // levels, filter settings
	bool first = true; ///< Nothing in oscOut yet
	bool ended = false; ///< Its drum voice has died away
	int through = 0; ///< The rest of it in one pass: 1 BRUNO106's (filterInto()), 2 BROPHET's, 3 no filter. 2 and 3 from chunk
	KitSink* tail = nullptr; ///< A kit row's voice into the kit from oscOut (KitSink), after its filters
	if (P.engine) {
		if constexpr (kTribe)
			tail = sink && !wide && !stereo ? sink : nullptr;
		if (P.stock) {
			const int32_t from[2] = {v.oscLevel, v.oscLevel2}, to[2] = {oscLevel, oscLevel2}, steps[2] = {oscStep, (oscLevel2 - v.oscLevel2) / n};
			first = !stockBlock(v, slot, pitch, from, to, steps, gain, startAtLevel, n, wide, ended, through);
			v.oscLevel2 = oscLevel2;
		}
		else
		if constexpr (!kTribe) {
			if (P.saws) {
				first = !sawBlock(v, slot, pitch, {v.oscLevel, v.oscLevel2}, {oscStep, (oscLevel2 - v.oscLevel2) / n}, n, wide, through);
				v.oscLevel2 = oscLevel2;
			}
			else
				first = !engineBlock(v, slot, pitch, oscStep, n, wide, ended, &through);
		}
		else
			first = !engineBlock(v, slot, pitch, oscStep, n, wide, ended, nullptr);
	}
	else if constexpr (kTribe) {
#ifdef TRIBE_PROF
		const uint32_t blockAt = bribe_ticks();
#endif
		constexpr float kUnit = 1.f / 2147483648.f;
		tail = sink && !wide && !stereo ? sink : nullptr;         // (renderVoice's out loop on into the kit)
		KitSink* const direct = tail && !P.drive && !filtersOn(slot) ? tail : nullptr; // (drumBlock's last pass too, when no row filter)
		first = !drumBlock(v, slot, pitch, oscStep, n, ended, changed, direct, (float)v.level * kUnit, (float)step * kUnit);
		if (direct && (direct->used || first)) { // (first: nothing from it this block, nothing to add)
#ifdef TRIBE_PROF
			tribe_prof_block[0] += bribe_ticks() - blockAt, tribe_prof_block[1] += (uint32_t)n;
#endif
			direct->used = true;
			v.oscLevel = oscLevel;
			v.level = level;
			return !over && !ended;
		}
#ifdef TRIBE_PROF
		tribe_prof_block[0] += bribe_ticks() - blockAt, tribe_prof_block[1] += (uint32_t)n;
#endif
	}
	else if (value[OSC_A_VOLUME] != kMin) {
		through = lpf && !wide && v.filter.dry < 0.001f;
		const osc::Settings set = settingsFor(v);
		for (int u = 0; u < P.unison; u++) {
			OscT& o = osc(slot, u);
			uint32_t inc = o.increment;
			if (!o.playing || !bend(inc, pitch) || !bend(inc, v.final[A_PITCH]))
				continue;
			if (!asDeluge)
				inc = (uint32_t)(((uint64_t)inc * 4293249309u) >> 32); // 44100 / (24 MHz / 544): in tune with the Deluge
			if (o.trigger) {
				o.trigger = false;
				slopSeed += 0x9E3779B9u;
				osc::trigger(o.v, knob(control(v, MOD1_FEEDBACK)), slopSeed);
			}
			LAP(1);
			float* const to = through && first ? oscOut : chunk;
			osc::render(o.v, set, inc, to, n);
			LAP(2);
			if (through) { // (its level comes with the filter)
				if (!first)
					for (int32_t i = 0; i < n; i++)
						oscOut[i] += chunk[i];
				first = false;
				continue;
			}
#if BRIBE_NANLOG
			for (int32_t i = 0; i < n; i++)
				if (badF(chunk[i]) || chunk[i] > 100.f || chunk[i] < -100.f) {
					const float w[12] = {chunk[i], i ? chunk[i - 1] : 0.f, i + 1 < n ? chunk[i + 1] : 0.f, set.sub, set.noise, set.pw, o.v.level, o.v.sub, o.v.noise, o.v.sawGain, o.v.pulseGain, o.v.pitchMul};
					nanLog(1, slot, i, w, 12);
					break;
				}
#endif
			float amp = (float)v.oscLevel;
			const float ampStep = (float)oscStep;
			if (wide) {
				int32_t l, r;
				panTo(P.unisonPan[u], l, r);
				const float gl = (float)l * (1.f / 1073741824.f), gr = (float)r * (1.f / 1073741824.f);
				for (int32_t i = 0; i < n; i++) {
					amp += ampStep;
					const float x = chunk[i] * amp;
					oscOut[2 * i] = (first ? 0.f : oscOut[2 * i]) + x * gl;
					oscOut[2 * i + 1] = (first ? 0.f : oscOut[2 * i + 1]) + x * gr;
				}
			}
			else if (first)
				for (int32_t i = 0; i < n; i++) {
					amp += ampStep;
					oscOut[i] = chunk[i] * amp;
				}
			else
				for (int32_t i = 0; i < n; i++) {
					amp += ampStep;
					oscOut[i] += chunk[i] * amp;
				}
			first = false;
		}
	}
	if (first)
		for (int32_t i = 0; i < (wide ? 2 * n : n); i++)
			oscOut[i] = 0.f;
	const float oscLevelWas = (float)v.oscLevel;
	v.oscLevel = oscLevel;
	LAP(3); // the last of the oscillator's level
#if BRIBE_NANLOG
	const ir::State was = v.filter.l, wasR = v.filter.r;
	const float gWas = v.filter.g1, dWas = v.filter.invDen;
	const uint32_t seenWas = bribe_nan[0];
	if (lpf)
		for (int32_t i = 0; i < (wide ? 2 * n : n); i++)
			if (badF(oscOut[i]) || oscOut[i] > 1e11f || oscOut[i] < -1e11f) {
				const float w[8] = {oscOut[i], (float)v.oscLevel, (float)oscStep, (float)n, (float)v.level, (float)gain, (float)first, (float)v.final[OSC_A_VOLUME]};
				nanLog(2, slot, i, w, 8);
				break;
			}
#endif
	if (lpf && !through)
		filterBlock(v.filter, oscOut, n, wide);
#if BRIBE_NANLOG
	if (lpf && bribe_nan[0] == seenWas && (badF(v.filter.l.s0) || badF(v.filter.l.s3) || badF(v.filter.r.s0) || badF(v.filter.r.s3) || badF(v.filter.g1To) || badF(v.filter.invDenTo))) {
		const float w[20] = {was.s0, was.s1, was.s2, was.s3, wasR.s0, wasR.s3, v.filter.l.s0, v.filter.l.s3, v.filter.r.s0, v.filter.r.s3, gWas, v.filter.g1To, dWas, v.filter.invDenTo, v.filter.inGain, v.filter.outGain, v.filter.g1, v.filter.fixed.noise, v.filter.fixed.k, v.filter.fixed.kFb};
		nanLog(3, slot, n, w, 20);
	}
#endif
	LAP(4);

	int32_t l = 1073741823, r = 1073741823, pan = 0;
	if (P.panCabled || P.spread) {
		pan = v.final[PAN];
		if (v.spreadPan && P.spread)
			pan = addSat(pan, (int32_t)((int64_t)v.spreadPan * P.spread / 50));
	}
	if (pan)
		panTo(pan, l, r);
	constexpr float kUnit = 1.f / 2147483648.f;
	float amp = fm ? 1.f : (float)v.level * kUnit;
	float ampStep = fm ? 0.f : (float)step * kUnit;
	if (P.drive) {
		if (!fm)
			for (int32_t i = 0; i < n; i++) {
				amp += ampStep;
				if (wide)
					oscOut[2 * i] *= amp, oscOut[2 * i + 1] *= amp;
				else
					oscOut[i] *= amp;
			}
		fm1::drive(driveSettings(), value[DRIVE], driveOf(v), oscOut, n, wide);
		amp = 1.f, ampStep = 0.f;
	}
	if (through) {
		const float in = oscLevelWas, inStep = (float)oscStep, gl = (float)l * (1.f / 1073741824.f), gr = (float)r * (1.f / 1073741824.f);
		if constexpr (!kTribe) {
			if (through == 2) {
				auto& brophet = filters[slot].fs().lpfilter.brophet;
				stereo ? brophet.template into<3>(chunk, n, in, inStep, amp, ampStep, pan ? gl : 1.f, pan ? gr : 1.f, outL, outR)
				       : brophet.template into<1>(chunk, n, in, inStep, amp, ampStep, 1.f, 1.f, outL, outL);
			}
			if (through == 5) {
				auto& f = filters[slot].fs().lpfilter.broog;
				stereo ? bribe_filter::broogInto<3>(f, chunk, n, in, inStep, amp, ampStep, pan ? gl : 1.f, pan ? gr : 1.f, outL, outR)
				    : bribe_filter::broogInto<1>(f, chunk, n, in, inStep, amp, ampStep, 1.f, 1.f, outL, outL);
			}
			if (through == 6) {
				auto& f = filters[slot].fs().lpfilter.bruno106;
				stereo ? bribe_filter::sh101Into<3>(f, chunk, n, in, inStep, amp, ampStep, pan ? gl : 1.f, pan ? gr : 1.f, outL, outR)
				    : bribe_filter::sh101Into<1>(f, chunk, n, in, inStep, amp, ampStep, 1.f, 1.f, outL, outL);
			}
			if (through == 7) { // BRIBERSAW's: chunk, and scratch the other side
				auto& fs = filters[slot].fs();
				const float ll = pan ? gl : 1.f, rr = pan ? gr : 1.f;
				if (wide || !stereo) {
					bribe_filter::ladderInto(fs, filters[slot].l, chunk, n, amp * ll, ampStep * ll, outL);
					if (wide)
						bribe_filter::ladderInto(fs, filters[slot].r, scratch, n, amp * rr, ampStep * rr, outR);
				}
				else {
					bribe_filter::leanLadder(fs, filters[slot].l, chunk, chunk, n, 1.f, 0.f);
					for (int32_t i = 0; i < n; i++) {
						amp += ampStep;
						const float y = chunk[i] * amp;
						outL[i] += (int32_t)(y * ll), outR[i] += (int32_t)(y * rr);
					}
				}
			}
			if (through == 3) {
				float lv = in, a = amp;
				for (int32_t i = 0; i < n; i++) {
					lv += inStep, a += ampStep;
					const float y = chunk[i] * lv * a;
					outL[i] += pan ? (int32_t)(y * gl) : (int32_t)y;
					if (stereo)
						outR[i] += pan ? (int32_t)(y * gr) : (int32_t)y;
				}
			}
		}
		if (through == 1)
			pan ? filterInto<3>(v.filter, oscOut, n, in, inStep, amp, ampStep, gl, gr, outL, outR)
			: stereo ? filterInto<2>(v.filter, oscOut, n, in, inStep, amp, ampStep, 1.f, 1.f, outL, outR)
			         : filterInto<1>(v.filter, oscOut, n, in, inStep, amp, ampStep, 1.f, 1.f, outL, outL);
		v.level = level;
		LAP(5);
#if defined(BRIBE_FM1) && BRIBE_PROFILE
		laps += n;
#endif
		return !over && !ended;
	}
	if (tail) { // (wide and pan are off: tail asks for neither)
		tail->used = true;
		tail->sendVol ? sinkBlock<true, true>(*tail, nullptr, n, 0.f, 0.f, amp, ampStep, oscOut)
		              : sinkBlock<false, true>(*tail, nullptr, n, 0.f, 0.f, amp, ampStep, oscOut);
		v.level = level;
		LAP(5);
		return !over && !ended;
	}
	if (!wide && !pan) {
		for (int32_t i = 0; i < n; i++) {
			amp += ampStep;
			const int32_t x = (int32_t)(oscOut[i] * amp);
			outL[i] += x;
			if (stereo)
				outR[i] += x;
		}
	}
	else if (!pan) {
		for (int32_t i = 0; i < n; i++) {
			amp += ampStep;
			outL[i] += (int32_t)(oscOut[2 * i] * amp);
			outR[i] += (int32_t)(oscOut[2 * i + 1] * amp);
		}
	}
	else {
		const float gl = (float)l * (1.f / 1073741824.f), gr = (float)r * (1.f / 1073741824.f);
		for (int32_t i = 0; i < n; i++) {
			amp += ampStep;
			outL[i] += (int32_t)(oscOut[wide ? 2 * i : i] * amp * gl);
			outR[i] += (int32_t)(oscOut[wide ? 2 * i + 1 : i] * amp * gr);
		}
	}
	v.level = level;
	LAP(5);
#if defined(BRIBE_FM1) && BRIBE_PROFILE
	laps += n;
#endif
	return !over && !ended;
}

INLINE bool lpfOn() const { return P.lpf && ((!kTribe && (this->palm & PALM_LPF)) || P.cutoffCabled || value[LPF_FREQ] < 0x7FFFFFD2 || value[LPF_MORPH] > kMin); }
/// A kit row whose voice will go straight into the kit (KitSink: renderVoice()'s tail), so it needs no clear buffers
bool goesDirect() const {
	const bool voicePan = P.panCabled || P.spread;
	return kTribe && !asDeluge && !voicePan && !P.wide;
}
/// Adds n (up to kBlock) frames of every voice
void renderSound(int32_t* outL, int32_t* outR, int32_t n, KitSink* sink = nullptr) {
	for (int k = 0; k < 2; k++)
		if (isDx(k))
			dxPatch(k).run(n);
	for (int i = 0; i < 2; i++) {
		const LfoShape& shape = P.lfo[i * 2];
		if (!(P.sourcesUsed & (1u << i)) || shape.wave == SENT)
			continue;
		const int32_t rate = shape.syncLevel ? 0 : finalOf(LFO_RATE_G1 + i, mul(value[LFO_RATE_G1 + i], 1073741824));
		const int32_t was = globalSource[i];
		globalSource[i] = lfoRender(globalLfo[i], shape.wave, lfoIncrement(shape, rate), n);
		globalChanged |= (uint32_t)(was != globalSource[i]) << i;
	}
	const bool voicePan = P.panCabled || P.spread;
	const bool stereo = voicePan || P.wide;
	if (sink) { // (a kit row: its one voice can go straight into the kit, with the pan below)
		const int32_t pan = value[PAN] >> 1;
		sink->used = false;
		sink->pan = !voicePan && pan;
		if (sink->pan)
			panTo(pan, sink->panL, sink->panR);
		if (!kTribe)
			sink = nullptr;
	}
	bool any = early;
	early = false;
	at = 0;
	uint32_t after = 0; // (in the order they were played, as the Deluge has them)
	for (;;) {
		int next = -1;
		for (int k = 0; k < slots(); k++) {
			const int s = slot(k);
			if (voices[s].used && voices[s].order >= after && (next < 0 || voices[s].order < voices[next].order))
				next = s;
		}
		if (next < 0)
			break;
		after = voices[next].order + 1;
		any = true;
#ifdef TRIBE_PROF
		const uint32_t voiceAt = kTribe ? bribe_ticks() : 0;
#endif
#ifdef SYN_PROF
		const uint32_t synAt = kTribe ? 0 : bribe_ticks();
		const int synKind = voices[next].started ? (n - voices[next].from + 15) / 16 - 1 : 4;
		if constexpr (!kTribe)
			synNow[10 + (voices[next].env[0].state >= RELEASE)]++;
#endif
		Voice& v = voices[next];
		const int32_t from = kTribe ? 0 : v.from;
		if (from < n && !renderVoice(v, next, outL + from, outR + from, n - from, stereo, sink))
			v.used = false;
		v.from = v.envFrom = 0;
#ifdef SYN_PROF
		if constexpr (!kTribe)
			synNow[synKind] += bribe_ticks() - synAt, synNow[5 + synKind]++;
#endif
#ifdef TRIBE_PROF
		if constexpr (kTribe)
			tribe_prof_voice += bribe_ticks() - voiceAt;
#endif
	}
	globalChanged = 0;
	expressionChanged = 0;
	if (!any || (sink && sink->used))
		return;
	if constexpr (!kTribe)
		if (this->palm & PALM_TRACK)
			palmTone(outL, stereo ? outR : nullptr, n);
	if (monoOut)
		return;
	if (!stereo)
		for (int32_t i = 0; i < n; i++)
			outR[i] = outL[i];
	const int32_t pan = value[PAN] >> 1;
	if (!voicePan && pan && !monoOut) {
		int32_t l, r;
		panTo(pan, l, r);
		for (int32_t i = 0; i < n; i++) {
			outL[i] = (int32_t)((uint32_t)mul(outL[i], l) << 2);
			outR[i] = (int32_t)((uint32_t)mul(outR[i], r) << 2);
		}
	}
}

// --- Settings and events ----------------------------------------------------------------------------------------------

static uint32_t get32(const uint8_t* b) {
	return (uint32_t)b[0] << 28 | (uint32_t)b[1] << 21 | (uint32_t)b[2] << 14 | (uint32_t)b[3] << 7 | b[4];
}
/// A cable's id: the param, then up to two sources, the last being the cable's own (PatchCableSet::getParamId())
static void splitId(uint32_t id, uint32_t& to, uint8_t& from) {
	const bool second = (id & 0x00FF0000u) != 0x00FF0000u;
	from = (uint8_t)(second ? id >> 16 : id >> 8);
	to = id | (second ? 0xFFFF0000u : 0xFFFFFF00u);
}
static int32_t get14(const uint8_t* b) { return (((int32_t)b[0] << 7) | b[1]) - 8192; }

/// SETUP, as share_link.cpp writeSetup() there. The voices carry on
RARE bool setup(const uint8_t* b, int32_t length) {
	constexpr int32_t kFixed = 45;
	if (length == 0) { // the Deluge has no track for us any more
		silence();
		loaded = false;
		if constexpr (!kTribe)
			slotsFor(*this, 0);
		return true;
	}
	int32_t bytes = length >= kFixed ? b[44] : 0; // the engine's settings, before the cables
	const uint8_t* dx[2] = {}; // each DX7's patch, after a stock synth's settings
	if (length > kFixed + BRIBE_STOCK_BYTES && b[37] == BRIBE_STOCK && bytes == BRIBE_STOCK_BYTES)
		for (int k = 0; k < 2; k++)
			if (b[kFixed + 1 + 10 * k] == StockSet::DX7)
				dx[k] = b + kFixed + bytes, bytes += fm1::DxPatch::BYTES;
	if (length < kFixed || b[1] != BRIBE_SETUP_VERSION || b[40] > (dx[0] || dx[1] ? kCables - kDxCables : kCables) || length != kFixed + bytes + 6 * b[40]
	    || (bytes && bytes != (b[37] == BRIBE_SAWS ? BRIBE_SAW_BYTES : b[37] == BRIBE_STOCK ? bytes : dsynth::Patch::NUM_PARAMS)))
		return false;
	const uint8_t* const cablesAt = b + kFixed + bytes;
	Patch q;
	memset(&q, 0, sizeof q);
	q.drive = (uint8_t)((b[39] >> 1) & 7);
	if (q.drive && (q.drive > (int)deluge::dsp::SaturationType::NUM_TYPES || b[40] + kDriveCables > (dx[0] || dx[1] ? kCables - kDxCables : kCables) || (!kTribe && !b[37])))
		return false;
	q.saw = b[2] & 1;
	q.pulse = b[2] & 2;
	q.snappy = b[2] & 4;
	q.lpf = b[2] & 8;
	q.filters = b[2] & 16;
	q.tails = b[2] & 32;
	q.arp = b[2] & 64;
	q.unison = (uint8_t)std::clamp<int>(b[3], 1, 8);
	const int32_t detuneAmount = b[4];
	q.unisonSpread = b[5];
	q.spread = b[6];
	q.spreadMode = b[7];
	q.polyphony = b[8];
	if (q.polyphony != POLY && (q.polyphony != AUTO || kTribe)) // (Sound::canSpreadVoices(): since 1.79 AUTO on a track too)
		q.spread = 0;
	q.maxVoices = (uint8_t)std::max<int>(b[9], 1);
	q.transpose = (int16_t)get14(b + 10);
	q.oscTranspose = (int16_t)get14(b + 12);
	q.oscTune = (int32_t)get32(b + 14);
	q.tune = (int32_t)get32(b + 19);
	q.unisonLevel = (int32_t)get32(b + 24); // volumeNeutralValueForUnison
	q.saws = b[37] == BRIBE_SAWS;
	q.stock = b[37] == BRIBE_STOCK;
	q.engine = b[37] == 9 || q.saws || q.stock; // (else 0: a track on BRUNO106 as its own loop here has it; 1 to 8: a kit row's TRIBE voice)
	if ((!q.engine && kTribe != (b[37] != 0)) || b[37] > BRIBE_STOCK || (q.engine && !bytes) || (kTribe && q.saws))
		return false;
	q.kind = (uint8_t)(b[37] && !q.engine ? b[37] - 1 : 0);
	q.lpfMode = b[41], q.hpfMode = b[42], q.route = b[43];
	const uint8_t* at2 = b + kFixed;
	if (q.saws) { // each osc's settings, then the second's pitch
		for (SawOsc& o : q.sawOsc) {
			o = {std::min<uint8_t>(at2[0], fm1::kMaxSaws), std::min<uint8_t>(at2[1], 50), std::min<uint8_t>(at2[2], 50), at2[3], get32(at2 + 4)};
			at2 += 9;
		}
		q.oscTranspose2 = (int16_t)get14(at2);
		q.oscTune2 = (int32_t)get32(at2 + 2);
		if (!q.sawOsc[0].density)
			return false;
	}
	StockSet stock;
	memset(&stock, 0, sizeof stock);
	if (q.stock) {
		stock.mode = (StockSet::Mode)(at2[0] & 3);
		stock.sync = at2[0] & 4, stock.chained = at2[0] & 8;
		if (stock.mode > StockSet::RING)
			return false;
		at2++;
		for (int k = 0; k < 2; k++, at2 += 10) {
			stock.wave[k] = at2[0];
			if ((at2[0] > StockSet::DX7 && at2[0] != StockSet::NONE) || (at2[0] == StockSet::DX7 && stock.mode != StockSet::SUBTRACTIVE))
				return false;
			stock.retrig[k] = get32(at2 + 5);
			if (at2[0] == StockSet::CHIP)
				stock.chip[k] = {(uint8_t)(at2[1] & 7), at2[2], at2[3], (at2[1] & 8) != 0};
			else
				q.sawOsc[k] = {std::min<uint8_t>(at2[1], fm1::kMaxSaws), std::min<uint8_t>(at2[2], 50), std::min<uint8_t>(at2[3], 50), at2[4], stock.retrig[k]};
		}
		q.oscTranspose2 = (int16_t)get14(at2), q.oscTune2 = (int32_t)get32(at2 + 2), at2 += 7;
		for (int m = 0; m < 2; m++, at2 += 12)
			stock.modTranspose[m] = (int16_t)get14(at2), stock.modTune[m] = (int32_t)get32(at2 + 2), stock.modRetrig[m] = get32(at2 + 7);
	}
	else if (!q.saws)
		for (int i = 0; i < bytes; i++)
			q.drumBytes[i] = at2[i];
	const dsynth::Engine engine = bytes && !q.saws && !q.stock ? (dsynth::Engine)q.drumBytes[dsynth::Patch::ENGINE] : dsynth::Engine::BRUNO106;
	const bool rings = q.engine && !q.saws && !q.stock && dsynth::isRings(engine);
	if (rings && (kTribe || q.unison != 1 || q.drumBytes[dsynth::Patch::RINGS_MODEL] >= fm1::Rings::MODELS))
		return false;
	const int oscsWanted = rings ? ringsOscs(q.drumBytes[dsynth::Patch::RINGS_MODEL], q.drumBytes[dsynth::Patch::RINGS_POLY] != 0) : q.unison;
	q.env2 = q.engine && !q.stock && dsynth::isBrophet(engine);
	q.kindOf = q.saws ? 255 : q.stock ? 254 : (uint8_t)engine;
	q.drum = q.engine && !q.saws && !q.stock && !rings && !dsynth::isBruno106(engine) && !dsynth::isBrophet(engine) && !dsynth::isBroog(engine) && !dsynth::isBrash101(engine);
	// BRUNO106 going over to the way with an HPF and FEEDBACK carries on with its notes
	const bool carry = !kTribe && loaded && q.engine && !q.saws && !q.stock && !P.engine && dsynth::isBruno106(engine) && q.unison == P.unison;
	const bool another = !carry && (q.engine != P.engine || q.kindOf != P.kindOf);
	q.crush = b[38];
	q.punch = b[39] & 1;
	if (kTribe)
		q.unison = 1;
	q.wide = (q.unisonSpread && q.unison > 1) || ((q.saws || (q.stock && stock.mode == StockSet::SUBTRACTIVE)) && (q.sawOsc[0].width || (q.sawOsc[1].density && q.sawOsc[1].width)));
	for (int i = 0; i < 4; i++)
		q.lfo[i] = LfoShape{(uint8_t)(b[29 + i] & 7), (uint8_t)b[33 + i], 0};
	for (int i = 0; i < 4; i++) // sync type and level share a byte
		q.lfo[i].syncLevel = b[33 + i] & 15, q.lfo[i].syncType = (uint8_t)((b[33 + i] >> 4) == 1 ? 10 : (b[33 + i] >> 4) == 2 ? 19 : 0);
	for (int u = 0; u < q.unison; u++) {
		if (q.unison > 1) { // setupUnisonDetuners(), setupUnisonStereoSpread()
			const int32_t wide = detuneAmount * 42949672, spreadWide = q.unisonSpread * 42949672;
			q.unisonTune[u] = ((q.unison & 1) && u == (q.unison - 1) >> 1)
			                      ? 1073741824
			                      : table16(2147483648u + (uint32_t)(-(wide >> 1) + wide / (q.unison - 1) * u), 32, centAdjustTableSmall);
			const int32_t sign = (std::min(u, q.unison - 1 - u) & 1) ? -1 : 1;
			q.unisonPan[u] = sign * (-(spreadWide >> 1) + spreadWide / (q.unison - 1) * u);
		}
	}

	// The cables, grouped by where they go, the ones that move another's depth first
	Cable in[kCables];
	q.cables = b[40];
	for (int c = 0; c < q.cables; c++) {
		splitId(get32(cablesAt + 6 * c), in[c].to, in[c].from);
		in[c].bipolar = cablesAt[6 * c + 5];
		in[c].range = kCables;
		in[c].amount = 0;
		if (in[c].from >= SOURCES || (in[c].to & 0xFF) >= LOCALS)
			return false;
		for (int old = 0; old < P.cables; old++)
			if (cable[old].to == in[c].to && cable[old].from == in[c].from)
				in[c].amount = cable[old].amount;
	}
	if (q.unison != P.unison || another || (!kTribe && oscEach && oscEach != oscsWanted)) // each slot's oscillators move
		silence();
#ifdef BRIBE_FM1
	if (q.unison != P.unison || another || !loaded) // (a guess, until it has played: a big chord may be the first thing)
		voiceTicks = q.saws || rings ? 2000 : 1000 * q.unison;
#endif
	if constexpr (!kTribe)
		if (carry)
			for (int k = 0; k < slots(); k++) {
				const int s = slot(k);
				for (int u = 0; u < q.unison; u++) {
					Osc& o = oscs[oscAt[s][u]];
					dsynth::Voice* const e = new (o.engine, 0) dsynth::Voice{};
					e->xia_.bruno106 = o.v;
					e->bruno106Ready_ = true;
					o.made = 0;
				}
				memset(&filters[s], 0, sizeof filters[s]), filters[s].takeOver = !q.drive && voices[s].used && voices[s].filter.primed;
			}
	uint32_t done = 0;
	int at = 0;
	while (at < q.cables) {
		uint32_t lowest = 0xFFFFFFFFu;
		for (int c = 0; c < q.cables; c++)
			if (!((done >> c) & 1u) && in[c].to < lowest)
				lowest = in[c].to;
		Group& g = group[q.groups++];
		g.to = lowest;
		g.sources = 0;
		g.first = (uint8_t)at;
		for (int c = 0; c < q.cables; c++)
			if (!((done >> c) & 1u) && in[c].to == lowest) {
				done |= 1u << c;
				cable[at++] = in[c];
				g.sources |= 1u << in[c].from;
			}
		g.end = (uint8_t)at;
		q.ranges += lowest < 0xFFFFFF00u;
		q.sourcesUsed |= g.sources;
		const int p = lowest & 0xFF;
		q.panCabled |= lowest >= 0xFFFFFF00u && p == PAN;
		q.cutoffCabled |= lowest >= 0xFFFFFF00u && p == LPF_FREQ;
		q.hpfCabled |= lowest >= 0xFFFFFF00u && p == HPF_FREQ;
	}
	for (int i = 0; i < q.ranges; i++) {
		const uint32_t to = group[i].to | 0x0000FF00u; // the param
		const uint8_t moved = (uint8_t)((group[i].to >> 8) & 0xFF);
		for (int c = 0; c < q.cables; c++)
			if (cable[c].to == to && cable[c].from == moved)
				cable[c].range = (uint8_t)i;
		for (int j = q.ranges; j < q.groups; j++)
			if (group[j].to == to)
				group[j].sources |= group[i].sources;
	}
	rangeNow[kCables] = kOne;
	for (int k = 0; k < 14; k++) {
		q.drumGroup[k] = -1;
		for (int i = q.ranges; i < q.groups && q.drumGroup[k] < 0; i++)
			if ((int)(group[i].to & 0xFF) == kDrumParams[k])
				q.drumGroup[k] = (int8_t)i;
	}
	if (!q.drive != !P.drive)
		for (Voice& v : all()) {
			if (q.drive)
				driveOf(v).clear();
			else
				memset(&v.filter, 0, sizeof v.filter), v.filtersWere = false, v.filter.wasOff = true;
		}
	P = q;
	if constexpr (!kTribe)
	{
		if (const bool run = rings && oscsWanted > 1; run != oneRun)
			slotsFor(*this, 0), oneRun = run;
		slotsFor(*this, oscsWanted);
	}
	memset(drumPatch, 0, sizeof drumPatch);
	for (int i = 0; i < dsynth::Patch::NUM_PARAMS; i++)
		((dsynth::Patch*)drumPatch)->bytes()[i] = q.drumBytes[i];
	if (q.stock)
		memcpy(drumPatch, &stock, sizeof stock);
	for (int k = 0; k < 2; k++)
		if (dx[k]) {
			fm1::DxPatch& own = dxPatch(k);
			own.edition += __builtin_memcmp(own.p, dx[k], sizeof own.p) != 0;
			memcpy(own.p, dx[k], sizeof own.p);
		}
	if (P.drive) {
		fm1::Drive& d = driveSettings();
		d.known = false, d.type = (uint8_t)(P.drive - 1);
	}
	eng_epoch = ((eng_epoch + 2) & ~1u) | (uint32_t)core | (eng_epoch >= 0xFFFFFFFCu ? 2u : 0u); // (never 0, and never what the other core makes it just now)
	commonStale = true;
	plainKnown = false;
	loaded = true;
	loadedGeneration = b[0];
	for (Voice& v : all()) {
		if (v.used) {
			patchAll(v);
			setPitch(v, (int)(&v - &voices[0]));
		}
	}
	globalChanged = 0xFFFFFFFFu;
	return true;
}

void knobTo(int p, int32_t to) {
	if (p >= PARAMS || value[p] == to)
		return;
	value[p] = to;
	commonStale = true;
	if (p >= LOCALS || unread(p))
		return;
	for (int i = P.ranges; i < P.groups; i++)
		if ((int)(group[i].to & 0xFF) == p) {
			globalChanged |= group[i].sources;
			return;
		}
	const int32_t now = finalOf(p, combine(voices[0], p, nullptr));
	for (Voice& v : all())
		v.final[p] = now;
	if constexpr (!kTribe)
		plains[self][p] = now;
}


void run(uint8_t type, const uint8_t* b) {
	switch (type) {
	case BRIBE_NOTE_ON:
		if (!loaded)
			break;
		held[b[0] >> 5] |= 1u << (b[0] & 31);
		lastVelocity = b[1];
		if (kTribe)
			struck = ++kitStrikes;
		noteOnNow(b[0], b[1]);
		break;
	case BRIBE_NOTE_OFF:
		held[b[0] >> 5] &= ~(1u << (b[0] & 31));
		noteOffNow(b[0]);
		break;
	case BRIBE_ALL_OFF:
		silence();
		break;
	case BRIBE_PATCHED:
		knobMoved(b[0], (int32_t)get32(b + 1));
		break;
	case BRIBE_UNPATCHED:
		if (b[0] == BRIBE_PORTAMENTO)
			portamento = (int32_t)get32(b + 1);
		else if (b[0] == BRIBE_SATURATION)
			knobMoved(DRIVE, (int32_t)get32(b + 1));
		else if (!kTribe)
			palmFrom(b);
		break;
	case BRIBE_CABLE: {
		uint32_t to;
		uint8_t from;
		splitId(get32(b), to, from);
		for (int c = 0; c < P.cables; c++)
			if (cable[c].from == from && cable[c].to == to) {
				cable[c].amount = (int32_t)get32(b + 5);
				globalChanged |= 1u << cable[c].from;
			}
		break;
	}
	case BRIBE_EXPRESSION:
		if (b[0] < 3) {
			monoExpression[b[0]] = (int32_t)get32(b + 1);
			expressionChanged |= 1u << b[0];
		}
		else if (b[0] == 3)
			bendRange = (int32_t)get32(b + 1);
		else if (b[0] >= 5 && b[0] < 8) { // a source the Deluge works out (share_setup.cpp's sentSources()): at most every 128 frames, as there
			globalSource[b[0] - 5] = (int32_t)get32(b + 1);
			globalChanged |= 1u << (b[0] - 5);
		}
		break;
	case BRIBE_LFO_PHASE: {
		const uint32_t to = get32(b + 1);
		Lfo& l = globalLfo[b[0] & 1];
		const int32_t off = (int32_t)(to - l.phase);
		if (asDeluge || off > (1 << 26) || off < -(1 << 26)) // a block's difference isn't worth a step
			l.phase = to;
		break;
	}
	case BRIBE_TEMPO:
		tickInverse = get32(b + 10);
		break;
	case BRIBE_CHOKE: // another row's hit (SoundDrum::choke() there)
		for (Voice& v : all())
			if (v.used) {
				if (v.started)
					fade(v);
				else
					v.used = false;
			}
		break;
	}
}

void knobMoved(int p, int32_t to) {
	if (p < PARAMS)
		glideTo(glides, knobAt, p, to, eventTime, [this](int k, int32_t v) { knobTo(k, v); });
}
void glide(uint32_t n) {
	glideOn(glides, n, [this](int k) { return value[k]; }, [this](int k, int32_t v) { knobTo(k, v); });
}

RARE void reset() {
	silence();
	loaded = false;
	plainKnown = false;
	loadedGeneration = 0;
	P.unison = 1;
	for (int32_t& v : value)
		v = kMin;
	portamento = lastNote = kMin;
	if constexpr (!kTribe)
		this->palm = 0, palmTracks[this->self].param = kMax;
	bendRange = 2;
	globalLfo[0].phase = globalLfo[1].phase = 0;
	globalSource[SIDECHAIN] = 0;
	for (Glide& g : glides)
		g.left = 0;
	for (int32_t& e : monoExpression)
		e = 0;
	spreadCounter = 0;
	globalChanged = expressionChanged = 0;
	commonStale = true;
}
/// Its let go note that's furthest gone. from ATTACK: held ones too
__attribute__((noinline)) Voice* tail(int from = RELEASE) {
	Voice* worst = nullptr;
	for (Voice& v : all())
		if (v.used && v.env[0].state >= from && !fading(v) && (!worst || rating(*worst) < rating(v)))
			worst = &v;
	return worst;
}
/// Fades the note that's furthest gone
RARE void shed() {
	Voice* worst = nullptr;
	for (Voice& v : all())
		if (v.used && !fading(v) && (!worst || rating(*worst) < rating(v)))
			worst = &v;
	if (worst) {
		if (worst->env[0].state < RELEASE)
			cutSynth = cutSynth + 1;
		worst->env[0].release(FAST_RELEASE);
	}
}
int count() const {
	int n = 0;
	for (const Voice& v : all())
		n += v.used;
	return n;
}
};
BIG Bruno tracks[kTracks]; ///< Each a synth, or a 303 (acidOf())
using Row = Snd<true>;
/// The kits' rows and the synths' voices, in one piece: the rows past the sixteenth lie over the oscillators, from the first
/// on. So the synths take theirs from the last one down, and what there is goes to whoever needs it: a row (4.1 oscillators)
/// or more notes. rowsHere and oscFrom say where the one ends and the other begins
union Shed {
	Shed() {}
	Row row[kRows];
	struct {
		uint8_t own[kOwnRows * sizeof(Row)];
		Osc osc[kOscs];
		Voice voice[kSlots];
		Filters filter[kSlots];
	} syn;
};
BIG Shed shed;
constexpr Row (&rows)[kRows] = shed.row;
constexpr Osc (&polyOscs)[kOscs] = shed.syn.osc;
constexpr Voice (&polyVoices)[kSlots] = shed.syn.voice;
constexpr Filters (&polyFilters)[kSlots] = shed.syn.filter;
uint8_t rowsHere = kOwnRows, oscFrom = 0; ///< The rows with memory, and the first oscillator that's the synths' then
constexpr int oscsUnder(int count) {
	return count <= kOwnRows ? 0 : count > 29 ? kOscs : std::min<int>(kOscs, ((count - kOwnRows) * (int)sizeof(Row) + (int)sizeof(Osc) - 1) / (int)sizeof(Osc));
}
static_assert(29 * sizeof(Row) <= __builtin_offsetof(Shed, syn.voice)); // (past 29 no synth has any, so nobody's voice is under a row)
#ifdef BRIBE_FM1
static_assert(sizeof(Row) == 4456 && sizeof(Osc) == 1080 && oscsUnder(29) == 54); // what the Deluge counts by (share_link.cpp there)
#endif
uint8_t slotOf[kSlots], oscOf[kOscs]; ///< Whose each is: the track's number plus one, 0 nobody's
uint8_t polyOscAt[kSlots][kUnison];
/// One of nobody's voices to a track, and its oscillators. As at boot: what they worked out was another sound's
bool takeSlot(Bruno& track) {
	int s = 0, o = 0, u = 0;
	while (s < kSlots && slotOf[s])
		s++;
	if (s == kSlots || !track.oscEach)
		return false;
	uint8_t* const at = polyOscAt[s];
	if (track.oneRun) // BRIBERING's strings: from the other end, so that both stay in few pieces
		for (o = oscFrom; o < kOscs && u < track.oscEach; o++)
			oscOf[o] ? u = 0 : (at[u] = (uint8_t)o, u++);
	else
		for (o = kOscs - 1; o >= oscFrom && u < track.oscEach; o--)
			if (!oscOf[o])
				at[u++] = (uint8_t)o;
	if (u < track.oscEach)
		return false;
	while (u--) {
		oscOf[at[u]] = track.self + 1;
		polyOscs[at[u]].made = 0;
		polyOscs[at[u]].playing = false;
	}
	memset(&polyVoices[s], 0, sizeof polyVoices[s]);
	memset(&polyFilters[s], 0, sizeof polyFilters[s]);
	slotOf[s] = track.self + 1;
	track.slotAt[track.slotsHere++] = (uint8_t)s;
	return true;
}
void giveSlot(Bruno& track, int k) {
	const int s = track.slotAt[k];
	slotOf[s] = 0;
	for (int u = 0; u < track.oscEach; u++)
		oscOf[polyOscAt[s][u]] = 0;
	track.slotAt[k] = track.slotAt[--track.slotsHere];
}
/// A track's voices for a sound of these many oscillators each: some of nobody's, the rest when it needs them (feed()).
/// Its own from before are only kept if it's as many a voice as it was. On the first core, or with both idle
void slotsFor(Bruno& track, int unison) {
	if (track.oscEach != unison) {
		while (track.slotsHere)
			giveSlot(track, track.slotsHere - 1);
		track.oscEach = (uint8_t)unison;
		track.hungry = 0;
	}
	while (track.slotsHere < std::min(kStartSlots, track.mostSlots()) && takeSlot(track))
		;
}
int idleIn(const Bruno& track) {
	int n = 0;
	for (int k = 0; k < track.slotsHere; k++)
		n += !polyVoices[track.slotAt[k]].used;
	return n;
}
/// One more voice for a track: nobody's, else off the track with the most to spare. One that hasn't two yet may have what
/// the others only keep ready
bool oneMore(Bruno& track) {
	if (takeSlot(track))
		return true;
	const int least = track.slotsHere < 2 ? 0 : 2;
	int slotsLeft = 0, oscsLeft = 0; // (all there is to have: if it's not enough, nobody gives any up for nothing)
	for (uint8_t of : slotOf)
		slotsLeft += !of;
	for (int o = oscFrom; o < kOscs; o++)
		oscsLeft += !oscOf[o];
	for (Bruno& other : tracks)
		if (&other != &track)
			if (const int spare = std::min(idleIn(other) - least, other.slotsHere - 2); spare > 0)
				slotsLeft += spare, oscsLeft += spare * other.oscEach;
	if (!slotsLeft || oscsLeft < track.oscEach)
		return false;
	while (!takeSlot(track)) {
		Bruno* from = nullptr;
		int most = least;
		for (Bruno& other : tracks)
			if (&other != &track && other.slotsHere > 2)
				if (const int idle = idleIn(other); idle > most)
					from = &other, most = idle;
		if (!from)
			return false;
		int k = from->slotsHere - 1;
		while (polyVoices[from->slotAt[k]].used)
			k--;
		giveSlot(*from, k);
	}
	return true;
}
/// The voices to the tracks that need them: before each half, both cores idle. A track that's nearly out gets some of
/// nobody's, else of the track with the most to spare. With none to spare, one that has less than its share gets it from
/// the track with the most, whose oldest note goes
void feed() {
	int polys = 0, free = kSlots;
	for (const Bruno& track : tracks)
		if (track.loaded)
			track.oneNote() ? free -= 2 : polys++;
	for (Bruno& track : tracks) {
		if (!track.loaded || !track.oscEach)
			continue;
		const int most = track.mostSlots();
		for (int k = track.slotsHere - 1; k >= 0 && track.slotsHere > most; k--) // (it plays one note at a time now)
			if (!polyVoices[track.slotAt[k]].used)
				giveSlot(track, k);
		if (track.slotsHere >= most)
			continue;
		if (!track.hungry && idleIn(track) >= 2)
			continue;
		bool got = false;
		for (int more = 0; more < 8 && track.slotsHere < most && oneMore(track); more++)
			got = true;
		if (!track.hungry)
			continue;
		const int share = track.oneNote() ? 2 : std::max(2, std::min(free, (kOscs - oscFrom) / track.oscEach) / polys);
		if (got)
			track.hungry = track.wantsSlot() ? track.hungry + 1 : 0;
		else if (track.slotsHere < share && track.hungry < kStarved) {
			Bruno* most = &track;
			for (Bruno& other : tracks)
				if (other.slotsHere > most->slotsHere)
					most = &other;
			if (most != &track)
				most->shed();
			track.hungry++;
		}
		else
			track.hungry = kStarved;
	}
}
} // namespace
/// What a core works a voice's block out in. A 303's parts are there too (bench/eng/open303_fm1.h): it's never while a synth's are
extern "C" { alignas(8) float bribe_work[2][6 * kBlock]; }
namespace {
int32_t workIn[2][3 * kBlock];
fm1::SawSums sawSumsOf[2];
/// A track or a row to a core, for as long as it likes: between halves, with both cores idle
void toCore(Work& one, int core) {
	float* const at = bribe_work[core];
	one = Work{at, at + 2 * kBlock, at + 3 * kBlock, at + 5 * kBlock, workIn[core], &sawSumsOf[core], (uint8_t)core};
}
uint8_t rowKit[kRows]; ///< Which kit each is in
int32_t postReverbWas[kRows];
/// Where a kit's sound goes: its pair of channels. shared: kits with no effects of their own all go in one, and that goes into
/// the song's mix as it is, so their volume's done here
struct Place {
	uint8_t pair;
	bool shared;
	int32_t volume;
} kitAt[kKits], kitNext[kKits]; ///< This half's, and from the next (both cores write it, the same)
/// Whether a message's row byte means this one: its number, 64 + a kit for all of that kit's, 127 for all
INLINE bool meant(uint8_t b, int k) { return b == k || b == 127 || (b >= 64 && b - 64 == rowKit[k]); }
uint8_t kitGeneration;
uint32_t sampleTime; ///< Now, on the Deluge's clock as the events have it

// --- The 303: the Deluge's own (dsp/tb303), its knobs as Sound::renderTb303() there has them -------------------------------

struct Acid {
	alignas(8) uint8_t voice[sizeof(acid::Open303)];
	acid::Controls controls;
	int32_t value[LOCALS];
	uint32_t knobAt[LOCALS];
	Glide glides[kGlides];
	uint32_t eventTime;
	float pitch;
	bool built, loaded, stale; ///< (built and mapped: it all starts as zeroes, reborn())
	bool mapped, rangeWas, v2Was; ///< controls holds what valueWas came to
	int32_t valueWas[6];
	fm1::Drive drive;
	fm1::DriveState driveState;
	int32_t driveKnob;
	uint8_t driven; ///< Saturation: its type, plus one
	uint8_t generation;

	acid::Open303& v() { return *(acid::Open303*)voice; }
	float knob(int p) const { return ((float)value[p] + 2147483648.f) * (1.f / 4294967296.f); }
	static float curve(float at, float min, float max) { return min * powf(max / min, at); }
	/// The knobs as the 303 has them. One that hasn't moved keeps what it came to (each costs a power or two)
	void map() {
		stale = false;
		acid::Controls& c = controls;
		const bool all = !mapped || rangeWas != c.fishRange || v2Was != c.v2;
		int32_t* was = valueWas;
		const auto moved = [&](int p) { const bool m = all || value[p] != *was; *was++ = value[p]; return m; }; // (always asked for in the same order)
		if (moved(LPF_FREQ))
			c.cutoff = c.fishRange ? curve(knob(LPF_FREQ), 100.f, 5000.f) : curve(knob(LPF_FREQ), 314.f, 2394.f);
		c.resonance = 100.f * knob(LPF_RES);
		c.envMod = 100.f * knob(MOD0_VOLUME);
		const bool decay = moved(MOD1_VOLUME), accentDecay = moved(B_WAVE);
		if (decay)
			c.decay = -115.f / logf(0.03f + (0.96f - 0.03f) * knob(MOD1_VOLUME));
		if (decay || accentDecay)
			c.accentDecay = std::clamp((c.v2 ? 71.f : 0.5f * c.decay) * exp2f(6.f * (knob(B_WAVE) - 0.5f)), 10.f, 3000.f);
		c.accent = 100.f * knob(CARRIER0_FEEDBACK);
		c.waveform = knob(CARRIER1_FEEDBACK);
		if (moved(MOD0_FEEDBACK))
			c.slideTime = curve(knob(MOD0_FEEDBACK), 10.f, 300.f);
		c.drive = knob(MOD1_FEEDBACK);
		if (moved(A_WAVE)) {
			c.ampDecay = 60.f * powf(1230.f / 60.f, 2.f * knob(A_WAVE));
			c.ampSustain = knob(A_WAVE) >= 0.98f ? 1.f : 0.f;
		}
		if (moved(NOISE_VOLUME)) {
			const float soft = knob(NOISE_VOLUME);
			c.softAttack = soft > 0.f ? 0.3f * exp2f(6.6438562f * soft) : 0.f;
		}
		const float tracking = 2.f * knob(A_WIDTH) - 1.f, fm = 2.f * knob(B_WIDTH) - 1.f;
		c.tracking = tracking > 0.f ? 1.5f * tracking : tracking;
		c.filterFm = 8.f * fm * (fm < 0.f ? -fm : fm);
		mapped = true, rangeWas = c.fishRange, v2Was = c.v2;
		v().setControls(c);
	}
	/// Settings: generation, version, filter model, muffler, sweep, 1 accent sweep + 2 high resonance + 4 fish range + 8 V2,
	/// oversampling, the pitch in 1/65536 of a semitone, then the saturation's type plus one, or 0
	void setup(const uint8_t* b, int32_t length) {
		if (length != 13 || b[1] != BRIBE_SETUP_VERSION || b[12] > (int)deluge::dsp::SaturationType::NUM_TYPES) {
			if (built)
				v().reset();
			loaded = false;
			return;
		}
		if (!built) {
			new (voice, 0) acid::Open303();
			acid::wavetables::ensureBuilt();
			built = true;
		}
		controls.filterMode = (acid::FilterMode)std::min<int>(b[2], 2);
		controls.muffler = (acid::Muffler)std::min<int>(b[3], 2);
		controls.sweepSpeed = (acid::SweepSpeed)std::min<int>(b[4], 2);
		controls.accentSweep = b[5] & 1;
		controls.hiResonance = b[5] & 2;
		controls.fishRange = b[5] & 4;
		controls.v2 = b[5] & 8;
		controls.oversampling = b[6] == 1 ? 1 : 2;
		pitch = (float)(int32_t)Bruno::get32(b + 7) * (1.f / 65536.f) - (asDeluge ? 0.f : 0.0069286f); // (our rate)
		v().setPitchOffset(pitch);
		if (driven != b[12]) {
			driven = b[12];
			drive.known = false, drive.type = (uint8_t)(driven - 1);
			driveState.clear();
		}
		generation = b[0];
		loaded = stale = true;
	}
	void knobTo(int p, int32_t to) { stale |= value[p] != to, value[p] = to; }
	RARE void palmFrom(const uint8_t* b) {
		if (b[0] != BRIBE_PALM)
			return;
		const int32_t to = (int32_t)Bruno::get32(b + 1);
		v().setPalm(to >= kPalmOpen ? 0.f : deluge::dsp::PalmFeel::weightOf(to));
	}
	void run(uint8_t type, const uint8_t* b) {
		if (!built)
			return;
		if (type == BRIBE_NOTE_ON) {
			if (stale)
				map(); // (the accent counts from the note)
			v().noteOn(b[0], b[1]);
		}
		else if (type == BRIBE_NOTE_OFF)
			v().noteOff(b[0]);
		else if (type == BRIBE_ALL_OFF)
			v().reset();
		else if (type == BRIBE_UNPATCHED && b[0] == BRIBE_SATURATION)
			driveKnob = (int32_t)Bruno::get32(b + 1);
		else if (type == BRIBE_UNPATCHED)
			palmFrom(b);
		else if (type == BRIBE_PATCHED && b[0] < LOCALS)
			glideTo(glides, knobAt, b[0], (int32_t)Bruno::get32(b + 1), eventTime, [this](int p, int32_t to) { knobTo(p, to); });
	}
	void render(int32_t* out, int32_t n, float* x) { ///< x: room for n
		glideOn(glides, (uint32_t)n, [this](int p) { return value[p]; }, [this](int p, int32_t to) { knobTo(p, to); });
		if (!loaded || !v().isSounding())
			return;
		if (stale)
			map();
		v().render(std::span<int32_t>(out, n), 4194304.f);
		if (driven) { // (as Sound::saturateEngine() there)
			for (int32_t i = 0; i < n; i++)
				x[i] = (float)out[i];
			fm1::drive(drive, driveKnob, driveState, x, n, false);
			for (int32_t i = 0; i < n; i++)
				out[i] = (int32_t)x[i];
		}
	}
	void clear() {
		if (built)
			v().reset();
		loaded = false;
		driven = 0;
		generation = 0;
		for (Glide& g : glides)
			g.left = 0;
		for (int32_t& one : value)
			one = kMin;
	}
};
/// A 303's part of a track, after what every track has
constexpr size_t kAcidAt = (sizeof(Head) + 7) & ~(size_t)7;
static_assert(kAcidAt + sizeof(Acid) <= sizeof(Bruno));
INLINE Acid& acidOf(Bruno& track) { return *(Acid*)((uint8_t*)&track + kAcidAt); }
INLINE bool hasSound(Bruno& track) { return track.is303 ? acidOf(track).loaded : track.loaded; }
/// A track with nothing in it, to be one or the other. On the first core, or with both idle
RARE void reborn(Bruno& track, bool is303) {
	while (track.slotsHere)
		giveSlot(track, track.slotsHere - 1);
	track.oscEach = track.hungry = 0;
	track.loaded = false;
	track.unheard = 0;
	memset((uint8_t*)&track + sizeof(Head), 0, sizeof track - sizeof(Head));
	track.is303 = is303;
	if (is303) {
		acidOf(track).clear();
		return;
	}
	track.voices = polyVoices;
	track.filters = polyFilters;
	track.oscs = polyOscs;
	track.oscAt = polyOscAt;
	track.reset();
}
/// TRACK, after its number: 0 a synth or 1 a 303, its place, its settings. Nothing: it leaves
RARE void trackSetup(Bruno& track, const uint8_t* b, int32_t length) {
	if (length < 2) {
		reborn(track, false);
		fxLeave((int)(&track - tracks));
		return;
	}
	const int channel = b[1] & 15;
	if (b[0] > 1 || b[1] > (BRIBE_ONE_CHANNEL | 15) || (b[1] & BRIBE_ONE_CHANNEL ? channel >= BRIBE_SEND_CHANNEL : channel > BRIBE_SEND_CHANNEL - 2))
		return;
	if (track.is303 != (b[0] == 1))
		reborn(track, b[0] == 1);
	if (track.is303)
		acidOf(track).setup(b + 2, length - 2);
	else if (!track.setup(b + 2, length - 2))
		return;
	track.placeNext = b[1];
}
} // namespace

// --- Events in, from the USB interrupt ---------------------------------------------------------------------------------

static const uint8_t kBytes[16] = {5, 3, 1, 0, 6, 6, 10, 6, 6, 15, 0, 0, 6, 0, 7, 0};
constexpr uint32_t kRing = 4096;
extern "C" {
LOW int32_t bribe_out[2][BRIBE_CHANNELS][BRIBE_HALF];
uint16_t bribe_used[2];
}
LOW static uint8_t ring[kRing];
static volatile uint32_t ringTo, ringFrom; ///< Whole events only
static uint32_t ringAt;
// The tracks' events, and the kits' in a ring of their own. Both cores read both. The times go to both
LOW static uint8_t kring[kRing];
static volatile uint32_t kTo, kFrom;
static uint32_t kAt;
static struct {
	uint8_t state; ///< How far into F0 00 21 7B 01 02 60, then 7: the kind, 8: an event's type, 9: its bytes, 10: a setup, 11: a piece of the picture, 12: a setup's track, 13: a JACK's bytes
	uint8_t left;
	uint8_t to; ///< The rings it goes to: 1 the track's, 2 the kit's
	uint16_t length;
	uint32_t lengthAt;
	bool names; ///< (11's: a line, not a piece. 13's: a kit's)
} rx;
static volatile uint32_t messages;
extern "C" void bribe_mirror_in(const uint8_t* p, uint32_t n);
extern "C" void bribe_names_in(const uint8_t* p, uint32_t n);
static uint8_t piece[BRIBE_MIRROR_MOST];
static void jackSet(const uint8_t* b, bool kit);
#define BARRIER() __asm__ volatile("" ::: "memory")

static void put(uint8_t b) {
	if (rx.to & 1)
		ring[ringAt++ & (kRing - 1)] = b;
	if (rx.to & 2)
		kring[kAt++ & (kRing - 1)] = b;
}
static void publish(void) {
	BARRIER();
	ringTo = ringAt;
	kTo = kAt;
}
static void drop(void) { // (what was half there goes)
	ringAt = ringTo;
	kAt = kTo;
}
extern "C" int bribe_room(void) { return (int)(kRing - (ringAt - ringFrom)) > 80 && (int)(kRing - (kAt - kFrom)) > 80; }
extern "C" uint32_t bribe_messages(void) { return messages; }
static void take(uint8_t b) {
	static const uint8_t header[7] = {0xF0, 0x00, 0x21, 0x7B, 0x01, 0x02, 0x60};
	if (b == 0xF0) {
		drop();
		rx.state = 1;
		return;
	}
	if (b & 0x80) {
		if (b == 0xF7 && rx.state == 10) {
			uint8_t* r = ring;
			if (rx.to & 2)
				r = kring;
			r[rx.lengthAt & (kRing - 1)] = (uint8_t)(rx.length >> 8);
			r[(rx.lengthAt + 1) & (kRing - 1)] = (uint8_t)rx.length;
			publish();
		}
#ifdef BRIBE_FM1
		if (b == 0xF7 && rx.state == 11 && rx.length <= sizeof piece)
			(rx.names ? bribe_names_in : bribe_mirror_in)(piece, rx.length);
#endif
		if (b >= 0x80 && b < 0xF8) {
			drop();
			rx.state = 0;
		}
		return;
	}
	switch (rx.state) {
	case 0:
		return;
	case 7:
		messages++;
		rx.state = b == BRIBE_MSG_EVENTS ? 8 : 0;
		if (b == BRIBE_MSG_SYNC) {
			rx.to = 3;
			put(BRIBE_TIME);
			rx.left = 5;
			rx.state = 9;
		}
		else if (b == BRIBE_MSG_TRACK)
			rx.state = 12;
		else if (b == BRIBE_MSG_ROW) { // a kit row's settings: the row, then as a track's
			rx.to = 2;
			put(BRIBE_SETUP | BRIBE_OF_ROW);
			rx.lengthAt = kAt;
			kAt += 2;
			rx.length = 0;
			rx.state = 10;
		}
		else if (b == BRIBE_MSG_MIRROR || b == BRIBE_MSG_NAMES) {
			rx.names = b == BRIBE_MSG_NAMES;
			rx.length = 0;
			rx.state = 11;
		}
		return;
	case 12:
		rx.to = 1;
		put(BRIBE_SETUP | BRIBE_OF_TRACK);
		put(b);
		rx.lengthAt = ringAt;
		ringAt += 2;
		rx.length = 0;
		rx.state = 10;
		return;
	case 11:
		if (rx.length < sizeof piece)
			piece[rx.length] = b;
		rx.length++; // (too long: none of it)
		return;
	case 8:
		// Bytes can go missing on a bad cable, and what's left then isn't what it was: nothing but an event's type gets in
		// here (a SETUP without its length was 32 KB copied over whatever comes after a buffer), or the message ends
		if (b == (BRIBE_OF_TRACK | BRIBE_JACK) || b == (BRIBE_OF_ROW | BRIBE_JACK)) { // (it isn't for a time: it counts as soon as it's here)
			rx.names = b & BRIBE_OF_ROW;
			rx.length = 0;
			rx.state = 13;
			return;
		}
		if (b != (BRIBE_OF_TRACK | BRIBE_FX) && (b > (BRIBE_OF_TRACK | BRIBE_MARK) || ((b & 15) > BRIBE_MARK && b != (BRIBE_OF_ROW | BRIBE_PLACE) && b != (BRIBE_OF_ROW | BRIBE_FX))) || (b < 16) != ((b & 15) == BRIBE_TIME || (b & 15) == BRIBE_MARK)) {
			drop();
			rx.state = 0;
			return;
		}
		rx.to = b == BRIBE_TIME ? 3 : b & BRIBE_OF_ROW ? 2 : 1;
		put(b);
		rx.left = kBytes[b & 15] + (b >= 16); // (its row or its track first)
		rx.state = 9;
		if (rx.left == 0) {
			publish();
			rx.state = 8;
		}
		return;
	case 9:
		put(b);
		if (--rx.left == 0) {
			publish();
			rx.state = 8;
		}
		return;
	case 13:
		piece[rx.length++] = b;
		if (rx.length == 1 + BRIBE_JACK_BYTES) {
			jackSet(piece, rx.names);
			rx.state = 8;
		}
		return;
	case 10:
		if (rx.length < BRIBE_SETUP_MOST + 2) { // (a row's has its number first, a track's what it is and its place)
			put(b);
			rx.length++;
		}
		else {
			drop();
			rx.state = 0;
		}
		return;
	default:
		rx.state = (b == header[rx.state]) ? rx.state + 1 : 0;
	}
}
extern "C" int bribe_rx(uint8_t b) {
	const bool ours = rx.state >= 7;
	take(b);
	return ours || rx.state >= 7; // (its F7 too)
}

// --- The clock: the Deluge's event times in our samples ----------------------------------------------------------------
// Both count samples, ours at 1.0004 times its rate. An event's time plus the least delay seen lately is when it would
// have got here at best; a margin on top, for the late ones, makes every event's delay the same.

static struct {
	uint32_t seen;      ///< Events looked at for their times, ahead of being played
	uint32_t fraction;
	int32_t best[2], offset, margin;
	uint32_t count;
	bool any, set;
	uint32_t eventTime;
	uint32_t late, worst;
	uint32_t quiet; ///< Halves since a note was late
} clk;


static uint32_t eventLength(uint32_t at) { // the type byte and what follows. A track's: its number first
	const uint8_t type = ring[at & (kRing - 1)];
	if ((type & 15) == BRIBE_SETUP)
		return 4u + ((uint32_t)ring[(at + 2) & (kRing - 1)] << 8 | ring[(at + 3) & (kRing - 1)]);
	return 1u + kBytes[type & 15] + (type >> 5);
}
static void copyOut(uint8_t* to, uint32_t at, uint32_t n) {
	while (n--)
		*to++ = ring[at++ & (kRing - 1)];
}
/// The one look at what's new for the tracks, for ten of them to skip what isn't theirs
static struct {
	uint32_t time;              ///< The last TIME's
	uint32_t skipTo, skipTime;  ///< A track with nothing more here goes to here. (Not past a TIME whose event is still coming: whether that's late, its track says)
	uint32_t last[kTracks];     ///< After each track's last event
	uint8_t setups[kTracks];    ///< Settings of its to come: they're the first core's work
	uint32_t markAt;
	bool mark;                  ///< The Deluge is timing us
} ahead;
static void lookAhead(uint32_t to) {
	uint8_t b[5];
	uint32_t skipTo = to, skipTime = 0;
	if (clk.seen == to)
		return;
	while (clk.seen != to) {
		const uint8_t type = ring[clk.seen & (kRing - 1)];
		skipTo = to;
		if (type == BRIBE_MARK)
			ahead.mark = true, ahead.markAt = ahead.time;
		else if (const uint8_t t = ring[(clk.seen + 1) & (kRing - 1)]; type != BRIBE_TIME && t < kTracks) {
			ahead.last[t] = clk.seen + eventLength(clk.seen);
			ahead.setups[t] += (type & 15) == BRIBE_SETUP;
		}
		if (type == BRIBE_TIME) {
			skipTo = clk.seen, skipTime = ahead.time;
			copyOut(b, clk.seen + 1, 5);
			ahead.time = Bruno::get32(b);
			const int32_t d = (int32_t)(sampleTime + bribe_behind / 544 - ahead.time); // (when we look: a late half sees more)
			if (b[0] & BRIBE_TIME_AHEAD) { // (a TIME of its own went before it)
				clk.seen += eventLength(clk.seen);
				continue;
			}
			if (!clk.set || d - clk.offset > 22050 || d - clk.offset < -22050) { // the first, or the Deluge began again
				clk.offset = clk.best[0] = clk.best[1] = d;
				clk.margin = asDeluge ? BRIBE_HALF : BRIBE_MARGIN;
				clk.set = true;
				clk.count = 0;
			}
			clk.best[0] = clk.any ? std::min(clk.best[0], d) : d;
			clk.any = true;
		}
		clk.seen += eventLength(clk.seen);
	}
	ahead.skipTo = skipTo;
	ahead.skipTime = skipTo == to ? ahead.time : skipTime;
}
static void clockAdvance(uint32_t n) {
	clk.fraction += asDeluge ? 0 : n * 26844u; // 1 - 44100 / (24 MHz / 544) of a sample each, in 2^-26
	sampleTime += n - (clk.fraction >> 26);
	clk.fraction &= (1u << 26) - 1;
	clk.count += n;
	// A cable put back or a busy moment made notes late, and the margin grew for it. 8 s without one and it comes back, 2 ms
	// a second: the Deluge times the way there twice a second, so what it sends ahead stays on the beat
	if (++clk.quiet > 5500 && !(clk.quiet & 7) && clk.margin > (asDeluge ? BRIBE_HALF : BRIBE_MARGIN))
		clk.margin--;
	if (clk.count >= 66150 && clk.any) { // the least of the last 1.5 to 3 seconds
		clk.count = 0;
		const int32_t to = std::min(clk.best[0], clk.best[1]);
		clk.best[1] = clk.best[0];
		clk.any = false;
		clk.offset = (to - clk.offset > 2000 || clk.offset - to > 2000) ? to : clk.offset;
	}
	else if (clk.set) { // and there a sample a block at most: nobody hears it move
		const int32_t to = clk.any ? std::min(clk.best[0], clk.best[1]) : clk.best[1];
		clk.offset += (to > clk.offset) - (to < clk.offset);
	}
}

/// How far each of the tracks has read the ring, and the time its events there are at
static struct { uint32_t from, eventTime; } passes[kTracks];
/// How far the kits' ring is read, by each core for the rows it has: both stop at the same place, so a row may change core
static struct {
	uint32_t from, eventTime;
	uint32_t generationAt; ///< The last row's settings it took in this half: where they were, and
	uint8_t generation;    ///< which. 0 none
	uint32_t rows;         ///< Its rows, a bit each
	bool tight;            ///< The last half only just made it
} kitPass[2];
extern "C" int bribe_voices(void) {
	int n = 0;
	for (const Bruno& track : tracks)
		n += track.count();
	return n;
}
#if defined(BRIBE_FM1) && BRIBE_PROFILE
#if defined(BRIBE_FM1) && BRIBE_PROFILE
extern "C" uint32_t bribe_on_spent(int k) { // ns a note start, since last asked
	const uint32_t r = onCount ? (uint32_t)((uint64_t)onSpent[k] * 1000u / 24u / onCount) : 0;
	onSpent[k] = 0;
	if (k == 5)
		onCount = 0;
	return r;
}
extern "C" uint32_t bribe_sizes(int k) { return k == 0 ? sizeof(Voice) : k == 1 ? sizeof(Filters) : sizeof(dsynth::Voice); }
#endif
extern "C" uint32_t bribe_spent(int k) { // ps per voice and sample in each part of the work, since last asked
	if (k >= 6) { // ns: the longest event, the longest half
		uint32_t& m = (k == 6) ? mostEvent : mostHalf;
		const uint32_t t = m * 42u;
		m = 0;
		return t;
	}
	const uint32_t r = laps ? (uint32_t)((uint64_t)spent[k] * 41667u / laps) : 0;
	spent[k] = 0;
	if (k == 5)
		laps = 0;
	return r;
}
#endif
static uint32_t mostVoices;
extern "C" int bribe_most(void) {
	const int n = (int)mostVoices;
	mostVoices = 0;
	return n;
}
extern "C" uint32_t bribe_track_generation(uint32_t t) {
	Bruno& track = tracks[t < kTracks ? t : 0];
	return track.is303 ? (acidOf(track).loaded ? acidOf(track).generation : 0) : track.loaded ? track.loadedGeneration : 0;
}
extern "C" uint32_t bribe_generation(void) {
	uint32_t g = 0;
	for (uint32_t t = 0; t < kTracks && !g; t++)
		g = bribe_track_generation(t);
	return g;
}
extern "C" uint32_t bribe_late(uint32_t* worst) {
	*worst = clk.worst;
	return clk.late;
}
extern "C" int32_t bribe_margin(void) { return clk.margin; }
BIG struct Cost {
	uint32_t steady; ///< The last half's, less its notes' starts and knobs
	uint32_t dear;   ///< Up at once, down slowly: what to reckon with when the work's shared out
	void took(uint32_t ticks, uint32_t events, uint32_t slow) {
		steady = ticks - std::min(events, ticks);
		dear = ticks > dear ? dear + (ticks - dear) / 2 : dear - (dear - ticks + slow - 1) / slow;
	}
} cost[kTracks + kRows];           ///< The tracks', then the rows'
uint8_t dearest[kTracks + kRows];  ///< Their order, kept: it hardly changes from one half to the next
static uint8_t roomWaits; ///< Halves that a row's been waiting for its memory

// --- The FM-1's own output: the Deluge's outs 3 and 4 ---------------------------------------------------------------------
// A track that goes there is in the stream like any other, and the Deluge leaves it out of its mix. The USB ring (usb.c
// ua_wide) keeps the stream's last 512 frames, so its channels are read from there once more, as much later as the Deluge
// takes to play them: both outputs then have a beat at once. What a JACK says counts as soon as it's here, as the sound that
// it's for is only just due then too

constexpr int kJacks = kTracks + kKits;
struct Jack {
	volatile int32_t to[2];     ///< Its level left and right, 2^17 is 1 (the USB interrupt writes these four)
	volatile uint8_t want, hpf; ///< 0 the Deluge's outs, 1 both of ours, 2 the left one (3), 3 the right (4). BRUNO106's HPF slider: Hpf
	uint8_t route;              ///< What it is now: it goes quiet first
	float level[2], hpfAt[2]; ///< As the last half left them. (The HPF: out = in + the first x in + the second x its low pass)
	float pass[2];            ///< The low pass, each side's
};
LATE static Jack jacks[kJacks]; // (jackClear() before anything)
static volatile int32_t jackAlign; ///< Frames from an event to its sound in the Deluge's render, as it measures it
static uint32_t ticksNow();
static uint32_t jackLag, jackHalf; ///< Frames; the half being made
static float jackMaster;
/// A half's steps, worked out once for each
struct Now {
	float step[2], hpfStep[2], pole;
	bool hpf, there;
};
LATE static Now jackNow[kJacks];
/// Whose each channel is, for the halves in the ring: 0 nobody's, else a jack's number plus one, and how it has it
constexpr uint8_t kJackOnly = 64, kJackRight = 128;
LATE static uint8_t jackOwner[16][BRIBE_SEND_CHANNEL];
extern "C" { int32_t bribe_jack_state[4]; }
static void fxClear();
static void jackClear() {
	memset(jacks, 0, sizeof jacks);
	memset(jackOwner, 0, sizeof jackOwner);
	memset(jackNow, 0, sizeof jackNow);
	jackAlign = 0;
}
/// The track or kit, where it goes (+ 4 x the HPF), then the levels: 21 bits each. (The USB interrupt)
static void jackSet(const uint8_t* b, bool kit) {
	const int32_t l = b[2] << 14 | b[3] << 7 | b[4], r = b[5] << 14 | b[6] << 7 | b[7];
	if (!kit && b[0] == BRIBE_JACK_ALIGN) {
		jackAlign = l;
		return;
	}
	const uint32_t k = kit ? (uint32_t)b[0] - 64u + kTracks : b[0];
	if (k >= (uint32_t)kJacks || (!kit && k >= (uint32_t)kTracks))
		return;
	jacks[k].to[0] = l, jacks[k].to[1] = r;
	jacks[k].hpf = b[1] >> 2 & 3;
	jacks[k].want = b[1] & 3;
}
/// Adds n frames of a channel, at a level that moves
template <bool kHpf> static void jackAdd(float* to, const int16_t (*from)[BRIBE_CHANNELS], int32_t n, float level, float step, float& pass, float pole, float more, float moreStep, float low, float lowStep) {
	float lp = pass;
	for (; n > 0; n--, to += 2, from++) {
		const uint32_t c = (uint16_t)(*from)[0];
		const int32_t size = (int32_t)(((c & 0xFFF) + 4096) << ((c >> 12 & 7) + 10)) - (1 << 22); // (usb.c ua_code())
		float x = (float)(c >> 15 ? -size : size);
		if (kHpf) { // (dsp/drum_synth/bruno106_hpf.cpp there)
			const float s = (x - lp) * pole, y = lp + s;
			lp = y + s;
			more += moreStep, low += lowStep;
			x += x * more + y * low;
		}
		level += step;
		*to += x * level;
	}
	pass = lp;
}
/// Fills a half of the output. ring: the stream's, of so many frames (a power of two); to: the next one to be written; master:
/// the knob, 0 to 4095
extern "C" void bribe_jack(int32_t* out, const int16_t (*ring)[BRIBE_CHANNELS], uint32_t frames, uint32_t to, uint32_t master) {
	// The Deluge's kFullScale (dsp/soft_ceiling.h), where it clips, comes out at -6 dBFS: as loud as the FM-1's own firmware goes
	constexpr float kScale = 4194304.f / 1.151e8f / 131072.f, kStep = 1.f / BRIBE_HALF;
	constexpr float kKnee = 6000000.f, kRoom = 8388607.f - kKnee;
	static constexpr float kPole[4] = {0.f, 0.0042143f, 0.01653571f, 0.05102192f}, kMore[4] = {0.f, 0.1853541539f, 0.f, 0.f}, kLow[4] = {0.f, 2.1646433f, -1.f, -1.f};
	static uint32_t toWas, wait;
	const uint32_t began = ticksNow();
	int on = 0;
	for (Jack& j : jacks)
		on += (j.want | j.route) != 0;
	bribe_jack_state[2] = on;
	if (to - toWas != BRIBE_HALF)
		wait = 512 / BRIBE_HALF; // (the stream's begun again: what's in there is from another time)
	toWas = to;
	const float master1 = (float)std::min<uint32_t>(master, 4096) * (1.f / 4096.f), masterStep = (master1 - jackMaster) * (kStep / 8.f);
	if (!on || wait) {
		wait -= wait != 0;
		memset(out, 0, 2 * BRIBE_HALF * sizeof *out);
		jackMaster = master1;
		bribe_jack_state[3] = 0;
		jackLag = 0;
		return;
	}
	// An event's sound is made at the FM-1's margin after it, and goes out two halves later without any lag. In the Deluge it's
	// in a render at jackAlign, and out of its output some 100 frames on. The way here takes about 20
	const int32_t lag = std::clamp<int32_t>((jackAlign ? jackAlign : 488) - clk.margin - 48, BRIBE_HALF, (int32_t)frames - BRIBE_HALF);
	static bool moving;
	const int32_t off = lag - (int32_t)jackLag;
	if (!jackLag || off > 64 || off < -64) // (as much as this and the Deluge's own sound has jumped)
		jackLag = (uint32_t)lag, moving = false;
	else if (moving |= off > 11 || off < -11; moving) {
		jackLag += (off > 0) - (off < 0);
		moving = off != 0;
	}
	float mix[2 * BRIBE_HALF];
	memset(mix, 0, sizeof mix);
	Now* const now = jackNow;
	for (int k = 0; k < kJacks; k++) {
		Jack& j = jacks[k];
		if (!(j.want | j.route))
			continue;
		if (j.route != j.want && j.level[0] == 0.f && j.level[1] == 0.f)
			j.route = j.want;
		now[k].there = j.route == j.want;
		for (int side = 0; side < 2; side++)
			now[k].step[side] = ((now[k].there ? (float)j.to[side] : 0.f) - j.level[side]) * kStep;
		const int hpf = j.hpf;
		now[k].hpfStep[0] = (kMore[hpf] - j.hpfAt[0]) * kStep, now[k].hpfStep[1] = (kLow[hpf] - j.hpfAt[1]) * kStep;
		now[k].hpf = hpf || j.hpfAt[1] < -1e-3f || j.hpfAt[1] > 1e-3f;
		now[k].pole = hpf ? kPole[hpf] : now[k].pole; // (on its way out: the one it had)
		if (!now[k].hpf)
			j.hpfAt[0] = j.hpfAt[1] = 0.f;
		if (!now[k].hpf)
			j.pass[0] = j.pass[1] = 0.f;
	}
	const uint32_t back = BRIBE_HALF + jackLag; // from the ring's end to the first frame
	uint32_t at = to - back, done = 0;
	for (uint32_t half = (back - 1) / BRIBE_HALF; done < BRIBE_HALF; half--) { // (parts of two halves, which may be other tracks')
		uint32_t n = std::min<uint32_t>(back - done - half * BRIBE_HALF, BRIBE_HALF - done);
		const uint8_t* const owner = jackOwner[(jackHalf - 1 - half) & 15];
		while (n) {
			const uint32_t i = at & (frames - 1), run = std::min(n, frames - i);
			for (int c = 0; c < BRIBE_SEND_CHANNEL; c++) {
				if (!owner[c])
					continue;
				const int k = (owner[c] & 63) - 1;
				Jack& j = jacks[k];
				if (!j.route)
					continue;
				const bool right = owner[c] & kJackRight, only = owner[c] & kJackOnly;
				const Now& s = now[k];
				for (int side = 0; side < 2; side++) {
					if (j.route == 1 ? !only && right != (side == 1) : side != j.route - 2)
						continue;
					const float part = j.route == 1 || only ? 1.f : .5f; // (both sides into the one)
					const float step = s.step[side] * part, level = j.level[side] * part + step * (float)done;
					const auto from = (const int16_t(*)[BRIBE_CHANNELS])&ring[i][c];
					if (s.hpf) {
						float pass = j.pass[right]; // (one channel for both sides: the same again)
						jackAdd<true>(mix + 2 * done + side, from, (int32_t)run, level, step, pass, s.pole, j.hpfAt[0] + s.hpfStep[0] * (float)done, s.hpfStep[0], j.hpfAt[1] + s.hpfStep[1] * (float)done, s.hpfStep[1]);
						if (!only || side == 1 || j.route != 1)
							j.pass[right] = pass;
					}
					else {
						float none = 0.f;
						jackAdd<false>(mix + 2 * done + side, from, (int32_t)run, level, step, none, 0.f, 0.f, 0.f, 0.f, 0.f);
					}
				}
			}
			at += run, done += run, n -= run;
		}
	}
	for (int k = 0; k < kJacks; k++) {
		Jack& j = jacks[k];
		if (!(j.want | j.route))
			continue;
		const bool there = now[k].there;
		for (int side = 0; side < 2; side++)
			j.level[side] += now[k].step[side] * BRIBE_HALF;
		if (!there && (j.level[0] < 1.f && j.level[1] < 1.f))
			j.level[0] = j.level[1] = 0.f;
		j.hpfAt[0] += now[k].hpfStep[0] * BRIBE_HALF, j.hpfAt[1] += now[k].hpfStep[1] * BRIBE_HALF;
	}
	float most = 0.f, gain = jackMaster * kScale;
	for (int i = 0; i < BRIBE_HALF; i++) {
		gain += masterStep * kScale;
		for (int side = 0; side < 2; side++) {
			const float x = mix[2 * i + side] * gain, size = x < 0.f ? -x : x;
			most = std::max(most, size);
			// Under the knee as it is, over it round to the most there is
			const float y = size <= kKnee ? size : 8388607.f - kRoom * kRoom / (size - kKnee + kRoom);
			out[2 * i + side] = (int32_t)(x < 0.f ? -y : y);
		}
	}
	jackMaster += masterStep * BRIBE_HALF;
	bribe_jack_state[0] = (int32_t)jackLag;
	bribe_jack_state[1] = std::max(bribe_jack_state[1], (int32_t)most);
	bribe_jack_state[3] = (int32_t)(ticksNow() - began);
}
static uint32_t kitSeen;  ///< How far the kits' ring has been looked through for new rows (lookForRows())
extern "C" void bribe_reset(int likeDeluge) {
	asDeluge = likeDeluge;
	std::fill(oscOf, oscOf + kOscs, 0);
	std::fill(slotOf, slotOf + kSlots, 0);
	for (Bruno& track : tracks) {
		track.self = (uint8_t)(&track - tracks);
		track.slotsHere = 0;
		reborn(track, false);
		track.placeNext = BRIBE_ONE_CHANNEL;
		toCore(track, 0);
	}
	std::fill(cost, cost + kTracks + kRows, Cost{});
	for (int i = 0; i < kTracks + kRows; i++)
		dearest[i] = (uint8_t)i;
	stateCount = 1;
	slopSeed = 0x6A09E667u;
	noiseState = 380116160u;
	clk.set = false;
	ringFrom = clk.seen = ringTo;
	for (auto& pass : passes)
		pass.from = ringTo;
	ahead = {};
	ahead.skipTo = ringTo;
	for (uint32_t& at : ahead.last)
		at = ringTo;
	memset(shed.syn.osc, 0, sizeof shed.syn.osc); // (there may have been rows in it)
	rowsHere = kOwnRows, oscFrom = 0, roomWaits = 0;
	kitSeen = kTo;
	for (int k = 0; k < kKits; k++)
		kitAt[k] = kitNext[k] = {(uint8_t)(k % 5), false, 0};
	for (int k = 0; k < kRows; k++) {
		postReverbWas[k] = 0;
		rowKit[k] = 0;
	}
	for (int k = 0; k < kOwnRows; k++) {
		rows[k].reset();
		toCore(rows[k], 1);
	}
	jackClear();
	fxClear();
	kitGeneration = 0;
	kFrom = kTo;
	for (auto& pass : kitPass)
		pass = {}, pass.from = kTo;
}
#ifndef BRIBE_FM1
uint32_t* bribe_noise() { return &noiseState; } // (harness/fm1voice)
#endif
/// Fades the note that's furthest gone: the FM-1 is running late
extern "C" void bribe_shed(void) {
	Bruno* most = &tracks[0];
	for (Bruno& track : tracks)
		if (track.count() > most->count())
			most = &track;
	most->shed();
}

// This core's time. A half is 1451 us; a note that would take it past kFull makes one of its own track's go
constexpr uint32_t kHalfTicks = BRIBE_HALF * 544; ///< A frame is 544 ticks of the 24 MHz
constexpr uint32_t kSpare = BRIBE_DEEP * 544; ///< What a half may run over: the ring has that much sound left
constexpr uint32_t kFull = kHalfTicks * 82 / 100;
#ifndef BRIBE_FM1
uint32_t bribe_behind;
#endif
/// What each core has to do this half, in ticks: what its tracks and kit rows took in the last one, less their notes' starts, the voices begun since, and what it may take. shareOut() has it before every half
struct Core {
	int32_t base, begun, room = kHalfTicks;
	int32_t coming; ///< What the notes about to start will take: the last half may have been a quiet one
	uint32_t events, starts, blocks;
	bool playing;
	int32_t leaving; ///< What the notes let go for new ones still take this half
	uint32_t rows;   ///< Its kit rows' part, at its dearest
} cores[2];
constexpr uint32_t kShareLeast = 240; ///< Ticks (10 us): a track that's silent stays where the setups are
#ifdef SYN_PROF
extern "C" { uint32_t bribe_syn_prof[20]; }
#endif
uint32_t bribe_syn_worst[6]; ///< console kitstat, the slowest half of this core: ticks, the events' part, notes begun, voice blocks, the lead's and poly B's ticks, the voices at its end
namespace {
bool roomFor(int core, uint32_t ticks) {
	Core& c = cores[core];
	const int32_t with = c.base + (int32_t)ticks + c.begun;
	if ((with > (int32_t)kFull || with + (int32_t)c.events > c.room) && c.playing)
		return false;
	c.begun += (int32_t)ticks;
	return true;
}
constexpr int32_t kStartTicks = 960; ///< Starting a note, about 40 us
bool crowded(int core) {
	const Core& c = cores[core];
	return c.base + c.begun + c.coming > c.room * 6 / 10;
}
template <> INLINE void Snd<false>::leavingHere() { cores[core].leaving += (int32_t)voiceTicks; }
/// Of a core's tracks with more notes than these: the let go one that's furthest gone
template <> RARE Voice* Snd<false>::tailHere(int core, int over) {
	Voice* worst = nullptr;
	for (Bruno& track : tracks)
		if (track.core == core && track.loaded && track.playingNow() > over)
			if (Voice* const v = track.tail(); v && (!worst || rating(*worst) < rating(*v)))
				worst = v;
	return worst;
}
/// Whether another note still fits in this half, the ones it makes go still sounding
INLINE bool timeFor(const Bruno& track) {
	const Core& c = cores[track.core];
	return c.base + c.begun + c.leaving + (int32_t)(c.events + track.voiceTicks) + kStartTicks <= c.room - (int32_t)(kSpare * 4 / 10);
}
} // namespace
#ifdef BRIBE_FM1
static uint32_t ticksNow() { return bribe_ticks(); }
#else
static uint32_t ticksNow() { return 0; }
#endif
static uint32_t kitBack; ///< The half being made, of bribe_out
extern "C" { uint32_t bribe_mark[2]; }

// --- Effects (fx.h) ---------------------------------------------------------------------------------------------------------
// The Deluge gives them out: which of these is whose. A row's are all done here. A track's and a kit's may be on the Deluge or
// here, a stage at a time (FX_OWN), and the frame that changes at comes back marked, so that it leaves out what's done from
// just there on

constexpr int kFxs = BRIBE_FXS, kKitFxs = BRIBE_KIT_FXS;
using fm1::Fx;
LATE static Fx fxs[kFxs];
/// Whose each is: a track, kTracks + a row or kTracks + kRows + a kit, plus one. And which each of those has, plus one
constexpr int kOwners = kTracks + kRows + kKits;
LATE static uint8_t fxWhose[kFxs], fxOf[kOwners];
/// What a kit's saturation and filters remember
struct KitFx {
	Filters filters;
	fm1::Drive drive;
	fm1::DriveState driven;
	uint8_t was; ///< The saturation's type, plus one. 0 off
	bool taken;  ///< The filters have come from the Deluge, where they were running: they don't fade in
};
LATE static KitFx kitFxs[kKitFxs];
LATE static int8_t kitCore[kKits]; ///< Whose a kit with effects of its own is: all its rows are on one core
static uint32_t kitsPinned;     ///< Which those are, a bit each
static uint16_t channelsOf[2];  ///< The channels each core adds to this half
LATE static struct { uint32_t dear; } kitFxCost[kKits];
static int32_t* sendOf(int core);

static void fxClear() {
	memset(fxWhose, 0, sizeof fxWhose);
	memset(fxOf, 0, sizeof fxOf);
	memset(fxs, 0, sizeof fxs);
	memset(kitFxs, 0, sizeof kitFxs);
	memset(kitFxCost, 0, sizeof kitFxCost);
	memset(kitCore, 1, sizeof kitCore);
	kitsPinned = 0;
}
INLINE Fx* fxOn(int owner) {
	const int k = fxOf[owner] - 1;
	return k >= 0 && fxWhose[k] == owner + 1 && fxs[k].w[fm1::FX_FLAGS] ? &fxs[k] : nullptr;
}
static void fxLeave(int owner) {
	if (Fx* const fx = fxOn(owner))
		fx->w[fm1::FX_FLAGS] = 0, fxWhose[fxOf[owner] - 1] = 0;
	fxOf[owner] = 0;
}
/// FX, after whose they are: which, the word, its value. at: the frame of the half
static RARE void fxSet(int owner, const uint8_t* b, uint32_t at) {
	const int k = b[0], word = b[1];
	if (k >= kFxs || word >= fm1::kFxWords)
		return;
	Fx& fx = fxs[k];
	const uint32_t to = Bruno::get32(b + 2);
	if (fxWhose[k] != owner + 1 || fxOf[owner] != k + 1) {
		fxLeave(owner);
		fxWhose[k] = (uint8_t)(owner + 1), fxOf[owner] = (uint8_t)(k + 1);
		memset(fx.w, 0, sizeof fx.w);
		fx.clear();
	}
	const uint32_t was = fx.w[word];
	fx.w[word] = to;
	if (word == fm1::FX_OWN && (owner < kTracks || owner >= kTracks + kRows)) {
		bribe_mark[kitBack] = at + 1;
		if (!(was & fm1::FXS_LEVEL)) {
			fx.levelled = false, fx.ceiling = 1.f, fx.compWas = 0, fx.seeded = true;
			// Its compressor hasn't started if it's at nothing there: then not before there's a sound
			fx.quiet = (fx.w[fm1::FX_SEED] | fx.w[fm1::FX_SEED + 1] | fx.w[fm1::FX_SEED + 2]) ? 0 : 1u << 30;
		}
		if (!(was & fm1::FXS_CRUSH) && fx.begun)
			fx.crushWas = 0;
		fx.begun = true;
		if (to & ~was & fm1::FXS_FILTERS)
			kitFxs[std::min<uint32_t>(fx.w[fm1::FX_FLAGS] >> 28 & 7, kKitFxs - 1)].taken = true;
	}
	else if (word == fm1::FX_FLAGS && !to)
		fxLeave(owner);
}
/// A kit's saturation and filters, both sides
static __attribute__((noinline)) void fxFront(Fx& fx, uint32_t own, float* const* x, int32_t n, float* work) {
	const uint32_t flags = fx.w[fm1::FX_FLAGS];
	KitFx& kit = kitFxs[std::min<uint32_t>(flags >> 28 & 7, kKitFxs - 1)];
	const int type = own & fm1::FXS_DRIVE ? flags >> 12 & 7 : 0;
	if (kit.was != type) {
		kit.driven.clear();
		kit.drive.known = false, kit.drive.type = (uint8_t)(type - 1), kit.was = (uint8_t)type;
	}
	if (type)
		fm1::driveKit(kit.drive, (int32_t)fx.w[fm1::FX_DRIVE], kit.driven, x, n);
	Filters& f = kit.filters;
	const FilterMode lpf = (FilterMode)(flags >> 15 & 31), hpf = (FilterMode)(flags >> 20 & 31);
	const bool taken = kit.taken;
	kit.taken = false;
	if (!(own & fm1::FXS_FILTERS) || (lpf == FilterMode::OFF && hpf == FilterMode::OFF)) {
		if (f.keyed)
			memset(&f, 0, sizeof f);
		return;
	}
	deluge::dsp::filter::FilterSet& fs = f.fs();
	const int32_t* const to = (const int32_t*)fx.w + fm1::FX_FILTERS;
	const auto at = [&](int k) { return std::max<int32_t>(to[k], 0); }; // (tables are read with them)
	const int32_t key[7] = {at(0), at(1), at(2), at(3), at(4), at(5), (int32_t)(flags >> 15 & 0xFFF)};
	const bool engine = lpf >= FilterMode::BROPHET && lpf <= FilterMode::BRASH101; // (these step towards theirs every block)
	bool same = f.keyed && !engine;
	for (int k = 0; k < 7 && same; k++)
		same = f.key[k] == key[k];
	if (!same) {
		if (f.keyed && f.key[6] != key[6]) { // another filter
			memset(&f, 0, sizeof f);
		}
		if (!f.keyed)
			fs.lastLPFMode_ = fs.lastHPFMode_ = FilterMode::OFF;
		(void)fs.setConfig(key[0], key[1], lpf, key[2], key[3], key[4], hpf, key[5], 1 << 27, (FilterRoute)(flags >> 25 & 3), false, nullptr);
		if (taken)
			fs.lpfilter.ladder.dryFade = fs.hpfilter.ladder.dryFade = 0.f;
		for (int k = 0; k < 7; k++)
			f.key[k] = key[k];
		f.keyed = true;
	}
	if (fs.LPFOn && engine) {
		int32_t* const both = (int32_t*)work;
		for (int32_t i = 0; i < n; i++)
			both[2 * i] = (int32_t)x[0][i], both[2 * i + 1] = (int32_t)x[1][i];
		fs.renderLongStereo(both, both + 2 * n, 0);
		for (int32_t i = 0; i < n; i++)
			x[0][i] = (float)both[2 * i], x[1][i] = (float)both[2 * i + 1];
		return;
	}
	const float fadeL = fs.lpfilter.ladder.dryFade, fadeH = fs.hpfilter.ladder.dryFade;
	bribe_filter::render(fs, f.l, x[0], n, work, work + kBlock);
	fs.lpfilter.ladder.dryFade = fadeL, fs.hpfilter.ladder.dryFade = fadeH;
	bribe_filter::render(fs, f.r, x[1], n, work, work + kBlock);
}
static __attribute__((noinline)) void fxRun(Fx& fx, uint32_t own, int32_t* l, int32_t* r, int32_t n, int32_t* send, int core);
/// Before fxRun(), while there's sound: what the stages that are still done on the Deluge remember, so that they carry on from
/// there. All of them for the second or so before the first change hands, then the EQ (the slow one)
static __attribute__((noinline)) void fxAlong(Fx& fx, uint32_t own, int32_t* l, int32_t* r, int32_t n, int core) {
	if (!fx.begun)
		fxRun(fx, 0, l, r, n, nullptr, core);
	else if (!(own & fm1::FXS_EQ)) {
		const int32_t* const x[2] = {l, r};
		fm1::fxEqFollows(fx, x, r ? 2 : 1, n);
	}
}
/// n frames through the stages that are done here (own 0: it's fxAlong()'s, and nothing's changed). r: null if it's one side. After its voices, so their room is free
static __attribute__((noinline)) void fxRun(Fx& fx, uint32_t own, int32_t* l, int32_t* r, int32_t n, int32_t* send, int core) {
	float* const work = bribe_work[core];
	float* const x[2] = {work, work + kBlock};
	const int sides = r ? 2 : 1;
	if (sides == 2 && fx.sidesWere == 1)
		fx.two();
	fx.sidesWere = (uint8_t)sides;
	const bool heard = own;
	if (!heard)
		own = fm1::FXS_CRUSH | fm1::FXS_EQ | (fx.on(fm1::FXF_KIT) ? fm1::FXS_DRIVE | fm1::FXS_FILTERS : 0);
	for (int32_t i = 0; i < n; i++)
		x[0][i] = (float)l[i];
	if (r)
		for (int32_t i = 0; i < n; i++)
			x[1][i] = (float)r[i];
	if (r && own & (fm1::FXS_DRIVE | fm1::FXS_FILTERS))
		fxFront(fx, own, x, n, work + 2 * kBlock);
	if (own & fm1::FXS_CRUSH)
		fm1::fxCrush(fx, x, sides, n);
	if (own & fm1::FXS_EQ)
		fm1::fxEq(fx, x, sides, n);
	if (own & fm1::FXS_LEVEL)
		fm1::fxLevel(fx, x, sides, n, send, work + 2 * kBlock);
	if (!heard)
		return;
	for (int32_t i = 0; i < n; i++)
		l[i] = (int32_t)x[0][i];
	if (r)
		for (int32_t i = 0; i < n; i++)
			r[i] = (int32_t)x[1][i];
}

/// One of the tracks through n frames, reading the events that are its own. now: the half's start; delay: what an event
/// waits, plus its time; body: BRIBE_SETUP_MOST bytes of this core's to read a message into
static __attribute__((noinline)) void playTrack(Bruno& track, uint32_t slot, uint32_t to, uint32_t now, int32_t delay, int32_t* outL, int32_t* outR, uint32_t n, uint8_t* body) {
	Core& core = cores[track.core];
	auto& pass = passes[slot];
	const bool heard = hasSound(track);
	if ((int32_t)(ahead.last[slot] - pass.from) <= 0) { // none of what's here is its
		if ((int32_t)(ahead.skipTo - pass.from) > 0)
			pass.from = ahead.skipTo, pass.eventTime = ahead.skipTime;
		to = pass.from;
		if (!heard)
			return;
	}
	const auto mine = [&](uint32_t at) __attribute__((always_inline)) { return ring[at & (kRing - 1)] >> 4 == BRIBE_OF_TRACK >> 4 && ring[(at + 1) & (kRing - 1)] == slot; };
	uint32_t done = 0;
	int begun = 0;
	int spare = 99; // notes that may start in this block
	while (done < n) {
		// Everything due in the next block: knobs at its start, a note at the 16 samples it's nearest (track.at)
		uint32_t until = std::min<uint32_t>(n - done, kBlock);
		spare = 99;
		int coming = 0;
		const bool had = track.count() > 2;
		if (pass.from != to && !track.is303) {
			uint32_t time = pass.eventTime;
			for (uint32_t at = pass.from; at != to; at += eventLength(at)) {
				const uint8_t type = ring[at & (kRing - 1)];
				if (type == BRIBE_TIME) {
					copyOut(body, at + 1, 5);
					time = Bruno::get32(body);
				}
				else if (mine(at)) {
					const int32_t wait = (int32_t)(time - now - done) + delay;
					if (wait >= (int32_t)until && wait < 22050)
						break; // (nor is what comes after it, below)
					coming += (type & 15) == BRIBE_NOTE_ON && wait < (int32_t)until;
				}
			}
		}
		if (!had && coming <= 8)
			coming = 0; // (a chord out of silence, unless it's a big one)
		core.coming = coming > 2 ? coming * ((int32_t)track.voiceTicks + kStartTicks) : 0;
		track.blockL = outL + done, track.blockR = outR + done;
		track.at = 0;
		if (coming > 2 && crowded(track.core)) {
			const int gone = track.makeWay(coming);
			core.begun -= gone * (int32_t)track.voiceTicks;
			spare = gone > 2 ? 2 : 99;
			// (The old chord's note-offs come with the new one, so none may have gone.) As many as fit in this half
			const int32_t each = (int32_t)track.voiceTicks + kStartTicks, left = core.room * 9 / 10 - core.base - core.begun;
			if (coming * each > left)
				spare = std::min(spare, std::max(2, left / each));
		}
		while (pass.from != to) {
			const uint32_t at = pass.from, length = eventLength(at);
			const uint8_t type = ring[at & (kRing - 1)];
			if (type == BRIBE_TIME) {
				if (at + length == to)
					break; // (whether it's a note's is only known once what follows is here: until then that's the ring's old bytes)
				copyOut(body, at + 1, 5);
				pass.eventTime = Bruno::get32(body);
				const int32_t over = (int32_t)(now + done - pass.eventTime) - delay;
				// Only a note is worth more delay: a late knob's value counts as soon as it's here
				const uint8_t next = ring[(at + length) & (kRing - 1)];
				if (over > 0 && over < 22050 && mine(at + length) && (next & 15) >= BRIBE_NOTE_ON && (next & 15) <= BRIBE_ALL_OFF) {
					clk.late++;
					clk.quiet = 0;
					clk.worst = std::max<uint32_t>(clk.worst, (uint32_t)over);
					clk.margin = std::min<int32_t>(clk.margin + over, BRIBE_MARGIN_MOST);
				}
				pass.from = at + length;
				continue;
			}
			if (!mine(at)) { // another track's
				pass.from = at + length;
				continue;
			}
			const int32_t wait = (int32_t)(pass.eventTime - now - done) + delay;
			const bool note = (type & 15) >= BRIBE_NOTE_ON && (type & 15) <= BRIBE_ALL_OFF;
			if (wait >= (int32_t)until && wait < 22050)
				break;
			track.at = 0;
			if (note && wait >= 16 && wait < 22050) {
				if (asDeluge || (type & 15) == BRIBE_ALL_OFF || track.is303) {
					until = (uint32_t)wait & ~15u;
					break;
				}
				track.at = wait & ~15;
			}
			if ((type & 15) == BRIBE_SETUP) {
				if (track.core)
					break; // (its stack is small, and who has which voice is the first core's. shareOut() sees to it)
				const uint32_t eventAt = ticksNow();
				copyOut(body, at + 4, length - 4);
				trackSetup(track, body, (int32_t)length - 4);
				ahead.setups[slot]--;
				core.events += ticksNow() - eventAt;
				pass.from = at + length;
				if (!heard)
					return; // (its place is its own from the next half)
				continue;
			}
			if ((type & 15) == BRIBE_FX) {
				copyOut(body, at + 2, length - 2);
				fxSet((int)slot, body, done);
				pass.from = at + length;
				continue;
			}
			if (track.is303) {
				copyOut(body, at + 2, length - 2);
				acidOf(track).eventTime = pass.eventTime;
				acidOf(track).run(type & 15, body);
				pass.from = at + length;
				continue;
			}
			if ((type & 15) == BRIBE_NOTE_ON && track.wantsSlot()) {
				track.hungry = std::max<uint8_t>(track.hungry, 1);
				break; // (the next half, with one of another track's voices)
			}
			if ((type & 15) == BRIBE_NOTE_ON && (spare-- <= 0 || (begun && !timeFor(track))))
				break; // (the rest of the chord: the next block, 1.5 ms on, when the old one's gone)
			const uint32_t eventAt = ticksNow();
			if ((type & 15) == BRIBE_NOTE_ON) {
				core.starts++, begun++;
				track.unheard += track.voiceTicks * (uint32_t)track.at / kBlock;
			}
			copyOut(body, at + 2, length - 2);
			track.eventTime = pass.eventTime;
#if defined(BRIBE_FM1) && BRIBE_PROFILE
			const uint32_t t = bribe_ticks();
			track.run(type & 15, body);
			mostEvent = std::max(mostEvent, bribe_ticks() - t);
#else
			track.run(type & 15, body);
#endif
			core.events += ticksNow() - eventAt;
#ifdef SYN_PROF
			{
				const int kind = (type & 15) == BRIBE_NOTE_OFF ? 0 : (type & 15) == BRIBE_NOTE_ON ? 1 : (type & 15) == BRIBE_SETUP ? 3 : 2;
				synNow[12 + kind] += ticksNow() - eventAt, synNow[16 + kind]++;
			}
#endif
			pass.from = at + length;
		}
		core.coming = 0;
		Fx* const fx = fxOn((int)slot);
		const uint32_t own = fx ? fx->w[fm1::FX_OWN] : 0;
		int32_t* const send = own ? sendOf(track.core) : nullptr;
		const auto follow = [&]() __attribute__((always_inline)) { if (fx && !(own & fm1::FXS_EQ)) fxAlong(*fx, own, outL + done, track.monoOut ? nullptr : outR + done, (int32_t)until, track.core); };
		const auto through = [&]() __attribute__((always_inline)) { fxRun(*fx, own, outL + done, track.monoOut ? nullptr : outR + done, (int32_t)until, send ? send + done : nullptr, track.core); };
		if (track.is303) {
			const bool sounds = acidOf(track).built && acidOf(track).v().isSounding();
			acidOf(track).render(outL + done, (int32_t)until, track.oscOut);
			if (sounds)
				follow();
			if (own && (sounds ? (fx->quiet = 0, true) : fx->rests((int32_t)until)))
				through();
			done += until;
			continue;
		}
		track.glide(until);
		const int count = track.count();
		core.blocks += (uint32_t)count;
		if (track.loaded)
			track.renderSound(outL + done, outR + done, (int32_t)until);
		if (count && track.loaded)
			follow();
		if (own && track.loaded && (count ? (fx->quiet = 0, true) : fx->rests((int32_t)until)))
			through();
		done += until;
	}
}
/// A track's half, on the core it's on
static void trackHalf(uint32_t t, uint32_t to, uint32_t now, int32_t delay, uint32_t n, uint8_t* body) {
	Bruno& track = tracks[t];
	const int place = track.place & 15;
	int32_t *const outL = bribe_out[kitBack][place], *const outR = bribe_out[kitBack][track.monoOut ? place : place + 1];
	if (hasSound(track)) // (else it has no place yet)
		for (uint32_t i = 0; i < n; i++)
			outL[i] = outR[i] = 0;
	const uint32_t at = ticksNow(), events = cores[track.core].events;
	playTrack(track, t, to, now, delay, outL, outR, n, body);
	const uint32_t took = ticksNow() - at;
	cost[t].took(took, cores[track.core].events - events, 64);
	if (const int voices = track.count()) { // (up at once, down slowly: the dearest halves are what counts)
		const uint32_t one = took / (uint32_t)voices;
		uint32_t& known = track.voiceTicks;
		known = one > known ? known + (one - known) / 4 : known - (known - one) / 64;
	}
}
// --- The kits ----------------------------------------------------------------------------------------------------------
// The Deluge's kit rows that it can give us: each row's voice as the track's are above, then its level, pan and reverb
// send as Sound::render() there does them (processReverbSendAndVolume()), summed. The Deluge adds the sum into the
// kit's own buffer before the kit's effects, and the send into its reverb.

extern "C" {
uint32_t bribe_kit_worst[5]; ///< The second core's slowest half: its ticks, hits started, settings worked out, voices, blocks
extern int bribe_kit_voices(void);
}
/// What the second core makes of the kits the first has rows of too, until bribe_kit_sum()
LOW static int32_t shared[BRIBE_CHANNELS][BRIBE_HALF];
static uint16_t sharedChannels; ///< Which of those there are, a bit each
static volatile bool sharedDone;
static uint32_t kitTime;  ///< sampleTime when the half starts
static int32_t kitDelay;  ///< What the track's events wait, plus their time
static bool kitClock;
static uint32_t kitTo;    ///< How far both cores read the kits' ring this half
static uint8_t kitFirst;  ///< The row that's first to work out a moved knob this half
static uint32_t kitLate;
#ifndef BRIBE_FM1
extern "C" {
int32_t* bribe_kit_tap;
}
#endif

static uint32_t kLength(uint32_t at) {
	const uint8_t type = kring[at & (kRing - 1)];
	if ((type & 15) == BRIBE_SETUP)
		return 3u + ((uint32_t)kring[(at + 1) & (kRing - 1)] << 8 | kring[(at + 2) & (kRing - 1)]);
	return 1u + kBytes[type & 15] + ((type >> 4) == 1 ? 1u : 0u);
}
static void kCopy(uint8_t* to, uint32_t at, uint32_t n) {
	while (n--)
		*to++ = kring[at++ & (kRing - 1)];
}
/// ROW: the row (meant()), then its kit and its settings as a track's; nothing
/// more, it has no row there any more. One row going back (a knob moved past what we can play) keeps its tails until they
/// end, so the change is never a gap; all of them go at once (the kit going). at: where in the ring, for the last to count
static void rowSetup(const uint8_t* b, int32_t length, int c, uint32_t at) {
	if (length < 1)
		return;
	auto& pass = kitPass[c];
	if (length > 1) {
		const int k = b[0];
		if (k >= rowsHere || b[1] >= kKits || length < 3 || !(pass.rows >> k & 1))
			return;
		if (rowKit[k] != b[1])
			fxLeave(kTracks + k);
		rowKit[k] = b[1];
		rows[k].leaving = false;
		if (rows[k].setup(b + 2, length - 2))
			pass.generation = b[2], pass.generationAt = at;
		return;
	}
	for (int k = 0; k < rowsHere; k++) {
		if (!(pass.rows >> k & 1) || !meant(b[0], k))
			continue;
		if (b[0] < 64 && rows[k].loaded) {
			rows[k].letRing();
			rows[k].leaving = true;
			continue;
		}
		rows[k].leaving = false;
		rows[k].setup(b, 0);
		fxLeave(kTracks + k);
	}
	for (int k = 0; k < kKits; k++)
		if ((b[0] == 127 || b[0] == 64 + k) && kitCore[k] == c) // (one core's to change, as they're set)
			fxLeave(kTracks + kRows + k);
}
/// A row's volume after its reverb send, and its kit's in a shared pair: what the kit's own chain on the Deluge would do to it
INLINE int32_t rowVolume(int k) {
	const int32_t own = rows[k].value[LOCALS + 1];
	const Place& at = kitAt[rowKit[k]];
	const Fx* const fx = fxOn(kTracks + k);
	if (!at.shared || own == kMin || (fx && fx->on(fm1::FXF_COMP))) // (its compressor comes before the kit's)
		return own;
	return (int32_t)std::clamp<int64_t>((int64_t)own * at.volume >> 27, 1, 430000000); // (0 is "not known yet". The most: rowMix()'s products fit)
}
/// rowMix()'s levels for a row's one pass (KitSink). False if it's not here yet
static bool rowSink(int k, int32_t n, int32_t* outL, int32_t* outR, int32_t* outS, KitSink& sink) {
	const Row& row = rows[k];
	const int32_t postFX = row.value[LOCALS], postReverb = rowVolume(k), send = row.value[LOCALS + 2];
	if (postFX == kMin || postReverb == kMin)
		return false;
	if (postReverbWas[k] == 0)
		postReverbWas[k] = postReverb;
	sink.l = outL, sink.r = outR, sink.s = outS;
	sink.sendVol = (send > 0) ? (int32_t)((uint32_t)mul(postFX, send) << 5) : 0;
	sink.vol = (int32_t)((uint32_t)mul(postReverb, postFX) << 5);
	sink.volStep = (int32_t)((uint32_t)mul(postFX, (postReverb - postReverbWas[k]) / n) << 5);
	return true;
}
/// A row's sound into the kit: Sound::render()'s processReverbSendAndVolume() there, as it is
static void rowMix(int k, const int32_t* l, const int32_t* r, int32_t n, int32_t* outL, int32_t* outR, int32_t* outS) {
	const Row& row = rows[k];
	const int32_t postFX = row.value[LOCALS], postReverb = rowVolume(k), send = row.value[LOCALS + 2];
	if (postFX == kMin || postReverb == kMin)
		return; // (not here yet)
	if (postReverbWas[k] == 0)
		postReverbWas[k] = postReverb;
	const int32_t sendVol = (send > 0) ? (int32_t)((uint32_t)mul(postFX, send) << 5) : 0;
	int32_t vol = (int32_t)((uint32_t)mul(postReverb, postFX) << 5);
	const int32_t step = (int32_t)((uint32_t)mul(postFX, (postReverb - postReverbWas[k]) / n) << 5);
	for (int32_t i = 0; i < n; i++) {
		if (sendVol)
			outS[i] += (int32_t)((uint32_t)mul((int32_t)((uint32_t)l[i] + (uint32_t)r[i]), sendVol) << 1);
		vol += step;
		outL[i] += (int32_t)((uint32_t)mul(l[i], vol) << 5);
		outR[i] += (int32_t)((uint32_t)mul(r[i], vol) << 5);
	}
	postReverbWas[k] = postReverb;
}

/// A row with a compressor: its level, then that, then the kit's volume if it's done here
static __attribute__((noinline)) void rowSqueeze(int k, Fx& fx, const int32_t* l, const int32_t* r, bool one, int32_t n, int32_t* outL, int32_t* outR, int32_t* outS, int core) {
	float* const work = bribe_work[core];
	int32_t *const a = (int32_t*)work, *const b = a + kBlock;
	for (int32_t i = 0; i < 2 * kBlock; i++)
		a[i] = 0;
	rowMix(k, l, r, n, a, b, outS);
	if (rows[k].value[LOCALS] == kMin)
		return;
	fx.f[fm1::FX_LOUD] = fm1::fxLoud(rows[k].value[LOCALS]);
	float *const p = work, *const q = work + kBlock;
	for (int32_t i = 0; i < n; i++)
		p[i] = (float)a[i];
	if (!one)
		for (int32_t i = 0; i < n; i++)
			q[i] = (float)b[i];
	float* const both[2] = {p, q};
	fm1::fxCompress(fx, both, one ? 1 : 2, n, work + 2 * kBlock);
	const Place& at = kitAt[rowKit[k]];
	const float volume = at.shared ? (float)at.volume * (1.f / 134217728.f) : 1.f;
	for (int32_t i = 0; i < n; i++) {
		outL[i] += (int32_t)(p[i] * volume);
		outR[i] += (int32_t)((one ? p : q)[i] * volume);
	}
}

/// Which core plays what this half: the dearest track or row goes where there's less to do, and so on down. Nothing of either
/// stays in a core between halves, so it may change every time. A row counts at its hits, a while after them too: two that
/// come together are then apart
extern "C" { int bribe_share = -1; } ///< console share: -1 so; else a bit for each track that's the second core's whatever, and 1024: every row is the first's, 2048: every other one (a test)
extern "C" { uint32_t bribe_share_worst; }
static void shareOut() {
	uint32_t load[2] = {0, 0};
	feed();
	for (int c = 0; c < 2; c++) {
		cores[c] = Core{0, 0, (int32_t)(kHalfTicks + kSpare * 8 / 10) - (int32_t)std::min(bribe_behind, kSpare), 0, 0, 0, 0, false, 0, 0};
		kitPass[c].rows = 0;
	}
	load[0] = (uint32_t)bribe_jack_state[3]; // (our own output, the first core's before anything else)
	cores[0].room -= bribe_jack_state[3];
	uint8_t* const owner = jackOwner[++jackHalf & 15];
	memset(owner, 0, sizeof jackOwner[0]);
	uint32_t used = 0;
	for (Bruno& track : tracks) {
		track.place = track.placeNext;
		track.monoOut = track.place & BRIBE_ONE_CHANNEL;
		if (hasSound(track)) {
			const int at = track.place & 15, whose = &track - tracks + 1;
			used |= (track.monoOut ? 1u : 3u) << at;
			owner[at] = (uint8_t)(whose | (track.monoOut ? kJackOnly : 0));
			if (!track.monoOut)
				owner[at + 1] = (uint8_t)(whose | kJackRight);
		}
	}
	for (int k = 0; k < kKits; k++) {
		if (kitAt[k].pair != kitNext[k].pair || kitAt[k].shared != kitNext[k].shared) // (as loud as it was, by another way: no ramp)
			for (int row = 0; row < rowsHere; row++)
				if (rowKit[row] == k)
					postReverbWas[row] = 0;
		kitAt[k] = kitNext[k];
	}
	for (int i = 1; i < kTracks + kRows; i++) // (nearly in order already)
		for (int j = i; j && cost[dearest[j]].dear > cost[dearest[j - 1]].dear; j--)
			std::swap(dearest[j], dearest[j - 1]);
	uint32_t kitsOf[2] = {}; // their channels, and the reverb send's
	// A kit with effects of its own is one piece of work: they come after all of its rows
	kitsPinned = 0;
	for (int k = 0; k < kKits; k++) {
		// (what comes for one that has none, or has no rows, is the second core's to take: the first reads the kits' ring only
		// when it has a row. It was whoever had the last kit there: with no row on the first, nobody took them)
		kitCore[k] = 1;
		if (!fxOn(kTracks + kRows + k))
			continue;
		uint32_t dear = kitFxCost[k].dear;
		bool any = false;
		for (int row = 0; row < rowsHere; row++)
			if (rowKit[row] == k && rows[row].loaded)
				dear += cost[kTracks + row].dear, any = true;
		const int core = !any || (bribe_share >= 0 ? !(bribe_share & 1024) : load[0] >= load[1]);
		kitCore[k] = (int8_t)core;
		kitsPinned |= 1u << k;
		load[core] += dear;
		cores[core].base += (int32_t)kitFxCost[k].dear;
	}
	for (const uint8_t item : dearest) {
		const uint32_t dear = cost[item].dear;
		if (item < kTracks) {
			Bruno& track = tracks[item];
			int core = kitClock && load[1] < load[0] && dear > kShareLeast;
			if (bribe_share >= 0)
				core = kitClock && (bribe_share >> item & 1);
			if (ahead.setups[item])
				core = 0;
			if (track.core != core)
				toCore(track, core);
			load[core] += dear;
			cores[core].base += (int32_t)(cost[item].steady + track.unheard);
			track.unheard = 0;
			cores[core].playing |= track.count() != 0;
			if (fxOn(item))
				kitsOf[core] |= 1u << BRIBE_SEND_CHANNEL;
			continue;
		}
		const int k = item - kTracks;
		if (k >= rowsHere)
			continue;
		Row& row = rows[k];
		int core = load[0] >= load[1] || dear <= kShareLeast;
		if (bribe_share >= 0)
			core = !(bribe_share & 1024) && !(bribe_share & 2048 && k & 1);
		const bool pinned = kitsPinned >> rowKit[k] & 1;
		if (pinned)
			core = kitCore[rowKit[k]];
		if (row.core != core)
			toCore(row, core);
		kitPass[core].rows |= 1u << k;
		if (!row.loaded)
			continue;
		load[core] += pinned ? 0 : dear;
		cores[core].rows += dear;
		cores[core].base += (int32_t)cost[item].steady;
		const Place& at = kitAt[rowKit[k]];
		kitsOf[core] |= 3u << 2 * at.pair | 1u << BRIBE_SEND_CHANNEL;
		if (!at.shared)
			owner[2 * at.pair] = (uint8_t)(kTracks + rowKit[k] + 1), owner[2 * at.pair + 1] = (uint8_t)(kTracks + rowKit[k] + 1) | kJackRight;
	}
	used |= kitsOf[0] | kitsOf[1];
	sharedChannels = (uint16_t)(kitsOf[0] & kitsOf[1]);
	channelsOf[0] = (uint16_t)kitsOf[0], channelsOf[1] = (uint16_t)kitsOf[1];
	sharedDone = false;
	bribe_used[kitBack] = (uint16_t)used;
}
/// A core that's filling up: the tails a track has past eight notes make way, one a half, or two, before anybody's note
/// has to. Sooner on one with many rows: a hit comes all at once
static void trim() {
	for (int c = 0; c < 2; c++) {
		const int32_t full = (int32_t)(kHalfTicks * (cores[c].rows > kHalfTicks / 10 ? 48 : 62) / 100);
		for (int n = cores[c].base > full + (int32_t)(kHalfTicks / 10) ? 2 : cores[c].base > full; n > 0; n--)
			if (Voice* const v = Bruno::tailHere(c, kPlaying); v && v->started)
				v->env[0].release(FAST_RELEASE);
	}
}
static uint32_t tracksTo; ///< How far both cores read the tracks' ring this half
/// A row past the sixteenth is about to come: its memory, and that of those before it. The synths' voices there move up, as
/// they are. If there's no room for all of them, idle ones go, then the ones furthest gone fade. False: not yet
static RARE bool roomFor(int count) {
	oscFrom = (uint8_t)oscsUnder(count); // (none of those for anybody from here on)
	int short_ = 0;
	for (Bruno& track : tracks) // BRIBERING's strings can't move: their notes there fade, then go
		for (int k = track.oneRun ? track.slotsHere - 1 : -1; k >= 0; k--)
			if (const int s = track.slotAt[k]; polyOscAt[s][0] < oscFrom) {
				if (polyVoices[s].used && roomWaits < 8) {
					polyVoices[s].env[0].release(FAST_RELEASE);
					short_ = 1;
				}
				else
					giveSlot(track, k);
			}
	if (short_) {
		roomWaits++;
		return false;
	}
	for (int o = 0; o < kOscs; o++)
		short_ += o < oscFrom ? oscOf[o] != 0 : oscOf[o] == 0 ? -1 : 0;
	while (short_ > 0) {
		Bruno* off = nullptr;
		int most = 0;
		for (Bruno& track : tracks)
			if (track.oscEach)
				if (const int idle = idleIn(track); idle > most)
					off = &track, most = idle;
		int k = 0;
		if (off)
			for (k = off->slotsHere - 1; polyVoices[off->slotAt[k]].used;)
				k--;
		else {
			if (roomWaits < 8) {
				roomWaits++;
				for (Bruno& track : tracks)
					if (track.oscEach)
						track.shed();
				return false;
			}
			for (Bruno& track : tracks) // (they've had 12 ms)
				if (track.oscEach && track.slotsHere > most)
					off = &track, most = track.slotsHere;
			if (!off)
				break;
			k = off->slotsHere - 1;
		}
		short_ -= off->oscEach;
		giveSlot(*off, k);
	}
	roomWaits = 0;
	int to = kOscs - 1;
	for (int s = 0; s < kSlots; s++) {
		if (!slotOf[s])
			continue;
		for (int u = 0; u < tracks[slotOf[s] - 1].oscEach; u++) {
			uint8_t& at = polyOscAt[s][u];
			if (at >= oscFrom)
				continue;
			while (oscOf[to])
				to--;
			memcpy(&polyOscs[to], &polyOscs[at], sizeof(Osc));
			oscOf[to] = oscOf[at], oscOf[at] = 0;
			at = (uint8_t)to;
		}
	}
	memset(&rows[rowsHere], 0, (size_t)(count - rowsHere) * sizeof(Row));
	for (int k = rowsHere; k < count; k++) {
		rows[k].reset();
		postReverbWas[k] = 0;
		toCore(rows[k], 1);
		cost[kTracks + k] = {};
	}
	rowsHere = (uint8_t)count;
	return true;
}
/// What's new in the kits' ring: a row that has no memory yet gets it before anybody reads that far. And with nothing new,
/// what the last rows had goes back to the synths once they're gone
static RARE void lookForRows() {
	while (kitSeen != kitTo) {
		const uint32_t length = kLength(kitSeen);
		if ((kring[kitSeen & (kRing - 1)] & 15) == BRIBE_SETUP && length > 5)
			if (const int row = kring[(kitSeen + 3) & (kRing - 1)]; row >= rowsHere && row < kRows && !roomFor(row + 1)) {
				kitTo = kitSeen; // (the kits wait here meanwhile)
				return;
			}
		kitSeen += length;
	}
	if (rowsHere == kOwnRows || kitPass[0].from != kitTo)
		return;
	int count = rowsHere;
	while (count > kOwnRows && !rows[count - 1].loaded && !rows[count - 1].leaving)
		count--;
	if (count < rowsHere) {
		memset(&rows[count], 0, (size_t)(rowsHere - count) * sizeof(Row));
		rowsHere = (uint8_t)count;
		oscFrom = (uint8_t)oscsUnder(count);
	}
	else if (rows[count - 1].leaving && rows[count - 1].voices[0].env[0].state < FAST_RELEASE)
		for (const Bruno& track : tracks)
			if (track.loaded && track.oscEach && !track.slotsHere) // (it has no voice at all, for a tail)
				rows[count - 1].voices[0].env[0].release(FAST_RELEASE);
}
/// The audio interrupt, before each half, both cores idle: what's come, our clock, and who does what
extern "C" void bribe_kit_start(uint32_t back) {
	const uint32_t at = ticksNow();
	kitBack = back & 1u;
	kitTo = kTo;
	tracksTo = ringTo;
	BARRIER();
	lookAhead(tracksTo);
	kitTime = sampleTime;
	kitDelay = clk.offset + clk.margin;
	kitClock = clk.set;
	bribe_mark[kitBack] = 0;
	if (const int32_t wait = (int32_t)(ahead.markAt - kitTime) + kitDelay; ahead.mark && (wait < BRIBE_HALF || wait >= 22050)) {
		bribe_mark[kitBack] = (uint32_t)std::clamp<int32_t>(wait, 0, BRIBE_HALF - 1) + 1;
		ahead.mark = false;
	}
	// (the rows' settings: the last in the ring counts, whichever core took it)
	auto &a = kitPass[0], &b = kitPass[1];
	if (a.generation || b.generation)
		kitGeneration = b.generation && (!a.generation || (int32_t)(b.generationAt - a.generationAt) > 0) ? b.generation : a.generation;
	a.generation = b.generation = 0;
	a.from = b.from, a.eventTime = b.eventTime;
	if (kitSeen != kitTo || rowsHere > kOwnRows)
		lookForRows();
	shareOut();
	trim();
	kitFirst = kitFirst + 1 < rowsHere ? kitFirst + 1 : 0;
	bribe_share_worst = std::max(bribe_share_worst, ticksNow() - at);
}
#ifdef TRIBE_PROF
#define TP(x) x
#else
#define TP(x)
#endif
constexpr uint32_t kTight = kHalfTicks * 95 / 100 + kSpare * 6 / 10; ///< From when the half was due
/// A core's kit rows through n frames
static __attribute__((noinline)) void playTracksRows(int c, uint32_t n, uint8_t* body) {
	static int32_t apart[2][2][kBlock];
	int32_t *const l = apart[c][0], *const r = apart[c][1];
	auto& pass = kitPass[c];
	KitCount& count = kitCount[c];
	count = {1, 0, 0, 0};
	// Where they go: the stream's own, or the second core's beside it
	const uint32_t mine = channelsOf[c];
	const uint32_t beside = c ? sharedChannels : 0u;
	const auto channel = [&](int k) __attribute__((always_inline)) { return beside >> k & 1 ? shared[k] : bribe_out[kitBack][k]; };
	int32_t* const outS = channel(BRIBE_SEND_CHANNEL);
	if (pass.tight) { // the last half only just made it: the hit that's rung the longest fades, before the sound breaks up
		pass.tight = false;
		Row* oldest = nullptr;
		for (int k = 0; k < rowsHere; k++)
			if (Row& row = rows[k]; (pass.rows >> k & 1) && row.loaded && row.voices[0].used && row.voices[0].env[0].state < FAST_RELEASE
			                        && (!oldest || row.struck < oldest->struck))
				oldest = &row;
		if (oldest) {
			cutKit = cutKit + 1;
			oldest->voices[0].env[0].release(FAST_RELEASE);
		}
	}
	// A row's hit is only its own business, as a track's voice's (Snd::at): the others render the block whole
	uint32_t rowFrom[kRows], took[kRows] = {}, fxTook[kKits] = {};
	uint32_t sounding = 0; // which kits made anything in this block
	const auto playRow = [&](int k, uint32_t from, uint32_t end) __attribute__((noinline)) { // some of its block into the kit
		Row& row = rows[k];
		const uint32_t frames = end - from;
		if (!frames)
			return;
		row.glide(frames);
		row.at = 0;
		if (row.leaving && !row.count()) { // its tails are over
			row.leaving = false;
			row.setup(body, 0);
			fxLeave(kTracks + k);
		}
		const int pair = 2 * kitAt[rowKit[k]].pair;
		if (!row.loaded || !(mine >> pair & 1)) // (one that's only just here: from the next half)
			return;
		Fx* const fx = fxOn(kTracks + k);
		int32_t *const outL = channel(pair) + from, *const outR = channel(pair + 1) + from;
		if (!row.count()) {
			if (fx && fx->compWas && fx->rests((int32_t)frames)) {
				for (uint32_t j = 0; j < frames; j++)
					l[j] = r[j] = 0;
				rowSqueeze(k, *fx, l, r, true, (int32_t)frames, outL, outR, outS + from, c);
			}
			return;
		}
		if (fx)
			fx->quiet = 0;
		sounding |= 1u << rowKit[k];
		KitSink sink;
		bool direct = rowSink(k, (int32_t)frames, outL, outR, outS + from, sink) && !fx;
#ifndef BRIBE_FM1
		direct = direct && !bribe_kit_tap;
#endif
		if (!direct || !row.goesDirect()) // (a voice going straight into the kit leaves l and r alone)
			for (uint32_t j = 0; j < frames; j++)
				l[j] = r[j] = 0;
		count.blocks++;
		TP(const uint32_t soundAt = bribe_ticks());
		row.renderSound(l, r, (int32_t)frames, direct ? &sink : nullptr);
		TP(tribe_prof_sound[0] += bribe_ticks() - soundAt);
		TP(tribe_prof_sound[1]++);
		if (direct && (sink.used || row.goesDirect())) { // (it went straight into the kit, or made nothing)
			postReverbWas[k] = rowVolume(k);
			return;
		}
		TP(const uint32_t mixAt = bribe_ticks());
#ifndef BRIBE_FM1
		if (bribe_kit_tap) // (harness/fm1voice: the rows' voices before their levels)
			for (uint32_t j = 0; j < frames; j++)
				bribe_kit_tap[2 * (from + j)] += l[j], bribe_kit_tap[2 * (from + j) + 1] += r[j];
#endif
		if (fx) {
			uint32_t apart = 0; // whether the sides are the same
			for (uint32_t j = 0; j < frames; j++)
				apart |= (uint32_t)(l[j] ^ r[j]);
			fxRun(*fx, fm1::FXS_CRUSH | fm1::FXS_EQ, l, apart ? r : nullptr, (int32_t)frames, nullptr, c);
			if (!apart)
				for (uint32_t j = 0; j < frames; j++)
					r[j] = l[j];
			if (fx->on(fm1::FXF_COMP)) {
				rowSqueeze(k, *fx, l, r, !apart, (int32_t)frames, outL, outR, outS + from, c);
				return;
			}
			fx->compWas = 0;
		}
		rowMix(k, l, r, (int32_t)frames, outL, outR, outS + from);
		TP(tribe_prof_mix += bribe_ticks() - mixAt);
	};
	TP(uint32_t loopAt = bribe_ticks());
	for (uint32_t done = 0; done < n;) {
		uint32_t until = std::min<uint32_t>(n - done, kBlock);
		for (uint32_t& from : rowFrom)
			from = 0;
		while (pass.from != kitTo) {
			const uint32_t at = pass.from, length = kLength(at);
			const uint8_t type = kring[at & (kRing - 1)];
			if (type == BRIBE_TIME) {
				kCopy(body, at + 1, 5);
				pass.eventTime = Bruno::get32(body);
				pass.from = at + length;
				continue;
			}
			const int32_t wait = kitClock ? (int32_t)(pass.eventTime - kitTime - done) + kitDelay : 0;
			const bool note = (type & 15) >= BRIBE_NOTE_ON && (type & 15) <= BRIBE_ALL_OFF;
			if (wait >= (int32_t)until && wait < 22050)
				break;
			uint32_t in = 0; // how far into the block
			if (note && wait >= 16 && wait < 22050) {
				in = (uint32_t)wait & ~15u;
				if (asDeluge) {
					until = in;
					break;
				}
			}
			TP(const uint32_t eventAt = bribe_ticks());
			if ((type & 15) == BRIBE_SETUP) {
				kCopy(body, at + 3, length - 3);
				rowSetup(body, (int32_t)length - 3, c, at);
			}
			else if (type == (BRIBE_OF_ROW | BRIBE_PLACE)) { // 64 + a kit: its pair, 16 more if it's shared, and then its volume
				kCopy(body, at + 1, length - 1);
				if (const uint32_t kit = body[0] - 64u; kit < (uint32_t)kKits && (body[1] & 15) < 5)
					kitNext[kit] = {(uint8_t)(body[1] & 15), (body[1] & 16) != 0, (int32_t)Bruno::get32(body + 2)};
			}
			else if (type == (BRIBE_OF_ROW | BRIBE_FX)) { // (each is one core's to change: the one that plays it)
				kCopy(body, at + 1, length - 1);
				if (const uint32_t kit = body[0] - 64u; kit < (uint32_t)kKits) {
					if (kitCore[kit] == c)
						fxSet(kTracks + kRows + (int)kit, body + 1, done);
				}
				else if (body[0] < rowsHere && (pass.rows >> body[0] & 1))
					fxSet(kTracks + body[0], body + 1, done);
			}
			else {
				kCopy(body, at + 1, length - 1);
				for (int k = 0; k < rowsHere; k++) {
					if (!(pass.rows >> k & 1) || !meant(body[0], k))
						continue;
					if (note && wait < -16 && wait > -22050)
						kitLate++;
					Row& row = rows[k];
					const uint32_t began = ticksNow();
					if (in > rowFrom[k] && (type & 15) != BRIBE_NOTE_OFF) { // (one let go: its envelopes turn there, in one piece)
						const uint32_t from = rowFrom[k];
						rowFrom[k] = in;
						playRow(k, done + from, done + in);
					}
					row.at = in > rowFrom[k] ? (int32_t)(in - rowFrom[k]) : 0;
					row.eventTime = pass.eventTime;
					row.run(type & 15, body + 1);
					took[k] += ticksNow() - began;
				}
			}
#ifdef TRIBE_PROF
			{
				const uint32_t d = bribe_ticks() - eventAt;
				const int kind = (type & 15) == BRIBE_NOTE_ON ? 0 : (type & 15) == BRIBE_NOTE_OFF ? 1 : 2;
				tribe_prof_event[kind][0] += d, tribe_prof_event[kind][1]++;
				if (d > tribe_prof_event[kind][2])
					tribe_prof_event[kind][2] = d;
			}
#endif
			pass.from = at + length;
		}
		TP(const uint32_t rowsAt = bribe_ticks());
		TP(tribe_prof_loop[0] += rowsAt - loopAt);
		for (int i = 0; i < rowsHere; i++) {
			const int k = kitFirst + i < rowsHere ? kitFirst + i : kitFirst + i - rowsHere;
			if (!(pass.rows >> k & 1) || !(rows[k].loaded || rows[k].leaving))
				continue;
			const uint32_t began = ticksNow();
			playRow(k, done + rowFrom[k], done + until);
			took[k] += ticksNow() - began;
		}
		TP(loopAt = bribe_ticks());
		TP(tribe_prof_loop[1] += loopAt - rowsAt);
		for (uint32_t left = kitsPinned; left; left &= left - 1) { // the whole kit's
			const int kit = __builtin_ctz(left);
			Fx* const fx = kitCore[kit] == c ? fxOn(kTracks + kRows + kit) : nullptr;
			if (!fx || !(sounding >> kit & 1 ? (fx->quiet = 0, true) : fx->rests((int32_t)until)))
				continue;
			const uint32_t began = ticksNow();
			const int pair = 2 * kitAt[kit].pair;
			const uint32_t own = fx->w[fm1::FX_OWN];
			if (sounding >> kit & 1 && !(own & fm1::FXS_EQ))
				fxAlong(*fx, own, channel(pair) + done, channel(pair + 1) + done, (int32_t)until, c);
			if (own)
				fxRun(*fx, own, channel(pair) + done, channel(pair + 1) + done, (int32_t)until, outS + done, c);
			fxTook[kit] += ticksNow() - began;
		}
		sounding = 0;
		done += until;
	}
	for (int k = 0; k < rowsHere; k++)
		if (pass.rows >> k & 1)
			cost[kTracks + k].took(took[k], 0, 1024);
	for (uint32_t left = kitsPinned; left; left &= left - 1)
		if (const int kit = __builtin_ctz(left); kitCore[kit] == c) {
			uint32_t& dear = kitFxCost[kit].dear;
			dear = fxTook[kit] > dear ? dear + (fxTook[kit] - dear) / 2 : dear - (dear - fxTook[kit] + 1023) / 1024;
		}
}
static int32_t* sendOf(int core) {
	if (!(channelsOf[core] >> BRIBE_SEND_CHANNEL & 1))
		return nullptr; // (its effects are only just here: from the next half)
	return core && (sharedChannels >> BRIBE_SEND_CHANNEL & 1) ? shared[BRIBE_SEND_CHANNEL] : bribe_out[kitBack][BRIBE_SEND_CHANNEL];
}
/// What the second core made of the kits both have rows of, into the stream's own channels: the first core, once both are done
extern "C" void bribe_kit_sum(void) {
	if (!sharedDone)
		return;
	sharedDone = false;
	for (int k = 0; k < BRIBE_CHANNELS; k++)
		if (sharedChannels >> k & 1) {
			int32_t* const to = bribe_out[kitBack][k];
			for (int i = 0; i < BRIBE_HALF; i++)
				to[i] += shared[k][i];
		}
}
/// A core's part of a half: its kit rows, then its tracks
static INLINE void corePart(int c, uint32_t n) {
	static uint8_t bodies[2][BRIBE_SETUP_MOST + 4];
	for (int k = 0; k < BRIBE_CHANNELS; k++)
		if (channelsOf[c] >> k & 1) {
			int32_t* const to = c && (sharedChannels >> k & 1) ? shared[k] : bribe_out[kitBack][k];
			for (uint32_t i = 0; i < n; i++)
				to[i] = 0;
		}
	if (c || kitPass[0].rows)
		playTracksRows(c, n, bodies[c]);
	for (uint32_t t = 0; t < kTracks; t++)
		if (tracks[t].core == c)
			trackHalf(t, tracksTo, kitTime, kitDelay, n, bodies[c]);
	if (c) { // (the tracks' reverb sends are in there too)
		BARRIER();
		sharedDone = sharedChannels != 0;
	}
}
/// The second core's part of a half (n: 64 frames)
extern "C" void bribe_kit_job(uint32_t n) {
	const uint32_t at = ticksNow();
	corePart(1, n);
	const uint32_t spent = ticksNow() - at;
	kitPass[1].tight = spent + bribe_behind > kTight;
	if (spent > bribe_kit_worst[0]) {
		const uint32_t w[5] = {spent, kitCount[1].starts, kitCount[1].prepared, (uint32_t)bribe_kit_voices(), kitCount[1].blocks};
		std::copy(w, w + 5, bribe_kit_worst);
	}
}
/// After the first core's part: how far both have read, the clock and the counts. Whether a track is here to play
static RARE bool halfDone(uint32_t began, uint32_t n) {
	BARRIER();
	uint32_t least = passes[0].from; // (the other core's may be moving on just now: this is where they were, at the most)
	for (const auto& pass : passes) {
		const uint32_t from = *(const volatile uint32_t*)&pass.from;
		least = (int32_t)(from - least) < 0 ? from : least;
	}
	ringFrom = least;
	kFrom = *(const volatile uint32_t*)&kitPass[1].from;
	clockAdvance(n);
	const uint32_t took = ticksNow() - began;
	kitPass[0].tight = took + bribe_behind > kTight;
#ifdef SYN_PROF
	if (took > bribe_syn_worst[0])
		std::copy(synNow, synNow + 20, bribe_syn_prof);
	std::fill(synNow, synNow + 20, 0u);
#endif
	const uint32_t voices = (uint32_t)bribe_voices();
	if (took > bribe_syn_worst[0]) {
		const uint32_t w[6] = {took, cores[0].events, cores[0].starts, cores[0].blocks, kitCount[0].blocks, voices};
		std::copy(w, w + 6, bribe_syn_worst);
	}
	mostVoices = std::max<uint32_t>(mostVoices, voices);
#if defined(BRIBE_FM1) && BRIBE_PROFILE
	mostHalf = std::max(mostHalf, took);
#endif
	bool any = false;
	for (Bruno& track : tracks)
		any |= hasSound(track);
	return any;
}
/// The first core's. Returns whether a track is here to play. (outL, outR: the first track's place, for the harness)
extern "C" int bribe_render(int32_t* outL, int32_t* outR, uint32_t n) {
	const uint32_t began = ticksNow();
	corePart(0, n);
	bribe_kit_sum(); // (the other core not that far yet: before the next half)
#ifndef BRIBE_FM1
	const int place = tracks[0].place & 15;
	std::copy(bribe_out[kitBack][place], bribe_out[kitBack][place] + n, outL);
	std::copy(bribe_out[kitBack][tracks[0].monoOut ? place : place + 1], bribe_out[kitBack][tracks[0].monoOut ? place : place + 1] + n, outR);
#endif
	return halfDone(began, n);
}
extern "C" uint32_t bribe_cut(void) { return cutSynth + cutKit; }
extern "C" uint32_t bribe_cut_kit(void) { return cutKit; }
extern "C" uint32_t bribe_kit_generation(void) {
	for (int k = 0; k < rowsHere; k++)
		if (rows[k].loaded)
			return kitGeneration;
	return 0;
}
extern "C" int bribe_kit_voices(void) {
	int n = 0;
	for (int k = 0; k < rowsHere; k++)
		n += rows[k].count();
	return n;
}
extern "C" uint32_t bribe_kit_late(void) { return kitLate; }

#ifdef BRIBE_FM1
/// console clk: the best time of n calls (ticks of the 24 MHz), 0 nothing, 1 exp2f, 2 expf, 3 powf, 4 a soft double divide
extern "C" uint32_t bribe_maths(int which, uint32_t n) {
	uint32_t best = ~0u;
	volatile float out;
	volatile int32_t in = 67108864 + 12345678;
	for (int go = 0; go < 20; go++) {
		const uint32_t t = bribe_ticks();
		float x = 0.1f;
		for (uint32_t i = 0; i < n; i++, x += 0.013f)
			out = which == 1 ? exp2f(x) : which == 2 ? expf(0.69314718f * x) : which == 3 ? powf(3.7f, x) : which == 4 ? (float)(int32_t)(72057594037927936.0 / (double)(in + (int32_t)i)) : x;
		best = std::min(best, bribe_ticks() - t);
	}
	(void)out;
	return best;
}
#endif

#ifdef BRIBE_FM1
extern "C" { extern const uint32_t bribe_sizes[3]; const uint32_t bribe_sizes[3] = {sizeof(fm1::Fx), sizeof(KitFx), sizeof(Filters)}; }
#endif
