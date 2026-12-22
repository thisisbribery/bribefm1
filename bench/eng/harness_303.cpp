// 303 harness: compiles the firmware's real dsp/tb303/open303.{h,cpp} on the Mac and plays the BENCH3 acid line
// through it, the way Sound::renderTb303 does (knobs -> Controls every buffer, then render into a q31 buffer).
//
//   render <outdir> [case]        writes <outdir>/<case>.i32 (raw int32 q31, mono, 44.1 kHz)
//   render --time [reps] [case]   prints ns per output sample (min of reps) for each case
//
// Buffer sizes vary like the Deluge's render windows (12..128, multiples of 4, cut at note events).
#include "dsp/tb303/open303.h"
#if 0
#include "processing/engines/cpu_meter.h"
#define HAVE_VARIANT 1
#endif
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace deluge::dsp::tb303;

namespace {

// ---- Sound::renderTb303's knob mapping (sound.cpp / sound.h, v1.62) ----
constexpr float kTb303CutoffMin = 314.f;
constexpr float kTb303CutoffMax = 2394.f;
constexpr float kTb303DecayNote = 115.f;
constexpr float kTb303DecayLeftMin = 0.03f;
constexpr float kTb303DecayLeftMax = 0.96f;
constexpr float kTb303SlideMin = 10.f;
constexpr float kTb303SlideMax = 300.f;
constexpr float kTb303AmpDecayMin = 60.f;
constexpr float kTb303AmpDecayMid = 1230.f;
constexpr float kTb303FishCutoffMin = 100.f;
constexpr float kTb303FishCutoffMax = 5000.f;

int32_t knobValue(double position) { // make_songs.py k303 / tb303KnobValue
	return (int32_t)std::clamp<double>(position * 4294967296.0 - 2147483648.0, -2147483648.0, 2147483647.0);
}
float tb303Knob(int32_t v) {
	return ((float)v + 2147483648.f) * (1.f / 4294967296.f);
}
float tb303ExpKnob(float position, float min, float max) {
	return min * std::pow(max / min, position);
}
float tb303Decay(float position) {
	return -kTb303DecayNote / std::log(kTb303DecayLeftMin + (kTb303DecayLeftMax - kTb303DecayLeftMin) * position);
}
double expPos(double v, double lo, double hi) {
	return std::log(v / lo) / std::log(hi / lo);
}

struct Patch {
	const char* name;
	// knob positions as the param values (q31)
	int32_t cutoff, reso, envMod, decay, accent, wave, slide, drive, ampDecay;
	int32_t accDecay = 0, softAttack = INT32_MIN, tracking = 0, filterFm = 0;
	FilterMode filter = FilterMode::DIRT;
	Muffler muffler = Muffler::OFF;
	SweepSpeed sweep = SweepSpeed::NORMAL;
	bool accentSweep = true, hiReso = false, fish = false;
	int32_t oversampling = 2;
	int32_t transpose = 0;
	bool longNotes = false;  // whole-step notes, all slid (self-oscillation case)
	bool cutoffSweep = false; // cutoff knob moving every buffer
	bool driveToggle = false; // drive flips between 0 and 0.2 every 7 buffers (plain and general loops take turns)
};

Controls toControls(Patch const& p, int32_t cutoffValue) {
	Controls c;
	const float cutoffKnob = tb303Knob(cutoffValue);
	c.cutoff = p.fish ? tb303ExpKnob(cutoffKnob, kTb303FishCutoffMin, kTb303FishCutoffMax)
	                  : tb303ExpKnob(cutoffKnob, kTb303CutoffMin, kTb303CutoffMax);
	c.resonance = 100.f * tb303Knob(p.reso);
	c.envMod = 100.f * tb303Knob(p.envMod);
	c.decay = tb303Decay(tb303Knob(p.decay));
	c.accent = 100.f * tb303Knob(p.accent);
	c.waveform = tb303Knob(p.wave);
	c.slideTime = tb303ExpKnob(tb303Knob(p.slide), kTb303SlideMin, kTb303SlideMax);
	c.drive = tb303Knob(p.drive);
	const float ampDecay = tb303Knob(p.ampDecay);
	c.ampDecay = kTb303AmpDecayMin * std::pow(kTb303AmpDecayMid / kTb303AmpDecayMin, 2.f * ampDecay);
	c.ampSustain = (ampDecay >= 0.98f) ? 1.f : 0.f;
	c.filterMode = p.filter;
	c.accentDecay = std::clamp(0.5f * c.decay * std::exp2(6.f * (tb303Knob(p.accDecay) - 0.5f)), 10.f, 3000.f);
	const float softAttack = tb303Knob(p.softAttack);
	c.softAttack = (softAttack > 0.f) ? 0.3f * std::exp2(6.6438562f * softAttack) : 0.f;
	const float tracking = 2.f * tb303Knob(p.tracking) - 1.f;
	c.tracking = (tracking > 0.f) ? 1.5f * tracking : tracking;
	const float fm = 2.f * tb303Knob(p.filterFm) - 1.f;
	c.filterFm = 8.f * fm * std::abs(fm);
	c.muffler = p.muffler;
	c.sweepSpeed = p.sweep;
	c.accentSweep = p.accentSweep;
	c.hiResonance = p.hiReso;
	c.fishRange = p.fish;
	c.oversampling = p.oversampling;
	return c;
}

// make_songs.py tb303_sound(): the BENCH3 patch
Patch bench(const char* name) {
	Patch p{};
	p.name = name;
	p.cutoff = knobValue(expPos(420.0, 314.0, 2394.0));
	p.reso = knobValue(0.7);
	p.envMod = knobValue(0.55);
	p.decay = knobValue((std::exp(-115.0 / 400.0) - 0.03) / (0.96 - 0.03));
	p.accent = knobValue(0.6);
	p.wave = knobValue(0.0);
	p.slide = knobValue(expPos(60.0, 10.0, 300.0));
	p.drive = knobValue(0.0);
	p.ampDecay = knobValue(0.5);
	return p;
}

std::vector<Patch> cases() {
	std::vector<Patch> v;
	v.push_back(bench("bench2x"));
	{ Patch p = bench("bench1x"); p.oversampling = 1; v.push_back(p); }
	{ Patch p = bench("classic2x"); p.filter = FilterMode::CLASSIC; v.push_back(p); }
	{ Patch p = bench("classic1x"); p.filter = FilterMode::CLASSIC; p.oversampling = 1; v.push_back(p); }
	{ Patch p = bench("lp18_2x"); p.filter = FilterMode::LP18; v.push_back(p); }
	{ Patch p = bench("lp18_1x"); p.filter = FilterMode::LP18; p.oversampling = 1; v.push_back(p); }
	// make_songs.py shik=True: clipper SOFT, SHIK range, accent decay, soft attack, tracking centre, filter FM
	auto shik = [](const char* n) {
		Patch p = bench(n);
		p.muffler = Muffler::SOFT;
		p.fish = true;
		p.accDecay = knobValue(0.4);
		p.softAttack = knobValue(0.3);
		p.tracking = knobValue(0.5);
		p.filterFm = knobValue(0.3);
		return p;
	};
	v.push_back(shik("shik2x"));
	{ Patch p = shik("shik1x"); p.oversampling = 1; v.push_back(p); }
	// self-oscillating: hi reso, full resonance, long slid notes, low env mod
	for (FilterMode f : {FilterMode::DIRT, FilterMode::CLASSIC, FilterMode::LP18}) {
		static const char* names[] = {"selfosc_classic", "selfosc_lp18", "selfosc_dirt"};
		Patch p = bench(names[(int)f]);
		p.filter = f;
		p.reso = knobValue(1.0);
		p.hiReso = true;
		p.envMod = knobValue(0.1);
		p.cutoff = knobValue(0.6);
		p.longNotes = true;
		v.push_back(p);
	}
	{ Patch p = bench("drive2x"); p.drive = knobValue(0.7); v.push_back(p); }
	{ Patch p = bench("drive1x"); p.drive = knobValue(0.7); p.oversampling = 1; v.push_back(p); }
	{ // the other paths: square/saw blend, hard clipper, tracking, FAST sweep, cutoff moving, transposed up
		Patch p = bench("mix_hard_fast");
		p.wave = knobValue(0.5);
		p.muffler = Muffler::HARD;
		p.tracking = knobValue(0.8);
		p.sweep = SweepSpeed::FAST;
		p.cutoffSweep = true;
		p.transpose = 12;
		v.push_back(p);
	}
	{
		Patch p = bench("square_slow_classic");
		p.wave = knobValue(1.0);
		p.filter = FilterMode::CLASSIC;
		p.sweep = SweepSpeed::SLOW;
		p.tracking = knobValue(0.2);
		p.filterFm = knobValue(0.8);
		p.accentSweep = true;
		v.push_back(p);
	}
	{
		Patch p = bench("nosweep_lp18_1x");
		p.filter = FilterMode::LP18;
		p.accentSweep = false;
		p.oversampling = 1;
		p.drive = knobValue(0.3);
		p.ampDecay = knobValue(1.0);
		v.push_back(p);
	}
	{
		Patch p = bench("square_plain_lp18");
		p.wave = knobValue(1.0);
		p.filter = FilterMode::LP18;
		v.push_back(p);
	}
	{
		Patch p = bench("sustain_fast_dirt1x");
		p.ampDecay = knobValue(1.0);
		p.sweep = SweepSpeed::FAST;
		p.oversampling = 1;
		p.tracking = knobValue(0.9);
		v.push_back(p);
	}
	{
		Patch p = bench("toggle_drive_dirt");
		p.driveToggle = true;
		p.cutoffSweep = true;
		v.push_back(p);
	}
	return v;
}

// make_songs.py ACID: (note, accent, slide) or none, 120 BPM, STEP = 88200 / 16
struct Step {
	int note, accent, slide;
};
const Step kAcid[16] = {{36, 1, 0}, {36, 0, 0}, {48, 0, 1}, {46, 0, 0}, {36, 1, 0}, {-1, 0, 0}, {39, 0, 1}, {41, 0, 0},
                        {36, 0, 0}, {43, 1, 1}, {41, 0, 0}, {36, 0, 0}, {48, 1, 0}, {-1, 0, 0}, {34, 0, 1}, {36, 0, 0}};
constexpr int32_t kStep = 88200 / 16;

struct Event {
	int64_t time;
	bool on;
	int note, velocity;
};

std::vector<Event> events(Patch const& p, int64_t length) {
	std::vector<Event> ev;
	for (int64_t s = 0;; s++) {
		int64_t t = s * kStep;
		if (t >= length) {
			break;
		}
		Step st = kAcid[s % 16];
		if (st.note < 0) {
			continue;
		}
		int note = st.note + p.transpose;
		int64_t len = (st.slide || p.longNotes) ? kStep + 16 : kStep / 2; // slid notes overlap the next one
		ev.push_back({t, true, note, st.accent ? 110 : 80});
		ev.push_back({t + len, false, note, 0});
	}
	std::stable_sort(ev.begin(), ev.end(), [](Event const& a, Event const& b) { return a.time < b.time; });
	return ev;
}

struct Rng {
	uint32_t s = 12345;
	uint32_t next() { return s = s * 1664525u + 1013904223u; }
};

// The bench's code-path switch (cpu_meter::variant), from the environment: VAR=<bits> on from the start, and with
// VARTOGGLE=<n> on and off every n buffers instead (switching mid-note). Only builds of a source that has the switch.
uint32_t gVarBits = 0;
int32_t gVarToggle = 0;
void setVariant(int64_t bufIndex) {
#ifdef HAVE_VARIANT
	deluge::cpu_meter::variant = (gVarToggle > 0 && (bufIndex / gVarToggle) % 2 == 0) ? 0 : gVarBits;
#endif
}

// Plays the case. out (if not null) gets every output sample.
void play(Patch const& p, int64_t length, std::vector<int32_t>* out) {
	static Open303 synth; // reused: the constructor is cheap but keep it like the firmware (one per sound)
	synth = Open303();
	wavetables::ensureBuilt();
	auto ev = events(p, length);
	size_t e = 0;
	Rng rng;
	std::vector<int32_t> buf(128);
	if (out) {
		out->clear();
		out->reserve(length);
	}
	int64_t t = 0;
	int64_t bufIndex = 0;
	while (t < length) {
		while (e < ev.size() && ev[e].time <= t) {
			if (ev[e].on) {
				synth.noteOn(ev[e].note, ev[e].velocity);
			}
			else {
				synth.noteOff(ev[e].note);
			}
			e++;
		}
		int32_t n = 12 + 4 * (int32_t)(rng.next() >> 27); // 12 .. 136
		n = std::min(n, 128);
		if (e < ev.size()) {
			n = (int32_t)std::min<int64_t>(n, ev[e].time - t);
		}
		n = (int32_t)std::min<int64_t>(n, length - t);
		int32_t cutoff = p.cutoff;
		if (p.cutoffSweep) {
			double ph = 0.5 + 0.45 * std::sin((double)t * 2.0 * 3.141592653589793 / 88200.0);
			cutoff = knobValue(ph);
		}
		Patch q = p;
		if (p.driveToggle && (bufIndex / 7) % 2) {
			q.drive = knobValue(0.2);
		}
		setVariant(bufIndex);
		synth.setControls(toControls(q, cutoff));
		synth.setPitchOffset(0.f);
		std::fill(buf.begin(), buf.begin() + n, 0);
		synth.render(std::span<int32_t>(buf.data(), n), 4194304.f);
		if (out) {
			out->insert(out->end(), buf.begin(), buf.begin() + n);
		}
		t += n;
		bufIndex++;
	}
}

} // namespace

int main(int argc, char** argv) {
	if (argc < 2) {
		fprintf(stderr, "usage: render <outdir> [case] | render --time [reps] [case]\n");
		return 1;
	}
	auto all = cases();
	if (const char* v = getenv("VAR")) {
		gVarBits = (uint32_t)strtoul(v, nullptr, 0);
	}
	if (const char* v = getenv("VARTOGGLE")) {
		gVarToggle = atoi(v);
	}
	if (!strcmp(argv[1], "--time")) {
		int reps = argc > 2 ? atoi(argv[2]) : 7;
		const char* only = argc > 3 ? argv[3] : nullptr;
		const int64_t length = 88200 * 8; // 16 s
		for (auto& p : all) {
			if (only && strcmp(only, p.name)) {
				continue;
			}
			double best = 1e30;
			for (int r = 0; r < reps; r++) {
				auto t0 = std::chrono::steady_clock::now();
				play(p, length, nullptr);
				auto t1 = std::chrono::steady_clock::now();
				best = std::min(best, std::chrono::duration<double, std::nano>(t1 - t0).count() / (double)length);
			}
			printf("%-22s %7.2f ns/sample\n", p.name, best);
		}
		return 0;
	}
	const char* only = argc > 2 ? argv[2] : nullptr;
	const int64_t length = 88200 * 4 + 44100; // 2 loops of the 1-bar line + tail
	for (auto& p : all) {
		if (only && strcmp(only, p.name)) {
			continue;
		}
		std::vector<int32_t> out;
		play(p, length, &out);
		std::string path = std::string(argv[1]) + "/" + p.name + ".i32";
		FILE* f = fopen(path.c_str(), "wb");
		fwrite(out.data(), 4, out.size(), f);
		fclose(f);
	}
	return 0;
}
