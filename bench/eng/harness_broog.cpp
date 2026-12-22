#include <cstdlib>
// b-poly harness: BRUNO106 / BROPHET / BROOG, engine (drum_synth::Voice::render, the q31 conversion included) then
// the engine's own LPF (doFilter, mono), as voice.cpp runs them, from real presets.
// usage: harness render <outdir>      -> one float32 raw per case + cases.txt
//        harness time                 -> ns per voice-sample, engine / filter / total, per case
// Cutoff law is approximate (30 Hz * 2^(9.5 k), k the knob 0..1) with an envelope-like sweep of +1.5 oct decaying
// over ~0.4 s, so the ramps are exercised; resonance and drive as the ladders take them (linear params).
#include "dsp/drum_synth/broog.h"
#include "dsp/drum_synth/drum_synth.h"
#include "dsp/filter/broog.h"
#include "dsp/filter/brophet.h"
#include "dsp/filter/bruno106.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace deluge::dsp;
using drum_synth::DrumControls;
using drum_synth::Patch;

static const std::string kPresetRoot = std::string(getenv("HOME")) + "/research/bribeluge/public/presets/SYNTHS/";

static std::string readFile(const std::string& p) {
	std::ifstream f(p);
	std::stringstream ss;
	ss << f.rdbuf();
	return ss.str();
}
static std::string attr(const std::string& s, const std::string& name, size_t from = 0) {
	const std::string key = "\n" + std::string("\t");
	size_t pos = from;
	while (true) {
		pos = s.find(name + "=\"", pos);
		if (pos == std::string::npos) return "";
		const char c = pos > 0 ? s[pos - 1] : ' ';
		if (c == ' ' || c == '\t' || c == '\n') break;
		pos++;
	}
	pos += name.size() + 2;
	return s.substr(pos, s.find('"', pos) - pos);
}
static int32_t hex32(const std::string& h) {
	return h.empty() ? 0 : static_cast<int32_t>(strtoul(h.c_str(), nullptr, 16));
}

struct Preset {
	Patch patch;
	DrumControls controls;
	int32_t lpfFreq, lpfRes, lpfMorph;
};

static Preset loadPreset(const std::string& rel) {
	const std::string s = readFile(kPresetRoot + rel);
	if (s.empty()) {
		fprintf(stderr, "no preset %s\n", rel.c_str());
		exit(1);
	}
	Preset p{};
	const std::string hex = attr(s, "drumSynth");
	auto& b = p.patch.bytes();
	std::fill(b.begin(), b.end(), 0);
	int32_t len = 0;
	for (size_t i = 0; i + 1 < hex.size() && len < (int32_t)b.size(); i += 2) {
		b[len++] = static_cast<uint8_t>(strtoul(hex.substr(i, 2).c_str(), nullptr, 16));
	}
	p.patch.clampAll();
	p.patch.loadedBytes(len);
	const size_t dp = s.find("<defaultParams");
	static const char* kSlots[DrumControls::NUM_SLOTS] = {
	    "modulator1Amount", "modulator2Amount", "modulator1Feedback", "modulator2Feedback",
	    "carrier1Feedback", "carrier2Feedback", "mod1PitchAdjust",    "mod2PitchAdjust",
	    "oscAPulseWidth",   "oscAWavetablePosition", "oscBWavetablePosition", "oscASampleStartOffset", "oscBPulseWidth", "oscBSampleStartOffset"};
	for (int i = 0; i < DrumControls::NUM_SLOTS; i++) {
		p.controls.values[i] = hex32(attr(s, kSlots[i], dp));
	}
	if (p.patch.savedBeforeSwitchParams()) drum_synth::clearSwitchSlots(p.controls, p.patch.engine()); // as Sound does on load
	p.lpfFreq = hex32(attr(s, "lpfFrequency", dp));
	p.lpfRes = hex32(attr(s, "lpfResonance", dp));
	p.lpfMorph = hex32(attr(s, "lpfMorph", dp));
	return p;
}

// instantTan as the firmware's (stub/functions_stub.cpp); invert it for a cutoff
static int32_t freqParamFor(double hz) {
	const double target = std::tan(M_PI * std::min(hz, 21000.0) / 44100.0) * 268435456.0;
	int32_t lo = 0, hi = 1 << 26;
	while (hi - lo > 1) {
		const int32_t mid = lo + (hi - lo) / 2;
		if (instantTan(lshiftAndSaturate<5>(mid)) < target) lo = mid;
		else hi = mid;
	}
	return hi;
}
static double knob01(int32_t v) { return (static_cast<double>(v) + 2147483648.0) / 4294967296.0; }

enum class Kind { BRUNO, BROPHET, BROOG };

struct Case {
	const char* name;
	const char* preset;
	Kind kind;
	double hz;
	double resKnob = -1;   // override 0..1
	double cutHz = -1;     // override
	double morphKnob = -1; // override 0..1
	int patchSet[4][2] = {{-1, 0}, {-1, 0}, {-1, 0}, {-1, 0}};
	int ctlSet[4][2] = {{-1, 0}, {-1, 0}, {-1, 0}, {-1, 0}};
};

struct Filters {
	filter::Bruno106Filter bruno;
	filter::BrophetFilter brophet;
	filter::BroogFilter broog;
};

struct Timing {
	double engineNs = 0, filterNs = 0;
	long samples = 0;
};

static constexpr int kBuf = 128;
// Block sizes as the Deluge's render windows vary (cut at ticks, capped at 128), so the tails get exercised
static constexpr int kSizes[] = {128, 36, 100, 64, 7, 128, 93, 1, 128, 66};

// Render one voice of a case for nSamples; out may be null (timing)
static void runCase(const Case& c, int nSamples, std::vector<float>* out, Timing* t, int voiceIndex = 0) {
	Preset p = loadPreset(c.preset);
	for (auto& ps : c.patchSet)
		if (ps[0] >= 0) p.patch.set(static_cast<Patch::Param>(ps[0]), ps[1]);
	for (auto& cs : c.ctlSet)
		if (cs[0] >= 0) p.controls.values[cs[0]] = DrumControls::fromValue(cs[1]);
	const double k = knob01(p.lpfFreq);
	const double baseCut = c.cutHz > 0 ? c.cutHz : 30.0 * std::pow(2.0, 9.5 * k);
	const int32_t res = c.resKnob >= 0 ? static_cast<int32_t>(c.resKnob * 536870912.0)
	                                   : static_cast<int32_t>(knob01(p.lpfRes) * 536870912.0);
	const int32_t morphQ28 = c.morphKnob >= 0 ? static_cast<int32_t>(c.morphKnob * 268435455.0)
	                                          : static_cast<int32_t>(knob01(p.lpfMorph) * 268435455.0);

	static Filters f; // big-ish; reset per case
	f.bruno.reset();
	f.brophet.reset();
	f.broog.reset();
	drum_synth::Voice v{};
	v.trigger(p.patch);
	const uint32_t inc = static_cast<uint32_t>(c.hz * std::pow(2.0, voiceIndex * 4.0 / 12.0) / 44100.0 * 4294967296.0);
	int32_t buf[kBuf];
	int n = kBuf;
	for (int done = 0, blk = 0; done < nSamples; done += n, blk++) {
		n = std::min(kSizes[blk % 10], nSamples - done);
		const double tsec = done / 44100.0;
		const double env = std::exp(-tsec / 0.4);
		const int32_t freq = freqParamFor(baseCut * std::pow(2.0, 1.5 * env));
		// BROPHET's poly mod envelope (env 2): decays to 0.2
		const double env2 = 0.2 + 0.8 * std::exp(-tsec / 0.3);
		v.setPolyModEnvelope(static_cast<int32_t>((env2 - 0.5) * 4294967295.0));
		std::memset(buf, 0, sizeof buf);
		auto t0 = std::chrono::steady_clock::now();
		v.render(p.patch, p.controls, buf, n, inc, (1 << 27) - 1, 0);
		auto t1 = std::chrono::steady_clock::now();
		switch (c.kind) {
		case Kind::BRUNO:
			f.bruno.configure(freq, res, FilterMode::BRUNO106, morphQ28, 0);
			f.bruno.doFilter(buf, buf + n, 1);
			break;
		case Kind::BROPHET:
			f.brophet.configure(freq, res, FilterMode::BROPHET, morphQ28, 0);
			f.brophet.doFilter(buf, buf + n, 1);
			break;
		case Kind::BROOG:
			f.broog.configure(freq, res, FilterMode::BROOG, morphQ28, 0);
			f.broog.doFilter(buf, buf + n, 1);
			break;
		}
		drum_synth::broog::filterFm.numSamples = 0; // as voice.cpp
		auto t2 = std::chrono::steady_clock::now();
		if (t) {
			t->engineNs += std::chrono::duration<double, std::nano>(t1 - t0).count();
			t->filterNs += std::chrono::duration<double, std::nano>(t2 - t1).count();
			t->samples += n;
		}
		if (out)
			for (int i = 0; i < n; i++) out->push_back(buf[i] / 2147483648.f);
	}
}

// Patch params / control slots used for overrides
static std::vector<Case> cases() {
	using P = Patch;
	using S = DrumControls;
	std::vector<Case> v;
	v.push_back({"bruno_warmpad_c3", "BRUNO106/PAD/Warm Pad.XML", Kind::BRUNO, 130.81});
	v.push_back({"bruno_warmpad_c5", "BRUNO106/PAD/Warm Pad.XML", Kind::BRUNO, 523.25});
	v.push_back({"bruno_resbass_c2", "BRUNO106/BASS/Resonant Bass.XML", Kind::BRUNO, 65.41});
	{
		Case c{"bruno_bright_allsrc_c3", "BRUNO106/PAD/Warm Pad.XML", Kind::BRUNO, 130.81, 0.93, 2500, 0.3};
		c.patchSet[0][0] = P::BRUNO_SAW; c.patchSet[0][1] = 1;
		c.patchSet[1][0] = P::BRUNO_PULSE; c.patchSet[1][1] = 1;
		c.ctlSet[0][0] = S::BRUNO_PW; c.ctlSet[0][1] = 90;
		c.ctlSet[1][0] = S::BRUNO_SUB; c.ctlSet[1][1] = 100;
		c.ctlSet[2][0] = S::BRUNO_NOISE; c.ctlSet[2][1] = 40;
		v.push_back(c);
	}
	v.push_back({"bruno_selfosc_c4", "BRUNO106/PAD/Warm Pad.XML", Kind::BRUNO, 261.63, 1.0, 900, 0.0});
	v.push_back({"brophet_pulsedpad_c3", "BROPHET/BNK3/387 Pulsed Pad.XML", Kind::BROPHET, 130.81});
	v.push_back({"brophet_pulsedpad_c5", "BROPHET/BNK3/387 Pulsed Pad.XML", Kind::BROPHET, 523.25});
	v.push_back({"brophet_ultrasync_c3", "BROPHET/BNK3/312 Ultra Sync.XML", Kind::BROPHET, 130.81});
	{
		Case c{"brophet_bright_res_c3", "BROPHET/BNK3/312 Ultra Sync.XML", Kind::BROPHET, 130.81, 0.9, 3000, 0.4};
		c.ctlSet[0][0] = S::BROPHET_NOISE; c.ctlSet[0][1] = 30;
		c.ctlSet[1][0] = S::BROPHET_PM_OSC_B; c.ctlSet[1][1] = 40;
		v.push_back(c);
	}
	{
		Case c{"brophet_tripulse_c4", "BROPHET/BNK3/387 Pulsed Pad.XML", Kind::BROPHET, 261.63, 0.5, 6000, 0.0};
		c.patchSet[0][0] = P::BROPHET_WAVE_A; c.patchSet[0][1] = 2; // both
		c.patchSet[1][0] = P::BROPHET_WAVE_B; c.patchSet[1][1] = 6; // all
		c.ctlSet[0][0] = S::BROPHET_PM_ENV; c.ctlSet[0][1] = 50;
		v.push_back(c);
	}
	v.push_back({"broog_hollowpad_c3", "BROOG/PAD/Hollow Pad.XML", Kind::BROOG, 130.81});
	v.push_back({"broog_hollowpad_c5", "BROOG/PAD/Hollow Pad.XML", Kind::BROOG, 523.25});
	v.push_back({"broog_synclead_c3", "BROOG/LEAD/Sync Lead.XML", Kind::BROOG, 130.81});
	v.push_back({"broog_wahlead_c3", "BROOG/LEAD/Wah Lead.XML", Kind::BROOG, 130.81});
	v.push_back({"broog_laser_c3", "BROOG/MISC/Laser.XML", Kind::BROOG, 130.81});
	{
		Case c{"broog_bright_res_fm_c3", "BROOG/PAD/Hollow Pad.XML", Kind::BROOG, 130.81, 0.85, 2000, 0.5};
		c.patchSet[0][0] = P::BROOG_FILTER_MOD; c.patchSet[0][1] = 1;
		c.ctlSet[0][0] = S::BROOG_MOD_AMOUNT; c.ctlSet[0][1] = 60;
		c.ctlSet[1][0] = S::BROOG_MIX3; c.ctlSet[1][1] = 80;
		c.ctlSet[2][0] = S::BROOG_NOISE; c.ctlSet[2][1] = 30;
		v.push_back(c);
	}
	// Every oscillator shape on the unmodulated (four at a time) path, heard: shark / wide / reverse saw, then saw /
	// narrow / square, then the triangle high enough that its corner is band-limited
	{
		Case c{"broog_shapes_a_c3", "BROOG/PAD/Hollow Pad.XML", Kind::BROOG, 130.81};
		c.patchSet[0][0] = P::BROOG_WAVE1; c.patchSet[0][1] = 1;
		c.patchSet[1][0] = P::BROOG_WAVE2; c.patchSet[1][1] = 4;
		c.patchSet[2][0] = P::BROOG_WAVE3; c.patchSet[2][1] = 1;
		c.ctlSet[0][0] = S::BROOG_MIX2; c.ctlSet[0][1] = 90;
		c.ctlSet[1][0] = S::BROOG_MIX3; c.ctlSet[1][1] = 90;
		v.push_back(c);
	}
	{
		Case c{"broog_shapes_b_c4", "BROOG/PAD/Hollow Pad.XML", Kind::BROOG, 261.63};
		c.patchSet[0][0] = P::BROOG_WAVE1; c.patchSet[0][1] = 2;
		c.patchSet[1][0] = P::BROOG_WAVE2; c.patchSet[1][1] = 5;
		c.patchSet[2][0] = P::BROOG_WAVE3; c.patchSet[2][1] = 3;
		c.ctlSet[0][0] = S::BROOG_MIX2; c.ctlSet[0][1] = 70;
		c.ctlSet[1][0] = S::BROOG_MIX3; c.ctlSet[1][1] = 50;
		v.push_back(c);
	}
	v.push_back({"broog_hollowpad_c7", "BROOG/PAD/Hollow Pad.XML", Kind::BROOG, 2093.0});
	return v;
}

int main(int argc, char** argv) {
	if (argc < 2) return 1;
	const std::string mode = argv[1];
	auto all = cases();
	if (mode == "render") {
		const std::string dir = argc > 2 ? argv[2] : ".";
		FILE* idx = fopen((dir + "/cases.txt").c_str(), "w");
		for (auto& c : all) {
			std::vector<float> out;
			runCase(c, 44100, &out, nullptr);
			FILE* f = fopen((dir + "/" + c.name + ".f32").c_str(), "wb");
			fwrite(out.data(), 4, out.size(), f);
			fclose(f);
			fprintf(idx, "%s\n", c.name);
		}
		fclose(idx);
		return 0;
	}
	if (mode == "time") {
		const char* filt = argc > 2 ? argv[2] : "";
		printf("%-26s %9s %9s %9s  (ns per voice-sample, min of 7)\n", "case", "engine", "filter", "total");
		double sum[3][3] = {};
		int cnt[3] = {};
		for (auto& c : all) {
			if (*filt && !strstr(c.name, filt)) continue;
			double be = 1e30, bf = 1e30;
			for (int rep = 0; rep < 7; rep++) {
				Timing t;
				for (int vi = 0; vi < 8; vi++) runCase(c, 44100 / 2, nullptr, &t, vi);
				be = std::min(be, t.engineNs / t.samples);
				bf = std::min(bf, t.filterNs / t.samples);
			}
			printf("%-26s %9.2f %9.2f %9.2f\n", c.name, be, bf, be + bf);
			const int k = static_cast<int>(c.kind);
			sum[k][0] += be;
			sum[k][1] += bf;
			cnt[k]++;
		}
		const char* names[3] = {"BRUNO106", "BROPHET", "BROOG"};
		for (int k = 0; k < 3; k++)
			if (cnt[k])
				printf("MEAN %-21s %9.2f %9.2f %9.2f\n", names[k], sum[k][0] / cnt[k], sum[k][1] / cnt[k],
				       (sum[k][0] + sum[k][1]) / cnt[k]);
		return 0;
	}
	return 1;
}
