#!/bin/zsh
# sync_engines.sh [worktree]: the Deluge's own engine sources, as they are, into bench/src_eng (the five-engine speed
# test). One change: the 303's wave tables come ready made (gen303.cpp prints what its builder makes), not from an FFT here.
set -e; cd "$(dirname "$0")/.."
D=${1:-~/research/bribeluge/firmware/.claude/worktrees/fm1-voices}/src/deluge; T=bench/src_eng
rm -rf $T; mkdir -p $T/dsp/{drum_synth,filter,tb303} $T/model/mod_controllable/filters
cp $D/dsp/drum_synth/*.h $D/dsp/drum_synth/{drum_synth,brash101,broog,brophet,bruno106,cyc,gin,ultrakik,xia}.cpp $D/dsp/drum_synth/{drum_synth_transients,xia_tables}.c $T/dsp/drum_synth/
cp $D/dsp/filter/{filter,voice_feedback,broog,brophet,bruno106,bruno106_core}.h $D/dsp/filter/{broog,brophet,bruno106}.cpp $T/dsp/filter/
cp $D/dsp/tb303/open303.{h,cpp} $T/dsp/tb303/; cp $D/dsp/stereo_sample.h $T/dsp/ 
cp $D/model/mod_controllable/filters/filter_config.h $T/model/mod_controllable/filters/
cp bench/src_tribe/dsp/drum_synth/{tribe,sine_q31}.h $T/dsp/drum_synth/      # (TRIBE as it already runs here)
python3 - <<'E'
# C++17 has no defaulted ==: the same thing written out
import re
from pathlib import Path
for f in ('gin', 'ultrakik'):
    p = Path('bench/src_eng/dsp/drum_synth/' + f + '.h'); s = p.read_text()
    a = s.index('struct Settings {'); line = '	bool operator==(const Settings&) const = default;'; b = s.index(line, a)
    names = re.findall(r'^\t\w+ (\w+)(?: = [^;]+)?;', s[a:b], re.M)
    assert len(names) == {'gin': 18, 'ultrakik': 18}[f], (f, names)
    s = s[:b] + '	bool operator==(const Settings& o) const {\n		return ' + ' && '.join(n + ' == o.' + n for n in names) + ';\n	}' + s[b + len(line):]
    p.write_text(s)
E
python3 - <<'P'
from pathlib import Path
p = Path('bench/src_eng/dsp/tb303/open303.cpp'); s = p.read_text()
a = s.index('constexpr int32_t kStride = kLength + 4;'); d = s.index('const float* get(Wave wave, int32_t table) {'); e = s.index('} // namespace wavetables', d)
fm = '''#if defined(BRIBE_FM1) || defined(T303_READY)
[[gnu::always_inline]] constexpr int32_t shorter(int32_t t) { return t < 4 ? 0 : t < 6 ? 1 : 2; } // (the high tables, with their few harmonics, are half and a quarter as long)
struct Row { int32_t w; ::deluge::dsp::tb303::Wavetable operator[](int32_t t) const { t = t < 10 ? t : 9; // (from 11 kHz up there is silence there: waveRun())
	return {tb303_tables_at + w * 12328 + (t < 4 ? t * (kLength + 4) : t < 6 ? 4 * (kLength + 4) + (t - 4) * (kLength / 2 + 4) : 4 * (kLength + 4) + 2 * (kLength / 2 + 4) + (t - 6) * (kLength / 4 + 4)), shorter(t)}; } };
struct { Row operator[](int32_t w) const { return {w}; } } tables;
} // namespace
void ensureBuilt() {
	sweepCoeffs = {leakyCoeff(3.f, Open303::kSampleRate), leakyCoeff(15.f, Open303::kSampleRate),
	               leakyCoeff(60.f, Open303::kSampleRate), leakyCoeff(400.f, Open303::kSampleRate)};
}
bool built() { return true; }
#else
'''
s = s[:a] + fm + s[a:e] + '#endif\n' + s[e:]
s = s.replace('#include <complex>\n', '#ifndef BRIBE_FM1\n#include <complex>\n#endif\n')
s = s.replace('namespace deluge::dsp::tb303 {', '#if defined(BRIBE_FM1) || defined(T303_READY)\nextern const int16_t* tb303_tables_at; ///< the wave tables, 16 bit: in the flash, or a copy in RAM\nextern const float tb303_scale;\n#endif\nnamespace deluge::dsp::tb303 {', 1)
s = s.replace('''/// Linear interpolation into a wavetable
''', '''#if defined(BRIBE_FM1) || defined(T303_READY)
struct Wavetable { const int16_t* at; int32_t shorter; }; // (its points are 1 << shorter of the whole table's apart)
[[gnu::always_inline]] inline float readTable(Wavetable table, int32_t index, float frac) {
	frac = ((float)(index & ((1 << table.shorter) - 1)) + frac) * (table.shorter == 0 ? 1.f : table.shorter == 1 ? 0.5f : 0.25f);
	const int16_t* const p = table.at + (index >> table.shorter);
	return ((float)p[0] + frac * (float)(p[1] - p[0])) * tb303_scale;
}
#else
using Wavetable = const float*;
#endif
/// Linear interpolation into a wavetable
''', 1)
for v in ('wave', 'saw', 'square'):
    assert s.count('const float* ' + v + ' = wavetables::') == 1, v
    s = s.replace('const float* ' + v + ' = wavetables::', 'const Wavetable ' + v + ' = wavetables::')
p.write_text(s)
P
cp bench/src/dsp/drum_synth/bruno106.cpp $T/dsp/drum_synth/   # (BRUNO106 with the FM-1's own loop)
python3 tools/eng_fm1_paths.py
python3 tools/eng_fm1_settings.py
# the filters' base without double maths (the FM-1 has no unit for it): the same numbers
python3 - <<'Q'
from pathlib import Path
for f in ('bench/src_eng/dsp/filter/filter.h', 'bench/src_filter/dsp/filter/filter.h'):
    p = Path(f); s = p.read_text()
    for a, b, n in (('(q31_t)(288230376151711744.0 / (double)(ONE_Q16 + (tannedFrequency >> 1)))',
                     '(q31_t)((1ull << 58) / (uint32_t)(ONE_Q16 + (tannedFrequency >> 1)))', 1),
                    ('dryFade * 0.99;', 'dryFade * 0.99f;', 1), ('dryFade < 0.001)', 'dryFade < 0.001f)', 2)):
        assert s.count(a) == n or s.count(b) == n, (f, a)
        s = s.replace(a, b)
    p.write_text(s)
Q
python3 tools/eng_fm1_through.py
python3 tools/eng_fm1_lxr.py
python3 tools/eng_fm1_cyc.py
python3 tools/eng_fm1_lxr2.py
python3 tools/eng_fm1_cyc2.py
python3 tools/eng_fm1_sat15.py
python3 tools/eng_fm1_303.py
python3 tools/eng_fm1_303v2.py
python3 tools/eng_fm1_gin.py
python3 tools/eng_fm1_ultrakik.py
python3 tools/eng_fm1_xia.py
python3 tools/eng_fm1_raws.py
python3 tools/eng_fm1_sat16.py
