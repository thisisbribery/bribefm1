#!/bin/zsh
# sync_engines.sh [worktree]: the Deluge's own engine sources, as they are, into bench/src_eng (the five-engine speed
# test). One change: the 303's wave tables come ready made (gen303.cpp prints what its builder makes), not from an FFT here.
set -e; cd "$(dirname "$0")/.."
D=${1:-~/research/bribeluge/firmware/.claude/worktrees/fm1-voices}/src/deluge; T=bench/src_eng
rm -rf $T; mkdir -p $T/dsp/{drum_synth,filter,tb303} $T/model/mod_controllable/filters
cp $D/dsp/drum_synth/*.h $D/dsp/drum_synth/{drum_synth,brash101,broog,brophet,bruno106,cyc}.cpp $D/dsp/drum_synth/drum_synth_transients.c $T/dsp/drum_synth/
cp $D/dsp/filter/{filter,voice_feedback,broog,brophet,bruno106,bruno106_core}.h $D/dsp/filter/{broog,brophet,bruno106}.cpp $T/dsp/filter/
cp $D/dsp/tb303/open303.{h,cpp} $T/dsp/tb303/; cp $D/dsp/stereo_sample.h $T/dsp/ 
cp $D/model/mod_controllable/filters/filter_config.h $T/model/mod_controllable/filters/
cp bench/src_tribe/dsp/drum_synth/{tribe,sine_q31}.h $T/dsp/drum_synth/      # (TRIBE as it already runs here)
sed -i '' '/operator==(const Settings&) const = default/d' $T/dsp/drum_synth/{gin,ultrakik}.h
python3 - <<'P'
from pathlib import Path
p = Path('bench/src_eng/dsp/tb303/open303.cpp'); s = p.read_text()
a = s.index('constexpr int32_t kStride = kLength + 4;'); d = s.index('const float* get(Wave wave, int32_t table) {'); e = s.index('} // namespace wavetables', d)
fm = '''#ifdef BRIBE_FM1
struct Row { int32_t w; const float* operator[](int32_t t) const { return t < 10 ? tb303_tables_at + (w * 10 + t) * (kLength + 4) : tb303_silence; } };
struct { Row operator[](int32_t w) const { return {w}; } } tables;
} // namespace
void ensureBuilt() {
	sweepCoeffs = {leakyCoeff(3.f, Open303::kSampleRate), leakyCoeff(15.f, Open303::kSampleRate),
	               leakyCoeff(60.f, Open303::kSampleRate), leakyCoeff(400.f, Open303::kSampleRate)};
}
bool built() { return true; }
const float* get(Wave wave, int32_t table) { return tables[wave][table]; }
#else
'''
s = s[:a] + fm + s[a:e] + '#endif\n' + s[e:]
s = s.replace('#include <complex>\n', '#ifndef BRIBE_FM1\n#include <complex>\n#endif\n')
s = s.replace('namespace deluge::dsp::tb303 {', '#ifdef BRIBE_FM1\nextern const float* tb303_tables_at; ///< the wave tables: in the flash, or a copy in RAM\nextern float tb303_silence[];\n#endif\nnamespace deluge::dsp::tb303 {', 1)
p.write_text(s)
P
python3 tools/eng_fm1_paths.py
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
