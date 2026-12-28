#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# Copies the Deluge's row filters (the ladders, the SVF, the filter set) unchanged into bench/src_filter, for the
# Bribe link's kit rows. bench/shim_filter stands in for the rest of the Deluge they include.
# Usage: tools/sync_deluge_filters.sh <the Deluge's src/deluge>
set -e
D=${1:?the Deluge src/deluge folder}
cd "$(dirname "$0")/.."
for f in dsp/filter/filter.h dsp/filter/filter_set.h dsp/filter/filter_set.cpp dsp/filter/lpladder.h \
         dsp/filter/lpladder.cpp dsp/filter/hpladder.h dsp/filter/hpladder.cpp dsp/filter/svf.h dsp/filter/svf.cpp \
         dsp/filter/ladder_components.h dsp/filter/voice_feedback.h model/mod_controllable/filters/filter_config.h \
         model/global_effectable/output_stage_gain.h; do
    mkdir -p "bench/src_filter/$(dirname "$f")"
    cp "$D/$f" "bench/src_filter/$f"
done
echo "copied from $D"
# CHIP's filter, its loop picked without C++20's lambda templates
mkdir -p bench/src_filter/dsp/filter
cp "$D/dsp/fast_math16.h" bench/src_filter/dsp/fast_math16.h
cp "$D/dsp/filter/chip_filter.h" bench/src_filter/dsp/filter/chip_filter.h
python3 - "$D" <<'P'
import sys
s = open(sys.argv[1] + "/dsp/filter/chip_filter.cpp").read().replace("#include <cstdlib>\n", "")
a = s.index("		auto go = [&]<bool kLowOnly"); b = s.index("		sample = end;", a)
s = s[:a] + "		const int32_t kind = (lowOnly ? 2 : 0) + (increment == 1 ? 1 : 0);\n		kind == 3 ? runOne<true, 1>(c, state, sample, end) : kind == 2 ? runOne<true, 2>(c, state, sample, end)\n		    : kind == 1 ? runOne<false, 1>(c, state, sample, end) : runOne<false, 2>(c, state, sample, end);\n" + s[b:]
at = s.index("} // namespace\n\nq31_t ChipFilter::setConfig")
s = s[:at] + "template <bool kLowOnly, int32_t kIncrement>\nvoid runOne(const Coefs& c, State& state, q31_t* s, q31_t* end) {\n	Kernel<kLowOnly> kernel(c, state);\n	do {\n		*s = kernel.step(*s);\n		s += kIncrement;\n	} while (s != end);\n	state = kernel.s;\n}\n" + s[at:]
open("bench/src_filter/dsp/filter/chip_filter.cpp", "w").write(s)
P
