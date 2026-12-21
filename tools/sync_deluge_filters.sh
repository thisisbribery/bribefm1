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
