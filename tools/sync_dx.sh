#!/bin/zsh
# The Deluge's DX7 engine for the FM-1's speed test: bench/src_dx from the firmware worktree (W=<its src/deluge/dsp>)
set -e
cd "$(dirname "$0")/.."; W=${W:-~/research/bribeluge/firmware/.claude/worktrees/fm1-voices/src/deluge/dsp}; T=bench/src_dx
for f in EngineMkI.cpp EngineMkI.h aligned_buf.h fm_core.cpp fm_core.h fm_op_kernel.cpp fm_op_kernel.h env.cpp env.h pitchenv.cpp pitchenv.h dx7note.cpp dx7note.h math_lut.h; do cp $W/dx/$f $T/$f; done
python3 - <<'P'
from pathlib import Path
T = Path('bench/src_dx')
s = (T/'EngineMkI.cpp').read_text(); a = s.index('EngineMkI::EngineMkI() {'); b = s.index('\n}\n', a) + 3
s = s[:a] + '''EngineMkI::EngineMkI() {
	for (int i = 0; i < 2048; i++) tables_.sinLogHalf[i] = kDxSinLog[i];
	for (int i = 0; i < 1024; i++) tables_.sinExpRev[i] = kDxSinExp[i];
}
''' + s[b:]
(T/'EngineMkI.cpp').write_text(s.replace('#include "EngineMkI.h"', '#include "EngineMkI.h"\n#include "dx_tables.h"', 1))
P
sed -i '' '/#include <memory>/d; /#include <stddef.h>/d; /#include <math.h>/d; /#include <stdlib.h>/d; /#include <cstdlib>/d; /#include <cstddef>/d' $T/*.{cpp,h}
sed -i '' 's/#include "fm_core.h"/#include <cstdint>\n#include <cmath>\n#include <algorithm>\n#include "fm_core.h"/' $T/{fm_core,EngineMkI}.cpp
sed -i '' 's/#include <cstdint>/#include <cstdint>\n#include "dx_shim.h"/' $T/aligned_buf.h
python3 -c "p='$T/env.h'; s=open(p).read(); open(p,'w').write(s.replace('#include <stdint.h>', '#include <stdint.h>\n#include \"dx_shim.h\"', 1))"
