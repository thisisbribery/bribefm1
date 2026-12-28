#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# tools/dx_tables.py <Deluge src/deluge>: bribe/dx_tables.h, what the DX7 needs worked out ahead. The envelopes' tables and
# the algorithms as the Deluge has them (dsp/dx), its sine and exponential at the size that's enough
import re, sys, math
from pathlib import Path
D = Path(sys.argv[1]) / "dsp/dx"
def ints(f, name):
    s = (D / f).read_text(); a = s.index(name); b = s.index("{", a); return [int(x) for x in re.findall(r"-?\d+", re.sub(r"//.*", "", s[b:s.index("};", b)]))]
env = ints("env.cpp", "const int statics[]"); level = ints("env.cpp", "const int levellut[]")
rate = ints("pitchenv.cpp", "const uint8_t pitchenv_rate[]"); tab = ints("pitchenv.cpp", "const int8_t pitchenv_tab[]")
coarse = ints("dx7note.cpp", "const int32_t coarsemul[]"); velocity = ints("dx7note.cpp", "const uint8_t velocity_data[64]"); curve = ints("dx7note.cpp", "const uint8_t exp_scale_data[]")
c = (D / "fm_core.cpp").read_text(); algos = [int(x, 16) for x in re.findall(r"0x([0-9a-f]{2})", c[c.index("FmCore::algorithms[32] = {"):c.index("};", c.index("FmCore::algorithms[32] = {"))])]
assert (len(env), len(level), len(rate), len(tab), len(coarse), len(velocity), len(curve), len(algos)) == (77, 20, 100, 100, 32, 64, 33, 192), (len(env), len(level), len(rate), len(tab), len(coarse), len(velocity), len(curve), len(algos))
def out(kind, name, v): return f"constexpr {kind} {name}[{len(v)}] = {{\n" + "".join("\t" + ", ".join(map(str, v[i:i + 24])) + ",\n" for i in range(0, len(v), 24)) + "};\n"
N = 512; at = [round(32767.5 * math.sin(2 * math.pi * i / N)) for i in range(N + 1)]; at = [max(-32768, min(32767, x)) for x in at]
sine = [f"{{{at[i]}, {at[i + 1] - at[i]}}}" for i in range(N)]
exp = [min(2 ** 31 - 1, round(2 ** (30 + i / 1024))) for i in range(1025)]
# Mark I: the stock expressions, a half wave of the log sine, the exponential turned round with its 4096
log = []
for i in range(1024):
    x = math.sin((0.5 + i) / 1024 * math.pi / 2); log.append(round(-1024 * math.log2(x)))
ref = (Path(__file__).resolve().parent.parent / "bench/src_dx/dx_tables.h").read_text()
def had(name): a = ref.index(name); b = ref.index("{", a); return [int(x) for x in re.findall(r"-?\d+", ref[b:ref.index("};", b)])]
sinlog, sinexp = had("kDxSinLog"), had("kDxSinExp"); assert len(sinlog) == 2048 and len(sinexp) == 1024
s = "// Made by tools/dx_tables.py. Do not edit.\n// The DX7's numbers are Dexed's and msfa's (Apache 2.0, Google Inc. and Pascal Gauthier), by way of the Deluge\n#pragma once\n#include <cstdint>\nnamespace fm1 { namespace dx {\nstruct Line { int16_t v, d; };\n"
s += out("Line", "kSin", sine) + out("int32_t", "kExp", exp) + out("uint16_t", "kSinLog", sinlog[:1024]) + out("uint16_t", "kSinExp", sinexp)
s += out("int32_t", "kStatic", env) + out("uint8_t", "kLevel", level) + out("uint8_t", "kPitchRate", rate) + out("int8_t", "kPitch", tab) + out("int32_t", "kCoarse", coarse) + out("uint8_t", "kVelocity", velocity) + out("uint8_t", "kCurve", curve) + out("uint8_t", "kAlgorithm", algos) + "} }\n"
assert sinlog[:1024] == sinlog[:1023:-1]
Path("bribe/dx_tables.h").write_text(s); print(len(s))
