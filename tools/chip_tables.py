#!/usr/bin/env python3
"""chip_tables.py <the Deluge firmware's src/deluge>: bribe/chip_tables.h, what CHIP (dsp/oscillators/chip.cpp there)
works out at boot: its small stepped waves with their running sums, the 8580's combined waves with a sum every 16 steps,
and the frame lengths. The big triangle and saw are worked out as they're played."""
import math, re, sys
from pathlib import Path
src = Path(sys.argv[1]); inc = (src / "dsp/oscillators/chip_sid_waves.inc").read_text()
waves = {m[1]: [int(x, 0) for x in re.findall(r"0x[0-9a-fA-F]+|\b\d+\b", m[2])] for m in re.finditer(r"(\w+)\s*\[[^\]]*\]\s*=\s*\{([^}]*)\}", inc, re.S)}
sid = [waves[k] for k in ("kSid8580_ST", "kSid8580_P_T", "kSid8580_PS", "kSid8580_PST")]; assert all(len(w) == 4096 for w in sid)
AY = [0.0, 0.00999465934, 0.0144502937, 0.0210574502, 0.0307011521, 0.0455481804, 0.0644998856, 0.107362478, 0.126588846, 0.20498970, 0.292210269, 0.372838941, 0.492530709, 0.635324636, 0.805584802, 1.0]
H = [[0], [1, .5, .9, .8, .3, .2, .1, .05], [1, 0, 0, 0, .7, 0, 0, 0], [1, 0, .333, 0, .2, 0, .143, 0], [1, .5, 0, .25, 0, 0, 0, .125], [1], [0], [1, .5, .333, .25, .2, .167, .143, .125]]
rnd = lambda x: int(math.floor(x + .5))
small = [[(15 - k if k < 16 else k - 16) * 273 for k in range(32)]]
for w in range(8):
    x = [(k + .5) * 2 * math.pi / 32 for k in range(32)]
    s = [float(((k * 5) ^ (k >> 1)) & 15) for k in range(32)] if w == 0 else [max(0., math.sin(a)) for a in x] if w == 6 else [sum(h * math.sin(a * (n + 1)) for n, h in enumerate(H[w])) for a in x]
    lo, hi = min(s), max(s); small.append([min(15, max(0, rnd((v - lo) / (hi - lo) * 15))) * 273 for v in s])
small += [[rnd(AY[15 - k // 2] * 4095) for k in range(32)], [rnd(AY[k // 2] * 4095) for k in range(32)], [rnd(AY[15 - k if k < 16 else k - 16] * 4095) for k in range(32)]]
def info(v): # sum, mean, gain to the stock saw's RMS
    mean = sum(v) / len(v); rms = math.sqrt(sum(((x - mean) * 2 / 4095) ** 2 for x in v) / len(v))
    return "{%du, %.6ff, %.9ff}" % (sum(v), mean, min(2, max(.5, .57735 / rms)))
tri = [2 * k if k < 2048 else 2 * (4095 - k) for k in range(4096)]
o = ["// Made by tools/chip_tables.py. The combined waves are the MOS 8580's, sampled by reSID (Dag Lem, GPL-2.0-or-later)", "#pragma once", "#include <cstdint>", "namespace fm1 {", "namespace chip {",
     "struct Step { uint32_t value, from; };", "struct TableInfo { uint32_t sum; float mean, gain; };"]
o.append("const TableInfo kInfo[%d] = {%s};" % (6 + len(small), ", ".join(info(v) for v in [tri, list(range(4096))] + [[x << 4 for x in w] for w in sid] + small)))
o.append("const Step kSmall[%d][32] = {" % len(small))
for v in small:
    s = 0; e = []
    for k, x in enumerate(v): e.append("{%d, %du}" % (x, (s - k * x) & 0xFFFFFFFF)); s += x
    o.append("\t{%s}," % ", ".join(e))
o.append("};\n/// The combined waves (<< 4), and the sum of all the steps before every 16th\nconst uint8_t kSid[4][4096] = {")
o += ["\t{%s}," % ",".join(map(str, w)) for w in sid]
o.append("};\nconst uint32_t kSidSum[4][257] = {"); o += ["\t{%s}," % ",".join(str(sum(w[:k * 16])) for k in range(257)) for w in sid]
o.append("};\nconst uint16_t kFrames[51] = {%s};" % ", ".join(str(int(44100 / (6.25 * 2 ** (k * 6 / 50)))) for k in range(51)))
def lfsr(bits, tap, n):
    r = (1 << bits) - 1; out = []
    for _ in range(n): out.append(r & 1); r = (r >> 1) | (((r ^ (r >> tap)) & 1) << (bits - 1))
    return out
p4, p5, p9 = lfsr(4, 1, 15), lfsr(5, 2, 31), lfsr(9, 4, 511); word = lambda b: sum(x << i for i, x in enumerate(b))
o.append("const uint32_t kPoly4 = %du, kPoly5 = %du, kPoly9[16] = {%s};" % (word(p4), word(p5), ", ".join("%du" % word(p9[i * 32:i * 32 + 32]) for i in range(16))))
o += ["} // namespace chip", "} // namespace fm1", ""]
(Path(__file__).parent.parent / "bribe" / "chip_tables.h").write_text("\n".join(o))
