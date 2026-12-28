#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""bribe/stock_tables.h from the Deluge's lookup tables: its analog waves, band by band, as one or two jumps and a few
harmonics of a smooth rest, its sine, and the weights a jump is spread with. python3 tools/stock_tables.py <Deluge src/deluge>"""
import re, sys
import numpy as np
from pathlib import Path
src = Path(sys.argv[1])
text = "".join(p.read_text(errors="ignore") for p in sorted((src / "util/lookuptables").glob("*.cpp")) + sorted((src / "util/lookuptables").glob("*.h")))
def table(name):
    m = re.search(r"\b" + name + r"\s*\[[^\]]*\]\s*(?:__attribute__\s*\(\([^={]*\)\)\s*)?=?\s*\{(.*?)\};", text, re.S)
    return np.array([float(x) for x in re.sub(r"//.*|/\*.*?\*/", "", m[1]).replace("\n", " ").split(",") if x.strip()]) if m else None
N = [1722, 1217, 861, 609, 431, 305, 215, 153, 109, 76, 53, 39, 27, 19, 13, 9, 7, 5, 3, 1]
R = 8
def find(kind, n):
    for name in ([f"analogSquare_{n}"] if kind == "square" else [f"mysterySynthASaw_{n}", f"mysterySynthBSaw_{n}"]):
        t = table(name)
        if t is not None: return t
def jump(p, k): return -1j / (np.pi * k) * np.exp(-2j * np.pi * k * p)
def fit(t, n, count):
    size = len(t) - 1; x = t[:size] / 65536.
    c = (np.fft.rfft(x) / size * 2)[1:n + 1]; k = np.arange(1, n + 1); hi = k > R
    win = max(1, size // n); s = np.roll(x, -win) - x; pos = []
    for _ in range(count):
        i = int(np.argmax(abs(s))); pos.append((i + win / 2) / size)
        s[[(i + q) % size for q in range(-3 * win, 3 * win + 1)]] = 0
    def solve(pos):
        A = np.stack([jump(p, k[hi]) for p in pos], 1); b = c[hi]
        A2, b2 = np.r_[A.real, A.imag], np.r_[b.real, b.imag]
        J = np.linalg.lstsq(A2, b2, rcond=None)[0]; r = b2 - A2 @ J
        return r @ r, J
    step = .25 / n; best = solve(pos)[0]
    while step > 1e-6:
        moved = False
        for j in range(count):
            for by in (-step, step):
                p = list(pos); p[j] += by; e = solve(p)[0]
                if e < best: best, pos, moved = e, p, True
        if not moved: step /= 2
    J = solve(pos)[1]
    rest = c - sum(J[j] * jump(pos[j], k) for j in range(count))
    return pos, J, rest[:R]
def rest_table(h, n, scale):
    m = 64; i = np.arange(m + 1) / m
    v = sum((h[k - 1] * np.exp(2j * np.pi * k * i)).real for k in range(1, min(R, n, len(h)) + 1)) * 2 / scale * 32768
    v = np.round(v).astype(int); return [(int(v[a]), int(v[a + 1] - v[a])) for a in range(m)]
out = []
w = out.append
w("// SPDX-License-Identifier: GPL-3.0-only")
w("// Made by tools/stock_tables.py from the Deluge's lookup tables (GPL-3.0): don't edit")
w("#pragma once\n#include <cstdint>\nnamespace fm1 {\nstruct Pair { int16_t v, d; };")
w("#ifdef BRIBE_FM1\n#define HOT_TABLE_ __attribute__((section(\".hot_rodata\")))\n#else\n#define HOT_TABLE_\n#endif")
w("#define INLINE_ inline __attribute__((always_inline))\n#define SMALL_ __attribute__((noinline))")
# the weights
P = 32; fine = 64
tt = np.linspace(-3.5, 3.5, 7 * P * fine + 1); x = tt / 3.5; beta = 4.
h = np.sinc(2 * .44 * tt) * np.i0(beta * np.sqrt(np.clip(1 - x * x, 0, 1))) / np.i0(beta)
S = np.r_[0, np.cumsum((h[1:] + h[:-1]) / 2)]; S /= S[-1]
step = lambda t: np.interp(t, tt, S, 0, 1)
w(f"constexpr int kStepPhases = {P}; ///< by how long after the jump the sample is: what it moves by then, and at the 7 after")
w(f"HOT_TABLE_ static const float kStep[{P + 1}][8] = {{")
for p in range(P + 1):
    a = p / P; row = [step(a + j - 3.5) - step(a + j - 4.5) for j in range(8)]
    w("\t{" + ", ".join(f"{float(v):.8f}f" for v in row) + "},")
w("};")
sine = table("sineWaveSmall").astype(int)
w("HOT_TABLE_ static const Pair kSine[256] = {" + ", ".join(f"{{{sine[i]}, {sine[i + 1] - sine[i]}}}" for i in range(256)) + "};")
w("struct Analog { uint32_t at[2]; float j[2]; const Pair* rest; };")
bands = {}
for kind, count in (("square", 2), ("saw", 1)):
    rows = []; keep = None
    for n in N:
        t = find(kind, n)
        if t is not None and n >= 13: keep = fit(t, n, count)
        elif keep is None: rows.append(None); continue
        rows.append((keep[0], keep[1], keep[2], n))
    first = next(r for r in rows if r); bands[kind] = [r or first for r in rows]
scale = max(np.abs(sum((r[2][k - 1] * np.exp(2j * np.pi * k * np.arange(64) / 64)).real for k in range(1, R + 1))).max() * 2 for b in bands.values() for r in b) * 1.02
w(f"constexpr float kRestScale = {scale:.6f}f;")
for kind, name in (("square", "Square"), ("saw", "Saw")):
    seen = {}
    for b, (pos, J, rest, n) in enumerate(bands[kind]):
        tab = rest_table(rest, n, scale); key = str(tab)
        if key not in seen:
            seen[key] = b
            w(f"static const Pair kRest{name}{b}[64] = {{" + ", ".join(f"{{{a}, {d}}}" for a, d in tab) + "};")
    w(f"static const Analog kAnalog{name}[20] = {{")
    for b, (pos, J, rest, n) in enumerate(bands[kind]):
        p = [int(round((q % 1) * 2**32)) % 2**32 for q in pos] + [0]; j = [2 * float(v) for v in J] + [0.]
        w(f"\t{{{{{p[0]}u, {p[1]}u}}, {{{j[0]:.6f}f, {j[1]:.6f}f}}, kRest{name}{seen[str(rest_table(rest, n, scale))]}}},")
    w("};")
w("} // namespace fm1")
(Path(__file__).resolve().parents[1] / "bribe/stock_tables.h").write_text("\n".join(out) + "\n")
print("bands", len(N), "scale", scale, "missing", [(k, n) for k in ("square", "saw") for n in N if find(k, n) is None])
