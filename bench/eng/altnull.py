"""The FM-1's own ways through BROPHET and BROOG against the Deluge's, on the Mac: dB of difference below the signal"""
import math, os, struct, subprocess, sys
H = sys.argv[1]; names = [l.split()[2] for l in subprocess.run([H], capture_output=True, text=True).stdout.splitlines() if l[0] == "0"]
halves = (0, 1, 2, 5, 20, 60, 150, 250)
def run(alt, i): return [struct.unpack(">128i", bytes.fromhex(l[2:])) for l in subprocess.run([H] + [str(x) for h in halves for x in (0, i, h)], capture_output=True, text=True, env={**os.environ, "ALT": str(alt)}).stdout.splitlines()]
for i, n in enumerate(names):
    if "bruno" in n: continue
    a = run(0, i); o = []
    for alt in (1, 4, 8, 13) if "brophet" in n else (2,):
        b = run(alt, i); p = sum(x * x for r in a for x in r); e = sum((x - y) ** 2 for r, t in zip(a, b) for x, y in zip(r, t))
        o.append("alt %d: %s" % (alt, "same" if e == 0 else "%.0f dB" % (10 * math.log10(p / e))))
    print("%-26s" % n, "  ".join(o))
