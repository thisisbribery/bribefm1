"""osc_speed.py <host binary>: BRIBERSAW and the DX7 bare on the FM-1 (an OSC_BENCH=1 build): % of a core a voice, and the sound against the Mac's"""
import glob, math, subprocess, sys, time, serial
con = serial.Serial(sorted(glob.glob("/dev/cu.usbmodem*"))[0], 115200, timeout=.02); con.dtr = True; time.sleep(.3); con.read(8192)
def ask(cmd, limit=60):
    con.reset_input_buffer(); con.write(cmd.encode() + b"\r"); b = b""; end = time.time() + limit
    while time.time() < end and b"bench done" not in b: b += con.read(8192)
    assert b"bench done" in b, (cmd, b[-300:]); return b.decode(errors="replace")
P = 22675737 / 100; n = 0
rows = [l.split() for l in ask("osct 0 99").splitlines() if l.startswith("o ")]
for r in rows:
    i = int(r[1]); a = next(l for l in ask("oscs %d 20" % i).splitlines() if l.startswith("s "))[2:]
    b = subprocess.run([sys.argv[1], str(i), "20"], capture_output=True, text=True).stdout.split()[1]
    I = lambda h: [((int(h[k:k + 8], 16) + 2**31) % 2**32) - 2**31 for k in range(0, 512, 8)]
    x, y = I(a), I(b); d = sum((p - q) ** 2 for p, q in zip(x, y)); e = sum(q * q for q in y)
    print("%-3s %-26s %s start %5.1f us  mean %4.2f%%  worst %4.2f%% of a core  | against the Mac %6.1f dB" % (r[1], r[2], "MkI   " if i >= 9 + 14 else "", int(r[3]) / 1000, int(r[4]) / P, int(r[5]) / P, 10 * math.log10((d + 1e-9) / (e + 1e-9))))
