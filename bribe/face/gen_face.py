#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""The Bribery acid smiley for the FM-1's screen while a Deluge is linked (bribe/bribe_face.h).

The face is Glass's (acid.js is acidSvg / acidMouth / acidBrows from the Glass page), drawn by headless Chrome at
240 x 240, the way Glass plays it when it finds a Deluge: in, grin, brows, the charge shake. Then a held face, and
the charge again every few seconds. Frames share one palette and are run-length coded:
coded as enc() says; the intro steps keep only the rows that differ from the held face.

    python3 bribe/face/gen_face.py          (needs Google Chrome and Pillow)
"""
import math, os, subprocess, sys, tempfile
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
CHROME = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
OUT = os.path.join(HERE, "..", "bribe_face.h")
FRAME_MS = 83
HT = {"in": 380, "grin": 760, "brows": 960, "end": 1330}
GLOW = "drop-shadow(0 0 10px rgba(255,31,214,.55))"
CHARGE = ["drop-shadow(-3px 0 0 rgba(25,255,224,.85)) drop-shadow(3px 0 0 rgba(255,31,214,.9))",
          "drop-shadow(2px 0 0 rgba(25,255,224,.85)) drop-shadow(-4px 0 0 rgba(255,31,214,.9))",
          "drop-shadow(0 0 10px rgba(255,31,214,.7))"]


def ease(t):
    t = min(max(t, 0), 1)
    return 1 - (1 - t) ** 3


def ease_back(t):
    t = min(max(t, 0), 1)
    c = 1.9
    return 1 + (c + 1) * (t - 1) ** 3 + c * (t - 1) ** 2


def page(m, b, sc, op, x, filt):
    js = open(os.path.join(HERE, "acid.js")).read()
    return f"""<!DOCTYPE html><html><head><style>html,body{{margin:0;width:240px;height:240px;background:#000;overflow:hidden}}body{{position:relative}}
#f{{position:absolute;left:50%;top:50%;width:178px;aspect-ratio:172/180;opacity:{op:.3f};filter:{filt};
transform:translate(-50%,-50%) translate({x:.1f}px,0) scale({sc:.4f})}}#f svg{{width:100%;height:100%;display:block}}</style></head>
<body><div id="f"></div><script>{js}
var f=document.getElementById("f");f.innerHTML=acidSvg("a",0,0);
document.getElementById("aMouth").setAttribute("d",acidMouth({m}));
document.getElementById("aDimp").setAttribute("stroke-width",(5*Math.min(1,Math.max(0,{m}*1.6-0.6))).toFixed(2));
document.getElementById("aBrows").setAttribute("d",acidBrows((1-{b})*-14));
document.getElementById("aBrows").setAttribute("stroke-width",(6.5*Math.min(1,{b}*1.5)).toFixed(2));
</script></body></html>"""


def shot(html, tmp, i):
    p = os.path.join(tmp, "f%02d.html" % i)
    png = os.path.join(tmp, "f%02d.png" % i)
    open(p, "w").write(html)
    subprocess.run([CHROME, "--headless=new", "--disable-gpu", "--hide-scrollbars", "--force-device-scale-factor=1",
                    "--window-size=240,240", "--screenshot=" + png, "file://" + p],
                   check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return Image.open(png).convert("RGB").crop((0, 0, 240, 240))


def frames(tmp):
    """[0] the held face; then the intro steps as Glass plays them: neutral, the grin growing, the brows coming down"""
    out = [shot(page(1, 1, 1, 1, 0, GLOW), tmp, 0)]
    global TIMES
    steps = [(0.0, 0.0)]
    TIMES = [HT["brows"], 0]
    t = HT["in"] + 125
    while t <= HT["grin"]:
        steps.append((ease_back((t - HT["in"]) / (HT["grin"] - HT["in"])), 0.0))
        TIMES.append(t - 125 + 60)
        t += 125
    t = HT["grin"] + 100
    while t < HT["brows"]:
        steps.append((1.0, ease((t - HT["grin"]) / (HT["brows"] - HT["grin"]))))
        TIMES.append(t - 50)
        t += 100
    for m, b in steps:
        out.append(shot(page(m, b, 1, 1, 0, GLOW), tmp, len(out)))
    return out


def enc(d):
    """a byte = run length 1..15 (high nibble) and colour (low); high nibble 0 = colour, then 16..271 in the next byte"""
    o = bytearray()
    i = 0
    while i < len(d):
        j = i
        while j < len(d) and j - i < 271 and d[j] == d[i]:
            j += 1
        n = j - i
        o += bytes([n << 4 | d[i]]) if n <= 15 else bytes([d[i], n - 16])
        i = j
    return o


NCOL = 8
PINK = (255, 31, 214)


def main():
    with tempfile.TemporaryDirectory() as tmp:
        fr = frames(tmp)
    sheet = Image.new("RGB", (240, 240 * len(fr)))
    for i, f in enumerate(fr):
        sheet.paste(f, (0, 240 * i))
    pal = []  # black to the face's pink, even steps of paint
    for k in range(NCOL):
        pal += [round(c * k / (NCOL - 1)) for c in PINK]
    pi = Image.new("P", (1, 1))
    pi.putpalette(pal + [0] * (768 - len(pal)))
    q = sheet.quantize(palette=pi, dither=Image.Dither.NONE)
    data = q.tobytes()
    px = [data[240 * 240 * i:240 * 240 * (i + 1)] for i in range(len(fr))]
    rows = []  # (first row, rows) of each frame that differ from the held face
    for i, d in enumerate(px):
        if i == 0:
            rows.append((0, 240))
            continue
        diff = [y for y in range(240) if d[240 * y:240 * y + 240] != px[0][240 * y:240 * y + 240]]
        rows.append((diff[0], diff[-1] + 1 - diff[0]) if diff else (0, 0))
    blobs = [enc(px[i][240 * y0:240 * (y0 + n)]) for i, (y0, n) in enumerate(rows)]
    q.convert("RGB").save(os.path.join(HERE, "preview.png"))
    lum = [pal[3 * i] for i in range(NCOL)]
    with open(OUT, "w") as h:
        h.write("/* SPDX-License-Identifier: GPL-3.0-only\n * Generated by bribe/face/gen_face.py (do not edit by hand): the acid "
                "smiley, the held face and %d intro steps (rows that differ from it), %d bytes. */\n" % (len(fr) - 1, sum(map(len, blobs))))
        h.write("#define BRIBE_FACE_STEPS %du\n#define BRIBE_FACE_NCOL %du\n" % (len(fr), NCOL))
        h.write("static const uint8_t BRIBE_FACE_RGB[%d][3] = {%s};\n" % (NCOL, ", ".join(
            "{%d, %d, %d}" % tuple(pal[3 * i:3 * i + 3]) for i in range(NCOL))))
        h.write("static const uint8_t BRIBE_FACE_INK[%d] = {%s};   /* paint, for the charge's shadows */\n" % (
            NCOL, ", ".join("1" if v > 120 else "0" for v in lum)))
        h.write("static const uint16_t BRIBE_FACE_MS[%d] = {%s};   /* when each step starts in the intro ([0], the held "
                "face, ends it) */\n" % (len(fr), ", ".join(map(str, TIMES))))
        h.write("static const uint8_t BRIBE_FACE_ROWS[%d][2] = {%s};\n" % (len(fr), ", ".join(
            "{%d, %d}" % (y0, n) for y0, n in rows)))
        offs, pos = [], 0
        for bl in blobs:
            offs.append(pos)
            pos += len(bl)
        h.write("static const uint32_t BRIBE_FACE_AT[%d] = {%s};\n" % (len(fr), ", ".join(map(str, offs))))
        h.write("static const uint8_t BRIBE_FACE_DATA[%d] = {\n" % pos)
        allb = b"".join(blobs)
        for k in range(0, len(allb), 24):
            h.write(",".join(str(v) for v in allb[k:k + 24]) + ",\n")
        h.write("};\n")
    print("steps", len(fr), "bytes", sum(map(len, blobs)), "rows", rows, "ink", [l for l in lum])


if __name__ == "__main__":
    main()
