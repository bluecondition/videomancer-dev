"""p38.py: look at a putty program through the fast simulator, on the page's clips, beside its sketch.

    p38.py page   <name> [n ..]            the sketch's six looks beside the program's presets (n: only these, 0..5)   tid=6
    p38.py knobs  <name> [scene] [k1 ..]   every control at 0 / 50 / 100 % (switches off / on) from preset pre=<n> (0)
    p38.py sizes  <name> [scene]           one preset (pre=<n>) at 1080p, 720p, 1080i, NTSC, PAL, 480p
    p38.py film   <name> [scene]           eight moments, gap=<fields> apart
    p38.py full   <name> [scene]           one full-size PNG (tid=7), pre=<n>
    p38.py steady <name> [scene]           a held frame with fresh camera noise: how much the picture flickers
k1=<0..100> p12=<0..100> s7=1 .. change a control everywhere; n=<fields> before the picture; t=<second of the clip>; dir=<folder of programs>; tag=<name of the picture>
Pictures: view/<name>_<what>.jpg"""
import os, sys, json, re
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from PIL import Image, ImageDraw, ImageFont
R = "/home/ron/videomancer-dev"
W = R + "/.putty_work"
sys.path[:0] = [R + "/.r34_work/tools", R + "/.r24_work/tools", W + "/tools"]
import r34t, r24t, vsim
SK = json.load(open(W + "/still/looks.json")) if os.path.exists(W + "/still/looks.json") else {}


class Sim(r34t.Sim):
    def __init__(s, d):
        super().__init__(d, W + "/out/v_" + os.path.basename(d.rstrip("/")))


def sheet(cells, cols, w, path):
    """cells: (title, picture)"""
    f = ImageFont.load_default(18)
    hs = [round(p.height * w / p.width) for _, p in cells]
    rows = [max(hs[i:i + cols]) + 26 for i in range(0, len(cells), cols)]
    S = Image.new("RGB", (cols * (w + 6), sum(rows)), (24, 24, 28))
    d = ImageDraw.Draw(S)
    y = 0
    for r, h in enumerate(rows):
        for c in range(cols):
            i = r * cols + c
            if i < len(cells):
                t, p = cells[i]
                S.paste(p.convert("RGB").resize((w, hs[i]), Image.LANCZOS), (c * (w + 6), y + 24))
                d.text((c * (w + 6) + 4, y + 2), t, fill=(235, 235, 235), font=f)
        y += h
    S.save(path, quality=91)
    print(path, S.size)


def main():
    a = sys.argv[1:]
    cmd, name = a[0], a[1]
    kw = dict(q.split("=") for q in a[2:] if "=" in q)
    rest = [q for q in a[2:] if "=" not in q]
    d = kw.pop("dir", R + "/programs/ron/putty") + "/" + name
    tid, gap, pre, nn, t0, tag = int(kw.pop("tid", 7 if cmd == "full" else 6)), int(kw.pop("gap", 8)), int(kw.pop("pre", 0)), kw.pop("n", None), kw.pop("t", None), kw.pop("tag", "")
    ov = {k: (int(v) if k[0] == "s" else int(round(float(v) * 10.23))) for k, v in kw.items()}
    _, P = r24t.settings(d)
    names = list(P)
    s = Sim(d)
    looks = SK.get(name, [])
    sc = next((q for q in rest if q in r34t.SCENES), None)
    ex = ThreadPoolExecutor(10)
    out = W + "/view/%s_%s%s.jpg" % (name, cmd, tag)

    def shot(k, clip, tid, n, t, **m):
        """n fields that end at second t"""
        return r34t.play(s, tid, clip, t - (n - 1) / r34t.rate(tid), n, **{**r34t.ctl(k, clip), **ov, **m})
    N = lambda tid: int(nn) if nn else 24
    if cmd == "page":
        J = []
        for i, l in enumerate(looks):
            if [q for q in rest if q.isdigit()] and str(i) not in rest or i >= len(names):
                continue
            c = l["c"]
            n = int(nn) if nn else max(24, int(round((l["w"] or .2) * r34t.rate(tid))))
            J.append((i, l, c, ex.submit(shot, P[names[i]], c, tid, n, float(t0) if t0 else l["t"] + 4)))
        cells = []
        for i, l, c, j in J:
            cells += [("SKETCH  %s  (%s)" % (l["n"], c), Image.open(W + "/still/%s_%d.jpg" % (name, i))), ("CHIP  %s" % names[i], r24t.frame(j.result()[-1], tid))]
        sheet(cells, 4 if len(cells) > 4 else 2, 640 if len(cells) > 4 else 960, out)
    elif cmd == "knobs":
        c = sc or (looks[pre]["c"] if looks else "man")
        ks = [k for k in rest if k[0] in "ksp" and k[1:].isdigit()] or ["k1", "k2", "k3", "k4", "k5", "k6", "p12", "s7", "s8", "s9", "s10", "s11"]
        J = [(k, v, ex.submit(shot, P[names[pre]], c, tid, N(tid), float(t0 or 5), **{k: v})) for k in ks for v in ((0, 1) if k[0] == "s" else (0, 512, 1023))]
        sheet([("%s = %s" % (k, v if k[0] == "s" else "%d %%" % round(v / 10.23)), r24t.frame(j.result()[-1], tid)) for k, v, j in J], 6 if len(J) > 9 else 3, 420 if len(J) > 9 else 640, out)
    elif cmd == "sizes":
        c = sc or (looks[pre]["c"] if looks else "man")
        J = [(q, ex.submit(shot, P[names[pre]], c, q, N(q), float(t0 or 5))) for q in (7, 6, 2, 0, 8, 4)]
        sheet([("tid %d  %s" % (q, "x".join(map(str, vsim.TIMING[q][:2]))), r24t.frame(j.result()[-1], q)) for q, j in J], 3, 720, out)
    elif cmd == "film":
        c = sc or (looks[pre]["c"] if looks else "man")
        n = N(tid) + 7 * gap
        o = r34t.play(s, tid, c, float(t0 or 5), n, keep=8, step=gap, **{**r34t.ctl(P[names[pre]], c), **ov})
        sheet([("field %d" % (n - 1 - (7 - i) * gap), r24t.frame(o[i], tid)) for i in range(8)], 4, 640, out)
    elif cmd == "steady":
        c = sc or "man"
        o = s.stream(tid, lambda i: r34t.moment(c, float(t0 or 5), tid, i), N(tid) + 16, keep=16, step=1, **{**r34t.ctl(P[names[pre]], c), **ov}).astype(np.float32)
        df = np.abs(np.diff(o[..., 0], axis=0))
        print("luma change a field: mean %.2f of 1023, over 16: %.2f %%, over 64: %.3f %%, spread over 16 fields %.1f" % (df.mean(), 100 * (df > 16).mean(), 100 * (df > 64).mean(), np.ptp(o[..., 0], axis=0).mean()))
    elif cmd == "full":
        c = sc or (looks[pre]["c"] if looks else "man")
        o = shot(P[names[pre]], c, tid, N(tid), float(t0 or 5))
        f = out[:-4] + "_%d.png" % tid
        r24t.frame(o[-1], tid).save(f)
        print(f, "latency", s.latency)


if __name__ == "__main__":
    main()
