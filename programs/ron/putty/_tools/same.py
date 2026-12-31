"""same.py <name> [pre=0] [tid=6] [n=24] [clip=..] [t=5] [k3=0 ..]: the exact simulation of the chip against the numeric model, one picture, pixel by pixel (the model may be a field off: n - 1 .. n + 1 are tried)"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import num, make, p38, r24t, r34t
a = sys.argv[1:]
name = a[0]
kw = dict(q.split("=") for q in a[1:])
pre, tid, n, t = int(kw.get("pre", 0)), int(kw.get("tid", 6)), int(kw.get("n", 24)), float(kw.get("t", 5))
clip = kw.get("clip") or p38.SK[name][pre]["c"]
d = make.R + "/programs/ron/putty/" + name
_, P = r24t.settings(d)
ov = {k: (int(float(v) > 0) if k[0] == "s" else int(round(float(v) * 10.23))) for k, v in kw.items() if k in ("k1", "k2", "k3", "k4", "k5", "k6", "p12", "s7", "s8", "s9", "s10", "s11")}
op = {k: 100. * (float(v) > 0) if k[0] == "s" else float(v) for k, v in kw.items() if k in ov}                    # (the model takes per cent)
s = p38.Sim(d)
cam = r34t.moment(clip, t, tid)
o = s.stream(tid, lambda i: cam, n, keep=1, step=1, **{**r34t.ctl(P[list(P)[pre]], clip), **ov})[-1].astype(np.int64)
m = make.load(name)
built = make.build(m, name, True)
for k in (n, n - 1, n + 1):
    r = num.Run(name, pre, tid, k, op, clip, t, m=m, built=built)
    q = r.blocks({z: r.find(z) for z in ("oy", "ou", "ov")})
    z = np.stack([q["oy"], q["ou"] & 1023, q["ov"] & 1023], -1)
    e = np.abs(z - o[:z.shape[0], :z.shape[1]]).max(-1)
    print("model after %d fields: %.4f %% of the pixels differ, most %d; rows with most: %s, columns: %s" % (k, 100 * (e > 0).mean(), e.max(), np.argsort(-(e > 0).sum(1))[:4], np.argsort(-(e > 0).sum(0))[:4]))
    if not (e > 0).any():
        break
from PIL import Image
S = [r24t.frame(np.stack([o[..., i] for i in range(3)], -1), tid)]
R = num.Run(name, pre, tid, n, op, clip, t, m=m, built=built)
S.append(R.picture())
p38.sheet([("chip", S[0]), ("model", S[1])], 2, 1100, num.make.W + "/view/same_%s.jpg" % name)
z = np.stack([R.blocks({q: R.find(q)})[q] & 1023 for q in ("oy", "ou", "ov")], -1)
e = np.abs(z - o[:z.shape[0], :z.shape[1]])
print("differences in brightness %d, U %d, V %d pixels; by column (last 24): %s" % (*[(e[..., i] > 0).sum() for i in range(3)], (e.max(-1) > 0).sum(0)[-24:]))
if (e > 0).any():
    Image.fromarray((e.clip(0, 63) * 4).astype(np.uint8)).save(num.make.W + "/view/diff_%s.png" % name)     # (red: brightness, green: U, blue: V)
    L = np.argsort(-(e.max(-1) > 0).sum(1))[:2]
    for l in L:
        for i, q in enumerate(("oy", "ou", "ov")):
            print("line %d %s chip %s\n             model %s" % (l, q, o[l, -20:, i], z[l, -20:, i]))
