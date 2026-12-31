"""edges.py <names>: the program in the exact simulation, all six looks at 1080p, one at 720p and one at NTSC: is an outer pixel column out of step with its neighbours?"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import make, p38, r24t, r34t
for name in sys.argv[1:]:
    d = make.R + "/programs/ron/putty/" + name
    _, P = r24t.settings(d)
    s = p38.Sim(d)
    for pre, tid in [(i, 7) for i in range(6)] + [(0, 6), (3, 0)]:
        clip = p38.SK[name][pre]["c"]
        cam = r34t.moment(clip, 5., tid)
        o = s.stream(tid, lambda i: cam, 4, keep=1, step=1, **r34t.ctl(P[list(P)[pre]], clip))[-1].astype(np.int64)
        bad = []
        for i, c in enumerate("YUV"):
            a = o[..., i]
            dx = np.abs(np.diff(a, axis=1)).mean(0)
            if i: dx = dx[1::2]                                       # (colour comes in pairs)
            L, R = dx[:12], dx[-12:][::-1]
            for tag, q in (("left", L), ("right", R)):
                m = np.median(q[2:])
                if q[0] > 2.2 * m + 3 or q[1] > 2.2 * m + 3: bad.append("%s %s %s" % (c, tag, np.round(q[:5], 1)))
        dk = [round(float(o[:, k, 0].mean()) - float(o[:, k2, 0].mean()), 1) for k, k2 in ((0, 3), (1, 3), (-1, -4), (-2, -4))]
        print("%-13s look %d tid %d  brightness of columns 0, 1, last, last but one against the third: %s  %s" % (name, pre, tid, dk, "; ".join(bad) or "fine"), flush=True)
