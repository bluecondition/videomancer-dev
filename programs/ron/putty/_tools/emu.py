"""emu.py <name> [preset or -] [k1=.. s7=..] [tid=7] [fields=3]: runs a program's processor part alone: clocks of the field part and of the lines, overflows, first / middle lines"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make, cpu38
LINES = {0: (240, 4), 8: (288, 6), 4: (480, 3), 12: (576, 5), 6: (720, 2), 5: (720, 2), 2: (540, 1), 7: (1080, 0)}
FS = {0: 40, 2: 40, 4: 40, 6: 40, 5: 48, 8: 48, 12: 48, 7: 80}


def regs(m, pre, tid, ov):
    d = {"k%d" % (i + 1): (k[1] if not (len(k) > 3 and k[3]) else (2 * k[1] + 1) * 50 / len(k[3])) for i, k in enumerate(m.KNOBS)}
    d.update(k6=100, p12=m.SLIDER[1], s7=0, s8=0, s9=0, s10=0, s11=0)
    p = dict(m.PRESETS[pre][1])
    for k, v in p.items():
        if k[0] == "k" and k != "k6" and len(m.KNOBS[int(k[1]) - 1]) > 3 and m.KNOBS[int(k[1]) - 1][3]:
            p[k] = (2 * v + 1) * 50 / len(m.KNOBS[int(k[1]) - 1][3])
    d.update(p)
    d.update(ov)
    r = {k: (32768 if v else 0) if k[0] == "s" else int(round(v * 10.23)) << 5 for k, v in d.items()}
    r.update(tc=LINES[tid][1], fs=FS[tid] << 8, rnd=12345)
    return r


def run(name, pre=0, tid=7, fields=3, ov={}, wraps=()):
    m = make.load(name)
    v, lat, P, c, b = make.build(m, name, True)
    e = cpu38.Emu(c)
    for f in range(30):
        e.field(regs(m, pre, tid, ov), 1)                # knobs that glide get there
    e.over = {}
    for f in range(fields):
        o = e.field(regs(m, pre, tid, ov), LINES[tid][0])
    return m, c, e, o


if __name__ == "__main__":
    a = sys.argv[1:]
    kw = dict(q.split("=") for q in a if "=" in q)
    tid, fields = int(kw.pop("tid", 7)), int(kw.pop("fields", 3))
    ov = {k: float(v) for k, v in kw.items()}
    rest = [q for q in a[1:] if "=" not in q]
    for pre in ([int(q) for q in rest] or range(len(make.load(a[0]).PRESETS))):
        m, c, e, o = run(a[0], pre, tid, fields, ov)
        L = e.clocks[1:]
        print("%-16s field part %d clocks; a line: mean %d, most %d (line %d)" % (m.PRESETS[pre][0], e.clocks[0], sum(L) / len(L), max(L), L.index(max(L))))
        if len(rest) == 1:
            for i in (0, 1, 2, len(o) // 4, len(o) // 2, len(o) - 2):
                print("   line %d: %s" % (i, o[i]))
        cpu38.warn(e, getattr(m, "WRAPS", ()))
