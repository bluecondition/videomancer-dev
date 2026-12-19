#!/usr/bin/env python3
"""Video decoder input capture windows per routed build, and a seed check against a hardware-known pair of builds.

The core captures the decoder's pins (ADV7611 on the HDMI configs, ADV7181C on analog) in fabric flip-flops with no
input timing constraints, so where a build is placed decides on which clock edge each pin is captured. Two relations
decide the camera's colours:
  - DE into the 4:2:2 converter's phase flip-flop (s_phase, through one LUT into its clock enable) against the chroma
    pins: which sample is taken as Cb and which as Cr;
  - HSYNC against DE into s_avid_d1: the hsync -> avid parity that the program (or a generated avid) carries out.
Either one landing a clock apart from where it was in the program's good build swaps U and V over everything drawn
from the camera. rainpane v0.2.0 (2026-12-19): a steady green tint in every mode; the same netlist routed on another
seed was right on hardware. See CLAUDE.md, "Camera colour can flip with placement".

window = clock arrival - (data arrival + setup) at the capture flip-flop, in ns. A pin is captured a clock late when
its window is below the decoder's output delay T, which is unknown; a good and a bad build of one program bound it.

  rx_capture.py table ADV7611|ADV7181C build.sdf > build.cap     per flip-flop (route with nextpnr --sdf)
  rx_capture.py summary a.cap [b.cap ...]                        clock arrival and the windows that decide colour
  rx_capture.py score --good g.cap --bad b.cap c1.cap [c2.cap ...]
        for every T that explains "good right, bad wrong" (and no chroma bits split, i.e. no noise), does the
        candidate give the good build's U/V outcome? 100 % = for all of them. Ranked, best first.
"""
import re
import sys


def parse(path):
    users, into, iop, setup = {}, {}, {}, {}
    cell = None
    rx_ic = re.compile(r'\(INTERCONNECT (\S+)/(\S+) (\S+)/(\S+) \((\d+):')
    rx_inst = re.compile(r'\(INSTANCE (\S+)\)')
    rx_iop = re.compile(r'\(IOPATH (\S+) (\S+) \((\d+):')
    rx_su = re.compile(r'\(SETUPHOLD \(\w+ (\S+)\) \(posedge CLK\) \((\d+):')
    for line in open(path):
        if 'INTERCONNECT' in line:
            m = rx_ic.search(line)
            if m:
                dc, dp, uc, up, d = m.groups()
                dc, uc = dc.replace('\\', ''), uc.replace('\\', '')
                users.setdefault((dc, dp), []).append(((uc, up), int(d) / 1000))
                into[(uc, up)] = ((dc, dp), int(d) / 1000)
            continue
        m = rx_inst.search(line)
        if m:
            cell = m.group(1).replace('\\', '')
            continue
        m = rx_iop.search(line)
        if m and cell:
            iop.setdefault(cell, {})[(m.group(1), m.group(2))] = int(m.group(3)) / 1000
            continue
        m = rx_su.search(line)
        if m and cell:
            setup[(cell, m.group(1))] = int(m.group(2)) / 1000
    return users, into, iop, setup


def table(dec, path):
    users, into, iop, setup = parse(path)

    def clk_at(cell):
        a, node = 0.0, (cell, 'CLK')
        for _ in range(4):
            src = into.get(node)
            if not src:
                return None
            (dc, dp), d = src
            a += d
            if dc.endswith('$sb_io'):
                return a
            ins = [(i, dd) for (i, o), dd in iop.get(dc, {}).items() if o == dp]
            if not ins:
                return None
            a += ins[0][1]
            node = (dc, ins[0][0])
        return None

    def caps(pad):
        out, front = [], [((pad + '$sb_io', 'D_IN_0'), 0.0, 0)]
        for _ in range(4):
            nxt = []
            for drv, a, nl in front:
                for (uc, up), d in users.get(drv, []):
                    p = iop.get(uc, {})
                    if ('CLK', 'O') in p:
                        c = clk_at(uc)
                        if c is not None and up != 'CLK':
                            out.append((uc, up, nl, c - (a + d + setup.get((uc, up), 0.47)), c, a + d))
                    elif not uc.endswith('$sb_io'):
                        nxt += [((uc, o), a + d + dd, nl + 1) for (i, o), dd in p.items() if i == up]
            front = nxt
        return out

    de = 'ADV7611_DE' if dec == 'ADV7611' else 'ADV7181C_FIELD_DE'
    for nm in [de, f'{dec}_HSYNC', f'{dec}_VSYNC'] + [f'{dec}_D[{i}]' for i in range(24)]:
        for uc, up, nl, w, c, a in caps(nm):
            print(f"{nm:18s} w {w:+6.2f}  clk {c:5.2f} data {a:5.2f} luts {nl}  {uc}/{up}")


def load(path):
    rows = [l.split() for l in open(path) if l.strip()]
    de = [r for r in rows if r[0].endswith('_DE')]
    pick = lambda key: [float(r[2]) for r in de if key in r[-1]]
    d = dict(clk=float(de[0][4]) if de else None, ph=pick('s_phase'), av=pick('s_avid_d1'),
             hs=[float(r[2]) for r in rows if r[0].endswith('_HSYNC')],
             ch=[float(r[2]) for r in rows if 's_yuv422_c' in r[-1]],
             lu=[float(r[2]) for r in rows if 's_yuv422_y' in r[-1]])
    if not (d['ph'] and d['av'] and d['hs'] and d['ch']):
        sys.exit(f"{path}: missing DE / HSYNC / chroma captures (a config with no decoder input?)")
    d['ph'], d['av'], d['hs'] = d['ph'][0], d['av'][0], min(d['hs'])
    return d


def outcome(d, T):
    """U/V outcome at decoder delay T: (DE@s_phase vs chroma split) xor (HSYNC vs DE@s_avid_d1 split); None = noise."""
    cl = {w < T for w in d['ch']}
    if len(cl) > 1:
        return None
    late = cl.pop()
    return ((d['ph'] < T) != late) ^ ((d['hs'] < T) != (d['av'] < T))


def rng(a):
    return f"{min(a):+.2f}..{max(a):+.2f}" if a else "-"


def summary(paths):
    for p in paths:
        d = load(p)
        print(f"{p.split('/')[-1]:28s} clk {d['clk']:.2f}  DE@s_phase {d['ph']:+.2f}  DE@s_avid_d1 {d['av']:+.2f}  "
              f"HSYNC {d['hs']:+.2f}  chroma {rng(d['ch'])}  luma {rng(d['lu'])}")


def score(good, bad, cands):
    g, b = load(good), load(bad)
    Ts = [t / 100 for t in range(-500, 501)]
    ok = [T for T in Ts if outcome(g, T) is not None and outcome(b, T) is not None and outcome(g, T) != outcome(b, T)]
    if not ok:
        sys.exit("no decoder delay explains this good / bad pair under the model")
    runs = []
    for T in ok:
        if runs and T - runs[-1][1] < 0.011:
            runs[-1][1] = T
        else:
            runs.append([T, T])
    print("decoder delays T that explain the pair:", "  ".join(f"{a:+.2f}..{b:+.2f}" for a, b in runs))
    res = []
    for p in cands:
        d = load(p)
        res.append((sum(outcome(d, T) == outcome(g, T) for T in ok) / len(ok), p, d))
    for f, p, d in sorted(res, key=lambda r: -r[0]):
        print(f"  {100 * f:5.1f}%  {p.split('/')[-1]:28s} clk {d['clk']:.2f}  DE@s_phase {d['ph']:+.2f}  "
              f"DE@s_avid_d1 {d['av']:+.2f}  HSYNC {d['hs']:+.2f}  chroma {rng(d['ch'])}")


if __name__ == '__main__':
    a = sys.argv[1:]
    if len(a) == 3 and a[0] == 'table':
        table(a[1], a[2])
    elif len(a) >= 2 and a[0] == 'summary':
        summary(a[1:])
    elif len(a) >= 6 and a[0] == 'score' and a[1] == '--good' and a[3] == '--bad':
        score(a[2], a[4], a[5:])
    else:
        sys.exit(__doc__)
