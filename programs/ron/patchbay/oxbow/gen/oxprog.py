#!/usr/bin/env python3
"""Oxbow, stage B: the live river.  The engine's microprogram, the tables it starts from, and a Machine that runs engine
+ drawing model field by field.

The river is up to 254 points about 28 px apart (X at point-RAM word i, Y at 256 + i; Q10 virtual px about the
screen centre 960, 540).  Each field the engine
  - reads the controls (glides, the rate for the timing ID, the wander G, the valley belt, the lay-down interval),
    the camera's light balance (or the Osc's slow sine) and the edge guard's peak count;
  - scans 16 points (rotating) for a cut-off: a point j >= i + 6 nearer to point i than R; the loop between is
    re-stepped at 80 px into a free region as the lake (S7), then removed from the river;
  - steps the river in ONE forward pass: per point the turn (unit tangents from a reciprocal table, a cross
    product), r0 = clip(34 x curvature, 0.6) smoothed [1 2 1], r1 its lag down the chain, mig = rate (-r0 + G r1),
    the wall beyond the belt, the end taper, a pull toward the valley line ((G - 1) x rate x the distance / 4 Mi, so
    the river never pins itself straight along a wall), the wandering inlet and the outlet held on the valley line;
    the moved point is dropped when nearer than 16.8 px
    to the last kept one, else stored, checked for a split (> 42 px) and walked by the 80-px re-step that writes the
    river's steps into the back region;
  - inserts the split midpoints in a backward pass;
  - every D px of migration lays the present course down as the newest old course (a ring of six; each keeps its
    colour for life); writes the back header set (six old courses by age, the lake, the river), the colour codes,
    the palette; flips the header set and waits.
Ranks: 0 .. 5 the old courses (5 the newest), 6 the lake, 7 the river.  Colour codes: 1 + ring slot for the old
courses, 8 the river and the lake.  See ../../.patchbay_work notes for the design.
"""
import math, os, sys
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from oxasm import Asm, CTLR, PORTS, NWORDS
from oxemu import Emu, s24, sx
import oxmodel as mdl

FISK = [(0.906, 0.714, 0.612), (0.780, 0.840, 0.640), (0.945, 0.845, 0.480), (0.620, 0.770, 0.760),
        (0.890, 0.600, 0.430), (0.725, 0.650, 0.790), (0.850, 0.770, 0.545)]
NIGHT = [(0.20, 0.28, 0.52), (0.30, 0.24, 0.56), (0.16, 0.40, 0.56), (0.44, 0.28, 0.58), (0.22, 0.34, 0.66),
         (0.58, 0.32, 0.54), (0.18, 0.46, 0.52)]
PRINT = [(0.62, 0.74, 0.86), (0.46, 0.62, 0.80), (0.72, 0.80, 0.90), (0.38, 0.54, 0.76), (0.56, 0.68, 0.92),
         (0.78, 0.86, 0.94), (0.50, 0.60, 0.84)]
DUSK = [(0.86, 0.46, 0.32), (0.74, 0.36, 0.44), (0.92, 0.64, 0.36), (0.60, 0.32, 0.48), (0.96, 0.56, 0.46),
        (0.72, 0.46, 0.26), (0.82, 0.52, 0.58)]
# name, the seven old courses' colours, the river, the ground, the ink
PALETTES = [("Survey", FISK, (0.86, 0.94, 0.96), (0.945, 0.915, 0.83), (0.25, 0.20, 0.17)),
            ("Night", NIGHT, (0.99, 0.92, 0.70), (0.055, 0.065, 0.15), (0.03, 0.03, 0.09)),
            ("Blueprint", PRINT, (0.99, 0.95, 0.80), (0.07, 0.19, 0.42), (0.93, 0.96, 1.00)),
            ("Dusk", DUSK, (0.99, 0.86, 0.52), (0.20, 0.11, 0.16), (0.09, 0.05, 0.08))]
LGAIN = 0.88 / 0.8125          # luma authored so the output's luma scale lands the page's cream ground near 766
HW_OLD, HW_RIV = 15, 11        # the still's half-widths (K1's default)
K1_DEF, K2_DEF, K3_DEF, K5_DEF, P12_DEF = 417, 895, 868, 448, 512
TID_HZ = [60, 50, 60, 24, 60, 50, 60, 30, 50, 24, 60, 25, 50, 30, 60, 30]  # timing ID -> fields a second

# ---- the river's constants (Q10 px unless noted)
Q = 1024
CAP = 254                      # points (sentinels at n, n + 1)
DMIN = int(0.6 * 28 * Q)       # drop a point nearer than this to the last kept one
DSPLIT = int(1.5 * 28 * Q)     # split a segment longer than this
E80 = 80 * Q                   # the course step
R0MAX = 1229                   # 0.6, Q11
LAG = 819                      # 0.4, Q11
UFAC = 10384                   # r0 = sin x 68 / (la + lb): the factor after the reciprocal table (Q11)
XLO, XHI, YLO, YHI = -1560, 1640, -840, 840     # watchdog bounds of the re-stepped points (integer px about the centre)
JMAX, MGAP = 96, 6             # cut-off: j - i in MGAP .. JMAX
LBASE = 90                     # cut-off radius also grows 8 points' worth a step of the river's length over 90 steps
XCL, XCH = -1520 * Q, 1600 * Q   # points held inside screen x -560 .. 2560 px (off the picture; the watchdog's x range)
XSK = -1120                    # the river's course starts at its last step left of screen x -160 px (off the picture)
NREL = 24                      # watchdog: fewer points reload
# ---- work RAM (XLD / XST 512 + ...)
WR = 512
W_TBL, W_EXP, W_RATE, W_FLR, W_RING, W_BUSY, W_SPL = 0, 128, 192, 208, 216, 234, 244
NSPL = 8
# floor of the camera balance per timing class: 8 x samples in a half (every 16th pixel of every 4th row)
FLOOR = [8 * (w // 16) * (h // 4) // 2 for (_, w, h, *r) in mdl.CLS]


def rate_word(hz, scn=None):
    """the rate constant (Q12 x 1.06 x 60 / Hz) | the cut-off candidates a pass << 12 (16 x 60 / Hz)"""
    c = int(round(0.06 * (2048 / 1931.0) * (60.0 / hz) * 2048))
    return c | (scn if scn else int(round(16 * 60.0 / hz))) << 12


SCN_TID = {0: 11}              # 480i: 11 candidates a pass, not 16 (its field is the shortest: 225,225 clocks)


def yuv24(c):
    r, g, b = c
    y = 0.299 * r + 0.587 * g + 0.114 * b
    Y = 64 + 876 * y * LGAIN; cb = 512 + 896 * (b - y) / 1.772; cr = 512 + 896 * (r - y) / 1.402
    q = lambda v: max(0, min(255, int(round(v / 4))))
    return q(Y) << 16 | q(cr) << 8 | q(cb)


def pal_words(i):
    _, old, now, ground, ink = PALETTES[i]
    return [yuv24(ground)] + [yuv24(c) for c in old] + [yuv24(now), yuv24(ink)]


def pal_rom():
    """the pixel path's colour table: 4 palettes x 16 codes: 0 the ground, 1 .. 7 the old courses, 8 the river,
    9 .. 14 unused (black), 15 the ink"""
    out = []
    for i in range(4):
        w = pal_words(i)
        out += w[:9] + [16 << 16 | 128 << 8 | 128] * 6 + [w[9]]
    return out


def chains():
    """the still: (x0, y0, steps) for the six old courses and the river"""
    ch = mdl.load_chains()
    return [mdl.restep(ch[i]) for i in range(7)]


def store_init():
    """stage A's still without the halo: planes 0 .. 5 the old courses (rank = plane), 6 empty, 7 the river"""
    c = chains()
    pl = [(x0, y0, p, st, HW_OLD, p) for p, (x0, y0, st) in enumerate(c[:6])] + [None]
    x0, y0, st = c[6]
    pl.append((x0, y0, 7, st, HW_RIV, 7))
    return mdl.store_image(pl)


def river_start():
    """the river's start points: the still's river (its 80-px course), joined off the picture to the inlet at
    (-420, 540) and, by a curve that arrives level, to the outlet at (2,340, 540) (both on the valley line, where the
    engine holds them), resampled at an even spacing near 37 px; integer (X, Y) in Q10 about (960, 540)"""
    import numpy as np
    x0, y0, st = chains()[6]
    p = [(x0, y0)]
    for dx, dy in st: p.append((p[-1][0] + dx, p[-1][1] + dy))
    p = np.array(p, float)
    b = p[-1] - p[-2]; b /= math.hypot(*b)
    head = np.array([-420.0, 540.0])                 # where the inlet starts (the valley line, phase 0)
    P3 = np.array([2340.0, 540.0]); L = 0.45 * math.hypot(*(P3 - p[-1]))
    P1 = p[-1] + b * L; P2 = P3 - np.array([L, 0.0])
    u = np.linspace(0, 1, 401)[1:, None]
    tail = (1 - u) ** 3 * p[-1] + 3 * (1 - u) ** 2 * u * P1 + 3 * (1 - u) * u * u * P2 + u ** 3 * P3
    p = np.vstack([head, p, tail])
    seg = np.hypot(*np.diff(p, axis=0).T); s = np.concatenate([[0], np.cumsum(seg)])
    n = int(round(s[-1] / 37.0)) + 1
    t = np.linspace(0, s[-1], n)
    x = np.interp(t, s, p[:, 0]); y = np.interp(t, s, p[:, 1])
    X = [int(round((v - 960) * Q)) for v in x]; Y = [int(round((v - 540) * Q)) for v in y]
    assert len(X) <= 210
    return X, Y


def ring_init():
    """six slots (oldest .. newest = the still's courses 0 .. 5): [region | n << 4, x0, y0]"""
    out = []
    for p, (x0, y0, st) in enumerate(chains()[:6]):
        out += [p | len(st) << 4, x0, y0]
    return out


def tables():
    qsin = [int(round(2047 * math.sin((i + 0.5) * 2 * math.pi / 1024))) for i in range(256)]
    return qsin


def wram_tables():
    w = [0] * 256
    for i in range(128):        # reciprocal: 15,448 / L for L = (i + 0.5) / 2 px (capped so a unit tangent < 2048)
        w[W_TBL + i] = min(2047, int(round(30896.0 / (i + 0.5))), int(31700.0 / (i + 1)))
    for i in range(64):         # 40 ^ (i / 63), Q11
        w[W_EXP + i] = int(round(2048 * 40 ** (i / 63.0)))
    for t in range(16):
        w[W_RATE + t] = rate_word(TID_HZ[t], SCN_TID.get(t))
    for c in range(7):
        w[W_FLR + c] = FLOOR[c]
    w[W_RING:W_RING + 18] = ring_init()
    return w


def xram_init():
    X, Y = river_start()
    xr = [0] * 768
    for i in range(len(X)):
        xr[i] = X[i] & 0xFFFFFF; xr[256 + i] = Y[i] & 0xFFFFFF
    xr[512:768] = [v & 0xFFFFFF for v in wram_tables()]
    return xr


# ---------------------------------------------------------------- the microprogram
def amb(A, d, x, y):
    """d = max(mx, mx - mx / 8 + mn / 2) of |x|, |y| (alpha-max-beta-min)"""
    k = A.k
    A.ab('_ax', x); A.ab('_ay', y)
    A.mx('_mx', '_ax', '_ay'); A.mn('_mn', '_ax', '_ay')
    A.shr('_q', '_mx', 3); A.sub('_q', '_mx', '_q'); A.shr('_r', '_mn', 1); A.add('_q', '_q', '_r')
    A.mx(d, '_q', '_mx')


def build():
    A = Asm()
    k = A.k
    X0, Y0 = river_start()
    for nm, v in (('hset', 0), ('k1g', K1_DEF << 4), ('k3g', K3_DEF << 4), ('k5g', K5_DEF << 4),
                  ('p12g', P12_DEF << 4), ('pal', 0), ('bal', 0), ('cph', 0), ('ph', 0), ('odo', 0),
                  ('n', len(X0)), ('scan', 0), ('h', 5), ('nvis', 6), ('cool', 0), ('lowc', 0), ('rf', 7),
                  ('lk_on', 0), ('lk_r', 0), ('lk_n', 0), ('lk_x', 0), ('lk_y', 0), ('wdn', 0), ('rlen', 0)):
        A.reg(nm, v)

    A.label('top')
    for nm in ('k1', 'k2', 'k3', 'k4', 'k5', 'k6', 'p12', 'sw', 'cls', 'tid', 'peak', 'ltop', 'lbot'): A.ctl(nm, nm)

    # ---- K4 Colour: the label index at load, then four zones (no hysteresis needed: a zone is 256 counts)
    A.jlt('k4', k(4), 'pal_idx')
    A.shr('pal', 'k4', 8); A.jmp('pal_done')
    A.label('pal_idx'); A.mov('pal', 'k4')
    A.label('pal_done')

    # ---- K1 Width (stage A's): glided 1/8, hw 4 .. 31 for the old courses, 3/4 of it for the river and the lake
    A.shl('t', 'k1', 4); A.sub('t', 't', 'k1g'); A.shr('t', 't', 3); A.add('k1g', 'k1g', 't')
    A.shr('t', 'k1g', 4); A.mulf('t', 't', k(27)); A.add('t', 't', k(512)); A.shr('t', 't', 10)
    A.add('hw', 't', k(4))
    A.shl('t', 'hw', 1); A.add('t', 't', 'hw'); A.add('t', 't', k(2)); A.shr('hwr', 't', 2)
    # ---- K3 Valley (glided 1/16): belt 150 .. 480 px
    A.shl('t', 'k3', 4); A.sub('t', 't', 'k3g'); A.shr('t', 't', 4); A.add('k3g', 'k3g', 't')
    A.shr('t', 'k3g', 4); A.mulf('t', 't', k(330)); A.add('belt', 't', k(150 * Q))
    # ---- K5 Speed (glided 1/8): rate = 0.03 .. 1.2 px a step (Q12, x 1.06 for the normal's length) x 60 / Hz
    A.shl('t', 'k5', 4); A.sub('t', 't', 'k5g'); A.shr('t', 't', 3); A.add('k5g', 'k5g', 't')
    A.add('t', 'tid', k(WR + W_RATE)); A.xld('rw', 't'); A.andr('rc', 'rw', k(4095)); A.shr('scn', 'rw', 12)
    A.shr('t', 'k5g', 8); A.add('t', 't', k(WR + W_EXP)); A.xld('t', 't'); A.mulr('rate', 'rc', 't')
    # ---- P12 Wander (glided 1/16): G = 1.3 .. 3.7 (Q9), the inlet's swing 30 .. 110 px
    A.shl('t', 'p12', 4); A.sub('t', 't', 'p12g'); A.shr('t', 't', 4); A.add('p12g', 'p12g', 't')
    A.shr('t', 'p12g', 4); A.mulr('G', 't', k(2458)); A.add('G', 'G', k(666))
    A.mulf('amp', 't', k(80)); A.add('amp', 'amp', k(30 * Q))
    A.sub('t', 'G', k(512)); A.mulr('kp', 't', 'rate')          # the pull toward the valley line: (G - 1) x rate
    # ---- K2 Interval: D = 40 .. 400 px of migration (Q12 x 1.06, like the rate)
    A.mulf('t', 'k2', k(40)); A.shr('t', 't', 10); A.add('t', 't', k(WR + W_EXP)); A.xld('t', 't')
    A.mulf('D', k(85), 't')
    # ---- the inlet: y = ymid + amp sin(2 pi step / 900)
    A.mulf('t', 'rc', k(143)); A.add('ph', 'ph', 't')

    # ---- camera: the light balance b (Q11), eased 1/16; ymid = 540 - 250 px x K6 x b
    A.label('sec_cam')
    A.andr('t', 'sw', k(16)); A.jnz('t', 'cam_osc')
    A.sub('num', 'lbot', 'ltop'); A.add('den', 'lbot', 'ltop')
    A.add('t', 'cls', k(WR + W_FLR)); A.xld('t', 't'); A.add('den', 'den', 't')
    A.mov('sg', 'num'); A.ab('num', 'num')
    A.mov('bq', k(0)); A.mov('cnt', k(11))
    A.label('cam_div')
    A.shl('num', 'num', 1); A.shl('bq', 'bq', 1); A.jlt('num', 'den', 'cam_dn')
    A.sub('num', 'num', 'den'); A.add('bq', 'bq', k(1))
    A.label('cam_dn')
    A.sub('cnt', 'cnt', k(1)); A.jnz('cnt', 'cam_div')
    A.mn('bq', 'bq', k(2047))
    A.jge('sg', k(0), 'cam_ease'); A.sub('bq', k(0), 'bq'); A.jmp('cam_ease')
    A.label('cam_osc')
    A.mulf('t', 'rc', k(54)); A.add('cph', 'cph', 't'); A.shr('t', 'cph', 14); A.sin('t', 't')
    A.mulr('bq', 't', k(1229))
    A.label('cam_ease')
    A.sub('t', 'bq', 'bal'); A.shr('t', 't', 4); A.add('bal', 'bal', 't')
    A.mulf('t', 'k6', k(250)); A.mulr('t', 'bal', 't'); A.sub('ymid', k(0), 't')
    A.shr('t', 'ph', 14); A.sin('t', 't'); A.mulr('yin', 't', 'amp'); A.add('yin', 'yin', 'ymid')

    # ---- edge guard: the active table's peak count over the last field
    A.label('sec_guard')
    A.jnz('cool', 'gd_cool')
    A.jge('peak', k(209), 'gd_hide')
    A.jge('peak', k(150), 'gd_mid')
    A.add('lowc', 'lowc', k(1)); A.jlt('lowc', k(60), 'gd_done')
    A.mov('lowc', k(0)); A.add('nvis', 'nvis', k(1)); A.mn('nvis', 'nvis', k(6)); A.jmp('gd_done')
    A.label('gd_hide')
    A.sub('nvis', 'nvis', k(1)); A.mx('nvis', 'nvis', k(3)); A.mov('cool', k(4))
    A.label('gd_mid')
    A.mov('lowc', k(0)); A.jmp('gd_done')
    A.label('gd_cool')
    A.sub('cool', 'cool', k(1))
    A.label('gd_done')

    # ---- the regions the front set uses (ring, river, lake); the river's back region
    A.label('sec_busy')
    A.mov('i', k(0))
    A.label('bz_clr')
    A.add('t', 'i', k(WR + W_BUSY)); A.xst(k(0), 't'); A.add('i', 'i', k(1)); A.jlt('i', k(10), 'bz_clr')
    A.mov('i', k(WR + W_RING))
    A.label('bz_ring')
    A.xld('t', 'i'); A.andr('t', 't', k(15)); A.add('t', 't', k(WR + W_BUSY)); A.xst(k(1), 't')
    A.add('i', 'i', k(3)); A.jlt('i', k(WR + W_RING + 18), 'bz_ring')
    A.add('t', 'rf', k(WR + W_BUSY)); A.xst(k(1), 't')
    A.jnz('lk_on', 'bz_lk'); A.jmp('bz_done')
    A.label('bz_lk'); A.add('t', 'lk_r', k(WR + W_BUSY)); A.xst(k(1), 't')
    A.label('bz_done')
    A.call('alloc', 'ret'); A.mov('rb', 'ar')

    # ---- cut-off scan: candidates scan .. scan + scn - 1 (mod n); for each, the last j in i + 6 .. i + 96 nearer
    #      than R = (1.5 + 0.05 per point over 204) x 34 px
    A.label('sec_scan')
    A.sub('t', 'n', k(204)); A.mx('t', 't', k(0)); A.sub('u', 'rlen', k(LBASE)); A.shl('u', 'u', 3); A.mx('t', 't', 'u')
    A.mulf('R', 't', k(1741)); A.add('R', 'R', k(51 * Q))
    A.add('R2', 'R', 'R'); A.mov('newlk', k(0)); A.mov('q', k(0))
    A.label('co_cand')
    A.add('ci', 'scan', 'q'); A.jlt('ci', 'n', 'co_i'); A.sub('ci', 'ci', 'n')
    A.label('co_i')
    A.add('j', 'ci', k(MGAP)); A.add('j1', 'ci', k(JMAX)); A.sub('t', 'n', k(1)); A.mn('j1', 'j1', 't')
    A.jlt('j1', 'j', 'co_nx')
    A.xld('cx', 'ci'); A.add('t', 'ci', k(256)); A.xld('cy', 't'); A.sub('cxl', 'cx', 'R')
    A.mov('best', k(-1))
    # four j a round; a near x goes to the exact test (co_hit) and comes back through 'cr'
    A.label('co_j')
    A.xld('t', 'j'); A.sub('t', 't', 'cxl'); A.jlt('t', k(1), 'co_j1'); A.jlt('t', 'R2', 'co_h0')
    A.label('co_j1')
    A.add('jb', 'j', k(1)); A.xld('t', 'jb'); A.sub('t', 't', 'cxl'); A.jlt('t', k(1), 'co_j2'); A.jlt('t', 'R2', 'co_hb1')
    A.label('co_j2')
    A.add('jb', 'j', k(2)); A.xld('t', 'jb'); A.sub('t', 't', 'cxl'); A.jlt('t', k(1), 'co_j3'); A.jlt('t', 'R2', 'co_hb2')
    A.label('co_j3')
    A.add('jb', 'j', k(3)); A.xld('t', 'jb'); A.sub('t', 't', 'cxl'); A.jlt('t', k(1), 'co_jn'); A.jlt('t', 'R2', 'co_hb3')
    A.label('co_jn')
    A.add('j', 'j', k(4)); A.jge('j1', 'j', 'co_j')
    A.jmp('co_end')
    A.label('co_h0'); A.ldi('cr', 'co_j1'); A.mov('jb', 'j'); A.jmp('co_hit')
    A.label('co_hb1'); A.ldi('cr', 'co_j2'); A.jmp('co_hit')
    A.label('co_hb2'); A.ldi('cr', 'co_j3'); A.jmp('co_hit')
    A.label('co_hb3'); A.ldi('cr', 'co_jn')
    A.label('co_hit')                                     # jb within j1, then the exact distance
    A.jlt('j1', 'jb', 'co_hx')
    A.sub('dx', 't', 'R'); A.add('t', 'jb', k(256)); A.xld('dy', 't'); A.sub('dy', 'dy', 'cy')
    A.ab('u', 'dy'); A.jge('u', 'R', 'co_hx')            # |dy| >= R: no need for the exact distance
    amb(A, 'dd', 'dx', 'dy'); A.jge('dd', 'R', 'co_hx')
    A.mov('best', 'jb')
    A.label('co_hx')
    A.jr('cr')
    A.label('co_end')
    A.jge('best', k(0), 'co_cut')
    A.label('co_nx')
    A.add('q', 'q', k(1)); A.jlt('q', 'scn', 'co_cand')
    A.jmp('co_done')

    # a cut-off at (ci, best): the lake (S7 On), then the loop's points removed
    A.label('co_cut')
    A.andr('t', 'sw', k(1)); A.jnz('t', 'lk_go'); A.jmp('co_rm')
    A.label('lk_go')
    A.call('alloc', 'ret'); A.mov('lb', 'ar')
    A.mulf('em_a', 'lb', k(mdl.REG)); A.mov('em_k', k(0)); A.mov('arc', k(0)); A.mov('wdf2', k(0)); A.mov('skx', k(XLO))
    A.xld('kx', 'ci'); A.add('t', 'ci', k(256)); A.xld('ky', 't')
    A.add('t', 'kx', k(512)); A.shr('em_lx', 't', 10); A.add('t', 'ky', k(512)); A.shr('em_ly', 't', 10)
    A.mov('lhx', 'em_lx'); A.mov('lhy', 'em_ly')
    A.add('p', 'ci', k(1))
    A.label('lk_pt')
    A.xld('xn', 'p'); A.add('t', 'p', k(256)); A.xld('yn', 't')
    A.sub('tx', 'xn', 'kx'); A.sub('ty', 'yn', 'ky'); amb(A, 'dd', 'tx', 'ty')
    A.add('arc', 'arc', 'dd'); A.jlt('arc', k(E80), 'lk_nx')
    A.call('emit', 'ret')
    A.label('lk_nx')
    A.mov('kx', 'xn'); A.mov('ky', 'yn')
    A.add('p', 'p', k(1)); A.jge('best', 'p', 'lk_pt')
    A.mov('newlk', 'em_k')
    A.label('co_rm')                                     # points best .. n - 1 move down to ci + 1 ..
    A.add('d', 'ci', k(1)); A.mov('p', 'best')
    A.label('rm_pt')
    A.xld('t', 'p'); A.xst('t', 'd'); A.add('u', 'p', k(256)); A.xld('t', 'u'); A.add('u', 'd', k(256))
    A.xst('t', 'u'); A.add('p', 'p', k(1)); A.add('d', 'd', k(1)); A.jlt('p', 'n', 'rm_pt')
    A.mov('n', 'd')
    A.label('co_done')
    A.add('scan', 'scan', 'scn')
    A.label('co_mod')
    A.jlt('scan', 'n', 'co_md'); A.sub('scan', 'scan', 'n'); A.jmp('co_mod')
    A.label('co_md')

    # ---- the step: one forward pass over i = -1 .. n - 1 (see the module docstring)
    A.label('sec_step')
    A.sub('nm1', 'n', k(1))
    A.xld('t', 'nm1'); A.xst('t', 'n'); A.add('u', 'n', k(1)); A.xst('t', 'u')          # sentinels
    A.add('u', 'nm1', k(256)); A.xld('t', 'u'); A.add('u', 'n', k(256)); A.xst('t', 'u')
    A.add('u', 'u', k(1)); A.xst('t', 'u')
    A.xld('x1', k(0)); A.xld('y1', k(256))
    for nm in ('ux0', 'uy0', 'ux1', 'uy1', 'r0p', 'r0c', 'l1', 'r1', 'w', 'nspl', 'arc', 'em_k', 'wdf2', 'x0', 'y0'):
        A.mov(nm, k(0))
    A.mov('i', k(-1)); A.mov('a2', k(1)); A.mulf('em_a', 'rb', k(mdl.REG)); A.mov('skx', k(XSK))
    A.label('st_loop')
    A.xld('x2', 'a2'); A.add('t', 'a2', k(256)); A.xld('y2', 't')
    A.sub('tx', 'x2', 'x1'); A.sub('ty', 'y2', 'y1')
    amb(A, 'ln', 'tx', 'ty')
    A.shr('t9', 'ln', 9); A.jge('t9', k(128), 'st_long')
    A.add('t', 't9', k(WR + W_TBL)); A.xld('iv', 't')
    A.shr('t', 'tx', 2); A.mul('iv', 't', 1); A.shr('t', 'ty', 2); A.mrd('ux2', 1)
    A.mul('iv', 't', 1); A.add('lm', 'l1', 't9'); A.mrd('uy2', 1)
    A.label('st_u')
    A.mul('ux1', 'uy2', 1); A.shr('lm', 'lm', 1); A.mrd('c', 1)
    A.mul('uy1', 'ux2', 1); A.mn('lm', 'lm', k(127)); A.mrd('t', 1); A.sub('c', 'c', 't')
    A.add('lm', 'lm', k(WR + W_TBL)); A.xld('v', 'lm')
    A.mul('v', 'c', 1); A.add('sp', 'r0p', 'r0c'); A.mrd('v', 1)
    A.mul('v', k(UFAC), 1); A.add('sp', 'sp', 'r0c'); A.mrd('r2', 1)
    A.mn('r2', 'r2', k(R0MAX)); A.mx('r2', 'r2', k(-R0MAX))
    A.add('s', 'sp', 'r2'); A.shr('s', 's', 2)
    A.sub('d', 's', 'r1'); A.mul(k(LAG), 'd', 1); A.shr('s9', 's', 2); A.mrd('d', 1); A.add('r1', 'r1', 'd')
    A.mul('r1', 'G', 1); A.sub('m', 'nm1', 'i'); A.mrd('X9', 1); A.sub('X9', 'X9', 's9')
    A.mul('X9', 'rate', 1); A.mn('m', 'm', 'i'); A.mrd('mig', 1)
    A.jlt('m', k(10), 'st_end')
    A.label('st_mid')                                    # pl: the pull toward the valley line, (y - ymid) / 2 px x kp
    A.sub('t', 'y0', 'ymid'); A.shr('pl', 't', 11); A.mul('pl', 'kp', 1); A.ab('t', 't'); A.mrd('pl', 1)
    A.jge('t', 'belt', 'st_wall')
    A.label('st_move')
    A.add('t', 'uy0', 'uy1'); A.shr('t', 't', 1); A.mul('t', 'mig', 1); A.add('q', 'ux0', 'ux1'); A.mrd('t', 1)
    A.shr('q', 'q', 1); A.add('xn', 'x0', 't'); A.mul('q', 'mig', 1); A.mn('xn', 'xn', k(XCH)); A.mrd('t', 1)
    A.mx('xn', 'xn', k(XCL)); A.sub('yn', 'y0', 't'); A.sub('yn', 'yn', 'pl'); A.sub('tx', 'xn', 'kx')
    A.label('st_drop2')
    A.sub('ty', 'yn', 'ky'); amb(A, 'dd', 'tx', 'ty')
    A.jlt('dd', k(DMIN), 'st_next')
    A.label('st_keep')
    A.xst('xn', 'w'); A.add('t', 'w', k(256)); A.xst('yn', 't'); A.add('w', 'w', k(1))
    A.jge('dd', k(DSPLIT), 'st_spl')
    A.label('st_arc')
    A.add('arc', 'arc', 'dd'); A.jlt('arc', k(E80), 'st_kk')
    A.call('emit', 'ret')
    A.label('st_kk')
    A.mov('kx', 'xn'); A.mov('ky', 'yn')
    A.label('st_next')
    A.mov('x0', 'x1'); A.mov('y0', 'y1'); A.mov('x1', 'x2'); A.mov('y1', 'y2')
    A.mov('ux0', 'ux1'); A.mov('uy0', 'uy1'); A.mov('ux1', 'ux2'); A.mov('uy1', 'uy2')
    A.mov('r0p', 'r0c'); A.mov('r0c', 'r2'); A.mov('l1', 't9')
    A.add('a2', 'a2', k(1)); A.add('i', 'i', k(1)); A.jlt('i', 'n', 'st_loop')
    A.jmp('st_done')

    # the ends: i = -1 (nothing), 0 (the inlet), 1 (tapered, y the mean of its neighbours), n - 1 (the outlet), the
    # rest of the first and last ten tapered by min(i, n - 1 - i) / 10
    A.label('st_end')
    A.jlt('i', k(1), 'st_sp')
    A.jge('i', 'nm1', 'st_last')
    A.mulf('t', 'm', k(205)); A.mulr('mig', 't', 'mig')
    A.jge('i', k(2), 'st_mid')
    A.add('t', 'uy0', 'uy1'); A.shr('t', 't', 1); A.mulr('t', 't', 'mig'); A.add('xn', 'x0', 't')
    A.add('yn', 'yin', 'y1'); A.shr('yn', 'yn', 1)
    A.label('st_drop')
    A.sub('tx', 'xn', 'kx'); A.jmp('st_drop2')
    A.label('st_sp')
    A.jlt('i', k(0), 'st_next')
    A.mov('xn', 'x0'); A.mov('yn', 'yin')
    A.add('t', 'xn', k(512)); A.shr('em_lx', 't', 10); A.add('t', 'yn', k(512)); A.shr('em_ly', 't', 10)
    A.mov('rhx', 'em_lx'); A.mov('rhy', 'em_ly')
    A.xst('xn', k(0)); A.xst('yn', k(256)); A.mov('w', k(1))
    A.jmp('st_kk')
    A.label('st_last')                                   # the outlet: x fixed, y on the valley line
    A.mov('xn', 'x0'); A.mov('yn', 'ymid')
    A.sub('tx', 'xn', 'kx'); A.sub('ty', 'yn', 'ky'); amb(A, 'dd', 'tx', 'ty')
    A.jmp('st_keep')
    A.label('st_long')                                   # a segment over 64 px: the reciprocal at 2-px steps
    A.shr('t', 'ln', 11); A.mn('t', 't', k(127)); A.add('t', 't', k(WR + W_TBL)); A.xld('iv', 't')
    A.shr('t', 'tx', 4); A.mulr('ux2', 'iv', 't'); A.shr('t', 'ty', 4); A.mulr('uy2', 'iv', 't')
    A.add('lm', 'l1', 't9'); A.jmp('st_u')
    A.label('st_spl')
    A.jge('nspl', k(NSPL), 'st_arc')
    A.add('t', 'nspl', k(WR + W_SPL)); A.sub('q', 'w', k(1)); A.xst('q', 't'); A.add('nspl', 'nspl', k(1))
    A.jmp('st_arc')
    # the wall: beyond the belt the outward part of the move fades to 0 over 90 px (old y; side x the y-move < 0)
    A.label('st_wall')
    A.sub('e', 't', 'belt')
    A.add('q', 'ux0', 'ux1'); A.shr('q', 'q', 1); A.mulr('q', 'q', 'mig')
    A.sub('t', 'y0', 'ymid'); A.jlt('t', k(0), 'wl_neg')
    A.jge('q', k(0), 'st_move'); A.jmp('wl_sc')
    A.label('wl_neg'); A.jlt('q', k(1), 'st_move')
    A.label('wl_sc')
    A.mulr('e', k(46), 'e'); A.sub('e', k(2047), 'e'); A.mx('e', 'e', k(0)); A.mulr('mig', 'e', 'mig')
    A.jmp('st_move')

    # ---- splits: midpoints inserted in a backward pass
    A.label('st_done')
    A.mov('rlen', 'em_k'); A.mn('em_k', 'em_k', k(mdl.REG))
    A.sub('t', k(CAP), 'w'); A.mn('ins', 'nspl', 't'); A.add('n', 'w', 'ins')
    A.jlt('ins', k(1), 'sp_done')
    A.sub('src', 'w', k(1)); A.add('dst', 'src', 'ins'); A.add('jj', 'ins', k(WR + W_SPL - 1)); A.xld('sc', 'jj')
    A.label('sp_pt')
    A.xld('xs', 'src'); A.xst('xs', 'dst'); A.add('t', 'src', k(256)); A.xld('ys', 't'); A.add('t', 'dst', k(256))
    A.xst('ys', 't')
    A.jlt('src', 'sc', 'sp_nx'); A.jlt('sc', 'src', 'sp_nx')
    A.sub('dst', 'dst', k(1)); A.sub('t', 'src', k(1)); A.xld('q', 't'); A.add('q', 'q', 'xs'); A.shr('q', 'q', 1)
    A.xst('q', 'dst'); A.add('t', 't', k(256)); A.xld('q', 't'); A.add('q', 'q', 'ys'); A.shr('q', 'q', 1)
    A.add('t', 'dst', k(256)); A.xst('q', 't')
    A.sub('jj', 'jj', k(1)); A.jlt('jj', k(WR + W_SPL), 'sp_done'); A.xld('sc', 'jj')
    A.label('sp_nx')
    A.sub('src', 'src', k(1)); A.sub('dst', 'dst', k(1)); A.jmp('sp_pt')
    A.label('sp_done')

    # ---- watchdog: a re-stepped point out of bounds, or too few points: a gentle wave across the valley
    A.jnz('wdf2', 'wd_go'); A.jge('n', k(NREL), 'wd_done')
    A.label('wd_go')
    A.add('wdn', 'wdn', k(1)); A.mov('i', k(0)); A.mov('t', k(-1380 * Q)); A.mov('u', k(0))
    A.label('wd_pt')
    A.xst('t', 'i'); A.sin('q', 'u'); A.mulr('q', 'q', k(100 * Q)); A.add('q', 'q', 'ymid')
    A.add('d', 'i', k(256)); A.xst('q', 'd')
    A.add('t', 't', k(28548)); A.add('u', 'u', k(31)); A.add('i', 'i', k(1)); A.jlt('i', k(100), 'wd_pt')
    A.mov('n', k(100)); A.mov('scan', k(0))
    A.label('wd_done')

    # ---- lay-down: every D of migration the present course becomes the newest old course; the lake goes
    A.label('sec_lay')
    A.add('odo', 'odo', 'rate'); A.jlt('odo', 'D', 'ld_done')
    A.sub('odo', 'odo', 'D'); A.mn('odo', 'odo', 'D')
    A.add('h', 'h', k(1)); A.jlt('h', k(6), 'ld_h'); A.mov('h', k(0))
    A.label('ld_h')
    A.mulf('t', 'h', k(3)); A.add('t', 't', k(WR + W_RING))
    A.shl('q', 'em_k', 4); A.add('q', 'q', 'rb'); A.xst('q', 't')
    A.add('t', 't', k(1)); A.add('q', 'rhx', k(960)); A.xst('q', 't')
    A.add('t', 't', k(1)); A.add('q', 'rhy', k(540)); A.xst('q', 't')
    A.mov('lk_on', k(0)); A.mov('newlk', k(0))
    A.label('ld_done')
    A.jlt('newlk', k(1), 'lk_keep')
    A.mov('lk_on', k(1)); A.mov('lk_r', 'lb'); A.mov('lk_n', 'newlk')
    A.add('lk_x', 'lhx', k(960)); A.add('lk_y', 'lhy', k(540))
    A.label('lk_keep')
    A.andr('t', 'sw', k(1)); A.jnz('t', 'lk_sw'); A.mov('lk_on', k(0))
    A.label('lk_sw')

    # ---- the back header set: planes 0 .. 5 the ring by age (rank = plane), 6 the lake, 7 the river
    A.label('sec_hdr')
    A.sub('back', k(1), 'hset'); A.shl('hb', 'back', 5); A.add('hb', 'hb', k(mdl.HDR))
    A.shl('hwo', 'hw', 7); A.shl('hwq', 'hwr', 7)
    A.sub('sl', 'h', k(5)); A.jge('sl', k(0), 'hd_s0'); A.add('sl', 'sl', k(6))
    A.label('hd_s0')
    A.mov('p', k(0)); A.sub('vis', k(6), 'nvis')
    A.label('hd_pl')
    A.mulf('t', 'sl', k(3)); A.add('t', 't', k(WR + W_RING)); A.xld('q', 't')
    A.add('t', 't', k(1)); A.xld('u', 't'); A.csw('u', 'hb'); A.add('hb', 'hb', k(1))
    A.add('t', 't', k(1)); A.xld('u', 't'); A.csw('u', 'hb'); A.add('hb', 'hb', k(1))
    A.andr('u', 'q', k(15)); A.mulf('u', 'u', k(mdl.REG)); A.csw('u', 'hb'); A.add('hb', 'hb', k(1))
    A.shr('u', 'q', 4); A.jge('p', 'vis', 'hd_vis'); A.mov('u', k(0))
    A.label('hd_vis')
    A.add('u', 'u', 'hwo'); A.shl('t', 'p', 12); A.add('u', 'u', 't'); A.csw('u', 'hb'); A.add('hb', 'hb', k(1))
    A.add('sl', 'sl', k(1)); A.jlt('sl', k(6), 'hd_sl'); A.mov('sl', k(0))
    A.label('hd_sl')
    A.add('p', 'p', k(1)); A.jlt('p', k(6), 'hd_pl')
    # colour codes: rank p shows ring slot (h - 5 + p) mod 6, code 1 + slot
    A.sub('sl', 'h', k(4)); A.jge('sl', k(1), 'cd_s'); A.add('sl', 'sl', k(6))
    A.label('cd_s')
    for r in range(6):
        A.out('code%d' % r, 'sl')
        if r < 5:
            l = A.newl()
            A.add('sl', 'sl', k(1)); A.jlt('sl', k(7), l); A.mov('sl', k(1)); A.label(l)
    A.out('code6', k(8)); A.out('code7', k(8))
    # plane 6: the lake
    A.csw('lk_x', 'hb'); A.add('hb', 'hb', k(1)); A.csw('lk_y', 'hb'); A.add('hb', 'hb', k(1))
    A.mulf('u', 'lk_r', k(mdl.REG)); A.csw('u', 'hb'); A.add('hb', 'hb', k(1))
    A.mov('u', k(0)); A.jlt('lk_on', k(1), 'hd_lk')
    A.add('u', 'lk_n', 'hwq')
    A.label('hd_lk')
    A.add('u', 'u', k(6 << 12)); A.csw('u', 'hb'); A.add('hb', 'hb', k(1))
    # plane 7: the river
    A.add('u', 'rhx', k(960)); A.csw('u', 'hb'); A.add('hb', 'hb', k(1))
    A.add('u', 'rhy', k(540)); A.csw('u', 'hb'); A.add('hb', 'hb', k(1))
    A.mulf('u', 'rb', k(mdl.REG)); A.csw('u', 'hb'); A.add('hb', 'hb', k(1))
    A.add('u', 'em_k', 'hwq'); A.add('u', 'u', k(7 << 12)); A.csw('u', 'hb')
    A.out('pal', 'pal')
    A.mov('rf', 'rb')
    A.mov('hset', 'back'); A.out('hset', 'hset')
    A.wait()
    A.jmp('top')

    # ---- subroutines (return through 'ret')
    # alloc: the first region not busy, marked busy -> ar
    A.label('alloc')
    A.mov('ar', k(0))
    A.label('al_lp')
    A.add('t', 'ar', k(WR + W_BUSY)); A.xld('u', 't'); A.jlt('u', k(1), 'al_got')
    A.add('ar', 'ar', k(1)); A.jlt('ar', k(9), 'al_lp')
    A.label('al_got')
    A.add('t', 'ar', k(WR + W_BUSY)); A.xst(k(1), 't'); A.jr('ret')
    # emit: arc >= 80 px on the segment (kx, ky) -> (xn, yn) of length dd: the course's next point at 80 px of arc,
    # rounded to whole px, written as a step from the last one (the rounding carried forward)
    A.label('emit')
    A.sub('arc', 'arc', k(E80)); A.sub('rem', 'dd', 'arc')
    A.shr('t', 'dd', 9); A.mov('q', 'rem'); A.jlt('t', k(128), 'em_s')
    A.shr('t', 'dd', 11); A.shr('q', 'rem', 2)           # a segment over 64 px: the reciprocal at 2-px steps
    A.label('em_s')
    A.mn('t', 't', k(127)); A.add('t', 't', k(WR + W_TBL)); A.xld('t', 't')
    A.mulr('f', 't', 'q'); A.mulr('f', k(543), 'f'); A.mn('f', 'f', k(2047))
    A.sub('q', 'xn', 'kx'); A.mulr('q', 'f', 'q'); A.add('ex', 'kx', 'q')
    A.sub('q', 'yn', 'ky'); A.mulr('q', 'f', 'q'); A.add('ey', 'ky', 'q')
    A.mulr('ex', k(2), 'ex'); A.mulr('ey', k(2), 'ey')          # round(v / 1024)
    A.jlt('ex', k(XLO), 'em_bad'); A.jge('ex', k(XHI), 'em_bad')
    A.jlt('ey', k(YLO), 'em_bad'); A.jge('ey', k(YHI), 'em_bad')
    A.jge('em_k', k(1), 'em_w'); A.jge('ex', 'skx', 'em_w')
    A.mov('rhx', 'ex'); A.mov('rhy', 'ey'); A.jmp('em_mv')      # the river's head: a step wholly off the left
    A.label('em_w')
    A.jge('em_k', k(mdl.REG), 'em_ov')
    A.sub('q', 'ex', 'em_lx'); A.andr('q', 'q', k(255)); A.shl('q', 'q', 8)
    A.sub('u', 'ey', 'em_ly'); A.andr('u', 'u', k(255)); A.add('q', 'q', 'u')
    A.csw('q', 'em_a')
    A.label('em_ov')                                     # past 96 steps counted, not stored
    A.add('em_a', 'em_a', k(1)); A.add('em_k', 'em_k', k(1))
    A.label('em_mv')
    A.mov('em_lx', 'ex'); A.mov('em_ly', 'ey')
    A.label('em_full')
    A.jge('arc', k(E80), 'emit'); A.jr('ret')
    A.label('em_bad')
    A.mov('wdf2', k(1)); A.jmp('em_full')
    return A


def ucode_words(A):
    """the program, the rest of the 768 words filled with a fixed random pattern (never executed: it keeps the code
    ROM at its full size in synthesis)"""
    w = A.words()
    x = 0x2545F491
    out = list(w)
    while len(out) < NWORDS:
        x = (x * 1103515245 + 12345) & 0xFFFFFFFF
        out.append((x >> 1 ^ x << 7) & 0xFFFFFFFF)
    return out


class Machine:
    """engine + drawing model, field by field.  ctl: k1 .. k6, p12 (0 .. 1023), sw (bit 0 S7 .. bit 4 S11), tid, and
    the hardware inputs peak (the active table's peak count), ltop, lbot (the camera's sums)"""
    def __init__(self, **ctl):
        self.A = build()
        self.words = self.A.words()
        self.qsin = tables()
        self.cs = store_init()
        self.c = dict(k1=K1_DEF, k2=K2_DEF, k3=K3_DEF, k4=0, k5=K5_DEF, k6=1023, p12=P12_DEF, sw=3, tid=14,
                      peak=0, ltop=0, lbot=0)
        self.c.update(ctl)
        ctlmap = {CTLR[n]: (lambda n=n: self.c[n]) for n in ('k1', 'k2', 'k3', 'k4', 'k5', 'k6', 'sw', 'p12', 'tid',
                                                              'peak', 'ltop', 'lbot')}
        ctlmap[CTLR['cls']] = lambda: mdl.TCLASS[self.c['tid']]
        self.emu = Emu(self.words, self.A.rf_init(), self.qsin, xram_init(), self.cs, ctlmap)
        self.clocks = 0; self.nfield = 0
        self.front = 0                     # the header set the finder reads (latched at the field start)
        self.fports = {}

    def reg(self, name): return s24(self.emu.rf[self.A.regs[name]])

    def cols(self, P=None):
        """the ten colours the pixel path shows: the ground, ranks 0 .. 7 through their codes, the ink"""
        P = self.emu.ports if P is None else P
        rom = pal_rom()[16 * (P.get(PORTS['pal'], 0) & 3):][:16]
        w = [rom[0]] + [rom[P.get(PORTS['code%d' % r], 1 + r if r < 6 else 8) & 15] for r in range(8)] + [rom[15]]
        return [((v >> 16) & 255, (v >> 8) & 255, v & 255) for v in w]

    def step(self):
        """one field of the engine"""
        self.clocks = self.emu.run(); self.nfield += 1
        return self.clocks

    def frame(self, W=None, H=None, stats=None):
        """the field after the passes run so far (geometry from the last pass, its colours)"""
        cls = mdl.TCLASS[self.c['tid']]
        W = W or mdl.CLS[cls][1]; H = H or mdl.CLS[cls][2]
        hs = self.emu.ports.get(PORTS['hset'], 0) & 1
        return mdl.render(self.cs, hs, self.cols(), cls, W, H, stats, banks=bool(self.c['sw'] & 2))


if __name__ == '__main__':
    A = build()
    w = A.words()
    print('program %d words of %d, registers %d of 256' % (len(w), NWORDS, A.nreg))
