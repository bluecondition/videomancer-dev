"""WORMHOLE: a bending tunnel with walls made of the picture"""
import math
from pipe import *
import make, cpu38, polar
TITLE, VERSION = "Wormhole", "0.1.1"
DESC = "A bending tunnel with walls made of the picture, and the live picture at the far end."
CATS = ["Warp", "Scene"]
ABOUT = """
A tunnel opens in the picture and one falls into it. Its walls are the picture, copy behind copy, and at the far end hangs the picture itself. The tunnel bends and
winds; it can be round, a triangle, a square, a honeycomb cell or a star.

Engine:
  picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
  bend     every depth of the tunnel has a middle of its own on the screen (a table, 32 depths, straight lines in between). How deep a pixel lies depends on where
           that middle is, and the other way round: the pixel takes the depth found for it on the line above. A line later the answer is right to a hair, and
           because the middle never moves faster than the tunnel narrows, it always settles
  depth    log of the distance from that middle (two logs by turns, the hypotenuse by a small table in logic) plus the shape's own log for the angle; two to the power of it
           is the depth in true perspective
  round    arc tangent and the shapes share one table in block RAM
"""
KNOBS = [("Copies", 30, "how many times the picture goes round the wall, one to four (each time with its mirror image)", None),
         ("Speed", 34, "how fast one falls", None),
         ("Twist", 35, "the wall winds round like the thread of a screw", None),
         ("Shape", 0, "round, triangle, square, honeycomb cell, star", None),
         ("Bend", 45, "how far the tunnel bends to the sides", None)]
SWITCHES = [("End", "Picture", "Light", "the picture hangs at the far end, or bright light comes in"),
            ("Ribs", "Off", "On", "frames across the wall, every half picture"),
            ("Rainbow", "Off", "On", "the wall in colours that change with the depth"),
            ("Direction", "Forwards", "Backwards", "falling in, or being pulled out")]
SLIDER = ("Plunge", 60, "from a porthole at the edge of the screen to a long tunnel with a tiny end")
PRESETS = [("Init", {}),
           ("Square Shaft", dict(k1=30, k2=38, k3=0, k4=50, k5=30, s8=1, p12=78)),
           ("Light at End", dict(k1=55, k2=40, k3=70, k4=0, k5=70, s7=1, p12=92)),
           ("Starfish", dict(k1=10, k2=35, k3=45, k4=100, k5=40, s9=1, p12=82)),
           ("Honeycomb Pipe", dict(k1=75, k2=32, k3=90, k4=70, k5=60, s8=1, s9=1, p12=100)),
           ("Porthole", dict(k1=30, k2=30, k3=20, k4=0, k5=60, p12=26))]
NOTES = dict(mark="Approve",
    what="""A tunnel opens in the picture and one falls into it. Its walls are the picture, copy behind copy, and at the far end hangs the live picture itself, or bright light comes in. The tunnel bends and winds; it can be round, a triangle, a square, a honeycomb cell or a star, with frames across its walls or in all colours.""",
    law=dict(K1="the picture 1 to 4 times round the wall (each time with its mirror image), with a dead band", K2="square law: with two copies 0.2 to 6 half pictures of the wall a second go by",
             K3="0 to 103 degrees of twist for every doubling of the depth (with one copy; half that with two, a quarter with four)", K4="round, triangle, square, honeycomb cell, star (a fifth of the knob each, with a dead band)",
             K5="the middle of the tunnel moves aside by up to 55 % (down: 30 %) of what the tunnel has narrowed by, in a direction that turns with the depth and with time",
             S7="Picture / Light", S8="Off / On: a frame every half picture, black edges round a light core", S9="Off / On: half the colour wheel for every doubling of the depth", S10="Forwards / Backwards",
             P12="radius of the far end from 1,290 units (outside the screen) to 78 (a picture is 1,080 units high)"),
    engine="""
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  bend       every depth has a middle of its own on the screen: a table of 32 depths, an eighth of an octave apart, straight lines between, written once a field. How deep a pixel lies depends on
             that middle and the middle on the depth, so the pixel starts from the depth found for it on the line above (one block RAM, every 16th pixel, straight lines between)
  depth      two logarithms by turns, the hypotenuse by a small table in logic, plus the shape's own logarithm for the angle; two to the power of it is the place on the wall in true perspective
  round it   arc tangent and the four shapes share one block RAM, read twice for each pair of pixels
  processor  706 of 768 words. A line needs 94 clocks""",
    history="v0.1.1 (2026-12-31): on the last 16 columns the wall was bent wrongly, because the table of bends, which is read twice for each pair of pixels, lost its second reading at the end of the line; and the first pixel column took a quarter of its brightness and colour from a wrong place just outside the picture. Every other pixel is the same as before.",
    learned=["A bending tunnel needs the depth to find the middle and the middle to find the depth. Taking the depth from the line above settles it in a line or two, because the middle never moves as fast as the tunnel narrows. The sketch, which goes round a loop five times for each pixel, still had a kink there.",
             "One block RAM can answer twice for each pair of pixels when the two addresses are looked at an odd number of clocks apart. The compiler's solver keeps them so.",
             "A square with two fraction bits too few made the power of two go wrong near the top of every octave: some frames of the wall lost their light core and the depth stuck near the far end. At the size of a contact sheet it looked like a style. It led to a check in numbers (_tools/num.py) that draws a full 1080p picture of the compiled pixel path in 15 seconds.",
             "Counters that hold their first value until the picture starts can stand at the very start of the pipeline. The camera then waits 3 clocks for the test sheet instead of 6.",
             "The first stock build failed on SD Dual: 7,362 logic cells with all 32 block RAMs in use found no legal placement on any of the three seeds. The syncs now wait on a counter for every edge (about 45 cells) instead of three 74-stage shift registers, and the picture window with its two extra pixels is made where it is needed instead of being carried along. 7,228 cells fit."],
    seed="All eight configs of v0.1.1 finished on the first seed. SD Dual took 284 s of the 300 s a seed is allowed (on a busy computer); if one runs over, the stock flow goes on with seed 2, as it did for SD Analog of v0.1.0.",
    sketch=["The picture comes from a store of 128 x 128 points (sketch: 160 x 90).",
            "The frames across the wall are ivory (sketch: gold, white with the rainbow) and their edges are a pixel or two ragged.",
            "The rainbow goes by doublings of the depth, not by the depth itself, so it has more colours near the front and fewer at the end.",
            "The faint light ring round the far end is left out."],
    checked="""Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; two full-size 1080p pictures; the test sheet at 720p; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences). Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 6.2 to 7.3 in the picture; averaged over 4 x 4 pixels 5.7 becomes 4.8 to 6.4. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "The far walls at high Plunge: many small copies of a live camera, which may shimmer.", "Ribs are crisp light lines that move, the kind of picture that bars on HD HDMI came from in other programs (the output is smoothed and held under white here)."])
WORDS, SYNC_FF = 768, True
WRAPS = ("sqv", "phx", "phy", "phv", "u16", "hh")

L2 = math.log2
NS = (3, 4, 6, 5)                                                       # sides (the last: the star's arms)


def shapes():
    """for a triangle, a square, a honeycomb cell and a star: log2 of (distance to the side / distance to the middle), 32 steps from the middle of a side to the corner. Value (1/512 octave, signed)
    and how much it falls to the next step (1/512 octave)"""
    t = []
    for k, n in enumerate(NS):
        g = lambda d: L2(math.cos(d * 2 * math.pi / n) * (1.45 if k == 0 else 1.08)) if k < 3 else L2(1 + .24 * math.cos(d * 2 * math.pi))
        v = [round(512 * g(i / 64)) for i in range(33)]
        for i in range(32):
            s = v[i] - v[i + 1]
            assert 0 <= s < 64 and -512 <= v[i] < 512, (k, i, s)
            t.append(((v[i] & 1023) << 6) + s)
    return t


def atans():
    """arc tangent of 2 ** (i / 16), 1/8 to 1/4 of a turn (value, 1/16384 turn) and its rise (steps of 2)"""
    f = lambda z: math.atan(2 ** (z / 16)) / (2 * math.pi) * 16384 - 2048
    t = []
    for i in range(128):
        v = min(2047, round(f(i)))
        t.append((v << 5) + min(31, max(0, round((f(i + 1) - v) / 2))))
    return t


def pipe(P, b):
    b.mix()
    f = P.par
    ribs, light = P.ext("s_rb", 0, 1), P.ext("s_li", 0, 1)
    ix, found = b.above("ix", 11)                                        # how deep: 1/8 octave a step, 6 bits between
    xx = b.across()
    # the middle of the tunnel at that depth: across on even pixels, down on odd ones
    o = b.odd[0]
    cv, cs = P.table("tc", cat(ix[10, 6], o), 16, [(10, 0, True), (6, -1, True)])
    cm = P.mul(cs, P.reg(ix[5, 0], "if").f_(6), "cm", f=1)
    o = b.odd[0]
    a = P.reg(P.reg(mux(o, f("yl", -540, 540, 1), xx), "xy") - P.reg((cv + cm).lim(-511, 511.5), "ce"), "ao").lim(-1475, 1475)
    # its log; the longer side, the difference and both signs stay for a pair of pixels
    lo = polar.log2(P, P.reg(a.mag, "am"), "la")                         # log2 (half units) + 4
    o = b.odd[0]
    d = P.hold(lo - lo.px(1), o, "dt", strict=True)                                   # log |y| - log |x|
    o1 = b.odd[0]
    lm = P.hold(mux(d.neg, lo.px(1), lo).q(10), b.odd[0], "lm", strict=True)
    lr = P.reg(lm + polar.hyp(P, d), "lr")
    an_ = a.neg
    sy, sx = P.hold(an_, b.odd[0], "sy", strict=True), P.hold(an_.px(1), b.odd[0], "sx", strict=True)
    # the angle from straight down (a full turn = 2^14), counter-clockwise: arc tangent of |x| / |y|
    m = P.reg(clamp(d.mag, 0, 8 - 2 ** -10), "tm").u()
    ra, second = P.rom2a(atans() + shapes(), cat(P.k(0), m[12, 6]), "tb", w=16)
    i = P.reg(X(P, "row", (ra[4, 0], m[5, 0]), 0, 31 * 63, 5), "ti")
    q = P.reg((ra[15, 5] + i.q(0)).lim(0, 2048).wide(12), "tq").u()
    q = X(P, "same", (cat(P.k(0), q[11], ~q[11], q[10, 0]),), 2048, 4096, 0, 14, False)     # 2048 more
    th = P.reg(mux(P.reg(d.neg, "dg"), q, P.k(4096) - q).lim(0, 4096), "tt").wide(14).u()             # |x| longer (d negative): beyond an eighth of a turn
    z = th.flip(sy)
    be = P.reg(cat(z[13] ^ sy, z[12, 0]).flip(sx), "be")
    ns = f("ns", 0, 7, 0)
    # times the number of sides on odd pixels, times the copies on even ones
    o = b.odd[0]
    pr = P.mul(be, P.reg(mux(o, ns, f("nc", 0, 7, 0)), "mn"), "pr", f=0)
    s = pr.u()[13, 0]                                                    # odd pixels: the place within a side, 0 = its middle
    fo = P.reg(s[12, 0].flip(s[13] ^ ns[0]), "fo")                       # (odd numbers of sides: the middle of one points up)
    rb = second(cat(P.k(1), f("ks", 0, 3, 0), fo[12, 8]))
    fr = P.hold(fo[7, 2], b.odd[0], "fr", strict=True).f_(6)
    sv = rb[15, 6].s_(9) - P.mul(rb[5, 0].f_(9), fr, "sm", f=10)
    # log2 of the distance (units) + 5, with the shape
    rnd = f("ro", 0, 1, 0)
    lp = P.reg((lr + mux(rnd, P.k(0), sv).q(10)).lim(0, 18), "lp")
    dz = P.reg(P.c(L2(1000) + 5, 10) - lp, "dz")                         # octaves of depth
    found(P.reg(clamp(dz.q(9), 0, 4 - 2 ** -9), "dn").u()[10, 0])
    end = P.reg(f("lw", 0, 18, 10) - lp, "le")                           # positive: beyond the end of the tunnel
    ins = P.reg(~end.neg, "in")
    # the wall: round it and into its depth
    kt = P.mul(dz.q(7).lim(-1, 4.99), f("kt", 0, 74, 0), "kw", f=4)
    uc = P.hold(pr.u()[13, 3], ~b.odd[0], "uc", strict=True)                          # 2^11 = 256 points
    u = P.reg((uc.f_(3) - kt + f("u0", 0, 255.99, 4, drop=4)).wrap(8), "u1")
    v = polar.exp2(P, P.reg((dz + f("cv", 0, 15.99, 10)).lim(0, 15.999), "ev").wide(14), 4, 4, "vz")
    vt = P.reg((v + f("v0", 0, 255.99, 4, drop=4)).wrap(8).u(), "v1")
    # the end of the tunnel: the picture, straight
    ue = P.dda("ue", 8, 14, 4).q(4)
    U = P.reg(mux(ins, ue, u), "uu")
    V = P.reg(mux(ins, f("ve", 0, 255.99, 4), vt.f_(4)), "vv")
    y, k = b.copy(U, V)
    # frames across the wall: their width follows the perspective
    r = P.reg(vt[8, 0].flip(vt[9]), "rd").f_(4)                          # points to the nearest one, every 64
    w = P.reg(clamp((v >> 5).q(4) - f("nw", 0, 4, 0), 0.5, 32), "rw")
    r1, r2 = P.reg(lt(r, w) & ribs & ~ins, "r1"), P.reg((lt(r, w >> 1) & ribs & ~ins) | (ins & light), "r2")
    # the rainbow: brightness and the two colours as zigzags over the wheel, in the depth
    o = b.odd[0]
    dq = P.reg((dz.q(6).lim(-1, 7.9) + cat(b.odd[0] ^ b.lp, b.lp ^ b.odd[1]).f_(6)).q(4).lim(-1, 7.94), "dq")
    h = P.reg((cat(dq.u()[4, 0], P.k(0), P.k(0), P.k(0)) + f("hb", 0, 255, 0, drop=8)).wrap(8), "h")
    zz = P.reg(cat(h[6] ^ o, h[5, 0]).flip(h[7] ^ (h[6] & o)), "zz")
    lz = P.reg(~cat(~h[6], h[5, 0]).flip(~(h[7] ^ h[6])), "zl")
    a4 = P.reg(mux(ins | r1 | r2, P.k(0, 4), f("a4", 0, .94, 4)), "a4g")
    ta = P.mul(zz.f_(7) - .5, a4, "ta", f=6)
    gy = P.reg(P.c(1, 6) - P.mul((lz.f_(7) - (lz.f_(7) >> 3)).q(6), a4, "tg", f=6), "gy")
    k = P.reg(clamp(P.reg(mux(a4[3], (k >> 3).q(1), k), "ka") + P.mul(y, ta, "kb", f=1), -64, 63.5), "kt1")
    o = b.odd[0]
    y = P.reg(mux(r2, P.k(248), mux(r1, P.k(8), y)), "yr")
    k = P.reg(mux(r1 | r2, mux(r2 & ~f("wt", 0, 1, 0), mux(o, P.k(-9), P.k(4)), P.k(0)), k), "kr")
    # darker into the depth; the light of the far end on the wall
    fog = lambda z: min(.984, .12 + 1.15 * math.exp(-.22 * 2 ** z))
    fi = P.reg(clamp(dq + f("fo", -1.2, .5, 4), 0, 4 - 1 / 16), "fi").u()
    fi = P.reg(clamp(fi[5, 0] + b.odd[0], 0, 63), "fj").u()[5, 1]
    g = P.lut([round(64 * fog((i + .5) / 8 - .3)) for i in range(32)], fi, "fg")
    g = P.reg(mux(ins, P.k(63), g), "fh").f_(6)
    gi = P.reg(clamp(f("go", -.5, 4, 3) - dq.q(3), 0, 4 - 1 / 8), "gi").u()
    gw = P.lut([round(190 * math.exp(-(2 ** ((i + .5) / 8) - 1) / 1.25)) for i in range(32)], gi[4, 0], "gl")
    gw = P.reg(mux(light & ~ins, gw, P.k(0)), "gw")
    y, k = b.shade(y, k, P.mul(gy, g, "gg", f=6).lim(0, .99), gw, g)
    b.out(y, P.reg(clamp(k + mux(b.odd[0], -(gw >> 3).q(1), (gw >> 4).q(1)), -64, 63.5), "kg"), edge=True)


EXTRA_D = "\n    signal s_rb, s_li : unsigned(0 downto 0) := \"0\";\n"
EXTRA_B = "\n    s_rb(0) <= registers_in(6)(1) when rising_edge(clk);\n    s_li(0) <= registers_in(6)(0) when rising_edge(clk);\n"
RW = [1290 - 1212 * (i / 8) ** .62 for i in range(9)]                       # the end's radius for the slider
CONST = dict(LW_=[round(2048 * L2(r)) for r in RW], CV_=[round(1024 * L2(72.43 * n)) for n in (1, 2, 3, 4)])
CPU = make.CPU_HEAD + '''
LW = LW_
CV = CV_
XE = [15392, 15392, 15408, 11584, 11584, 11584, 11584]
NP = [8192, 16384, 24576, 32767]
SI = [3, 3, 4, 6, 5]
xe = XE[i]
''' + make.glide("k3", "k5", "p12", k=2) + "\n" + make.hold("k1") + "\n" + make.hold("k4") + '''
# how often the picture goes round, the shape
j = (h1 * 0.1247) >> 10
nc = j + 1
nw = j + 1
cv = CV[j]
u0 = 0 - ((j + 1) << 14) - 256
m = (h4 * 0.1559) >> 10
ns = SI[m]
ks = max(m - 1, 0)
q = 0
if m < 1:
    q = 1
ro = q
# falling
r = ((k2 * k2) * 0.0793 + 95) * fs
q = (r << 2) * NP[j]
if s10 < 0:
    r = 0 - r
    q = 0 - q
phv = raw(phv + q)
hh = raw(hh + r * 0.53)
v0 = phv
hb = hh
kt = (g3 * 0.004484 + 1) >> 1
# the end of the tunnel: log2 of its radius (2048 = an octave), and how much smaller the picture is there
j = g12 >> 12
q = LW[j]
lr = q + (LW[j + 1] - q) * ((g12 - (j << 12)) << 3)
lw = (lr >> 1) + 5120
go = 80 - (lr >> 8)
fo = g12 * 0.00111 - 27
q = ex(max(18950 - lr, 0) + 22528)
su = q + q * 0.066667
sv = (q * 0.94815) << 1
q = 0
z = 0
if s9 < 0:
    q = 14
    z = 1
a4 = q
wt = z
# the middle of the tunnel for 32 depths, an eighth of an octave apart: it moves by a share of what the tunnel narrows, in a direction that turns with the depth
phx = raw(phx + fs * 0.00784)
phy = raw(phy + fs * 0.00592)
q = ((min(g12, 13106) * 0.625) << 2) * g5
z = q * 0.55
e1 = sin(phx) * z
e2 = sin(raw(phx + 16384)) * z
z = q * 0.295
e3 = sin(raw(phy + 16384)) * z
e4 = 0 - sin(phy) * z
rw = ex(lr + 8192)
r = 16000
ox = 0
oy = 0
j = 0
while j < 64:
    rn = r * 0.917004
    d = max(r - max(rn, rw), 0)
    r = rn
    e = e1 * d
    tc_a = j
    q = (ox + 8) >> 4
    ox = ox + e
    z = (((ox + 8) >> 4) - q + 1) >> 1
    if z < 0:
        z = z + 64
    tc_d = (q << 6) + z
    e = e3 * d
    j = j + 1
    tc_a = j
    q = (oy + 8) >> 4
    oy = oy + e
    z = (((oy + 8) >> 4) - q + 1) >> 1
    if z < 0:
        z = z + 64
    tc_d = (q << 6) + z
    j = j + 1
    e1 = e1 + e2 * 0.06498
    e2 = e2 - e1 * 0.06498
    e3 = e3 + e4 * 0.08232
    e4 = e4 - e3 * 0.08232
us = 1016 - (xe + ox) * su
ud = su >> 1
if tc >= 2:
    ud = su * 0.75
    if tc >= 3:
        ud = su
y = (lp >> 3) - 17280
dy = lp >> 2
while True:
    v2 = ((y >> 1) - oy) * sv + 1016
    ''' + make.CPU_PRE + '''
    wait()
''' + make.ind(make.CPU_OUT) + '''
    yl = y >> 4
    ve = v2
    ue_0 = us
    ue_s = ud
    y = y + dy
def ex(v):
    # 2 to the power of v / 2048
    i = v >> 11
    f = (v - (i << 11)) << 4
    m = f * 0.32829 + (f * f) * 0.17171 + 16384
    while i < 14:
        m = m >> 1
        i = i + 1
    return m
''' + cpu38.SIN.replace("25733", "25724")
