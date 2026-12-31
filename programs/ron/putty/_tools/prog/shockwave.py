"""SHOCKWAVE: blasts run out through the picture"""
import math
from pipe import *
import make, cpu38, elem
from base38 import step
TITLE, VERSION = "Shockwave", "0.1.0"
DESC = "Blasts run out through the picture, and everything is thrown aside as the front passes."
CATS = ["Warp", "Pattern"]
ABOUT = """
Blasts run out through the picture. Where a front passes, everything is thrown aside, squeezed in front of it and torn open behind it, and falls back
into place. Four blasts are on their way at any time; where they meet they add up.

Engine:
  picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between; where nothing moves
           the live picture stands in its place, in full sharpness
  blasts   every pixel looks at one of the four: its distance from the middle (two squares, a square root), how far from the front, a table for the shape
           of the wave, two products. The four are added up and joined by straight lines from every fourth pixel to the next
  colours  Cr and Cb are read at other distances than the brightness: the edges come apart like in a cheap lens
"""
KNOBS = [("Tempo", 45, "how often there is a blast: one in two seconds to three a second", None),
         ("Speed", 40, "how the front runs: evenly, or off like a shot and then slower and slower", None),
         ("Width", 45, "the width of the wave, a thin ring to half the picture", None),
         ("Colour Fringes", 45, "how far the colours come apart in the wave", None),
         ("Light", 45, "light and shade on the wave, and a bright line along the front", None)]
SWITCHES = [("Blasts", "Middle", "Anywhere", "all in the middle of the picture, or each one somewhere else"),
            ("Shape", "Round", "Square", "round waves or square ones"),
            ("Way", "Outwards", "Inwards", "the front runs out, or in to the middle"),
            ("Aftershocks", "Off", "On", "two smaller waves follow every front")]
SLIDER = ("Force", 60, "how far everything is thrown aside")
PRESETS = [("Init", {}),
           ("Blast Site", dict(k1=35, k2=55, k3=80, k4=60, k5=70, s10=1, p12=100)),
           ("Hail", dict(k1=90, k2=35, k3=20, k4=40, k5=60, s7=1, p12=70)),
           ("Square Bang", dict(k1=50, k2=30, k3=50, k4=80, k5=55, s8=1, s10=1, p12=82)),
           ("Implosion", dict(k1=40, k2=45, k3=60, k4=30, k5=40, s9=1, p12=66)),
           ("Distant Thunder", dict(k1=55, k2=60, k3=70, k4=20, k5=20, s7=1, p12=20))]

NOTES = dict(mark="Approve",
    what="""Blasts run out through the picture. Where a front passes, everything is thrown aside, squeezed in front of it and torn open behind it, and falls back into place. Four blasts are on their way at any time; where they meet they add up. Between the waves the camera's own picture stands, in full sharpness. Light and shade lie on the waves, and a bright line runs along every front.""",
    law=dict(K1="a blast goes off every 2.3 to 0.31 seconds, square law", K2="how the front runs: evenly at 0; off like a shot and then slower and slower at 100 %", K3="width of the wave, 38 to 230 units (a picture is 1,080 units high); it grows on the way out",
             K4="how far the colours come apart in the wave; also the hue of the bright line, green over blue to violet", K5="light and shade on the waves, and the bright line", S7="Middle / Anywhere", S8="Round / Square",
             S9="Outwards / Inwards: the fronts run to the middle and pull the picture along", S10="Off / On: two smaller waves follow every front", P12="how far everything is thrown, up to three and a half widths of the wave"),
    engine="""
  picture    stored whole at 128 x 128 points of 4 bits (a point 15 x 8.4 units), sharpened and dithered when written, straight lines between the points; colour 64 x 32 points. Where nothing
             moves the live picture stands in its place; it waits in a ring of 256 pixels in block RAM
  blasts     every pixel looks at one of the four, at its own true place: its way from the blast's middle, two squares, a square root (one block RAM, right to 1 in 4,000), how many widths from
             the front, a table with the shape of the wave (and one with the two aftershocks), times the throw, times the way from the middle again
  together   the four throws of a block of four pixels are added up, and from block to block it goes on a straight line. That comes 8 pixels late, so the counters of the place run 8 pixels ahead
  rings      what the processor says about the four blasts lies in rings of four registers that turn with the pixels: wherever the pipeline needs a blast's number, one of the four just holds it
  colours    Cr and Cb are read at other distances than the brightness, by turns on even and odd pixels
  processor  763 of 768 words. The field part needs about 8,400 clocks, a line 60""",
    learned=["Things that act on the whole picture can be seen by turns, one a pixel, and joined by straight lines every four pixels: it looks like all four on every pixel, at a quarter of the logic.",
             "Numbers that go round in rings: a second reader further down the pipeline needs neither a delay nor a switch. With counters whose step is chosen once, in a register of its own, that took the program from 7,408 to 6,870 cells.",
             "The delay of the live picture gave the outermost colour pair on each side the wrong one of the two colours. The pictures did not show it; comparing single registers of the simulated chip with the model did (tools/probe.py).",
             "Exactly on the front the throw is nothing, so the sharp live picture showed there as a hairline. The curve of the bright line now also keeps the stored picture in."],
    sketch=["Colour fringes are the two colour signals coming apart (sketch: red, green and blue): green and violet edges rather than red and blue ones.",
            "Light and shade come from the sum of all throws, as if the light stood above on the left (sketch: worked out for every wave by itself). The slight shadow over a whole wave at low Light is left out.",
            "The bright line has one hue; in the sketch it shifts a little where two lines cross."],
    checked="""Six presets beside the sketch's looks, every control at 0 / 50 / 100 %, nine extreme settings and six sizes from 1080p to NTSC and PAL in numbers; the numbers against the exact simulation of the chip, seven whole pictures at 1080p, 720p, 1080i and 480p: the same but for 1 to 6 pixels in a thousand, on the lines where the store is being written (there a point that is read and written at once is taken from its neighbour, on purpose); the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences). Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 7.7 to 9.3 in the picture; averaged over 4 x 4 pixels 5.7 becomes 5.6 to 6.7. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "How the step from the sharp live picture to the softer stored one looks at the edge of a wave when the camera is noisy."])
WORDS, XBITS, SMALL, SYNC_FF = 768, 6, True, True
WRAPS = ("sqv", "ph", "rn")


def wave(s):
    return 2.1 * s * math.exp(-1.1 * s * s)


def points(P):
    """the pixel's place in points of the stored picture (0 = the middle of the first one), 16 fraction bits"""
    def emit(t, q):
        return ["signal %s_i : unsigned(13 downto 0) := (others => '0');" % q], [step("%s_i" % q, 14, 11651, 6554, 4369), "if p_ax(%d) = '1' then %s <= %s + %s_i; else %s <= to_unsigned(33554432 - 45056, 25); end if;" % (t, q, q, q, q)], []
    return P.gen("up", -(1 << 24), (1 << 24) - 1, 16, emit, 25, num=lambda E: -45056 + E.n * (11651 if E.sd else 6554 if E.md else 4369))


def pipe(P, b):
    b.mix()
    f = lambda n, lo, hi, k: P.par(n, lo, hi, k)
    s8, s9, s10, sd = [P.ext("s_" + n, 0, 1) for n in ("s8", "s9", "s10", "sdv")]
    # what the processor says about each blast: C its middle (8 units, 4 units), R how far the front has got, I one over the width and how loud, K how far it throws
    C, R, I, K = [elem.Ring(P, [n + q for q in "abcd"], w) for n, w in (("c", 16), ("r", 14), ("i", 14), ("k", 10))]
    way = lambda q: (P.reg(elem.place(P, 4, "x" + q).q(0) - (C.tap(15, 8, "cx" + q, -3, True)), "dx" + q).lim(-2000, 2000), P.reg(b.sy.q(0) - C.tap(7, 0, "cy" + q, -2, True), "dy" + q).lim(-1000, 1000))
    dx, dy = way("a")
    # its distance: the square root of the sum of two squares; for a square blast the longer way counts alone
    cm = P.reg(lt(dx.mag, dy.mag), "cm")
    nx, ny = s8 & cm, s8 & ~cm
    ax, ay = P.reg(mux(nx, P.k(0), P.reg(dx.mag, "ax")), "bx"), P.reg(mux(ny, P.k(0), P.reg(dy.mag, "ay")), "by")
    r = elem.root(P, P.reg(P.sq(ax, "x2") + P.sq(ay, "y2"), "q2").lim(0, (1 << 22) - 1))
    # how many widths from the front, and how high the wave is there
    d = P.reg((r - R.tap(11, 0, "ra", 1)).flip(s9), "rd")
    s = P.reg(clamp(P.mul(d, I.tap(9, 0, "iw", 14), "sm", f=8), -4, 3.99609375), "s")
    g2 = lambda s: wave(s) + .55 * wave(s + 2.6) + .3 * wave(s + 5)
    T = []
    for h, z in ((wave, 1), (g2, 2)):
        v = [h(z * (i - 64) / 16) for i in range(129)]
        T += [((round(256 * v[i]) & 511) << 7) + (round(128 * (v[i + 1] - v[i])) & 127) for i in range(128)]
    w = P.rom(T, cat(s10, ~s[10], s[9, 4]), "wv", w=16)
    g = P.reg(w[15, 7].s_(8) + P.mul(w[6, 0].s_(7), s.u()[3, 0].f_(4), "wm", f=8), "g").lim(-.98, .98)
    g = P.mul(g, K.tap(9, 0, "kk", 7), "gk", f=8).lim(-7.8, 7.8)
    # thrown that way: the same place again, a little later
    dx, dy = way("b")
    e = R.tap(13, 12, "ex")
    near = lambda d, off, n: P.reg(mux(off, P.k(0), mux(e[1], (d >> 2).q(0).wide(10).swrap(10), mux(e[0], (d >> 1).q(0).swrap(10), d.swrap(10)))), n)
    sx = elem.ramp(P, P.mul(g, near(dx, nx, "nx"), "px", f=0).lim(-1023, 1023), 4, "sx", -1023, 1023)
    sy = elem.ramp(P, P.mul(g, near(dy, ny, "ny"), "py", f=0).lim(-1023, 1023), 4, "sy", -1023, 1023)
    # the bright line along the front
    a = P.reg(clamp(mux(s10, s.mag.f_(7), s.mag.f_(8)).q(6), 0, 31 / 64), "ra0").u()
    li = P.lut([round(15 * math.exp(-17.6 * ((i + .5) / 64) ** 2)) for i in range(32)], a, "rl").f_(4)
    ri = elem.ramp(P, P.mul(li, I.tap(13, 10, "en", 4), "rm", f=5), 4, "ri", 0, 1.9)
    hot = mux(f("hot", 0, 1, 0), (ri << 4).q(0), P.k(0))
    ri = P.reg(clamp(ri.q(5), 0, 31 / 32), "rc")
    # where the picture comes from (points of the store); the colours from further in and further out
    su = P.reg(((sx >> 4) + mux(sd, (sx >> 5).q(6), (sx >> 8).q(6))).q(4), "su")
    sv = P.reg(((sy >> 3) - (sy >> 7).q(5)).q(4), "sv")
    kf, o = f("kf", 0, .9375, 4), b.odd[0]
    fu, fv = P.mul(su, kf, "fu", f=4), P.mul(sv, kf, "fv", f=4)
    u = P.reg(points(P).q(4) - su, "u").swrap(9)
    v = P.reg(f("vy", -1, 128, 4) - sv, "v").swrap(9)
    y, k = b.copy(u, v, uc=P.reg(u.add(fu.flip(o), o), "uc").swrap(9), vc=P.reg(v.add(fv.flip(o), o), "vc").swrap(9))
    # where nothing has moved the live picture stands in its place (not on the front itself, where the throw passes through nothing)
    m = P.reg(clamp(P.reg(sx.mag.q(0) + sy.mag.q(0), "m0"), 0, 15), "m1").u()
    m = P.reg(clamp(P.reg(m + hot, "m2"), 0, 15), "m").f_(4)
    ly, lc = b.live()
    lc = clamp(lc, -64, 63).q(1)
    y = P.reg((ly + P.mul(P.reg(y - ly, "my"), m, "mm", f=0)).lim(0, 255), "y1")
    k = P.reg((lc + P.mul(P.reg(k - lc, "mc"), m, "mn", f=1)).lim(-64, 63.5), "k1")
    # light from above on the left
    t = P.reg(sx.q(0) + sy.q(0), "lt")
    L = P.reg(clamp(P.mul(t.q(-2), f("kl", -31 / 4096, 31 / 4096, 12), "lm", f=6) + 1, 0, 1.984375), "lg")
    rg = P.mul(ri, f("rg", 0, 255, 0), "rg0", f=0)
    y, k = b.shade(y, k, L, rg)
    k = P.reg(clamp(k + P.mul(rg.q(-3), P.reg(mux(b.odd[0], f("hb", -.5, .484375, 6), f("hr", -.5, .484375, 6)), "hu"), "rh", f=1), -64, 63.5), "k2")
    b.out(y, k)


EXTRA_D = "\n    signal s_s8, s_s9, s_s10, s_sdv : unsigned(0 downto 0) := \"0\";\n"
EXTRA_B = "\n    s_s8(0) <= registers_in(6)(1) when rising_edge(clk);\n    s_s9(0) <= registers_in(6)(2) when rising_edge(clk);\n    s_s10(0) <= registers_in(6)(3) when rising_edge(clk);\n    s_sdv(0) <= s_sd;\n"
P1 = [round(32767 * (i / 16) ** 1.25) for i in range(17)]
P2 = [round(32767 * (i / 16) ** .62) for i in range(17)]
# the colour of the front line: red, yellow, green, cyan, blue, magenta, a third of it in white; Cr and Cb in 1/64 of the brightness
HR, HB = [[round(z * 65.5) for z in q] for q in ([.232, .03, -.171, -.195, -.041, .184, .232], [-.078, -.182, -.136, .066, .254, .146, -.078])]
CPU = make.CPU_HEAD + '''
T1 = %r
T2 = %r
HR = %r
HB = %r
RN = [9000, -21000, 26000, -4000]
RM = [-15000, 8000, 21000, -26000]
FO = [0] * 4
OC = [0] * 4
OR = [0] * 4
OI = [0] * 4
OK = [0] * 4
''' % (P1, P2, HR, HB) + make.glide("k2", "k3", "k4", "k5", "p12", k=2) + '''
# force x size (/ 4), width (1/32 unit)
pa = g12 * (g12 * 0.6 + 9011)
wd = g3 * 0.1875 + 1216
oc = 0
if i >= 3:
    oc = -7680
# every blast: f = how old it is, 0 .. 1
ph = raw(ph + ((k1 * k1) * 0.07363 + 385) * fs)
q = ph
j = 0
while j < 4:
    f = (q >> 1) + 16384
    if f < FO[j]:
        # a new one, somewhere
        RN[j] = rand()
        RM[j] = rand()
    FO[j] = f
    q = raw(q + 16384)
    # where its middle is
    a = 4
    if s7 < 0:
        a = 95
    OC[j] = ((RN[j] * a) << 8) + RM[j] * a + oc
    # how far the front has got (1/2 unit), how loud it is
    if s9 < 0:
        p = 32767 - f
        a = p
        e = (min(f, 11460) * 2.8592) * (min(p, 4587) * 7.143)
    else:
        n = f >> 11
        b = (f - (n << 11)) << 4
        m = T1[n]
        p = m + (T1[n + 1] - m) * b
        m = T2[n]
        m = m + (T2[n + 1] - m) * b
        p = p + (m - p) * g2
        a = f
        e = ((min(f, 1638) * 20) * (32767 - f)) * (32767 - f * 0.23)
    rr = p * 0.0915527
    w = (wd * (a * 0.375 + 9011)) << 1
    # which part of the numbers counts
    t = rr + w * 0.16875
    x2 = 0
    a = ((pa * e) * w) >> 2
    if t >= 1022:
        x2 = 4096
        a = a + a
    if t >= 2044:
        x2 = 8192
        a = a + a
    OR[j] = rr + x2
    b = max(rr, w * 0.05) << 3
    OK[j] = min(div(min(a, b - 1), b) >> 5, 1023)
    a = div(16, w)
    if s10 < 0:
        a = a >> 1
    OI[j] = a + ((e >> 11) << 10)
    j = j + 1
ca = OC[0]
cb = OC[1]
cc = OC[2]
cd = OC[3]
ra = OR[0]
rb = OR[1]
rc = OR[2]
rd = OR[3]
ia = OI[0]
ib = OI[1]
ic = OI[2]
id = OI[3]
ka = OK[0]
kb = OK[1]
kc = OK[2]
kd = OK[3]
# light, the bright line and its colour, the fringes
m = min(g12 * 2.2 + 3277, 32767)
b = max((pa * wd) << 2, 64)
a = (g5 * 0.0562 + 276) * m
a = (div(min(a, b - 1), b) + 512) >> 10
if s9 >= 0:
    a = 0 - a
kl = a
rg = ((g5 * g5) * m) * 0.00763
hot = 0
if g12 >= 1600:
    hot = 1
q = g4 * 0.0915 + 992
j = q >> 10
q = (q - (j << 10)) << 5
hr = HR[j] + (HR[j + 1] - HR[j]) * q
hb = HB[j] + (HB[j + 1] - HB[j]) * q
kf = g4 * 0.00046
y = (lp >> 3) - 17280
dy = lp >> 2
while True:
    ''' + make.CPU_PRE + '''
    t = y * 0.0592593 + 1016
    wait()
''' + make.ind(make.CPU_OUT) + '''
    vy = t
    y = y + dy
''' + cpu38.DIV + '''
def rand():
    global rn
    rn = raw((rn << 2) + rn + 77)
    rn = raw((rn << 4) + rn + 12345)
    return rn
'''
