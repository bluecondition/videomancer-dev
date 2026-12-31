"""PROPELLER: a camera that reads line by line while the picture swings"""
import math
from pipe import *
import make, cpu38
TITLE, VERSION = "Propeller", "0.1.1"
DESC = "A camera that reads line by line while the picture swings, so every line is caught at another angle."
CATS = ["Warp", "Glitch", "Pattern"]
ABOUT = """
A slow camera films a picture that swings on a pivot. It reads one line after the other, and by the time it gets to the next line the picture has
turned on: every line shows it at another angle. The three colours are read one after the other as well, so their edges come apart.

Engine:
  picture   stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
  turning   one unit for everything: four products give the place of a point in the turned picture. It works on four pixels in turn: brightness, Cr,
            brightness, Cb. Sines and cosines of a line come from the processor
  sideways  read column by column the angle changes along the line: its phase from a counter, a parabola for the swing, sine and cosine from two tables
"""
KNOBS = [("Colour Lag", 30, "how far the colours are read after one another", None),
         ("Speed", 40, "how fast the picture swings", None),
         ("Centre", 50, "the pivot, from the left to the right", None),
         ("Zoom", 45, "from far to near", None),
         ("Scan Lines", 25, "the lines the camera reads, thin to coarse; their thickness is the brightness", None)]
SWITCHES = [("Motion", "Swing", "Spin", "the picture swings to and fro, or spins right round"),
            ("Read", "Downwards", "Sideways", "the camera reads line by line, or column by column"),
            ("Order", "Through", "Bow Tie", "from one side to the other, or from both ends to the middle"),
            ("Blades", "Smooth", "Eighteen", "the angle changes with every line, or in eighteen steps")]
SLIDER = ("Swing", 42, "from a loose tripod to a propeller: how far it turns, and how much of it while one picture is read")
PRESETS = [("Init", {}),
           ("Helicopter", dict(k1=35, k2=45, k3=50, k4=60, k5=0, s7=1, p12=66)),
           ("Bow Tie", dict(k1=60, k2=36, k3=50, k4=50, k5=45, s9=1, p12=72)),
           ("Eighteen Blades", dict(k1=0, k2=34, k3=40, k4=55, k5=0, s10=1, p12=80)),
           ("Sideways", dict(k1=55, k2=42, k3=50, k4=30, k5=45, s8=1, p12=52)),
           ("Loose Tripod", dict(k1=40, k2=35, k3=50, k4=40, k5=20, p12=10))]
NOTES = dict(mark="Approve",
    what="""A slow camera films a picture that swings on a pivot. It reads line after line, and by the time it reads the next one the picture has turned on: every line shows the picture at another angle, so a still face winds up like a propeller. Brightness and the two colours can be read one after the other, and then their edges come apart.""",
    law=dict(K1="how far Cr and Cb are read before and after the brightness, square law: up to 50 degrees of the swing's phase, or 32 degrees of a turn when it spins. Below 2 % they lie on each other",
             K2="0.12 to 3.1 rad/s, square law", K3="the pivot, from 420 to 1500 of 1920 across; always in the middle of the height",
             K4="from 1.55 pictures wide to half a picture wide; it breathes a little with the slider", K5="the thickness of the lines grows from 5 to 22 screen lines at 1080p (always a whole number); the white part of each is as thick as the picture is bright. At 0 they are gone",
             S8="Downwards / Sideways: line by line, or column by column", S10="Smooth / Eighteen: eighteen blades with a dark edge between them",
             P12="the swing from 2.6 to 137 degrees each way, and how much of its phase (0 to 241 degrees) goes by while one picture is read; spinning, 0 to 505 degrees of a turn"),
    engine="""
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  turning    one rotation unit (four products) for everything: it works on brightness, Cr, brightness, Cb in turn, each with its own angle. Two pixels share a brightness place and the blend
             between the four neighbours makes the steps invisible
  sideways   the angle changes along the line: a phase counter, a parabola for the swing, sine and cosine from two block RAMs; the last two angle bits are dithered
  processor  768 words. A line (at most 803 clocks of 858 at NTSC): the swing's sine, sine and cosine of brightness on each line and of Cr / Cb on every other line by turns""",
    learned=["A rotation per pixel is affordable (about 1,300 cells) when brightness and the two colours take turns in one unit: the 4:2:2 output needs a colour place only on every other pixel anyway.",
             "An angle that changes along a line shows as vertical steps every 22 pixels when it has 10 bits. Two more bits, dithered over a 2 x 2 pattern, take them away.",
             "Scan lines must be a whole number of screen lines each, or they beat with the raster."],
    seed="The stock build took 474 s for SD Standalone: its first seed must have hit the 300 s limit (the known stall of the core's own sync generator) and the stock fallback finished on the next one. It is not a property of this program.",
    sketch=["The picture comes from a store of 128 x 128 points (sketch: 160 x 90).",
            "The colours that come apart are Cr and Cb (the sketch moved red and blue apart). The look is the same kind of coloured edge.",
            "The scan lines are 5 to 22 screen lines thick (sketch: 3.6 to 23): thinner ones would shimmer.",
            "Reading sideways, the light that goes with the swing is left out."],
    history="v0.1.1 (2026-12-31): the first three picture lines had their colours at a wrong angle, the one that belonged to the bottom of the picture before, because the angles of Cr and Cb are worked out by turns and the first turns came too late. Four silent passes before the first line cure it. The outermost colour pair on each side took a quarter of its value from just outside the picture; it doesn't any more. Every other pixel is the same as before.",
    checked="""Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; one full-size 1080p picture of Sideways; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences); whole pictures of the simulated chip against the numeric model at 1080p (0.03 % of the pixels differ, on the edges of slanted lines); no overflow in any preset. Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 8.9 to 10.1 in the picture; averaged over 4 x 4 pixels 5.7 becomes 7.8 to 8.0. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "Scan Lines at high settings on a camera picture: crisp lines that move are what bars on HD HDMI came from in other programs (the output is smoothed and held under white here)."])

WORDS, SYNC_FF = 768, True
WRAPS = ("sqv", "tq", "ta", "tz", "ph", "q", "p2")


def pipe(P, b):
    b.mix()
    o0, o1 = b.odd[0], b.odd[1]                                         # 0, 2: brightness   1: Cr   3: Cb
    o = o0 & ~P.par("one", 0, 1, 0)                                      # one: no colour lag, everything at the same place
    three = lambda l, a, c: mux(o, mux(o1, c, a), l)
    f = lambda n, lo, hi, k: P.par(n, lo, hi, k)
    # sine and cosine from the processor
    cc = three(*[f(n, -1, .99997, 15).q(11) for n in ("cl", "ca", "cb")])
    ss = three(*[f(n, -1, .99997, 15).q(11) for n in ("sl", "sa", "sb")])
    # sideways: the angle along the line
    s7, s8, s9, s10 = [P.par(n, 0, 1, 0) for n in ("spin", "side", "tie", "steps")]
    w = P.dda("w", 0, 16, 16, still=True)
    w12 = P.reg(mux(s9, w[14, 3].flip(w[15]), w[15, 4]).u(), "w12")
    e18 = P.reg(((w12 << 4) + (w12 << 1)).up(0), "e18")
    st = P.lut([round((min(k, 17) + .5) / 18 * 4096) for k in range(32)], e18[16, 12], "st")
    wq = P.reg(mux(s10, st, w12).u(), "wq")
    lag = P.mul(wq.f_(12), f("kw", 0, 1.99, 14).q(7), "lag", f=12)
    ph0 = three(*[f(n, 0, 4095.98, 4).q(0) for n in ("fl", "fa", "fb")])
    ph = P.reg((ph0 - lag.f_(0)).wrap(12), "ph")
    h = ph[10, 1]
    pb = P.mul(h, (~h).u(), "pb").u()[17, 8]                             # 4 x (1 - x) of a half turn
    an = P.mul(pb, f("am", 0, .4999, 16).q(11).f_(0), "an", f=0)[19, 9]
    an = P.reg(mux(s7, ph, an.wide(12).flip(ph[11])).u(), "a")
    an = P.reg((an + cat(o1 ^ b.lp, b.lp ^ o0)).wrap(12), "ad")[11, 2]   # the last two bits by turns from place to place
    sn = [round(2047 * math.sin((i + .5) / 512 * math.pi)) for i in range(256)]
    rs = P.rom(sn, an[7, 0].flip(an[8]), "rs", w=12)
    rc = P.rom(sn, an[7, 0].flip(~an[8]), "rc", w=12)
    sg = lambda r, g: X(P, "same", (r.flip(g),), -2048, 2047, 11, 12, True)
    c = P.reg(mux(s8, sg(rc, an[9] ^ an[8]), cc), "c")
    s = P.reg(mux(s8, sg(rs, an[9]), ss), "s")
    # the turned place
    xs = P.dda("x", 9, 14, 6, signed=True, still=True).q(4)
    ys = f("ys", -80, 80, 6).q(4)
    m = lambda a, q, n: P.mul(a, q, n, f=5).lim(-256, 255.9)
    u = P.reg(f("cu", 0, 127.98, 6).q(5) + P.reg(m(xs, c, "xc") - m(ys, s, "ys"), "u0"), "u1").swrap(9).q(4)
    q = P.reg(m(xs, s, "xs") + m(ys, c, "yc"), "q")
    sd = P.ext("s_sdv", 0, 1)
    q1 = P.reg(q + mux(sd, (q >> 2).q(5), (q >> 1).q(5)), "q1")
    v = P.reg(q1 + mux(sd, (q >> 4).q(5), (q >> 2).q(5)) + 63.5, "v1").swrap(9).q(4)
    L = lambda z, n: P.reg(mux(o0, z.px(1), z), n)
    C = lambda z, n: P.reg(mux(o1, mux(o0, z, z.px(1)), mux(o0, z.px(-2), z.px(-1))), n)
    y, k = b.copy(L(u, "ul"), L(v, "vl"), uc=C(u, "uc"), vc=C(v, "vc"))
    y, k = b.shade(y, k, P.par("g", 0, 1.98, 14), None, P.par("gc", 0, 1.98, 14))
    # the camera's lines: as thick as the picture is bright
    ln = P.dda("ln", 0, 16, 16, still=True)
    t5 = P.reg(ln[14, 10].flip(ln[15]).u(), "t5")
    lev = lambda i: max(0, ((.5 - i / 62) / 1.15 - .2) / .3) ** 2 / 1.15 * 255
    l0 = P.lut([min(255, round(lev(i))) for i in range(32)], t5, "l0")
    dl = P.reg(clamp((y - l0).q(0), 0, 31), "dl")
    fr = e18[11, 8]
    edge = P.reg((eq(fr, 0) | eq(fr, 15)) & s10 & s8, "edge")
    a0 = P.par("a0", 0, 31, 0)
    gg = P.reg(mux(edge, P.k(18), P.reg(mux(lt(dl, a0), a0, dl).u(), "gm")) + 1, "gg")
    y = P.reg(clamp(P.mul(y, gg.f_(5), "ly", f=0), 0, 255), "yo")
    k = P.reg(clamp(P.mul(k, gg.f_(5), "lc", f=1), -64, 63.5), "ko")
    b.out(y, k, edge="mirror")


EXTRA_D = "\n    signal s_sdv : unsigned(0 downto 0) := \"0\";\n"
EXTRA_B = "\n    s_sdv(0) <= s_sd;\n"
CPU = make.CPU_HEAD + '''
ust = [1092, 1092, 1638, 2913, 2913, 2913, 2913]
NY = [23, 12, 16, 11, 5, 13, 6]
NX = [23, 23, 16, 12, 12, 12, 12]
us = ust[i]
''' + make.glide("k1", "k3", "k4", "k5", "p12", k=2) + '''
r = ((k2 * k2) * 0.0531 + 70) * fs
tq = raw(tq + r)
ta = raw(ta + r * 1.143)
tz = raw(tz + r * 0.381)
zm = 25395 - g4 * 0.515
zm = zm + (zm * ((g12 * 0.16) * sin(tz)))
# the swing (32768 = half a turn), how much of it a picture takes, the colours' distance
an = g12 * 0.748 + 469
am = an
kl = g12 * 0.3169
q0 = tq - g12 * 0.66846
q = tq
kk = g12 * 0.3342
dq = (g1 * g1) * 0.2801
m1 = k1 - 650
one = 0
if m1 < 0:
    one = 1
if s7 < 0:
    kl = g12 * 0.6655
    q0 = raw(ta - g12 * 0.70188 - g12 * 0.70188)
    q = ta
    kk = g12 * 0.7018
    dq = (g1 * g1) * 0.1751
fl = q
fa = q + dq
fb = q - dq
kw = kk
# the scan lines: a whole number of the screen's lines (sideways: columns) each, 6 to 23 at 1080p
n = NY[i]
if s8 < 0:
    n = NX[i]
n = max(n >> 2, 3) + ((n * 0.78) * g5)
q = 0
t = 1
j = 15
while j > 0:
    q = q + q
    t = t + t - n
    if t >= 0:
        q = q + 1
    else:
        t = t + n
    j = j - 1
dph = q + q
kx = g3 * 0.1406 + 1792
yk = zm * 0.26667
i = tc - 3
if i >= 0:
    kx = g3 * 0.1875 + 1024
    yk = zm * 0.35556
cu = kx - 32
x_0 = 0 - ((kx + 6) * zm << 1)
x_s = us * zm << 1
w_0 = 0
w_s = us * 0.03114
m = min(g5 * 1.4, 32767)
a0 = 31 - (m >> 10)
gm = 16384 + m * 0.09
ks = min(g1 * 3, 24000)
gp = g12 * 0.12
spin = 0
if s7 < 0:
    spin = 1
side = 0
if s8 < 0:
    side = 1
tie = 0
if s9 < 0:
    tie = 1
steps = 0
if s10 < 0:
    steps = 1
BL = [-16320, -14400, -12480, -10560, -8640, -6720, -4800, -2880, -960, 960, 2880, 4800, 6720, 8640, 10560, 12480, 14400, 16320]
y = (lp >> 3) - 17280
dy = lp >> 2
ln_s = 0
if s8 < 0:
    ln_s = dph
    dph = 0
ph = dph
odd = 0
sn = 0
# four passes for the first line before the picture starts: the colours' angles are worked out by turns
pr = 4
while True:
    y2 = y
    gl = gm
    if s9 < 0:
        y2 = 17280 - abs(y) - abs(y)
    if s10 < 0:
        e = (y2 >> 1) + 8640
        k = e * 0.00103760
        y2 = BL[k]
        e = e - (y2 >> 1) - 8160
        if min(e, 960 - e) < 67:
            if s8 >= 0:
                gl = gl * 0.62
    q = raw(q0 - ((y2 * kl) << 2))
    if s8 >= 0:
        p = q
        if s7 >= 0:
            sn = sin(q)
            p = an * sn
        s1 = sin(p)
        c1 = sin(raw(p + 16384))
        if m1 >= 0:
            # the colours' angles take two lines each, by turns
            if odd < 0:
                c2 = sin(raw(p2 + 16384))
            else:
                dq = 0 - dq
                p2 = raw(q + dq)
                if s7 >= 0:
                    p2 = an * sin(p2)
                s2 = sin(p2)
    gl = gl + gl * (gp * sn)
    yv = y * yk
    ''' + make.CPU_PRE + '''
    if pr <= 0:
        wait()
    cl = c1
    sl = s1
    if odd < 0:
        if dq < 0:
            cb = c2
            sb = s2
        else:
            ca = c2
            sa = s2
    ys = yv
    g = gl
    gc = min(gl + gl * ks, 32400)
    ln_0 = ph
''' + make.ind(make.CPU_OUT) + '''
    odd = 0 - 1 - odd
    if pr > 0:
        pr = pr - 1
    else:
        y = y + dy
        ph = raw(ph + dph)
''' + cpu38.SIN.replace("25733", "25724")
