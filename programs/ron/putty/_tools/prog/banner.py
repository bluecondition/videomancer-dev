"""BANNER: the picture printed on a big flag. Folds run through the cloth from the pole to its free end"""
import math
from pipe import *
import make, cpu38
TITLE, VERSION = "Banner", "0.1.0"
DESC = "The picture printed on a big flag. Folds run through the cloth from the pole to its free end."
CATS = ["Warp", "Material"]
ABOUT = """
The picture is printed on a big flag. Folds run through the cloth from the pole to its free end and grow on the way; with more wind smaller waves cross them.

Engine:
  picture  the last 32 rows of a picture of 480 x 360 points (4 bits, sharpened, dithered; colour 60 x 30 for the whole picture), read up to 300 units to the side and 37 up or down
  cloth    four waves: the big fold with its first overtone and two that cross it. Two block RAMs hold a sine and its slope, each is read twice for every pair of pixels
  light    one table by how steep the cloth is, written by the processor: how bright, and the shine of the satin
"""
KNOBS = [("Folds", 40, "how many folds from the pole to the free end", None),
         ("Wind Speed", 35, "how fast they run", None),
         ("Slant", 68, "how the folds lean: to one side, upright (50 %), to the other", None),
         ("Satin", 70, "from linen to satin: a sharper and stronger shine", None),
         ("Depth Of Light", 68, "how deep light and shadow are", None)]
SWITCHES = [("Pole", "Left", "Right", "which end of the cloth is held"),
            ("Sun", "In Front", "Behind", "light falls on the cloth, or shines through it"),
            ("Threads", "Off", "On", "the weave of the cloth"),
            ("Hangs As", "Flag", "Curtain", "a flag in the wind, or a stage curtain with deep upright folds")]
SLIDER = ("Wind", 66, "how strong: from hardly any to a storm")
PRESETS = [("Init", {}),
           ("Satin", dict(k1=55, k2=30, k3=85, k4=100, k5=90, p12=72)),
           ("Sun Behind", dict(k1=28, k2=35, k3=35, k4=25, k5=55, s8=1, s9=1, p12=58)),
           ("Curtain", dict(k1=85, k2=25, k3=50, k4=45, k5=75, s10=1, p12=60)),
           ("Storm", dict(k1=48, k2=75, k3=78, k4=70, k5=85, p12=100)),
           ("Hardly Any Wind", dict(k1=22, k2=22, k3=60, k4=50, k5=50, s9=1, p12=14))]
NOTES = dict(mark="Approve",
    what="""The picture is printed on a big flag. One to six folds run through the cloth from the pole to its free end and grow on the way; smaller waves cross them, more of them the harder it blows. The picture is stretched and squeezed with the cloth. Light from the left lies on one side of every fold and the other side falls into shadow; satin has short bright glints. The cloth can also hang as a stage curtain with deep upright folds, or stand against the sun and glow.""",
    law=dict(K1="1.2 to 6.5 folds across the picture (curtain: half as many again)", K2="how fast they run: 0.3 to 7.5 radians a second, square law", K3="how the folds lean: 0 % to the right on their way down, 50 % upright, 100 % to the left on their way down",
             K4="how sharp and how strong the shine is: from linen, without any, to satin", K5="how deep the shadows are: 0 % almost none, 100 % black. It also makes the slopes steeper for the light", S7="Left / Right: the end of the cloth that is held. The folds start there, small, and run away from it",
             S8="In Front / Behind: light falls on the cloth, or shines through it: brighter where the cloth turns away, and warmer", S9="Off / On: the weave of the cloth, threads over and under, bent with it",
             S10="Flag / Curtain: a flag in the wind, or a stage curtain with deep upright folds that move slowly and are as big at one end as at the other", P12="how far the cloth stands out: the picture moves up to 20 units to the side at 0 %, up to 300 at 100 % (a picture is 1,920 wide), and the more, the more small waves run through the folds"),
    engine="""
  picture    the last 32 rows of a picture of 480 x 360 points (4 bits, sharpened and dithered when written), straight lines between the points; colour 60 x 30 for the whole picture. A
             pixel can be fetched from any distance to the side and from about 13 rows (40 units) up or down. So the picture on the screen stands 15 rows lower than the camera's
  cloth      the sum of four waves: the big fold, its first overtone (they make it lean like a real fold), a wave that crosses it and a small one that the crossing one pushes to and fro.
             Two block RAMs hold a sine and its slope; each is read twice for every pair of pixels. An envelope makes the waves grow from the pole on
  light      the slopes of the four waves, added up the same way, are the address in a table that the processor writes: for every slope how bright the cloth is and how much it shines, from
             the sketch's own formula (one step of Newton's method an entry for the length of the normal). 96 of its 256 words are new in every field (SD: 40)
  glints     where the cross wave tilts the cloth sideways the shine goes out: the lines of light along the folds break up into short glints
  threads    from the place in the stored picture that a pixel shows, so the weave bends with the cloth
  processor  761 of 768 words. The field part needs 32,500 clocks (SD 14,200), a line about 505 of 858""",
    learned=["A sine and its slope in one word of 16 bits: the slope serves twice, for the straight line to the next entry and for the light.",
             "The processor's multiplier can be one or two too low for negative numbers: an address made with a shift of a negative number missed entries. Count addresses, do not compute them.",
             "At NTSC a line's numbers must be ready before the line before ends: after wait() only loads and stores.",
             "Checking against the sketch's formula at the same phases found a slope at half its size, which the eye had taken for a matter of taste."],
    sketch=["The lamp always stands across the folds, so light and shadow are strong at every slant (sketch: a fixed lamp, folds along its direction had almost none).", "The glints lie where the cross wave has its highest and lowest points; in the sketch the exact angle decides.",
            "The curtain has no small waves in it and can lean too (sketch: broad weak waves, always upright).", "The small waves run at twice the pace of the big fold (sketch: 1.9 times).", "Up and down the picture moves up to 37 units (sketch: 48).",
            "Satin works with the sun behind the cloth as well (sketch: no shine there)."],
    checked="""Six presets on moving clips in the exact simulation of the chip, beside the sketch's; the waves and the light against the sketch's formula at the same phases; every control at 0 / 50 / 100 %, twelve extreme settings and six sizes from 1080p to NTSC and PAL in numbers; the numbers against the exact simulation of the chip, six whole pictures at 1080p, 720p, 1080i, 480p and NTSC: the same but for 0 to 3 pixels in a thousand, on the lines where the store is being written; the processor on the simulated chip against its emulator, word by word, in three settings at NTSC (0 differences). Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 8.9 to 11.2 in the picture; averaged over 4 x 4 pixels 5.7 becomes 7.3 to 8.9. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "Whether the cloth's fine grain (the stored picture's dither, magnified) shows on a big screen.",
          "The first 29 rows of the screen show the first 14 rows of the picture at twice their height, because the store needs a few rows before it can reach up and down."])
WORDS, XBITS, SMALL, SYNC_FF = 768, 6, True, True
INIT = {"j": 32896}                     # (the table's slopes: the middle of every step, from its first entry on)
WRAPS = ("sqv", "pa", "pb", "pc", "pd", "a_0", "h_0", "c_0", "j", "t", "q")

# a sine and its slope: 9 bits (1/256), 7 bits (1/64, .782 of it: 1/8 of the way to the next entry is then slope / 64)
SC = [((round(255 * math.sin(t)) & 511) << 7) + (round(50.07 * math.cos(t)) & 127) for t in (2 * math.pi * i / 256 for i in range(256))]
GLI = [round(15 * math.exp(-((i + .5) / 16) ** 2)) for i in range(32)]
THR = [round(128 * (-.14 + .28 * (1 - 4 * ((i + .5) / 16 - .5) ** 2))) for i in range(16)]


def pipe(P, b):
    b.mix()
    s8, s9, s10 = [P.ext("s_" + n, 0, 1) for n in ("s8", "s9", "s10")]
    # where the pixel lies in the big fold, in half a cross wave and in the small one, in turns
    a, h, c = [P.dda(n, 0, 22, 16).u() for n in "ahc"]
    w1, nx = P.rom2a(SC, a[21, 14], "wva", 16, True)
    w2 = nx(P.reg((a[20, 13] + mux(s10, P.k(64), P.k(152))).wrap(8).u(), "a2"))
    w3, nx = P.rom2a(SC, h[20, 13], "wvh", 16, True)
    # (the small wave is pushed to and fro by the cross wave: a quarter of a turn, a parabola for the sine)
    m = P.reg(P.k(62) - P.sq(P.reg(h[19, 14].flip(~h[20]), "h1"), "h2").u()[11, 6], "h3").lim(0, 62)
    w4 = nx(P.reg(c[21, 14].wide(9).add(m.wide(8).flip(h[21]), h[21]).wrap(8).u(), "c2"))
    sn, cs = lambda w: w[15, 7].s_(8), lambda w: w[6, 0].s_(6)
    # how far the cloth stands out: up to 2, times the wind
    s1 = P.reg((sn(w1) + P.mul(w1[6, 0].s_(0), P.hold(a[13, 11], ~b.odd[0], "de"), "dm").f_(14)).q(10), "s1")
    s2 = P.reg(((sn(w2) >> 2) - (sn(w2) >> 5)).q(10), "s2")
    s34 = P.reg(P.mul(sn(w3).q(7), P.par("wcr", 0, 63 / 128, 7), "m3", f=10) + P.mul(sn(w4).q(7), P.par("wsm", 0, 63 / 128, 7), "m4", f=10), "s34")
    z = P.reg(P.reg(s1 + s2, "s12") + s34, "zz").q(9).lim(-2.1, 2.1)
    g = P.dda("g", 8, 16, 7, fs=16)
    dx = P.mul(z, g.q(1), "dx", f=2).lim(-318, 318)
    dy = P.mul(clamp(dx.q(1), -128, 127.5), P.par("ky", 0, 127 / 1024, 10), "dy", f=4).lim(-13.5, 13.5)
    u = P.reg((b.along() + dx).lim(-330, 2250), "c_u")
    y, k = b.ring(dx, dy, u=u)
    # how steep it is there: a place in the table of the light
    c12 = P.reg(cs(w1) + ((cs(w2) >> 1) - (cs(w2) >> 4)).q(6), "c12")
    c34 = P.reg(P.mul(cs(w3), P.par("rcr", 0, 63 / 64, 6), "m5", f=6) + P.mul(cs(w4), P.par("rsm", 0, 63 / 32, 5), "m6", f=6), "c34")
    e = P.mul(P.reg(c12 + c34, "me").lim(-3, 3), g.q(0), "mi").f_(7)
    i = P.reg(clamp((e.q(2) + cat(b.odd[0] ^ b.lp, b.lp).f_(2)).q(0), -128, 127), "li")
    T = P.table("lt", cat(~i[7], i[6, 0]), 16, auto=True)
    # the shine is broken into glints where the cross waves tilt the cloth sideways
    e = P.mul(P.mul(cs(w3), P.par("kq", -.25, .24609375, 8), "q1").q(10), g.q(0), "q2", f=4)
    e = P.lut(GLI, P.reg(clamp(P.reg(e.mag, "q3"), 0, 31 / 16), "q4").u()[4, 0], "q5", f=4)
    sh = P.mul(T[7, 0], e, "gl", f=0)
    # the threads
    v = b.rv.u()
    uu = u.u()
    t = P.reg(mux(uu[5] ^ v[5] ^ P.par("pk", 0, 1, 0), uu[4, 1], v[4, 1]), "tx")
    t = P.reg(mux(s9, P.lut(THR, t, "th", f=7), P.c(0)), "tw")
    g = P.reg((P.reg(T[15, 8].f_(7) + sh.f_(8).q(7), "gt") + t).lim(0, 1.9921875), "gn")
    y = P.reg(clamp(P.mul(y, g, "sh_y", f=0) + sh, 0, 255), "ys")
    k = P.mul(k.q(1), g.q(5), "sh_c", f=0)
    # the sun behind it: warm
    y4 = y.f_(4)
    t = P.reg(mux(b.odd[0], -(y4 + (y4 >> 2)).q(0), y4.q(0)), "tn")
    k = P.reg(clamp(k + mux(s8, t, P.c(0)), -128, 127), "ks")
    b.out(y, k)


EXTRA_D = "\n    signal s_s8, s_s9, s_s10 : unsigned(0 downto 0) := \"0\";\n"
EXTRA_B = "\n" + "".join("    s_s%d(0) <= registers_in(6)(%d) when rising_edge(clk);\n" % (i + 7, i) for i in (1, 2, 3))
CPU = make.CPU_HEAD.replace("x0t = [28800, 28800, 28800, 16200, 16200, 16200, 16200]\n", "").replace("x0 = x0t[i]\n", "x0 = 28800\n") + make.RING_HEAD + make.glide("k1", "k3", "k4", "k5", "p12", k=2) + '''
ud = 4369
n = 96
if i == 2:
    ud = 6554
if i >= 3:
    ud = 11651
    n = 40
    x0 = 16200
# folds (x 2048; the other way round when the pole is on the right), slant (x 16384), the wind (150 units x 128)
fo = g1 * 0.33155 + 2458
if s7 < 0:
    fo = 0 - fo
s = g3 * 1.4007 - 22938
ga = g12 * 0.5161 + 2304
# the cross waves: how strong they are
wq = g12 * 0.375 + 4423
wcr = wq * 0.003125
rcr = wq * 0.00214
xc = (g12 * g12) * 0.001563
sb = fo * ud
gs = ga * 0.28
ge = (ga * ud) * 1.44
ra = 0 - 4096
if s10 < 0:
    fo = fo * 1.5
    xc = 0
    ra = 0 - 1434
    ge = 0
    gs = ga
if s7 < 0:
    gs = ga
    ge = 0 - ge
wsm = xc
rsm = xc * 0.7379
sa = fo * ud
es = fo * s
ka = es * 2.12384
ks = (es * ud) * 0.84953
sh_ = sb * 3.66
sc = sb * 6.2
# how fast
v = (((k2 * k2) * 0.6118 + 834) * fs) * 1.6
pa = raw(v * ra + pa)
pb = raw(v * -0.085625 + pb)
pd = raw(v * 0.03875 + pd)
# the light, which always comes across the folds: how steep one step of the table is, how sharp the shine, how strong; how much the cross waves break it up
e = (s * s) * 1.424
dm = (((g5 * 0.7196 + 5888) * fo) * (e * 0.2175 + 16384)) * -1.82836
nn = g4 * 0.3519 + 1792
gk = (g4 * g4) * 0.004 + 3
kq = ((dm * s) * wq) * (g4 * 0.00655 + 131)
t1 = g5 * 0.0077 + 34
t0 = 143
l1 = 17695
l0 = 0 - 14090
if s8 < 0:
    t0 = 171
    t1 = 250
    l1 = 0 - 9011
    l0 = 2458
# the table (a part of it in every field): for every slope the cosine and the sine of its angle (one step of Newton's from its neighbour's), the lamp's light, the shine
lt_a = ja
ja = raw(ja + n)
while n > 0:
    s = ((j * dm) * c) << 5
    e = 8192 - c * c - s * s
    c = max(c + ((c * e) << 1), 1000)
    s = (s + ((s * e) << 1)) * 0.7379 + c * 0.6749
    v = max(((((s + c) * 0.2732 - 8192) * nn) << 4) + 16300, 0)
    v = v + v
    v = v * v
    v = v * v
    v = v * v
    v = v * v
    s = min(max(((s * l1) << 1) + l0, 0 - 16384), 0) * t1 + t0
    lt_d = s * 256 + v * gk
    j = raw(j + 256)
    n = n - 1
y = (lp >> 3) - 17280
while True:
    ''' + make.CPU_PRE + "\n" + make.ind(make.RING_PRE) + '''
    # (names of the field's part serve again here)
    wq = min(d * 0.16667, cf * -0.0735 + 167)
    fo = (p - o) * 0.33334
    ga = max(p * cf - 5, 4)
    xc = o * 0.00069446
    t = raw(y * 1.517 + pd)
    e = sin(t) * 0.2
    t = y * ka
    e = raw((t << 3) + e + pa)
    es = raw(t * -5.23 + pb)
    v = raw((t << 5) + pa + pa)
    s = (sa << 2) + y * ks
    wait()
    a_0 = e
    a_s = s << 1
    h_0 = es
    h_s = sh_ << 1
    c_0 = v
    c_s = sc << 2
    g_0 = gs
    g_s = ge
    ''' + make.CPU_OUT.replace("\n", "\n    ") + '''
    bl = b
    vb = fo
    vc = ga
    ky = wq
    pk = xc
    y = y + (lp >> 2)
''' + cpu38.SIN.replace("25733", "25724")
