"""GLOBULE: blobs of liquid glass float over the picture, melt together and part; each one is a lens"""
import math
from pipe import *
import make, cpu38, elem
TITLE, VERSION = "Globule", "0.1.0"
DESC = "Blobs of liquid glass float over the picture, melt together and part again. Each one is a lens."
CATS = ["Warp", "Material"]
ABOUT = """
Two to eight blobs of glass float over the picture, melt together and part again like the wax in a lava lamp. In each of them the picture stands magnified and bent;
light runs round the rim, a highlight sits at the top left, and each one throws a shadow on the picture behind it.

Engine:
  picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between; outside the glass the live picture
           stands in its place, in full sharpness
  blobs    every pixel looks at one of the eight, so each has its turn on every eighth pixel. A table (one block RAM) says how much a blob counts at a pixel, by the square of the
           distance; where the eight add up to more than one there is glass. The same sums, weighted with the way from the blob's middle, say where in the glass the pixel lies
  lens     one table, written anew in every field, says how far the picture is moved, by how deep the pixel lies in the glass
"""
KNOBS = [("Blobs", 50, "two to eight; the next one drifts in from the right", None),
         ("Heat", 35, "how fast they rise, sink and wobble", None),
         ("Bend", 80, "how the glass bends the picture: 0 % makes it smaller, 33 % leaves it, 100 % magnifies most", None),
         ("Glass Colour", 0, "0 %: clear glass. Then once round the colour wheel", None),
         ("Shine", 70, "light on the rim, the highlights and the glow at the bottom", None)]
SWITCHES = [("Blobs Are", "Lenses", "Mirrors", "they bend what is behind them, or each one mirrors the whole picture like a ball of mercury"),
            ("Room", "Light", "Dark", "the picture behind them is there, or nearly dark"),
            ("Skin", "Glass", "Soap", "solid glass, or thin soap bubbles with rainbow skins that bend nothing"),
            ("Colour Fringes", "Off", "On", "red is bent more than blue")]
SLIDER = ("Size", 52, "how big they are: from drops to blobs that fill the picture")
PRESETS = [("Init", {}),
           ("Lava Lamp", dict(k1=67, k2=30, k3=55, k4=4, k5=80, s8=1, p12=66)),
           ("Mercury", dict(k1=67, k2=42, k3=50, k4=0, k5=100, s7=1, p12=62)),
           ("Upside Down", dict(k1=33, k2=28, k3=100, k4=0, k5=60, s10=1, p12=88)),
           ("Gin Fizz", dict(k1=100, k2=60, k3=20, k4=52, k5=85, p12=34)),
           ("Two Big Ones", dict(k1=0, k2=25, k3=70, k4=86, k5=75, s10=1, p12=100))]

NOTES = dict(mark="Approve",
    what="""Two to eight blobs of glass rise and sink over the picture, melt together where they meet and part again, like the wax in a lava lamp. In each of them the picture stands magnified, bent and turned by the glass; where two melt together the two pictures flow into each other. Light runs round the rim, two highlights sit at the top left, a glow at the bottom right, and every blob throws a soft shadow on the picture behind it. Round them stands the camera's own picture, in full sharpness.""",
    law=dict(K1="two blobs to eight, evenly spread; the next one drifts in from the right as the knob is turned up, and all of them get a little smaller", K2="how fast they rise and sink: 0.08 to 1.25 radians a second, square law; no two keep the same time. They also sway sideways and pulse",
             K3="how the glass bends the picture: 0 % makes it smaller, 33 % leaves it as it is, 100 % magnifies most", K4="0 %: clear glass. From 2 % on once round the colour wheel: red, yellow, green, cyan, blue, magenta, red. Coloured glass takes half of the picture's own colour away",
             K5="light on the glass: rim, highlights and glow, from a fifth to full", S7="Lenses / Mirrors: they bend what is behind them, or each one mirrors the whole picture, like a ball of mercury, with half its colour",
             S8="Light / Dark: the picture behind the glass is there, or nearly dark (11 %) and without shadows", S9="Glass / Soap: solid glass, or thin soap bubbles: they bend nothing, and rainbow bands run over their skins",
             S10="Off / On: red is bent more than blue, so every edge in the glass gets coloured borders", P12="how big they are: about 50 to 380 units from middle to rim (a picture is 1,080 units high)"),
    engine="""
  picture    stored whole at 128 x 128 points of 4 bits (a point 15 x 8.4 units), sharpened and dithered when written, straight lines between the points; colour 64 x 32 points. Outside the
             glass the live picture stands in its place; it waits in a ring of 256 pixels in block RAM
  blobs      eight pixels in a row look at the eight blobs, one each. A table (one block RAM, interpolated) says how much a blob counts, by the square of the distance: 3.1 in its middle, 1 at its
             rim, nothing from twice the rim on. The eight numbers of a block are added up, and from block to block it goes on a straight line: where the sum is more than 1 there is glass
  place      the same numbers times the way from the blob's middle, added up the same way: divided by the first sum they would say where in the glass the pixel lies, from the middle (0) to the
             rim (1). There is no divider: the table of the lens has the division in it
  lens       one table of 192 words, written anew by the processor in every blanking (straight pieces between ten corners): how far the picture is moved, by the first sum. The two sums of the
             place times that is the way to the point of the picture that is seen. The mirror and the phase of the soap's rainbow are other fillings of the same table
  fringes    even pixels are moved by a shorter way than odd ones (the table's words take turns). An even pixel carries red, an odd one blue; the difference in brightness between neighbours goes
             into the colour, so that black and white edges get their borders too
  numbers    the blobs' numbers (place across, for the whole field; height, for every line) turn in registers, one word a pixel. They come in through one entry, one after the other
  processor  765 of 768 words. The field part needs about 11,900 clocks (the table alone 5,000), a line 604 of 858""",
    learned=["Weighted sums need no division when the next step is a table: put 1/f into the table and multiply once.",
             "The mean of the places in all blobs, each weighted by how much it counts, is smooth everywhere. The sketch took the direction of the steepest slope, which has a star-shaped knot between any two blobs.",
             "A second highlight costs little when neighbouring pixels take turns and each pixel adds its own finding to its neighbour's.",
             "One table, three fillings: lens, mirror and rainbow are the same pipeline with other numbers.",
             "Eight big blobs in one row add up to 8.4, not to the 6 I had guessed: a sum's range must be looked for in the worst case, or a hole opens in the glass."],
    sketch=["Between two blobs the picture flows smoothly from one into the other (sketch: star-shaped knots).", "A blob's outline is a little rounder where two melt together: its pull ends at twice its size (sketch: reaches everywhere).",
            "The blobs drift in one by one as the first knob is turned (sketch: they appear at once and all others jump).", "Three sizes, always the same for the same blob (sketch: eight sizes, closer together).",
            "The picture in the glass is the small stored copy, so it is a little softer than in the sketch.", "Mirrors have less contrast than in the sketch."],
    checked="""Six presets on moving clips in the exact simulation of the chip, beside the sketch's; every control at 0 / 50 / 100 %, twelve extreme settings and six sizes from 1080p to NTSC and PAL in numbers; the numbers against the exact simulation of the chip, five whole pictures at 1080p, 720p, 1080i, 480p and NTSC, one of them soap: the same but for 0 to 2 pixels in a thousand, on the lines where the store is being written (there a point that is read and written at once is taken from its neighbour, on purpose); the processor on the simulated chip against its emulator, word by word, in five settings at NTSC (0 differences); no number leaves its range in any preset at 1080p, 720p and NTSC. Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 9.3 to 9.5 in the picture; averaged over 4 x 4 pixels 5.7 becomes 5.1 to 5.2. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "Whether the glass's fine grain (the stored picture's dither, magnified) shows on a big screen."])
WORDS, XBITS, SMALL, SYNC_FF = 768, 6, True, True
WRAPS = ("sqv", "q", "v", "h", "a", "b", "po")

N = 8
# how much a blob counts at a distance (square of it, 0 .. 4): 1 at its rim, 3.1 in its middle, nothing from 3.9 on. 9 bits (1/128) and how much it falls to the next entry (1/2048)
KA = 1.1
kc = math.exp(-KA * 2.9)
kern = lambda z: max(0., (math.exp(-KA * (z - 1)) - kc) / (1 - kc))
KERN = [(round(128 * kern(i / 64)) << 7) + round(2048 * (kern(i / 64) - kern((i + 1) / 64))) for i in range(256)]
hh = lambda f: math.sqrt(min(1., max(0., math.log(max(f, 1.)) / KA)))      # how high the glass stands (0 at the rim, 1 in the middle), by the sum
ix = [1 + (i + .5) / 64 for i in range(32)]
RD = [round(128 * .38 * (1 - hh(f)) ** 2.6) for f in ix]                    # the rim is darker ...
RL = [round(72 * (1 - hh(f)) ** 4.4) for f in ix]                            # ... and light runs round it
AM = [min(63, round(63 * (.07 + .9 * (1 - hh(f)) ** 1.9))) for f in ix]     # how strong the soap's colours are
CO = [round(31 * math.cos(2 * math.pi * (i + .5) / 32)) for i in range(16)]
G2 = [min(47, round((i + .5) ** 2 / 16)) for i in range(32)]                 # the highlight: squares of the distance from its middle, 1/256


H = [.858, .975, .068, .264, .013, .312, .136, .127]                    # (the sketch's own dice)
H2 = [.260, .605, .082, .602, .698, .515, .697, .601]
SZ = [0, 3, 1, 0, 3, 0, 0, 3]                                           # as it is, a third bigger, a quarter smaller


def points(P):
    """the pixel's place in points of the stored picture (0 = the middle of the first one), 16 fraction bits; mirrors: the middle of the picture"""
    def emit(t, q):
        return ["signal %s_i : unsigned(13 downto 0) := (others => '0');" % q], [elem.step("%s_i" % q, 14, 11651, 6554, 4369),
            "if s_s7(0) = '1' then %s <= to_unsigned(4161536, 25); elsif p_ax(%d) = '1' then %s <= %s + %s_i; else %s <= to_unsigned(33554432 - 45056, 25); end if;" % (q, t, q, q, q, q)], []
    return P.gen("up", -(1 << 24), (1 << 24) - 1, 16, emit, 25, num=lambda E: E.n * 0 + 4161536 if E.ext["s_s7"] else -45056 + E.n * (11651 if E.sd else 6554 if E.md else 4369))


def pipe(P, b):
    b.mix()
    f = lambda n, lo, hi, k: P.par(n, lo, hi, k)
    s7, s8, s9, s10, sd = [P.ext("s_" + n, 0, 1) for n in ("s7", "s8", "s9", "s10", "sdv")]
    par = b.odd[0]
    # every blob's words: C where its middle is across the screen (in blob sizes, for the whole field); V how far below it this line runs (in its own sizes, for every line) and its size
    C, V = elem.Ring(P, ["c%d" % i for i in range(N)], 16, True), elem.Ring(P, ["v%d" % i for i in range(N)], 10, True)
    f("dx", 0, 16383, 0)
    x = elem.count(P, N, "xr", 6, 18, "dx")
    d = P.reg((x.q(9) - C.tap(15, 0, "cc", 9, True)).swrap(7), "d0")
    far = P.reg(~eq(d[14, 11] ^ cat(*[d[15]] * 4), 0), "far")
    e = d.swrap(3)
    sz = P.lut(SZ, elem.turn(P, N, "tn"), "sz")                         # 0: as it is, 1: a quarter smaller, 3: a third bigger
    g = mux(sz[0], (e >> 2).q(9), P.c(0, 9))
    u = P.reg(e.add(g.wide(12).s_(9).flip(sz[1]), sz[1]).q(8), "u1")
    um = P.reg(clamp(cat(far, u.mag.u()), 0, 511), "um").f_(8)
    z = P.reg(clamp(P.sq(um, "uq", f=9) + P.sq(P.reg(V.tap(9, 0, "vv", 8, True).mag, "vm"), "vq", f=9), 0, 2047 / 512), "zz").u()
    t = P.rom(KERN, z[10, 3], "kv", w=16)
    a = P.reg((t[15, 7].f_(7) - P.mul(t[6, 0], z[2, 0], "km").f_(14).q(10)).q(8), "aa").lim(0, 3.1)
    # the sums: how deep in the glass (1: the rim), and where in it, from the middle to the rim, times that
    F = elem.ramp(P, a, N, "ff", 0, 16 - 1 / 256)                     # (eight big ones in a row: up to 8.4)
    Su = elem.ramp(P, P.mul(a, u.swrap(2), "au", f=8).lim(-2, 2 - 1 / 256), N, "su", -4 + 1 / 256, 4 - 1 / 256)
    Sv = elem.ramp(P, P.mul(a, V.tap(9, 0, "vw", 8, True), "av", f=8).lim(-2, 2 - 1 / 256), N, "sv", -4 + 1 / 256, 4 - 1 / 256)
    fi = P.reg(clamp((F.q(8) + cat(par ^ b.lp, b.lp).f_(8)).q(6), 0, 255 / 64), "fi").u()
    # how far the picture is moved. (Fringes: neighbouring pixels are moved by a different way, red one way, blue the other)
    T = P.table("tb", cat(fi[7, 1], mux(s10, par, fi[0])), 16, auto=True)[15, 6].s_(3)
    ox, oy = P.mul(Su.q(8), T, "mvx", f=4).lim(-128, 127.9), P.mul(Sv.q(8), T, "mvy", f=4).lim(-128, 127.9)
    hd = P.reg(~sd & ~s7, "hd7")                                        # a point is 1.78 times as wide as high (SD: 1.33)
    oy = P.reg(mux(hd, oy << 1, oy).add(mux(s7, P.c(0, 4), (oy >> 2).q(4)).flip(hd), hd), "mvz")
    u = P.reg((points(P).q(4) - ox).q(4), "u").swrap(9)
    v = P.reg((f("vy", -1, 128, 6).q(4) - oy).q(4), "v").swrap(9)
    y, k = b.copy(u, v)
    # inside the glass the stored picture, outside the live one
    z = P.reg(clamp(F.q(9), 0, 1023 / 512), "zc").u()
    ins = z[9]
    big = ~eq(z[8, 4], 0)
    m = P.reg(mux(ins & ~s9, z[3, 0] | cat(big, big, big, big), P.c(0)), "m").f_(4)
    ly, lc = b.live()
    lc = clamp(lc, -64, 63).q(1)
    k = mux(f("hf", 0, 1, 0), (k >> 1).q(1), k)
    y = P.reg((ly + P.mul(P.reg(y - ly, "my"), m, "mm", f=0)).lim(0, 255), "y1")
    k = P.reg((lc + P.mul(P.reg(k - lc, "mc"), m, "mc2", f=1)).lim(-64, 63.5), "k1")
    fr = P.reg(mux(s10 & ins & ~s9, (y - y.px(1)), P.c(0)), "fr")
    k = P.reg(clamp(k + (fr >> 2).q(1), -64, 63.5), "k2")
    # the colour of the glass (or of the soap's skin)
    i5 = P.reg(z[7, 3] | cat(*[z[8]] * 5), "ix")
    ph = T.u()[9, 5]
    ph = P.reg((cat(ph[4] ^ (ph[3] & par), ph[3] ^ par, ph[2, 0]) + (Sv >> 1).q(5).wrap(0).u()).wrap(5).u(), "ph")
    co = P.lut(CO, ph[3, 0].flip(ph[4]), "co", f=6)
    hu = P.reg(mux(ins, mux(s9, co, mux(par, f("hb", -.5, .484375, 6), f("hr", -.5, .484375, 6))), P.c(0)), "hu")
    tc = P.mul(mux(s9, P.lut(AM, i5, "am"), y.u()[7, 2]), hu, "tc", f=4).f_(-2 + 4).q(0)
    # light: outside the shadow, inside the darker rim, then the light round the rim, the highlight at the top left, the glow at the bottom right
    dd = P.reg(mux(ins, P.lut(RD, i5, "rd").f_(7), mux(z[8] & ~s8, z[7, 2].f_(7), P.c(0))), "dd")
    g = P.reg(mux(ins, f("ty", 0, 1.9921875, 7), f("go", 0, 1.9921875, 7)) - dd, "g").lim(0, 1.9921875)
    # (two highlights: a pixel looks at the big one, its neighbour at the small one beside it; two pixels together have both)
    fh = (F >> 1).q(6)
    e = [P.reg(mux(par, (fh >> 1).q(6), fh), "fx"), P.reg(fh + mux(par, (fh >> 1).q(6), P.c(0)), "fy")]
    ex, ey = [P.reg(clamp(P.reg(s.q(6) + e[i], n), -.5, 31 / 64).mag.u(), n + "m") for i, (s, n) in enumerate(((Su, "ex"), (Sv, "ey")))]
    gl = P.reg(clamp(mux(par, P.c(8), P.c(34)) - P.reg(P.lut(G2, ex.wide(5), "g2x") + (P.lut(G2, ey.wide(5), "g2y") << 1), "gr"), 0, 15), "gl")
    gl = P.reg(gl + gl.px(1), "gb").lim(0, 23)
    bl = P.reg(clamp(P.reg(Su.q(6) + Sv.q(6), "bs") - F.q(6), 0, 31 / 64), "bl").u()
    L = P.reg(P.lut(RL, i5, "rl") + (gl << 2).q(0), "l1") + mux(s9, (P.lut(AM, i5, "am2") >> 1).q(0), bl)
    L = P.reg(mux(ins, L, P.c(0)), "l2")
    s = P.reg(clamp((P.mul(L, f("kl", 0, 15, 0), "ls") >> 2).q(0), 0, 255), "s")
    y = P.reg(clamp(P.mul(y, g, "sh_y", f=0) + s, 0, 255), "ys")
    k = P.reg(clamp(P.mul(k.q(1), g.q(5), "sh_c", f=0) + tc, -128, 127), "ks")
    b.out(y, k)


EXTRA_D = "\n    signal s_s7, s_s8, s_s9, s_s10, s_sdv : unsigned(0 downto 0) := \"0\";\n"
EXTRA_B = "\n" + "".join("    s_s%d(0) <= registers_in(6)(%d) when rising_edge(clk);\n" % (i + 7, i) for i in range(4)) + "    s_sdv(0) <= s_sd;\n"
# where the lens's table has its corners (1/64), and there: the lens, the mirror, the soap's phase
KN = [64, 68, 72, 80, 96, 128, 160, 192, 224, 256]
LN = [KN[i + 1] - KN[i] for i in range(9)]
KT = [round(32767 * (1 - .45 * hh(i / 64)) / (i / 64)) for i in KN] + [round(32767 * 64 / i) for i in KN] + [round(32767 * .95 * (1 - hh(i / 64))) for i in KN]
# the colour wheel: red, yellow, green, cyan, blue, magenta: how bright the tinted picture is (1/128), its colours (1/64 of the untinted brightness)
HUE = []
for q in ((1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 1, 1), (0, 0, 1), (1, 0, 1), (1, 0, 0)):
    r_, g_, b_ = [.33 + .975 * i for i in q]
    y_ = .299 * r_ + .587 * g_ + .114 * b_
    HUE.append((round(128 * y_), round(64 * .626 * (r_ - y_)), round(64 * .4954 * (b_ - y_))))
HY, HR, HB = [[q[i] for q in HUE] for i in range(3)]
wr = lambda a: ((round(a) + 32768) & 65535) - 32768
# one word more in front of every row: the first pass only finds out where the first corner lies
CPU = make.CPU_HEAD.replace("x0t = [28800, 28800, 28800, 16200, 16200, 16200, 16200]\n", "").replace("x0 = x0t[i]\n", "x0 = 28800\n") + '''
KT = %r
SL = %r
EN = %r
HY = %r
HR = %r
HB = %r
FP = %r
FS = %r
QS = %r
CY = [0] * 8
CQ = [0] * 8
OV = [0] * 8
''' % (KT, [0] + [32768 // i for i in LN], [0] + [i // 2 for i in LN], HY, HR, HB, [wr(65536 * (i / 2 + 19.95 * (.55 + .7 * j) / (4 * math.pi))) for i, j in zip(H2, H)], [round(32767 * (.55 + .7 * i) / 1.25) for i in H],
       [round(32768 * .44444 * {0: 1, 1: 1.25, 3: .75}[i]) for i in SZ]) + make.glide("k1", "k3", "k4", "p12", k=2) + '''
# the size (1/16 unit) and one over it
nq = g1 * 0.75 + 8192
r0 = ((g12 * 0.1169 + 1030) * (19333 - g1 * 0.2202)) << 1
ir = div(720, r0)
kd = 5825
kc = 23302
am = 16602
if i == 2:
    kd = 8738
if i >= 3:
    kd = 11651
    kc = 17476
    x0 = 16200
    am = 22136
dx = ir * kd
sp = div(1750, nq)
p = 680 + (sp >> 1)
q = r0 * 0.2717 + 7520
# the blobs
v = (((k2 * k2) * 0.0622 + 139) * fs) * 3.2
j = 0
while j < 8:
    a = raw(FP[j] + ((v * FS[j]) >> 4))
    FP[j] = a
    h = sin(a)
    b = raw(a + a)
    CY[j] = sin(b) * q
    CQ[j] = (ir * (26214 - sin(raw(b + 16384)) * 0.112 - h * 0.072)) * QS[j]
    c_in = ((raw(h * 0.0171 + p) * ir) * kc) << 1
    p = raw(p + sp)
    j = j + 1
# the lens
am = (r0 * (g3 * 1.3 - 13926)) * am
n = 0
po = 0
cf = 32767
hf = 0
if s10 < 0:
    cf = 13500
    am = am * 1.4
if s7 < 0:
    n = 10
    am = 0 - 7552
    hf = 1
if s9 < 0:
    n = 20
    am = 32767
    cf = 32767
    po = FP[1]
tb_a = 64
j = 0
while j < 10:
    b = raw(((KT[n] * am) << 2) + po)
    d = raw(b - a) * SL[j]
    e = EN[j]
    while e > 0:
        tb_d = a * cf
        a = raw(a + d)
        tb_d = a
        a = raw(a + d)
        e = e - 1
    a = b
    n = n + 1
    j = j + 1
# colour
a = 128
b = 0
d = 0
if g4 >= 655:
    hf = 1
    j = 0
    q = g4
    while q >= 5456:
        q = q - 5456
        j = j + 1
    q = q * 6
    a = HY[j]
    a = (HY[j + 1] - a) * q + a
    b = HR[j]
    b = (HR[j + 1] - b) * q + b
    d = HB[j]
    d = (HB[j + 1] - d) * q + d
ty = a
hr = b
hb = d
go = 128
if s8 < 0:
    go = 14
kl = k5 * 0.00035 + 4
y = (lp >> 3) - 17280
dy = lp >> 2
while True:
    ''' + make.CPU_PRE + '''
    t = 4064
    if s7 >= 0:
        t = t + y * 0.237037
    e = y >> 1
    j = 0
    while j < 8:
        OV[j] = min(max((e - CY[j]) * CQ[j], 0 - 511), 511)
        j = j + 1
    wait()
''' + make.ind(make.CPU_OUT + "\n" + "\n".join("v%d = OV[%d]" % (i, i) for i in range(N))) + '''
    vy = t
    y = y + dy
''' + cpu38.DIV + cpu38.SIN.replace("25733", "25724")
