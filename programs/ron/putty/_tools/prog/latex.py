"""LATEX: the picture printed on a sheet of rubber, fingers pull at it"""
import math
from pipe import *
import make, cpu38, elem
TITLE, VERSION = "Latex", "0.1.1"
DESC = "The picture is printed on a rubber sheet. Fingers take hold of it, pull, and let go."
CATS = ["Warp", "Material"]
ABOUT = """
The picture is printed on a sheet of rubber. Up to five fingers take hold of it, pull, and let go: the sheet snaps back and trembles. Stretched rubber
turns pale, squeezed rubber dark, and light from above on the left lies on the dents and bumps.

Engine:
  picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between; where nothing pulls
           the live picture stands in its place, in full sharpness
  fingers  a pull is a bell curve round the finger. In axes along and across the light a bell is the product of two curves, one for each axis, so ten
           pixels in a row look at the ten curves of five fingers, one a pixel. One table holds the curve and its slope: the slope gives the light and
           how far the rubber is stretched
  sheet    grid and rings are drawn where the picture comes from, so they are pulled along with it
"""
KNOBS = [("Fingers", 72, "one finger to five; the next one comes in little by little", None),
         ("Speed", 35, "how fast they pull and let go", None),
         ("Printed Grid", 55, "a grid printed on the sheet: none, fine, broad", None),
         ("Rubber Colour", 10, "0 %: clear rubber. Then once round the colour wheel", None),
         ("Reach", 40, "how much of the sheet a finger takes along", None)]
SWITCHES = [("Touch", "Pull", "Poke", "they pull the sheet along, or press into it from behind"),
            ("Let Go", "Snap", "Slowly", "the sheet snaps back and trembles, or goes back slowly"),
            ("Grid Ink", "White", "Black", "the ink of the grid and the rings"),
            ("Stretch Rings", "Off", "On", "a line for every step the sheet has been moved, like on a map")]
SLIDER = ("Pull", 88, "how far the fingers pull")
PRESETS = [("Init", {}),
           ("Balloon Skin", dict(k1=62, k2=30, k3=0, k4=96, k5=62, s7=1, p12=92)),
           ("Chewing Gum", dict(k1=80, k2=35, k3=0, k4=92, k5=45, p12=100)),
           ("Graph Paper", dict(k1=80, k2=40, k3=100, k4=58, k5=45, s9=1, p12=60)),
           ("Slow Hands", dict(k1=40, k2=15, k3=30, k4=12, k5=90, s8=1, p12=75)),
           ("All Fingers", dict(k1=100, k2=45, k3=60, k4=33, k5=38, p12=100))]

NOTES = dict(mark="Approve",
    what="""The picture is printed on a sheet of rubber. Up to five fingers take hold of it, pull, and let go: the sheet snaps back and trembles, or goes back slowly. Or they press into it from behind, and it bulges. A grid printed on the sheet is pulled along with the picture. Stretched rubber turns pale, squeezed rubber dark, and light from above on the left lies on the dents and bumps, with a bright spot. Where nothing pulls, the camera's own picture stands, in full sharpness.""",
    law=dict(K1="one finger to five; the next one comes in little by little", K2="how fast they pull and let go: 0.1 to 1.1 pulls a second for each finger, square law; no two fingers keep the same time",
             K3="a grid printed on the sheet, lines every 120 units: none at 0, then finer or broader and more or less opaque", K4="0 %: clear rubber. From 2 % on once round the colour wheel: red, yellow, green, cyan, blue, magenta, red",
             K5="how much of the sheet a finger takes along: a bell curve 170 to 620 units wide (a picture is 1,080 units high)", S7="Pull / Poke: they pull the sheet along, or press into it from behind",
             S8="Snap / Slowly: the sheet snaps back and trembles, or goes back slowly", S9="White / Black: the ink of the grid and the rings", S10="Off / On: a line for every 21 units the sheet has been moved, like height lines on a map",
             P12="how far the fingers pull, up to 470 units; also how strong the light is"),
    engine="""
  picture    stored whole at 128 x 128 points of 4 bits (a point 15 x 8.4 units), sharpened and dithered when written, straight lines between the points; colour 64 x 32 points. Where nothing
             pulls the live picture stands in its place; it waits in a ring of 256 pixels in block RAM
  fingers    a pull is a bell curve round the finger. In axes turned by 45 degrees, along and across the light, a bell is the product of two curves, one for each axis. Ten pixels in a row look at
             the ten curves of the five fingers, one a pixel, and every one is multiplied with its neighbour's. One table (one block RAM) holds the curve, interpolated, and its slope
  sums       the ten numbers of a block are added up, those along and those across the light apart, and from block to block it goes on a straight line. That comes 20 pixels late, so the counter of
             the place runs 20 pixels ahead
  light      the slope of the curve times how high the finger stands is the slope of the sheet, and it already lies along the light: brightness is one subtraction, the bright spot two small
             tables. The slope along the pull says how far the rubber is stretched or squeezed
  sheet      grid and rings are drawn where the picture comes from, so the grid lines grow broad where the sheet is stretched and fine where it is squeezed
  processor  924 of 1,024 words. The field part needs about 4,500 clocks, a line 78""",
    history="v0.1.1 (2026-12-31): in SD the pulls came out a third too narrow and beside their fingers, because a test for 720p in the processor's program was true for SD as well; the grid lines of 576p and PAL were a little too broad for the same reason. HD is unchanged.",
    learned=["In axes turned along the light a bell curve splits into two factors, and the slope along the light, which is all the light needs, comes for nothing.",
             "A block of ten pixels (five fingers, two axes) works as well as a power of two: every picture width is a multiple of ten.",
             "Twenty registers with a load enable of their own each (the fingers' numbers) were more than the placer could pack: SD Analog ran into the stock 300-second limit on all three seeds, at 7,097 cells. With one entry for each ring, its words shifted in one after the other, a ring has a single enable: the same route takes 52 seconds.",
             "Contour steps in soft light vanish when the number that is cut off gets a small dither that changes from pixel to pixel: the output's [1 2 1] takes it away again.",
             "Lines at equal heights (the stretch rings) show every rounding error where the ground is nearly flat. Two more bits in the sums and a slightly bolder line did more than a finer table.",
             "In the small processor's language a whole number is a plain factor; only two variables multiply as fractions. Three constants written the wrong way threw the fingers off the screen."],
    sketch=["The picture is the small stored copy where the sheet is pulled, so it is a little softer there than in the sketch.",
            "Pale and dark rubber follow how far the sheet is pulled apart or together (sketch: the change of area, worked out exactly). The two agree except in the tightest folds.",
            "Rings are a little bolder than in the sketch, and broader where the sheet hardly moves.", "The deepest shadow is never quite black.",
            "A finger comes in little by little as Fingers is turned up (sketch: at once)."],
    checked="""Six presets, and four of them beside the sketch's own law with the same fingers at the same moment; every control at 0 / 50 / 100 %, nine extreme settings and six sizes from 1080p to NTSC and PAL in numbers; the numbers against the exact simulation of the chip, seven whole pictures at 1080p, 720p, 1080i, 480p and NTSC (two of them once more with the final way of loading the numbers): the same but for 1 to 3 pixels in a thousand, on the lines where the store is being written (there a point that is read and written at once is taken from its neighbour, on purpose); the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences); 1,500 fields at four extreme settings without a finger's number leaving its range. Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 7.6 to 8.9 in the picture; averaged over 4 x 4 pixels 5.7 becomes 4.4 to 4.9. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "At 240 and 288 lines (NTSC, PAL) the grid lines are drawn a little broader, so that they do not break into dashes where the sheet is squeezed."])

WORDS, XBITS, SMALL, SYNC_FF = 1024, 6, True, True
WRAPS = ("sqv", "q", "rn", "v", "h")

N = 10                                                                  # two pixels a finger: along the light, across it
bell = lambda u: math.exp(-2.1 * u * u)
# the bell (9 bits) and how much it falls to the next step (1/16), for 0 .. 2 reaches
BELL = [(min(511, round(512 * bell(i / 128))) << 7) + round(8192 * (bell(i / 128) - bell((i + 1) / 128))) for i in range(256)]
gs = lambda z, k: math.exp(-k * z * z)
LIT = .625                                                             # the lit side: at most this much slope (x 1.25), so 1.3 times as bright
sg6 = lambda i: (i - 64 if i > 31 else i) / 16
# the bright spot: slopes along the light (the other way round) and across it
SPA = [round(15 * gs(-(sg6(i) + 1 / 32) / 1.25 - .44, 12.6)) for i in range(64)]
SPB = [round(15 * gs((sg6(i) + 1 / 32) / 1.25, 15)) for i in range(64)]


def points(P):
    """the pixel's place in points of the stored picture (0 = the middle of the first one), 16 fraction bits"""
    def emit(t, q):
        return ["signal %s_i : unsigned(13 downto 0) := (others => '0');" % q], [elem.step("%s_i" % q, 14, 11651, 6554, 4369), "if p_ax(%d) = '1' then %s <= %s + %s_i; else %s <= to_unsigned(33554432 - 45056, 25); end if;" % (t, q, q, q, q)], []
    return P.gen("up", -(1 << 24), (1 << 24) - 1, 16, emit, 25, num=lambda E: -45056 + E.n * (11651 if E.sd else 6554 if E.md else 4369))


def pipe(P, b):
    b.mix()
    f = lambda n, lo, hi, k: P.par(n, lo, hi, k)
    s7, s9, s10, sd = [P.ext("s_" + n, 0, 1) for n in ("s7", "s9", "s10", "sdv")]
    slot = lambda n: elem.turn(P, 2, n, 2 * N)                          # 0: along the light, 1: across it
    # every finger's two words, one for each axis: C where it is (in reaches), A how far it pulls and how steep that stands
    C, A = elem.Ring(P, ["c%d" % i for i in range(N)], 15, True), elem.Ring(P, ["a%d" % i for i in range(N)], 17, True)
    f("dx", 0, 16383, 0)
    x = elem.count(P, N, "xr", 4, 20, "dx")
    d = P.reg((x.q(10) - C.tap(14, 0, "cc", 10, True)).swrap(5), "d0")
    q = slot("s0")
    d = P.reg(d.add(f("yy", -4, 4 - 1 / 1024, 10).flip(q), q).swrap(5), "d1")
    u = P.reg(clamp(d.mag, 0, 2047 / 1024), "uu").u()
    t = P.rom(BELL, u[10, 3], "gv", w=16)
    # the curve on this axis, times the one on the other axis: the bell; its slope times the other: the bell's slope along this axis
    g = P.reg((t[15, 7].f_(9) - P.mul(t[6, 0], u[2, 0], "gm").f_(16).q(11)).q(10), "g0").lim(0, 1023 / 1024)
    o = P.reg(mux(slot("s1"), g.px(1), g.px(-1)), "gp")
    w = P.mul(g, o, "w", f=10)
    ls = P.reg(P.mul(t[6, 0].f_(7), o.q(8), "l", f=10).wide(11).s_(10).flip(d.neg), "ls").lim(-.63, .63)
    # how far this finger moves the sheet (points), along and across
    pr = P.mul(P.reg(mux(s7, ls, w), "pm"), A.tap(16, 7, "pp", 3, True), "pr", f=7).lim(-64, 63.96875)
    Da, Db = [elem.ramp(P, pr, N, n, -128, 128 - 1 / 32, (i, 2)) for i, n in enumerate(("da", "db"))]
    # how much it stretches it, how steep it stands
    tt = elem.ramp(P, P.mul(P.reg(mux(s7, w.q(7), ls.q(7)), "tm"), A.tap(16, 11, "p6", 0, True), "tp", f=2).lim(-16, 15.75), N, "tt", -128, 127.75)
    al = P.mul(ls.q(8), A.tap(6, 0, "aa", 4), "al", f=6).lim(-4, 4 - 1 / 64)
    La, Lb = [elem.ramp(P, al, N, n, -8, 8 - 1 / 64, (i, 2)) for i, n in enumerate(("la", "lb"))]
    # turned back to the screen's axes: where the picture comes from
    su = P.reg((Da + Db).q(6), "su")
    e = P.reg((Da - Db).q(5), "sv0")
    sv = P.reg(mux(sd, e, e << 1).q(6).add((e >> 2).q(6).flip(~sd), ~sd), "sv")
    u = P.reg(points(P).q(6) - su, "u").swrap(9)
    v = P.reg(f("vy", -1, 128, 6) - sv, "v").swrap(9)
    y, k = b.copy(u.q(4), v.q(4))
    # how far the sheet has moved here (1 = 21 units); where it has not, the live picture stands in its place
    ma, mb = P.reg(Da.mag.q(6), "ma"), P.reg(Db.mag.q(6), "mb")
    c = P.reg(lt(ma, mb), "mlt")
    h = P.reg(P.reg(mux(c, mb, ma), "mx") + (P.reg(mux(c, ma, mb), "mn") >> 1).q(6), "h")
    m = P.reg(clamp((h << 4).q(0), 0, 15), "m").f_(4)
    ly, lc = b.live()
    lc = clamp(lc, -64, 63).q(1)
    y = P.reg((ly + P.mul(P.reg(y - ly, "my"), m, "mm", f=0)).lim(0, 255), "y1")
    k = P.reg((lc + P.mul(P.reg(k - lc, "mc"), m, "mc2", f=1)).lim(-64, 63.5), "k1")
    # the colour of the rubber
    hu = P.reg(mux(b.odd[0], f("hb", -.5, .484375, 6), f("hr", -.5, .484375, 6)), "hu")
    k = P.reg(clamp(k + P.mul(y.q(-2), hu, "tc", f=1), -64, 63.5), "kt")
    # the grid: 120 units
    gx = P.reg(u + mux(sd, (u >> 2).q(6).flip(sd), P.c(.5, 6)), "gx").swrap(3)
    gy = P.reg((v + (v >> 3).q(6)).q(5), "gy").swrap(4)
    gx, gy = [P.reg(clamp(z.mag, 0, 31 / 2 ** z.f), n).u() for z, n in ((gx, "gxm"), (gy, "gym"))]
    ln = P.reg(clamp(f("hw", 0, 31, 0) - P.reg(mux(lt(gx, gy), gx, gy), "gg"), 0, 3), "ln")
    og = P.mul(cat(ln, ln).f_(4), f("op", 0, 15 / 16, 4), "og", f=4)
    # rings: a line for every step the sheet has moved, about equally thick everywhere
    z = h.u()[5, 0]
    di = P.reg(z[4, 0].flip(~z[5]), "di")
    d2 = cat(b.odd[0] ^ b.lp, b.lp).f_(6)
    ga, gb = [P.reg(clamp((x.q(6) + d2).q(4), -2, 31 / 16), n) for x, n in ((La, "l6a"), (Lb, "l6b"))]
    sl = P.reg(ga.mag + gb.mag, "sl").u()
    G = P.reg(mux(sd, sl >> 1, sl >> 2) + P.c(2, 2), "gw")
    rg = P.reg(mux(s10, clamp((G - di) << 2, 0, 15), P.c(0)), "rg").f_(4)
    o = P.reg(mux(lt(og, rg), rg, og), "oo")
    y = P.reg(y.add(P.mul(cat(s9, ~y).s_(0), o, "ym", f=0), P.reg(s9 & ~eq(o, 0), "ink")).lim(0, 255), "y2")
    k = P.reg(mux(o[3], (k >> 2).q(1), k), "k2")
    # stretched: pale; squeezed: dark
    S = P.reg(clamp(P.mul(tt.q(3), f("ks", -.5, .5 - 1 / 64, 6), "sm", f=5), -1, 31 / 32), "ss")
    # light from above on the left, and its spot
    gl = P.reg(clamp(P.reg(La.q(6) + P.c(LIT, 6), "gl0"), 0, 127 / 64), "gl") >> 1
    g = P.reg(f("ty", 0, 1.984375, 6).up(7).add(gl.wide(8).s_(7).flip(P.k(1)), b.odd[0]), "g1")
    g = P.reg(clamp(g - (S.mag >> 2).q(7), 0, 255 / 128), "g2")
    sp = P.mul(P.lut(SPA, ga.u(), "spa"), P.lut(SPB, gb.u(), "spb"), "sp")
    s = P.reg((sp >> 1).q(0) + clamp(S, 0, 31 / 32).u(), "sadd")
    y, k = b.shade(y, k, g, s, gf=7)
    b.out(y, k)


EXTRA_D = "\n    signal s_s7, s_s9, s_s10, s_sdv : unsigned(0 downto 0) := \"0\";\n"
EXTRA_B = "\n    s_s7(0) <= registers_in(6)(0) when rising_edge(clk);\n    s_s9(0) <= registers_in(6)(2) when rising_edge(clk);\n    s_s10(0) <= registers_in(6)(3) when rising_edge(clk);\n    s_sdv(0) <= s_sd;\n"
# letting go: back past the middle and forth again, three times
SN = [round(32767 * math.exp(-11 * .38 * i / 32) * math.cos(52 * .38 * i / 32)) for i in range(33)]
DR = [round(16383 * math.cos(2 * math.pi * i / 16)) for i in range(20)]      # (a half)
# the colour wheel: red, yellow, green, cyan, blue, magenta; brightness of the tinted picture (1/64) and its colours (1/64 of the brightness)
HUE = []
for q in ((1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 1, 1), (0, 0, 1), (1, 0, 1), (1, 0, 0)):
    r_, g_, b_ = [.604 + .5775 * z for z in q]
    y_ = .299 * r_ + .587 * g_ + .114 * b_
    HUE.append((round(64 * y_), round(65.5 * .713 * (r_ - y_) / y_), round(65.5 * .564 * (b_ - y_) / y_)))
HY, HR, HB = [[q[i] for q in HUE] for i in range(3)]
CPU = make.CPU_HEAD + '''
SN = %r
DR = %r
HY = %r
HR = %r
HB = %r
FP = [0, 24707, -16122, 8585, -32244]
FO = [0] * 5
RX = [9000, -21000, 26000, -4000, 15000]
RY = [-15000, 8000, 21000, -26000, 3000]
RS = [12000, -20000, 3000, 25000, -9000]
OC = [0] * 10
OP = [0] * 10
OA = [0] * 5
''' % (SN, DR, HY, HR, HB) + make.glide("k1", "k3", "k4", "k5", "p12", k=2) + '''
# reach R (1/10 unit); 90.5 / R
r0 = g5 * 0.137329 + 1700
ir = div(905, r0)
w = ir >> 2
ax = 5600
xs = 7692
kd = 400
kp = r0 * 0.03003
m = ir * 0.00183
if i == 2:
    w = w + (w >> 1)
if i >= 3:
    w = w + w
    ax = 4200
    xs = 5784
    kd = 534
    kp = kp * 1.3333
    m = m * 0.75
if s7 >= 0:
    m = 0 - m
dx = w
ks = m
ia = ir * (g12 * 0.6 + 13107)
v = ((k2 * k2) * 0.10663 + 349) * fs
nq = g1 * 0.6244 + 4095
r = 13107
j = 0
n = 0
while j < 5:
    q = raw(FP[j] + ((v * r) << 1))
    FP[j] = q
    f = (q >> 1) + 16384
    if f < FO[j]:
        # it takes hold somewhere else
        RX[j] = rand()
        RY[j] = rand()
        RS[j] = rand()
    FO[j] = f
    # how hard it pulls just now
    if f < 20316:
        e = min(ease(f * 1.6129), 32767)
    else:
        a = (f - 20316) * 2.6316
        if s8 < 0:
            e = 32767 - ease(a)
        else:
            t = a >> 10
            b = (a - (t << 10)) << 5
            a = SN[t]
            e = a + (SN[t + 1] - a) * b
    h = abs(raw(RS[j] << 3))
    e = ((e * (min(max(nq, 0), 4095) << 3)) * g12) * (h * 0.4544 + 17872)
    OA[j] = (abs(e) * ia) * 0.0056976
    cx = 0
    cy = 0
    if s7 < 0:
        a = e * kp
        b = a
    else:
        t = (RS[j] >> 12) + 8
        cx = e * DR[t]
        cy = (e * DR[t + 4]) * 0.8
        a = (cx + cy) * kd
        b = (cx - cy) * kd
        cx = cx * 0.230957
        cy = cy * 0.230957
    OP[n] = a << 6
    m = n + 1
    OP[m] = b << 6
    cx = cx + RX[j] * ax + xs
    cy = cy + RY[j] * 0.0878906
    OC[n] = (cx + cy) * ir
    OC[m] = (cx - cy) * ir
    nq = nq - 4096
    r = r + 2130
    n = n + 2
    j = j + 1
''' + "".join("c%d = OC[%d]\na%d = (OP[%d] << 1) + OA[%d]\n" % (i, i, i, i, i // 2) for i in range(N)) + '''
# ink
op = min(min(g3, 2047) << 4, g3 * 0.7 + 8192) >> 11
m = g3 * 0.000312 + 7
if i >= 3:
    m = m + 2
if i == 4:
    m = m + 4
if i == 6:
    m = m + 3
hw = m
# colour
q = g4 * 0.18745
j = q >> 10
q = (q - (j << 10)) << 5
t = min(g4, 655) * 50
a = HY[j]
ty = (a + (HY[j + 1] - a) * q - 64) * t + 84
a = HR[j]
hr = (a + (HR[j + 1] - a) * q) * t
a = HB[j]
hb = (a + (HB[j + 1] - a) * q) * t
y = (lp >> 3) - 17280
dy = lp >> 2
i4 = ir >> 2
while True:
    ''' + make.CPU_PRE + '''
    t = y * 0.237037 + 4064
    a = y * i4
    wait()
''' + make.ind(make.CPU_OUT) + '''
    yy = a
    vy = t
    y = y + dy
''' + cpu38.DIV + '''
def ease(z):
    return ((z * z) * (24576 - (z >> 1))) << 2
def rand():
    global rn
    rn = raw((rn << 2) + rn + 77)
    rn = raw((rn << 4) + rn + 12345)
    return rn
'''
