"""BARLEY: the picture printed on a field of stalks, and the wind goes over it"""
import math, random
from pipe import *
import base38, make, cpu38
TITLE, VERSION = "Barley", "0.1.0"
DESC = "The picture is printed on a field of stalks, and the wind goes over it in gusts: they lean, cross and swing back."
CATS = ["Warp", "Material"]
ABOUT = """
The picture printed on a field of stalks. Each stalk carries its own narrow strip of it. Gusts run through the field: the stalks lean over, more towards their
tips, lie across each other and swing back, and light runs over them where they bend. Every line keeps its full sharpness: it is only moved sideways.

Engine:
  picture  the line before the one that is drawn, in block RAM, read at any place (every pixel's brightness; colour by groups of four)
  stalks   while a line is shown, a second small pipeline works out one stalk after the other for the next line: three waves of wind at its foot, how far it leans at this
           height, how thick it is, how much light it gets. A painter writes the stalk's number over the pixels between its two ends, eight pixels a clock, into a line
           bank (255: no stalk there)
  pixels   the number of the stalk on top picks two words: its middle, its place in the picture, its light and its thickness
  behind   a second row fills the gaps: a counter along the line, all of it leaning alike
"""
KNOBS = [("Stalks", 78, "28 thick ones to 120 thin ones", None),
         ("Wind Speed", 36, "how fast the gusts run through the field", None),
         ("Gust Size", 40, "one long swell, or many short gusts", None),
         ("Sunlight", 14, "white light, or light of any colour", None),
         ("Thickness", 74, "thin stalks with dark between them, or thick ones that cover each other", None)]
SWITCHES = [("Field", "Standing", "Hanging", "stalks that stand, or strings that hang from above"),
            ("Wind From", "Left", "Right", "where the wind comes from"),
            ("Second Row", "Off", "On", "a second row behind the first"),
            ("Ears", "Off", "On", "rows of grains towards the tips")]
SLIDER = ("Wind", 46, "how hard it blows")
PRESETS = [("Init", {}),
           ("Storm Coming", dict(k1=100, k2=58, k3=70, k4=58, k5=66, s9=1, p12=88)),
           ("Bead Curtain", dict(k1=40, k2=35, k3=30, k4=0, k5=70, s7=1, s10=1, p12=55)),
           ("Seaweed", dict(k1=16, k2=25, k3=55, k4=45, k5=55, s9=1, p12=78)),
           ("Harvest", dict(k1=100, k2=48, k3=45, k4=12, k5=62, s8=1, s10=1, p12=100)),
           ("Light Air", dict(k1=50, k2=32, k3=35, k4=20, k5=72, p12=14))]
NOTES = dict(mark="Approve",
    what="""The picture printed on a field of stalks. Each stalk carries its own narrow strip of it. Gusts run through the field: the stalks lean over, more towards their tips, lie across each other and swing back, and light runs over them where they bend. Every line keeps its full sharpness: it is only moved sideways.""",
    law=dict(K1="28 to 120 stalks across the picture, with a hold", K2="the gusts run at 0.15 to 2.6 radians a second, square law",
             K3="a gust is 1,900 to 560 units long (a picture is 1,920 wide)", K4="under 2 % white light; above it the light's hue turns once round",
             K5="a stalk is 0.34 to 1.5 of the distance to the next one thick at its foot, and thinner towards its tip", S7="Standing / Hanging: stalks that stand, or strings that hang from above",
             S8="Left / Right: where the wind comes from", S9="Off / On: a second row fills the gaps, all of it leaning alike", S10="Off / On: rows of grains towards the tips",
             P12="how far the tips lean: up to 800 units sideways, about four tenths of the picture's width. At 0 % the field only breathes"),
    engine="""
  picture    two lines in block RAM: one is written while the one before it is read at any place, with straight lines between the pixels. Colour by groups of four pixels.
             The top line of the picture has no line before it and stays black
  stalks     while a line is shown, a second pipeline works out one stalk after the other for the next line, three clocks each: three waves of wind by turns through one sine (a folded square) and
             one product, a number of its own for how stiff and how thick it is (two small tables, one turned into the other), its light from how far it leans, its grains, its two ends
  painter    writes a stalk's number over the pixels between its ends, eight pixels a clock, into a bank of two lines (8 block RAM), in four passes, so that neighbours never lie in the order they
             stand. Only stalks that can reach the picture at this height are worked out. 279 to 567 of the 858 clocks a line has at NTSC
  pixels     the number of the stalk on top picks two words (its middle, its place in the picture, thickness, light), also written by the stalks' pipeline
  second row a counter along the line for its round stalks; all of it moves by one distance a line
  processor  942 of 1,024 words. The field part needs at most 4,896 clocks, a line 612""",
    learned=["Clock budgets at NTSC decide how many objects a line can hold: three clocks a stalk and 212 of them is the most that fits beside the emptying of the line. Working out only the stalks that can reach the picture at this height keeps it under that.",
             "A random number for every object needs no block RAM: two tables of 16 words, one by the low and one by the high half of the number, put together bit by bit."],
    sketch=["28 to 120 stalks (sketch: 34 to 230): more do not fit into a line at NTSC, and the picture is to be the same at every size.", "Which stalk lies over which repeats every four stalks (sketch: at random).",
            "The second row leans all alike and has one thickness (sketch: a whole row of its own with its own gusts).", "The light sits where a stalk leans by a certain distance (sketch: by a certain slope).", "The picture's top line is black."],
    checked="""Six presets beside the sketch's six looks, every control at 0 / 50 / 100 % and six sizes from 1080p to NTSC and PAL in numbers; the numbers against the exact simulation of the chip, four whole pictures at four sizes: every pixel the same; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences). Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 9.0 to 9.6 in the picture; averaged over 4 x 4 pixels 5.7 becomes 3.6 to 3.9. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "How the many thin stalks and the grains look on a real screen while they move."])
WORDS, XBITS, SMALL, SYNC_FF = 1024, 6, True, True
SLOT_BITS, ITEM_BITS, ORDER = 6, 8, 4
WRAPS = ("sqv", "sht", "srt", "t1", "t2", "t3", "t4", "t5", "f", "q2", "calc.v")

rnd = random.Random(5)
RA, RB = [[(q << 9) + (r << 5) + rnd.randrange(32) for q, r in zip(rnd.sample(range(16), 16), rnd.sample(range(16), 16))] for _ in (0, 1)]                 # thickness, bend, where the grains begin
ROUND = [round(32 * (.40 + .72 * math.sqrt(1 - ((k + .5) / 32) ** 2))) for k in range(32)] + [0] * 32
ss = lambda x: (lambda t: t * t * (3 - 2 * t))(min(max(x, 0), 1))
EAR = [round(16 * (ss((.45 - abs((k + .5) / 32 - .5)) / .33) - .38)) for k in range(32)]


def pipe(P, b):
    b.mix()
    n = b.strips()
    no, a = eq(n, 255), cat(b.lp, n)
    xc, g = P.given("xw", a, 16, [(9, 2, True), (7, 6, False)])
    xi, z = P.given("xv", a, 16, [(12, 0, True), (4, 0, False)])
    x = b.pixel()
    # where the pixel lies on the stalk, in pixels of the picture; between the stalks: the second row, all of it leaning alike
    d = P.reg((x - xc).swrap(7), "d")
    k = P.mul(P.par("sc", 0, 7.99, 6), P.lut([round(128 * 32 / (23 + i)) for i in range(16)], z, "iz", f=7), "k", f=6).lim(0, 7.99)
    o = P.mul(d, k, "o", f=3).lim(-64, 63.9)
    pl = P.reg((P.reg(mux(no, x, xi), "pa") + P.reg(mux(no, P.par("bb", -1024, 1023, 2), o), "pb")).lim(-1920, 3839), "pl")
    r = b.fold(pl.q(3))
    y = b.sharp(r)
    c = b.groups(r)
    # round stalks
    m = P.dda("m", 1, 15, 8, still=True)
    u2 = m[13, 8].flip(~m[14])
    u2 = P.reg((u2 >> 1).q(0) + (u2 >> 3).q(0), "u2")
    u = P.reg(clamp(P.mul(o.mag.q(1), P.par("iu", 0, 15.99, 6), "um", f=0), 0, 31), "u")
    e = P.lut(ROUND, P.reg(mux(no, u2, u), "uu").wide(6), "rd", f=5)
    g = P.mul(P.reg(mux(no, P.par("gb", 0, 1.98, 6), g), "gs"), e, "gn", f=6).lim(0, 1.99)
    y = P.reg(clamp(P.mul(P.reg(y + 5, "y5"), g, "yg", f=0), 0, 255), "yo")
    t = P.mul(y, mux(b.odd[0], P.par("tb", -.25, .249, 8), P.par("tr", -.25, .249, 8)), "ct", f=0)
    c = P.reg(clamp(P.mul(c, g, "cg", f=0) + t, -128, 127), "co")
    b.out(y, c)


def items(Q, b):
    k = b.slot[1, 0]
    three = lambda *a: mux(k[1], a[2], mux(k[0], a[1], a[0]))
    i = Q.reg((b.item + Q.par("fi", -256, 255)).lim(-256, 255), "i")
    # the wind at its foot: three waves by turns (1/4 pixels)
    w = Q.reg(three(*[Q.par("w%d" % j, 0, 4095, 0, drop=4) for j in (1, 2, 3)]), "w")
    al = Q.reg(three(*[Q.par("al%d" % j, 0, 4095.5, 1, drop=3) for j in (1, 2, 3)]), "al")
    ph = Q.reg((w + Q.mul(al, i, "am").wrap(12).q(0)).wrap(12), "ph")
    sq = Q.sq(ph[9, 0].flip(~ph[10]).f_(10), "s2", f=11)
    am = Q.reg(three(*[Q.par("a%d" % j, 0, 2047) for j in (1, 2, 3)]), "aa")
    s = Q.mul((~sq.wide(11)).f_(11), am, "z", f=0)
    s = Q.reg(cat(Q.c(0), s.wide(11)).s_(0).flip(ph[11]), "zs")
    s = Q.reg(Q.reg(s + s.px(1), "z2") + s.px(2), "z3")
    s = Q.reg(s + Q.par("b0", 0, 2047), "b1")
    # clock 2: every stalk is a little stiffer or softer than the others
    rn = Q.reg(Q.lut(RA, i[3, 0], "ra").wide(13) ^ Q.lut(RB, i[7, 4], "rb").wide(13), "rn")
    z = rn[12, 9]
    bn = Q.reg((s + Q.mul(s, (rn[8, 5] ^ 8).s_(6), "bj", f=0)).lim(-4096, 4095), "bn")
    xi = Q.mul(Q.par("pw", 0, 127.9, 4), i, "xi", f=2)
    xc = Q.reg(xi + bn.flip(Q.par("fl", 0, 1)).f_(2), "xs")
    wd = Q.mul(Q.par("hw", 0, 63.9, 3), Q.lut([23 + j for j in range(16)], z, "wf", f=5), "wd", f=2)
    # its light: where it stands at the right angle, and the grains
    v = Q.mul(Q.reg(clamp(bn >> 4, 0, 255.94).q(0), "bp").lim(0, 255), Q.par("kb", 0, 1.99, 6), "v", f=0)
    v = Q.reg(v - 30, "v1")
    v = Q.reg(clamp(31 - v.mag, 0, 31), "v2").f_(5)
    sh = Q.mul(Q.sq(v, "sh", f=5), Q.par("ks", 0, .48, 6), "sk", f=6)
    el = Q.lut(EAR, (Q.par("ey", 0, 31) + rn[4, 0]).wrap(5), "el", f=4)
    g = Q.reg(Q.par("gl", 0, 1.98, 6) + Q.mul(Q.par("ge", 0, .98, 6), el, "ge2", f=6), "g1")
    g = Q.reg(clamp(g + sh, 0, 127 / 64), "g2")
    b.give("xw", cat(xc.wrap(7), g.wide(7)), 2)
    b.give("xv", cat(xi.q(0).swrap(12).wide(12), z), 2)
    b.strip((xc - wd).q(0), (xc + wd).q(0), 2)


CPU = make.CPU_HEAD + """
pxq = [240, 240, 160, 90, 90, 90, 90]
w4t = [7680, 7680, 5120, 2880, 2880, 2880, 2880]
mst = [2185, 2185, 3277, 5825, 5825, 5825, 5825]
iut = [273, 273, 410, 728, 728, 728, 728]
kbt = [24, 24, 37, 65, 65, 65, 65]
TY = [77, 227, 150, 179, 29, 106, 77]
TR = [124, 21, -107, -124, -21, 107, 124]
TB = [-43, -124, -85, 43, 124, 85, -43]
""" + make.glide("k2", "k3", "k4", "k5", "p12") + "\n" + make.hold("k1") + """
# how many stalks, how far apart they stand (x 16), how thick they are
n = ((h1 * 0.35976) >> 7) + 28
n8 = n << 8
ws = div(pxq[i], n8)
pw = ws
m_s = n8 * mst[i]
iu = n8 * iut[i]
kb = kbt[i]
q = g5 * 0.58 + 5571
w8 = (q * ws) >> 1
s0 = div(2048, q)
pit = max((w8 * 0.2975 + 9) >> 3, 2)
# the wind, in parts of the picture's width
a = (g12 * g12) * 0.29167 + g12 * 0.11979 + 119
al = min(a, 9728 - g3 * 0.20937)
q = al * w4t[i]
c1 = q * 0.62
c2 = q * 0.3
c3 = q * 0.06
c0 = (a * w4t[i]) * 0.52
bh = a * 0.593 + al * 1.117
bl = a * 0.447 - al * 1.117
# its waves: turns from stalk to stalk
q = div(480, 1900 - g3 * 0.040894) * div(2560, n8)
t = ((g2 * g2) * 0.08335 + 167) * (fs >> 1)
t1 = t1 - t * 1.55
t2 = t2 - t * 2.35
t3 = t3 - (t << 2)
t4 = t4 + t * 0.31
t5 = t5 - t * 2.1
bk = (al * sin(t5)) * 0.62 + a * 0.52
fl = 0
if s8 < 0:
    q = 0 - q
    fl = 1
    bk = 0 - bk
    t = bh
    bh = 0 - bl
    bl = 0 - t
al1 = q * 0.576
al2 = q * 1.288
al3 = q * 2.96
w1 = sin(t4) * 0.35 + t1
w2 = t2 + 9000
w3 = t3
rh = bh * n8
rl = bl * n8
rb = bk * n8
cb = bk * w4t[i]
# the sun
q = 0
j = 0
k = 0
f = 0
gy = 64
if g4 >= 640:
    q = g4 * 0.375
    j = q >> 11
    k = j + 1
    f = raw(q << 4)
    if f < 0:
        f = f + -32768
    gy = tint(TY[j], TY[k]) * 0.0955 + 44
    j = tint(TR[j], TR[k]) * 0.44
    k = tint(TB[k - 1], TB[k]) * 0.44
tr = j
tb = k
ks = min(g12 * 0.00147, 16)
# the first line is painted, the second one worked out
y = (lp >> 3) - 17280
dy = lp >> 2
yn = y
calc()
send()
pr = 1
keep()
calc()
while True:
    """ + make.CPU_PRE + """
    wait()
""" + make.ind(make.CPU_OUT) + """
    sc = d1
    bb = d2
    m_0 = d3
    gb = d4
    send()
    keep()
    y = y + dy
    calc()
def send():
    # the painter's numbers for the next line
    global pr
    fi = e1
    nit = e2
    a1 = e3
    a2 = e4
    a3 = e5
    b0 = e6
    hw = e7
    gl = e8
    ge = e9
    ey = ea
    go = pr
    pr = 1 - pr
def keep():
    global d1, d2, d3, d4
    d1 = f1
    d2 = f2
    d3 = f3
    d4 = f4
def calc():
    # the line at yn: how high it is on the stalks, how far they lean there
    global yn, e1, e2, e3, e4, e5, e6, e7, e8, e9, ea, f1, f2, f3, f4
    v = yn * 0.948 + 16384
    ea = yn * 0.04545
    yn = yn + dy
    h = v
    if s7 >= 0:
        h = 32767 - v
    h2 = h * h
    hp = (3604 - h * 0.2504) * h2 + h2 + h * 0.1404
    q = ((rh * hp) >> 10) + 1
    q = 0 - (q << 2)
    e1 = q
    e2 = min(n + 3 - ((rl * hp) >> 8) - q, nm)
    e3 = c1 * hp
    e4 = c2 * hp
    e5 = c3 * hp
    e6 = c0 * hp
    e7 = w8 - (h2 * 0.304) * w8
    f1 = (((h2 * 0.137 + 9830) * h2) * s0 + s0) >> 6
    f2 = 0 - cb * hp
    f3 = 0 - rb * hp
    q = min(h * 0.8635 + 10158, 16384) * gy
    e8 = q + q
    f4 = 0
    if s9 < 0:
        f4 = q * 0.68
    e9 = 0
    if s10 < 0:
        e9 = min(max(h - 18022, 0), 6553) * q
        e9 = e9 * 10
def tint(a, b):
    return (b - a) * f + a
""" + cpu38.DIV + cpu38.SIN.replace("25733", "25724")
CPU = CPU.replace("# the wind, in parts", "nm = 254\nif i >= 3:\n    nm = 212\n# the wind, in parts")
