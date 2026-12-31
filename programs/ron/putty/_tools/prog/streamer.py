"""STREAMER: a curtain of hanging strips, each one turning about its own middle"""
import math
from pipe import *
import base38, make, cpu38
TITLE, VERSION = "Streamer", "0.1.0"
DESC = "The picture cut into hanging strips that twist in the wind: each one turns about its own middle and shows a foil back."
CATS = ["Warp", "Material"]
ABOUT = """
The picture on a curtain of hanging strips. The wind turns every strip about its own middle, more towards its lower end: it grows narrow, turns over, shows its back
and comes round again. Light flashes on it as it turns. Every line keeps its full sharpness: it is only squeezed, turned over and moved sideways.

Engine:
  picture  the line before the one that is drawn, in block RAM, read at any place (every pixel's brightness; colour by groups of four)
  strips   while a line is shown, a second small pipeline works out one strip after the other for the next line: two waves for the turn, two for the sway, then the
           two ends. A painter writes the strip's number over the pixels between them, eight pixels a clock, into a line bank (255: no strip there)
  pixels   the number of the strip on top picks three words: its middle, its place in the picture, how much it is squeezed, its light and its back
"""
KNOBS = [("Strips", 50, "seven wide ones to fifty-two narrow ones", None),
         ("Wind Speed", 35, "how fast the wind turns them", None),
         ("Sway", 45, "they only turn, or they also swing to the side and lie over each other", None),
         ("Foil", 12, "the colour of the back: a darker print, then foil of every hue", None),
         ("Shine", 45, "the flash of light on a strip as it turns", None)]
SWITCHES = [("Back", "Foil", "Negative", "what is on the back: coloured foil, or the picture's negative"),
            ("Every Other", "Alike", "Turned", "every other strip shows its back and turns the other way"),
            ("Held", "Above", "Both Ends", "they hang from above, or are also held below"),
            ("Behind", "Dark", "Picture", "dark behind the strips, or the still picture")]
SLIDER = ("Twist", 42, "how far the wind turns them")
PRESETS = [("Init", {}),
           ("Tinsel", dict(k1=100, k2=45, k3=50, k4=14, k5=100, s8=1, p12=78)),
           ("Three Metres", dict(k1=8, k2=30, k3=30, k4=58, k5=55, p12=60)),
           ("Negative Back", dict(k1=42, k2=35, k3=20, k4=0, k5=25, s7=1, s8=1, p12=55)),
           ("Held Both Ends", dict(k1=55, k2=40, k3=80, k4=88, k5=60, s9=1, s10=1, p12=100)),
           ("Just a Draught", dict(k1=62, k2=25, k3=35, k4=0, k5=40, p12=16))]
NOTES = dict(mark="Approve",
    what="""The picture on a curtain of hanging strips. The wind turns every strip about its own middle, more towards its lower end: it grows narrow, turns over, shows its foil back and comes round again, and light flashes on it as it turns. The strips also swing to the side and lie over each other. Every line keeps its full sharpness: it is only squeezed, turned over and moved sideways.""",
    law=dict(K1="7 to 52 strips across the picture, square law, with a hold", K2="the waves of the wind run at 0.15 to 4.2 radians a second, square law",
             K3="the strips swing by up to 1.1 of their width and 26 units (a picture is 1,920 wide)", K4="under 2 % the back is a darker print of the picture; above it foil, the hue turns once round",
             K5="the flash where a strip stands at 43 degrees to the light", S7="Foil / Negative: the back is coloured foil, or the picture's negative", S8="Alike / Turned: every other strip turns the other way and shows its back first",
             S9="Above / Both Ends: the strips hang from above, or are also held below", S10="Dark / Picture: dark behind the strips, or the still picture at 42 %",
             P12="how far the wind turns them: at 100 % 1.7 turns from top to bottom, and two waves of 0.49 and 0.27 turns on top"),
    engine="""
  picture    two lines in block RAM: one is written while the one before it is read at any place, with straight lines between the pixels. Colour by groups of four pixels.
             The top line of the picture has no line before it and stays black
  strips     while a line is shown, a second pipeline works out one strip after the other for the next line: two waves for the turn and two for the sway by turns through one sine (a folded square)
             and one product, a table with the cosine and one over it, a table with the flash, then the strip's two ends
  painter    writes a strip's number over the pixels between its ends, eight pixels a clock, into a bank of two lines (8 block RAM). Even strips first, then the odd ones over them.
             The emptying of a line and up to 56 strips need 401 clocks at NTSC, 657 to 700 at 1080p
  pixels     the number of the strip on top picks three words (its middle, its place in the picture, squeeze, light, flash, back), also written by the strips' pipeline
  processor  586 of 768 words. A line needs 350 clocks at most, of 858 at NTSC""",
    learned=["Objects that overlap need no comparison at every pixel: paint their numbers into a line bank while the line before is shown, eight pixels a clock, and let every pixel look up the words of the number it finds. The cost does not grow with how many objects there are, only the time does.",
             "The end of a long pipeline can have a second pair of counters that starts when the run gets there; that saved about 250 flip-flops of delay.",
             "What the output's filter needs beside the first and the last pixel must be there too: a pixel counter that goes back to 0 at the right edge mixed a quarter of the left edge into the last column."],
    sketch=["Odd strips always lie over even ones (sketch: which one is in front changes on the way down).", "The rail along the top is left out.", "The light on a strip is the same on both of its sides, less for the flash.",
            "The picture's top line is black."],
    checked="""Six presets beside the sketch's six looks, every control at 0 / 50 / 100 %, six sizes from 1080p to NTSC and PAL and a film strip in numbers; the numbers against the exact simulation of the chip, five whole pictures at five sizes: every pixel the same; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC and two at 1080p (0 differences). Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 7.3 to 7.4 in the picture; averaged over 4 x 4 pixels 5.7 becomes 2.9 to 3.0. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "The strips' edges are sharp and stand against black; the output is smoothed as in all programs of the set."])
WORDS, XBITS, SMALL, SYNC_FF = 768, 6, True, True
SLOT_BITS, ITEM_BITS, ORDER = 6, 7, 2
WRAPS = ("sqv", "sht", "srt", "t1", "t2", "t3", "t4", "f", "strips.w1", "strips.w3")

# a quarter turn: how wide the strip looks (8 bits), and one over it as 1.xxxxxxx x 2^e (up to 4)
TURN = []
for k in range(256):
    c = math.cos((k + .5) / 256 * math.pi / 2)
    v = min(1 / c, 3.99)
    e = int(v >= 2)
    TURN.append((min(255, round(256 * c)) << 8) + (e << 7) + min(127, round((v / 2 ** e - 1) * 128)))
FLASH = [min(255, round(256 * math.cos(k / 2048 * 2 * math.pi) ** 26)) for k in range(255)] + [0]
EDGE = [round(16 * (1 - math.sqrt(1 - ((k + .5) / 32) ** 2))) for k in range(32)]


def pipe(P, b):
    b.mix()
    # the strip on top and its three words
    n = b.strips()
    no, a = n[7], cat(b.lp, n[6, 0])
    xc, hl = P.given("xc", a, 16, [(11, 2, False), (5, 0, False)])
    xi, bk, _ = P.given("xi", a, 16, [(12, 0, True), (1, 0, False), (3, 0, False)])
    e, m, g = P.given("sg", a, 16, [(1, 0, False), (7, 7, False), (8, 7, False)])
    x = b.pixel()
    # where the pixel lies on the strip, in pixels of the picture
    d = P.reg((x - xc).swrap(9), "d")
    o = P.mul(d, cat(P.c(1), m).f_(7), "o", f=3).lim(-512, 511.9)
    o = P.reg(mux(e, o << 1, o).lim(-256, 255.9), "of")
    pl = P.reg(mux(no, x.up(3), xi + o.flip(bk)).lim(-1920, 3839), "pl")
    r = b.fold(pl)
    y = b.sharp(r)
    c = b.groups(r)
    # the back
    bn, bf = P.par("bn", 0, 1), P.par("bf", 0, 1)
    ba = P.reg(bk & ~no, "ba")
    l = P.reg(mux(bn, (~y).u(), y + (y >> 3).q(0) + P.par("lo", 0, 31)), "l")
    y = P.reg(clamp(mux(ba, P.mul(l, P.par("hy", 0, 1.99, 7), "ly", f=0), y), 0, 255), "yb")
    a = P.reg(mux(bf, l, mux(bn, (~c).s_(0), c)), "ca")
    c = P.reg(clamp(mux(ba, P.mul(a, mux(b.odd[0], P.par("hb", -1, .99, 7), P.par("hr", -1, .99, 7)), "lc2", f=0), c), -128, 127), "cb")
    # the light; darker towards the strip's edges
    u = P.reg(clamp(P.mul(o.mag.q(0), P.par("iu", 0, 7.99, 6), "um", f=0), 0, 31), "u")
    ed = P.lut(EDGE, u, "ed", f=6)
    g = P.reg(mux(no, P.par("g0", 0, .99, 7), P.reg(g - P.mul(g, ed, "ge", f=7), "gd")).lim(0, 1.99), "gn")
    y = P.reg(clamp(P.mul(y, g, "yg", f=0) + (P.reg(mux(no, P.c(0), hl), "hn") << 2), 0, 255), "yo")
    c = P.reg(clamp(P.mul(c, g.q(6), "cg", f=0), -128, 127), "co")
    b.out(y, c)


def items(Q, b):
    s, k = b.item, b.slot[1, 0]
    four = lambda *a: mux(k[1], mux(k[0], a[3], a[2]), mux(k[0], a[1], a[0]))
    # four waves by turns: two for the turn (1/4096 turns), two for the sway (1/4 pixels)
    w = Q.reg(four(*[Q.par("w%d" % i, 0, 4095, 0, drop=4) for i in range(4)]), "w")
    ph = Q.reg((w + (Q.mul(Q.lut([28, 197, 18, 49], k, "al"), s, "as").wrap(8) << 4)).wrap(12), "ph")
    sq = Q.sq(ph[9, 0].flip(~ph[10]).f_(10), "s2", f=11)
    am = Q.reg(four(*[Q.par("a%d" % i, 0, 2047) for i in range(1, 5)]), "am")
    z = Q.mul((~sq.wide(11)).f_(11), am, "z", f=0)
    z = Q.reg(cat(Q.c(0), z.wide(11)).s_(0).flip(ph[11]), "zs")
    z = Q.reg(z + z.px(1), "zz")
    # clock 1: the turn (1/2048)
    th = Q.reg((Q.par("a0", 0, 2047, 0, drop=4) + z.f_(1)).wrap(11).q(0), "th")
    s = b.late(True)[1]
    od = Q.par("fl", 0, 1) & s[0]
    bk = th[10] ^ th[9] ^ od
    t = Q.rom(TURN, th[8, 1].flip(th[9]), "tn", w=16)
    cs = t[15, 8].f_(8)
    q = Q.reg((cat(th[10], th[9, 0].flip(od)) - mux(bk, Q.c(1331), Q.c(244))).swrap(11), "dl")
    fs = Q.rom(FLASH, clamp(q.mag, 0, 255), "fh", w=8).f_(8)
    ks = Q.mul(fs, Q.par("k5a", 0, .94, 5), "ks", f=7)
    g = Q.reg(Q.reg(cs.q(7) - (cs >> 2).q(7), "g1") + ks, "g2")
    g = Q.reg((g + Q.c(.3, 7)).lim(0, 1.99), "g3")
    b.give("sg", cat(t[7, 0], g.wide(8)), 1)
    # clock 3: the sway, and the two ends
    pw = Q.par("pw", 0, 511.9, 4)
    xi = Q.reg(Q.mul(pw, s, "xm", f=2).lim(0, 2800) + Q.par("xo", -600, 0, 2), "xi")
    h = Q.mul(pw.f_(5), cs, "h", f=2).px(2)
    xc = Q.reg(xi + z.f_(2), "xs")
    b.give("xi", cat(xi.q(0).swrap(12).wide(12), bk.px(2), Q.c(0), Q.c(0), Q.c(0)), 3)
    b.give("xc", cat(xc.wrap(9), ks[6, 2].px(2)), 3)
    b.strip((xc - h).q(0), (xc + h).q(0), 3)


CPU = make.CPU_HEAD + """
pxq = [480, 480, 320, 180, 180, 180, 180]
iut = [273, 273, 410, 728, 728, 728, 728]
TY = [77, 227, 150, 179, 29, 106, 77]
TR = [124, 21, -107, -124, -21, 107, 124]
TB = [-43, -124, -85, 43, 124, 85, -43]
""" + make.glide("k2", "k3", "k4", "k5", "p12") + "\n" + make.hold("k1") + """
# how many strips, how wide they are (x 16), and what lies outside the picture on the left
n = ((h1 * h1) * 0.17613 + 916) >> 7
q = n << 9
ws = div(pxq[i], q)
pw = ws
xo = 0 - ((ws * 0.75) >> 1)
nit = n + 4
pit = (ws >> 7) + 3
iu = (q * iut[i]) >> 1
# the sway: 1.1 strips and 26 units (1/4 pixels)
sf = (ws * 0.275 + pxq[i] * 0.11667) * g3
# the back
bn = 0
bf = 0
fl = 0
if s8 < 0:
    fl = 1
q = 0
if s10 < 0:
    q = 54
g0 = q
if s7 < 0:
    bn = 1
    hy = 128
    hr = 127
    hb = 127
elif g4 < 640:
    lo = 0
    hy = 68
    hr = 77
    hb = 77
else:
    bf = 1
    lo = 30
    q = g4 * 0.375
    j = q >> 11
    k = j + 1
    f = raw(q << 4)
    if f < 0:
        f = f + -32768
    hy = tint(TY[j], TY[k]) >> 1
    hr = tint(TR[j], TR[k]) >> 1
    hb = tint(TB[j], TB[k]) >> 1
k5a = g5 >> 10
# the wind
t = ((g2 * g2) * 0.13776 + 167) * (fs >> 1)
t1 = t1 - t
t2 = t2 - t * 1.7
t3 = t3 - t * 0.8
t4 = t4 - t * 1.3
pr = 0
y = (lp >> 3) - 17280
dy = lp >> 2
strips(y)
while True:
    """ + make.CPU_PRE + """
    wait()
""" + make.ind(make.CPU_OUT) + """
    y = y + dy
    strips(y)
def strips(y):
    # the line at y: how free the strips are there, then the waves
    global pr
    v = y * 0.948 + 16384
    if s9 < 0:
        h = sin(v)
    else:
        h = min(v * 0.59524, 8191) << 2
        h = ((h * h) * (24575 - (h >> 1))) << 2
    q = g12 * h
    a0 = (q * v) * 1.7
    a1 = q * 0.0616
    a2 = q * 0.0337
    q = sf * h
    a3 = q
    a4 = q * 0.4
    w0 = v * 1.2 + t1
    w1 = ((v * 0.7) << 2) + t2
    w2 = v * 0.9 + t3
    w3 = ((v * 0.55) << 2) + t4
    go = pr
    pr = 1 - pr
def tint(a, b):
    return (b - a) * f + a
""" + cpu38.DIV + cpu38.SIN.replace("25733", "25724")
