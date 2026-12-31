"""WRINGER: the picture wrapped round turning columns with flat sides, and wrung like a wet towel"""
import math
from pipe import *
import base38, make, cpu38
TITLE, VERSION = "Wringer", "0.1.0"
DESC = "The picture wrapped round turning columns with flat sides and wrung like a wet towel, between a warm and a cold lamp."
CATS = ["Warp", "Material"]
ABOUT = """
The picture wrapped round upright columns with flat sides, and wrung like a wet towel. The columns turn, and the further up or down, the further they have turned: the
sides run round them like the stripes of a barber's pole. A warm lamp stands on one side, a cold one on the other. Every line keeps its full sharpness: it is only
squeezed, turned over and moved sideways.

Engine:
  picture  the line before the one that is drawn, in block RAM, read at any place (every pixel's brightness; colour by groups of four)
  sides    while a line is shown, a second small pipeline works out one side of a column after the other for the next line: its two corners (two parabolas in place of the
           sine), one over its width, and the light of three lamps, all by turns through one square and one product. A painter writes the side's number over the pixels
           between its corners, eight pixels a clock, into a line bank (255: nothing there). Neighbouring columns reach into each other: a column begins where it comes
           out in front of the one to its left
  pixels   the number of the side on top picks three words: its middle and which way round the picture is on it, how much it is squeezed, its light and its colour
"""
KNOBS = [("Columns", 40, "one thick column to seven thin ones", None),
         ("Turn Speed", 32, "how fast the columns turn", None),
         ("Tight", 45, "wrung evenly from top to bottom, or all of it in the middle", None),
         ("Sides", 50, "two (a flat strip) to six on every column", None),
         ("Lamps", 35, "white light, or a warm lamp on one side and a cold one on the other", None)]
SWITCHES = [("Picture", "In Strips", "On Each", "a column shows its own strip of the picture, or the whole picture on each side"),
            ("Neighbours", "Alike", "Opposed", "every other column turns and is wrung the other way"),
            ("Waist", "Off", "On", "the columns grow thin where they are wrung"),
            ("Surface", "Solid", "See-through", "the back of the column shines through")]
SLIDER = ("Wring", 36, "how far the columns are wrung")
PRESETS = [("Init", {}),
           ("One Big Towel", dict(k1=0, k2=26, k3=100, k4=50, k5=80, s7=1, s9=1, p12=62)),
           ("Barber's Poles", dict(k1=85, k2=40, k3=0, k4=50, k5=100, s8=1, p12=78)),
           ("Foil Strips", dict(k1=60, k2=45, k3=25, k4=0, k5=60, p12=45)),
           ("Wrung Dry", dict(k1=28, k2=30, k3=85, k4=75, k5=70, s8=1, s9=1, p12=100)),
           ("Six Sides", dict(k1=45, k2=38, k3=60, k4=100, k5=55, s10=1, p12=58))]
NOTES = dict(mark="Approve",
    what="""The picture wrapped round upright columns with flat sides, and wrung like a wet towel. The columns turn, and what is further up or down has turned further: the sides run round them like the stripes of a barber's pole, and the picture runs with them. A warm lamp stands on one side, a cold one on the other. Neighbouring columns reach into each other. Every line keeps its full sharpness: it is only squeezed, turned over and moved sideways.""",
    law=dict(K1="one column to seven, with a hold", K2="they turn at 0.05 to 2.6 radians a second, square law", K3="wrung evenly from top to bottom, up to all of it within the middle two fifths of the height",
             K4="two sides (a flat strip) to six, with a hold", K5="white light from the front, slightly from the left, over to a warm lamp on the left and a cold one on the right", S7="In Strips / On Each: a column shows its own strip of the picture, or every side the whole picture",
             S8="Alike / Opposed: every other column turns and is wrung the other way", S9="Off / On: a waist; the columns grow thinner in the middle, by 30 to 68 % with the slider", S10="Solid / See-through: the back of the column shines through, mirrored",
             P12="how far they are wrung from top to bottom: 0 to 5.2 turns, square law; it breathes by 12 %"),
    engine="""
  picture    two lines in block RAM: one is written while the one before it is read at any place, with straight lines between the pixels. Colour by groups of four pixels.
             The top line of the picture has no line before it and stays black
  sides      while a line is shown, a second pipeline works out one side of a column after the other for the next line. Angles are counted in sides, so the first side to be seen is the fraction of
             a number. By turns through one square and one product: its two corners (two parabolas in place of the sine) and the light of three lamps. Then one over its width: the leading one
             brought to the top, a table of 256 steps with the way to the next one
  seam       a column begins where it comes out in front of the one to its left: from how far in front the last corner of the one and the first corner of the other lie, a straight cut
  painter    writes a side's number over the pixels between its corners, eight pixels a clock, into a bank of two lines (8 block RAM). At most 21 sides; 306 to 415 of the 858 clocks a line has at NTSC
  pixels     the number of the side picks three words (middle and mirroring; one over the width; light and colour). Two products: the place on the side (-1 .. 1), the place in the picture.
             See-through: every other pixel reads the mirrored place, the output's filter makes one picture of the two
  processor  681 of 768 words. The field part needs 2,418 clocks, a line 412 at most""",
    learned=["A turning shape needs no true sine as long as both sides of a corner use the same curve: with a parabola the corners always meet, and nobody sees the 6 %.",
             "Count angles in units of what repeats (a side): which side comes first and where it begins are then the whole part and the fraction of one number, and mirroring every other one is its lowest whole bit.",
             "Two shapes that reach into each other: painting order alone gives square steps where the order changes. A straight cut that moves with the depth of the two corners gives the slanted seam.",
             "A second reading of the line store for nothing: read by turns on even and odd pixels, and let the output's [1 2 1] filter mix them half and half."],
    sketch=["The sine is a parabola: a column's sides are up to 6 % wider or narrower than on a true turning shape.", "Where two columns meet is a straight cut worked out from their corners (sketch: every pixel compares the depths).",
            "The lamps tint the picture (sketch: they multiply it), so strong colours of the camera stay visible in the light of the other lamp.", "What shines through is the back's brightness only, and the picture has half its sharpness while See-through is on (sketch: the back in exchanged colours).",
            "Every other side is mirrored all the way round (sketch: with three or five sides two alike meet once).", "Neighbours stand a quarter of a side apart, 15 to 22 degrees (sketch: 20).",
            "The sixth preset is Six Sides (sketch: the test sheet, which switch 11 gives at any time).", "The picture's top line is black."],
    checked="""Six presets beside the sketch's looks, every control at 0 / 50 / 100 %, nine extreme settings and six sizes from 1080p to NTSC and PAL in numbers; the numbers against the exact simulation of the chip, four whole pictures at four sizes: every pixel the same; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences). Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 8.0 to 8.3 in the picture; averaged over 4 x 4 pixels 5.7 becomes 3.1 to 3.2. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues of the two lamps, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "How fine detail in the picture shimmers on sides that are nearly edge-on: they are read without a filter."])
WORDS, XBITS, SMALL, SYNC_FF = 768, 6, True, True
SLOT_BITS, ITEM_BITS, ORDER = 8, 5, 1
WRAPS = ("sqv", "sht", "srt", "pv", "t8", "v", "e1", "calc.v", "sin.p")

# one over 1.xxx, 256 steps and the way to the next one
REC = []
for k in range(256):
    a, z = 4096 / (1 + k / 256), 4096 / (1 + (k + 1) / 256)
    REC.append((min(2047, round(a) - 2048) << 5) + min(31, round(a) - round(z)))
# three sides a column: number -> column (3 bits), side (2 bits)
BY3 = [((k // 3) << 2 | k % 3) & 31 for k in range(32)]
# darker towards the corners, in the outer eighth of a side (sixteenths)
EDGE = [0] * 32 + [max(0, min(7, round(16 * .45 * (1 - (.125 - (k + .5) / 256) / .085)))) for k in range(32)]


def left(x, c, k):
    """k places to the left where c is 1, in the same width"""
    return mux(c, cat(x[x.w - 1 - k, 0], X(x.P, "const", (0,), 0, 0, 0, k)), x)


def pipe(P, b):
    b.mix()
    n = b.strips()
    s, no, col, ln = n[4, 0], P.reg(n[7], "no"), P.reg(n[4, 2], "cn"), P.reg(~eq(n[4, 0], n[4, 0].px(1)) & ~n[7], "ln")
    a = cat(b.lp, s)
    xm, mi, _ = P.given("xw", a, 16, [(13, 1, True), (1, 0, False), (2, 0, False)])
    q, m, _ = P.given("rw", a, 16, [(4, 0, False), (10, 0, False), (2, 0, False)])
    g, t, _ = P.given("gw", a, 16, [(8, 7, False), (6, 5, True), (2, 0, False)])
    x = b.pixel()
    st, odd = P.par("st", 0, 1), b.odd[0]
    # where the pixel lies on the side: -1 .. 1 (the distance from its middle, brought to full scale, by one over the width)
    d = P.reg((x - xm).swrap(12), "d")
    d = cat(d.neg, d.u())
    d = P.reg(left(left(d, q[3], 8), q[2], 4), "d1")
    d = P.reg(left(left(d, q[1], 2), q[0], 1), "d2").s_(12).q(11)
    d = X(P, "ext", (d,), d.lo, d.hi, d.f, d.w + 1, True)
    o = P.mul(d, cat(P.c(1), m).f_(10), "o", f=11)
    bk = st & odd
    of = P.reg(clamp(o, -2, 2 - 2 ** -11).flip(mi ^ bk), "of")
    # that place in the picture
    xi = P.reg(P.mul(P.par("pi", 0, 1920, 2), col, "xc", f=2) + P.par("p0", 0, 960, 2), "xi")
    pl = P.reg((P.mul(of, P.par("hw", 0, 960), "om", f=3) + xi).lim(-1920, 3839.9), "pl")
    r = b.fold(pl)
    y = b.sharp(r)
    c = b.groups(P.reg(mux(bk, r.px(1), r), "rc"))
    # its light, darker towards the corners; the back that shines through: every other pixel (the output's filter makes one picture of the two)
    e = o.mag.u()
    ed = P.lut(EDGE, cat(eq(e[10, 8], 7) | X(P, "any", (e[e.w - 1, 11],), 0, 1), e[7, 3]), "ed", f=4)
    g = P.reg(mux(no, P.c(0), P.reg(g - P.mul(g, ed, "ge", f=7), "gd")), "gn")
    gy = P.reg(g + mux(st & ~odd, (g >> 2).q(7), P.c(0)), "gy").lim(0, 1.99)
    y1 = P.mul(y, gy, "yg", f=0)
    y2 = P.reg(clamp(y1 + P.reg(mux(ln, P.par("eg", 0, 95), P.c(0)), "lh"), 0, 255), "yo")
    tb = P.lut([round((k * .6 if k < 32 else (k - 64) * 1.5) * 2) for k in range(64)], t.u(), "tb", f=6)      # the warm lamp takes 5/8 as much blue away as it gives red, the cold one adds 3/2 of the red it takes
    tt = P.mul(y, P.reg(mux(no, P.c(0), mux(odd, (~tb).s_(6), t)), "tn"), "tt", f=0)
    c = P.reg(clamp(P.mul(c, g.q(6), "cg", f=0) + tt, -128, 127), "co")
    b.out(y2, c)


def items(Q, b):
    k, u2 = b.slot[2, 0], Q.par("u2", 0, 1)

    def side(i):
        """the item -> column (3 bits), side counted from the left (2 bits)"""
        return mux(Q.par("n3", 0, 1) if "n3" not in Q.pars else Q.pars["n3"], X(Q, "tab", (i, tuple(BY3)), 0, 31, 0), cat(i[3, 1], Q.c(0), i[0]))
    s = Q.reg(side(b.item), "s")
    # how far the column has turned (4 units, 12 fraction bits; a side is 1 unit, on columns with two or three sides 2): the fraction is where the first side to be seen begins
    v = Q.reg((Q.par("va", 0, 4 - 2 ** -12, 12, drop=2).flip(Q.par("ot", 0, 1) & s[2]) + cat(s[4, 2], X(Q, "const", (0,), 0, 0, 0, 10)).f_(12)).wrap(2), "v").u()
    j = s[1, 0]
    mirror = Q.reg(mux(u2, v[13], v[12]) ^ j[0], "mi")
    bm = cat(mux(u2, j[0], j[1]), mux(u2, v[12], j[0]), v[11, 0]).f_(12)                 # the side's middle, from the left outline
    qn = Q.par("qn", 1, 1.5, 2)
    t = Q.reg(bm - qn, "t1")                                                              # from the front
    # clocks 0, 1: its corners; 2, 3, 4: from the white, the warm and the cold lamp
    of = mux(k[2], Q.par("o2", 0, 1.99, 7), mux(k[1], mux(k[0], Q.pars.get("o2"), Q.par("o1", 0, .99, 7)), cat(u2, ~u2, *[Q.c(0)] * 6).f_(7)))
    t = Q.reg(t + Q.reg(cat(Q.c(0), of.wide(8)).s_(7).flip(~k[1] & ~k[0]), "of"), "t")
    cr = ~k[2] & ~k[1]
    f, tn = Q.reg(t.mag, "f"), Q.reg(t.neg, "tn")
    e = Q.reg(cat(Q.c(0), f.wide(14)).s_(12).flip(cr).add(mux(cr, qn, Q.c(0)), cr), "e")
    ef = Q.reg(clamp(e.q(7), -1, 1 - 2 ** -7), "ef")                                                              # how far in front of the outline the corner lies
    e = Q.reg(clamp(e.mag, 0, 2 - 2 ** -12), "em").u()
    q2 = Q.reg((Q.sq(e[12, 3].f_(9), "s2", f=13) + (Q.mul(e[12, 3].f_(9), e[2, 1].f_(11), "hl", f=14) << 1)).q(11), "q2").lim(0, 3.9999)
    lamp = lambda n: mux(k[2], Q.par(n + "3", 0, 1.99, 7), mux(k[0], Q.par(n + "2", 0, 1.99, 7), Q.par(n + "1", 0, 1.99, 7)))
    z = lambda x: cat(x, *[Q.c(0)] * 4).f_(1)
    am = Q.reg(mux(cr, Q.par("ra", 0, 2047.9, 1), z(lamp("a"))), "am")
    cc = Q.reg(mux(cr, Q.par("rr", 0, 2047.9, 1), z(lamp("c"))), "cc")
    r = Q.reg(cc - Q.mul(q2, am, "zz", f=1), "r")
    x = Q.reg(r.flip(tn.px(0)), "xk").lim(-4096, 4095.9)
    # clock 1: both corners are there. Its ends, its middle, one over its width
    kl, il = b.late()
    s = Q.reg(side(il), "sl")
    cx = (Q.mul(Q.par("pw", 0, 1920, 2), cat(s[4, 2], Q.c(1)), "cx", f=2) >> 1).q(1)
    w, m2 = Q.reg(x - x.px(1), "w"), Q.reg(x + x.px(1), "m2")
    x0, x1 = Q.reg((cx + x.px(1)).q(0).lim(-4096, 4095), "x0"), Q.reg((cx + x).q(0).lim(-4096, 4095), "x1")
    # the column to the left: both corners of its last side to be seen, and how far in front the last corner lies. From there: where the two columns meet
    one, wn = Q.reg(eq(kl, 1), "one"), Q.reg(w.neg, "wn")
    last = one & ~wn
    xl, xa, el = Q.hold(x1, last, "xl"), Q.hold(x0, last, "xa"), Q.hold(ef, last, "el")
    ed = Q.reg(clamp(Q.reg(el.px(1) - ef.px(1), "ed"), -1, 1 - 2 ** -7), "ec")
    xb = Q.reg(Q.reg((cx - (Q.pars["pw"] >> 1).q(1)).q(0), "xq") + Q.mul(Q.par("kx", 0, 1023), ed, "sk", f=0), "xb").lim(-2048, 3071)
    low = lambda a, z: mux(lt(a, z), a, z)
    # (a side seen nearly from its edge is in front with its near corner)
    xb = Q.reg(mux(el.px(1).neg & lt(xb, xa.px(1)), xa.px(1), xb), "xv")
    le = Q.reg(low(xl.px(1), xb), "lm")
    le = Q.reg(mux(Q.reg(ef.px(1).neg, "en") & lt(x1, le), x1, le), "ln")
    le = Q.hold(mux(eq(s[4, 2], 0), Q.c(-2048), le), one & eq(s[1, 0], 0), "le")
    xs = Q.reg(mux(lt(x0, le), le, x0), "xs")
    hid = wn | ge(xs, x1)
    b.strip(xs, cat(x1.wide(13).u()[12] | hid, x1.wide(13).u()[11, 0]).s_(0), one, ident=s)
    xm = Q.reg((cx.up(2) + (m2 >> 1)).q(1).swrap(12).wide(13), "xm").u()
    b.give("xw", cat(xm, mirror, Q.c(0), Q.c(0)), one, ident=s)
    a, sh = w.lim(0, 4095.9).wide(13).u()[12, 0], []
    for i, p in enumerate((8, 4, 2, 1)):                                                  # the leading one to the top
        c = eq(a[12, 13 - p], 0)
        a = left(a, c, p)
        sh.append(c)
        if i & 1:
            a = Q.reg(a, "nx%d" % i)
            sh[-2:] = [Q.reg(cat(*sh[-2:]), "ns%d" % i)]
    rt = Q.rom(REC, a[11, 4], "rt", w=16)
    m = Q.reg((rt[15, 5] - (Q.mul(rt[4, 0], a[3, 1], "ri", f=0) >> 3).q(0)).lim(0, 2047), "m")
    b.give("rw", cat(*sh, m.wide(11).u()[10, 1], Q.c(0), Q.c(0)), one, ident=s)
    # clock 4: the light. The warm lamp adds red and takes blue away, the cold one the other way round
    l = Q.reg(clamp(r.f_(11).q(7), 0, 2 - 2 ** -7), "l")
    sm, df = Q.reg(l + l.px(1), "sm"), Q.reg(l.px(1) - l, "df")
    g = Q.reg(clamp(Q.reg(sm + (sm >> 1).q(7), "g1") + Q.reg(l.px(2) + Q.par("g0", 0, .49, 7), "g2"), 0, 2 - 2 ** -7), "g")
    kl, il = b.late(True)
    b.give("gw", cat(g.wide(8), clamp(df.q(5), -1, 1 - 2 ** -5).wide(6).u(), Q.c(0), Q.c(0)), eq(kl, 4), ident=side(il))


CPU = make.CPU_HEAD + """
w2t = [3840, 3840, 2560, 1440, 1440, 1440, 1440]
# for two to six sides: a full turn in units, one over (a quarter of that) squared, the widest side in widths of the column
nst = [4, 6, 4, 5, 6]
c4t = [32767, 14563, 32767, 20971, 14563]
fwt = [32767, 29131, 24576, 20972, 18219]
kxt = [32767, 7430, 6431, 3744, 2474]
""" + make.glide("k2", "k3", "k5", "p12") + "\n" + make.hold("k1") + "\n" + make.hold("k4") + """
# how many columns with how many sides
n = ((h1 * 0.2187) >> 10) + 1
j = (h4 * 0.156) >> 10
nu = nst[j]
c4 = c4t[j]
fw = fwt[j]
kq = kxt[j]
u2 = 0
n3 = 0
q = n + n
if j < 2:
    u2 = 1
if j >= 3:
    n3 = 1
    q = q + n
nit = q
qn = nu
o1 = nu * 11.2
o2 = nu * 21.4
# how wide a column is (1/16 pixels), and twice as far as its corners reach (1/8 pixels)
w2 = w2t[i]
wp = div(w2, n << 12)
pw = wp >> 2
pi = wp >> 2
p0 = wp >> 3
hw = wp >> 5
if s7 < 0:
    pi = 0
    p0 = w2
    hw = w2 >> 2
q = 18514
if n < 3:
    q = 20890
if n < 2:
    q = 23265
r8 = wp * q
pit = min(max(((r8 * fw) >> 6) + 1, 5), 255)
wa = 0
if s9 < 0:
    wa = g12 * 0.38 + 9830
iw = g3 * 0.275 + 10650
q = 0
if s8 < 0:
    q = 1
ot = q
q = 0
if s10 < 0:
    q = 1
st = q
# the lamps
q = 32767 - g5
c1 = (q * 0.95) >> 8
a1 = ((q * 0.57) * c4) >> 7
g0 = (q * 0.12 + 3277) >> 8
c2 = (g5 * 0.58) >> 8
a2 = ((g5 * 0.348) * c4) >> 7
c3 = g5 >> 9
a3 = ((g5 * 0.3) * c4) >> 7
eg = (g5 >> 9) + 25
# how far they are wrung, and how fast they turn
b = nu << 12
t8 = t8 + fs * 0.01358
a = ((g12 * g12) * b) * 0.65
a = (a * sin(t8)) * 0.12 + a
a8 = min(a, 2047) << 3
pv = pv - (((g2 * g2) * b) * 0.0865 + b * 0.0017) * fs
pr = 0
y = (lp >> 3) - 17280
dy = lp >> 2
yn = y
calc()
send()
while True:
    """ + make.CPU_PRE + """
    calc()
    wait()
""" + make.ind(make.CPU_OUT) + """
    send()
    y = y + dy
def calc():
    # how far the columns have turned at the line yn, and how thick they are there
    global yn, e1, e2, e3, e4
    d = yn * 0.945
    yn = yn + dy
    z = min(max(d * 0.625, -4060), 4060) << 3
    t = z * z
    z = ((z - t * z) >> 1) + z
    d = d + d
    q = (z - d) * g3 + d
    if a < 2048:
        v = (q * a8) << 1
    else:
        v = (q * a) << 4
    e1 = v + pv
    r = r8
    if s9 < 0:
        t = min(abs(d) * iw, 8191) << 2
        t = 32767 - t * t
        r = r - (r * wa) * (t * t)
    e2 = r >> 3
    e3 = (r * c4) >> 3
    e4 = min((r * kq) >> 2, 1023)
def send():
    global pr
    va = e1
    rr = e2
    ra = e3
    kx = e4
    go = pr
    pr = 1 - pr
""" + cpu38.DIV + cpu38.SIN.replace("25733", "25724")
