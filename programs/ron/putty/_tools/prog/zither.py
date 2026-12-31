"""ZITHER: the picture strung on strings; a hand goes across and plucks them, and so does whatever moves in it"""
import math
from pipe import *
import base38, make, cpu38
TITLE, VERSION = "Zither", "0.1.0"
DESC = "The picture is strung on strings. A hand goes across and plucks them, and so does whatever moves in front of the camera."
CATS = ["Warp", "Material"]
ABOUT = """
The picture strung on upright strings. A hand goes across and plucks one after the other: they swing out to both sides, cross each other and come to rest again.
Whatever moves in the picture plucks the strings it is on. Every line keeps its full sharpness: a string only carries its strip of it sideways.

Engine:
  picture  the line before the one that is drawn, in block RAM, read at any place (every pixel's brightness; colour by groups of four)
  strings  the processor keeps every string's phase and how loud it still is. While a line is shown, a second small pipeline works out one string after the other for the
           next line: three ways of swinging at once, by turns through one sine and one product. A painter writes the string's number over the pixels between its two
           edges, eight pixels a clock, into a line bank (255: no string there); the strings beside the hand come last, so the loudest lie on top
  pixels   the number of the string on top picks two words: its middle, its place in the picture, how loud it is
  gaps     the number of the string that belongs there picks the blurred picture it leaves (Blur)
"""
KNOBS = [("Strings", 62, "18 thick ones to 96 thin ones", None),
         ("Tension", 40, "how fast they swing, and how often the hand comes by", None),
         ("Ring", 55, "how long a string goes on after it was plucked", None),
         ("Glow", 0, "a plucked string lights up: off, then the light's hue", None),
         ("Thickness", 92, "wires with dark between them, or a closed curtain", None)]
SWITCHES = [("Plucked By", "Hand", "Movement", "a hand that goes across, or only what moves in the picture"),
            ("Fan", "Off", "On", "the strings run together towards the bottom, as on a harp"),
            ("Octave", "Off", "Up", "they swing twice as fast, with a still point in the middle"),
            ("Blur", "Off", "On", "a swinging string leaves a blurred picture where it was")]
SLIDER = ("Pluck", 26, "how far the strings swing")
PRESETS = [("Init", {}),
           ("Piano Wire", dict(k1=100, k2=62, k3=80, k4=8, k5=52, p12=52)),
           ("Harp", dict(k1=84, k2=45, k3=60, k5=90, s8=1, p12=40)),
           ("Bass", dict(k1=8, k2=22, k3=85, k4=30, k5=82, s10=1, p12=78)),
           ("Fast Passage", dict(k1=62, k2=46, k3=80, k4=66, k5=62, s9=1, p12=88)),
           ("Barely Touched", dict(k1=45, k2=40, k3=45, k4=58, k5=96, p12=12))]
NOTES = dict(mark="Approve",
    what="""The picture strung on upright strings, each carrying its own narrow strip of it. A hand goes across and comes back, and plucks one string after the other: they swing out to both sides, cross each other and come to rest again. Whatever moves in the picture plucks the strings it is on. Every line keeps its full sharpness: a string only carries its strip of it sideways.""",
    law=dict(K1="18 to 96 strings, with a hold", K2="they swing at 3.2 to 19 radians a second, square law; the hand goes across in 10 to 3 seconds. A string swings a little faster the further right it is",
             K3="a plucked string dies away by a factor e in 0.18 to 2.4 seconds", K4="under 2 % off; above it the light's hue. The louder a string is, the further on round the circle its hue goes, by almost half of it",
             K5="a string is 0.16 to 1.04 of the distance to the next one thick", S7="Hand / Movement: a hand that goes across, or only what moves in the picture (movement plucks in both)",
             S8="Off / On: the strings run together towards the bottom, to about a third of the width", S9="Off / Up: twice as fast, with a still point in the middle", S10="Off / On: a swinging string leaves a blurred picture where it was",
             P12="how far a loud string swings: 2.5 to 400 units to either side (the picture is 1,920 wide), square law. At 0 % they only tremble"),
    engine="""
  picture    two lines in block RAM: one is written while the one before it is read at any place, with straight lines between the pixels. Colour by groups of four pixels.
             The top line of the picture has no line before it and stays black
  strings    the processor keeps the phase and the loudness of up to 96 strings and writes them into a table before the picture starts. While a line is shown, a second pipeline works out one
             string after the other for the next line, five clocks each: three ways of swinging by turns through one sine (a folded square) and one product, where it hangs, its two ends
  painter    writes a string's number over the pixels between its ends, eight pixels a clock, into a bank of two lines (8 block RAM). It starts at the far end on the side the hand goes to and works
             towards the hand, then from the other end towards the hand: so the strings plucked last lie on top. At most 675 of the 858 clocks a line has at NTSC
  pixels     the number of the string on top picks two words (its middle, its place in the picture, how loud it is). In the gaps the string that belongs there gives its blur
  movement   the mean of 16 pixels in every column (64 pixels wide, SD 32) on eight lines, against the one two fields before; the strongest of the eight rows makes the strings of that column louder
  processor  1,000 of 1,024 words. The field part needs at most 12,100 clocks, a line 785 of the 858 at NTSC""",
    learned=["Painting order can stand in for a sort: the loudest strings are the ones the hand has just passed, so painting from both ends towards the hand puts them on top without comparing anything.",
             "A value that is collected line by line and used once a field must hardly fall within the field. With a quarter lost every 32 lines, only the lowest two of the eight measured rows still counted.",
             "The third harmonic comes from the first (3s - 4s^3, worked out at half size so that nothing overflows): 75 clocks a line saved."],
    sketch=["Three ways of swinging (sketch: four).", "A string that is plucked again starts anew (sketch: the new pluck adds to the old).", "The hand always plucks at the same height; on its way back it gives the mirrored shape (sketch: a new height each time).",
            "The winding on the strings is 8 units high (sketch: 5), so that it is the same picture at 720p and SD.", "The blur is the string's middle colour spread over its place, with soft edges, in the string's own light (sketch: a smear of the strip behind it).",
            "Strings that only movement has plucked lie over each other from left to right (sketch: the loudest on top).", "The picture's top line is black."],
    checked="""Six presets beside the sketch's six looks on moving footage in the exact simulation of the chip; every control at 0 / 50 / 100 % and six sizes from 1080p to NTSC and PAL in numbers; the numbers against the chip, four whole pictures at four sizes: every pixel the same; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences). Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 7.1 to 9.7 in the picture; averaged over 4 x 4 pixels 5.7 becomes 2.8 to 3.9. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["Whether movement in front of the camera plucks as readily as it should: the strength is set from film clips.", "The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI."])
WORDS, XBITS, SMALL, SYNC_FF = 1024, 7, True, True
SLOT_BITS, ITEM_BITS, ORDER = 4, 7, 1
WRAPS = ("sqv", "sht", "srt", "sin.p", "up", "ph[x]", "calc.p", "calc.f", "r")
EXTRA_D, EXTRA_B, RAMS = base38.COLS_D, base38.COLS_B, ["r_mv"]

# light on a round string, with a thin bright line on its left (u = -1 .. 1)
SHADE = []
for k in range(64):
    u = ((k + 32) % 64 - 31.5) / 32
    SHADE.append(round(32 * (.34 + .72 * math.sqrt(1 - u * u) + .42 * max(0, 1 - abs(u + .36) * 2.4) ** 2)))
LOUD = [min(15, round(1.6 * (k + .5))) for k in range(16)]


def pipe(P, b):
    b.mix()
    # the string on top; in the gaps: the one that belongs there
    n = b.strips()
    no = eq(n, 255)
    m = P.dda("m", 8, 14, 8, signed=True)
    i = m[20, 14]
    out = m.neg | ge(i, P.par("nn", 0, 127))
    a = P.reg(cat(b.lp, mux(no, i, n[6, 0])), "a")
    xc, hv, _ = P.given("xw", a, 16, [(9, 2, True), (4, 5, False), (3, 0, False)])
    xi, lv, _ = P.given("xv", a, 16, [(11, 0, False), (4, 0, False), (1, 0, False)])
    x = b.pixel()
    # where the pixel lies on the string, in pixels of the picture
    d = P.reg((x - xc).swrap(7), "d")
    o = P.mul(d, P.par("sc", 0, 31.9, 5), "o", f=3).lim(-64, 63.9)
    pl = P.reg(mux(P.reg(no, "n1"), P.c(0), o) + xi, "pl")
    r = b.fold(pl)
    y = b.sharp(r)
    c = b.groups(r)
    # round strings
    u = P.reg(clamp(P.mul(o.q(1), P.par("iu", 0, 15.99, 6), "um", f=0), -32, 31), "u")
    wi = P.reg((P.par("wy", 0, 63, drop=2) + u.wide(6)).wrap(6), "wi")                  # the winding: one turn is 8 units high and goes once across
    e = P.reg(P.lut(SHADE, u.u(), "rd", f=5) - wi[4, 2].flip(wi[5]).f_(5), "rw").lim(0, 1.6)
    e = P.mul(e, P.par("r1", 0, 1.1, 4), "gr", f=6)
    # the blur has soft edges: no brighter than the way to the middle between two strings
    q = m[12, 9].flip(m[13])
    q = P.reg(cat(q[2, 0], P.c(1)) | cat(q[3], q[3], q[3], q[3]), "hw1")
    hz = P.reg(mux(lt(q, hv.f_(0)), q, hv.f_(0)), "hm")
    g = P.reg(mux(P.reg(no, "n2"), P.reg(mux(out, P.c(0), hz), "hz").f_(5), (P.par("r0", 0, .94, 4) + e).lim(0, 1.98)), "g")
    # a plucked string lights up
    od = b.odd[0]
    hu = P.reg((P.par("h0", 0, 255) + cat(lv, P.c(0), P.c(0), P.c(0))).wrap(8), "hu")
    zz = P.reg(cat(hu[6] ^ od, hu[5, 0]).flip(hu[7] ^ (hu[6] & od)) ^ 64, "hz1").s_(7)          # Cr and Cb: the same zigzag a quarter apart
    am = P.mul(P.lut(LOUD, lv, "ld", f=4), P.par("ka", 0, .94, 4), "am", f=5)
    tt = P.mul(zz, am, "tt", f=8)
    ct = P.mul(P.reg(y + cat(lv, P.c(0), P.c(0), P.c(0)), "y3"), tt, "ct", f=0)
    c = P.reg(clamp(c + ct, -128, 127), "c2")
    y = P.reg(clamp(y + am.f_(0), 0, 255), "y2")
    by = P.par("by", 0, 127)
    y = P.reg(clamp(P.mul(y, g, "yg", f=0) + by, 0, 255), "yo")
    c = P.reg(clamp(P.mul(c, g, "cg", f=0) + P.reg(cat(P.c(0), by[6, 2]).s_(0).flip(b.odd[0]), "bc"), -128, 127), "co")
    b.out(y, c)


def items(Q, b):
    k = b.slot[2, 0]
    ng, f1, o1, o2 = Q.par("ng", 0, 127), Q.par("f1", 0, 1), Q.par("o1", 0, 127), Q.par("o2", 0, 127)

    def which(i, nm):
        """painted as number i: the string. From the far end to the hand on the side it goes to, then from the other end to the hand"""
        q = lt(i, ng)
        return Q.reg((i.flip(f1 ^ ~q) + mux(q, o1, o2)).wrap(7).u(), nm)
    # its phase (clock 0) and how loud it is (clock 1)
    w = Q.table("sg", cat(which(b.item, "s"), k[0]), 16, auto=True)
    f = Q.hold(w[15, 4], eq(k, 0), "fh")
    e = Q.hold(w[14, 7].f_(8), eq(k, 1), "eh")
    # clocks 1, 2, 3: once, twice, three times the phase; how far (1/4 pixels) it swings that way at this height
    ph = Q.mul(f, k[1, 0], "ph", f=0).wrap(12).u()
    sq = Q.sq(ph[9, 0].flip(~ph[10]).f_(10), "s2", f=11)
    am = Q.reg(mux(k[2], Q.par("hl", 0, 2047), mux(k[1], mux(k[0], Q.par("a3", -2047, 2047), Q.par("a2", -2047, 2047)), Q.par("a1", -2047, 2047))), "aa")
    ea = Q.mul(am, e, "ea", f=0)
    z = Q.mul((~sq.wide(11)).f_(11), ea, "z", f=0)
    z = Q.reg(z.flip(ph[11]), "zs")
    z = Q.reg(Q.reg(z + z.px(1), "z2") + z.px(2), "z3")
    # clock 4: the blur it leaves
    hv = Q.reg(clamp(ea.f_(5).q(0), 0, 15), "hv")
    # where it hangs: odd clocks with the fan, even ones where it belongs in the picture
    kl, il = b.late()
    t = which(il, "t")
    pr = Q.mul(mux(kl[0], Q.par("pf", 0, 127.9, 8), Q.par("pw", 0, 127.9, 8)), t, "pr", f=2)
    xr = Q.reg((pr + mux(kl[0], Q.par("xf", 0, 4095.9, 2), Q.par("xo", 0, 255.9, 2))).lim(0, 4095.9), "xr")
    xs = Q.reg(xr + z.f_(2), "xs")
    hw = Q.par("hw", 0, 63.9, 2)
    b.strip((xs - hw).q(0), (xs + hw).q(0), 3, ident=t)
    b.give("xw", cat(xs.px(1).wrap(7), hv, Q.c(0), Q.c(0), Q.c(0)), 4, ident=t)
    b.give("xv", cat(xr.q(0).wrap(11), e[7, 4], Q.c(0)), 4, ident=t)


CPU = make.CPU_HEAD + """
w2t = [3840, 3840, 2560, 1440, 1440, 1440, 1440]
ph = [0] * 96
ep = [0] * 96
pu = [0] * 32
""" + make.glide("k5", "p12") + "\n" + make.hold("k1") + """
# how many strings, how far apart they hang (1/256 pixels), how thick they are (1/4 pixels to either side)
n = h1 * 0.0024109 + 18
nn = n
nit = n
n8 = n << 8
w2 = w2t[i]
wp = div(w2, n8)
pw = wp
xo = wp >> 7
ms = div(512, wp)
iu = ms >> 4
q = g5 * 0.44 + 2621
hw0 = (wp * q) >> 6
sc0 = div(64, q)
pit = max((hw0 + 16) >> 4, 4)
# how far they swing (1/4 pixels), three ways at once
a = (g12 * g12) * 0.17188 + g12 * 0.036459 + 43
hk = 0
if s10 < 0:
    hk = a + a
a = (a * w2) << 1
m1 = a * 0.77
m2 = a * 0.52
m3 = a * 0.26
# the hand goes across and comes back: every string it passes starts anew
up = up + (k2 * 0.01172 + 175) * fs
p = raw(up)
j = 0
if p < 0:
    j = -32768
    p = -1 - p
t = min((p * (n8 + 300)) >> 8, n)
if s7 >= 0:
    while hs < t:
        ph[hs] = 0
        ep[hs] = 32767
        hs = hs + 1
    while hs > t:
        hs = hs - 1
        ph[hs] = -32768
        ep[hs] = 32767
# painted towards the hand, the side it has passed last
if j < 0:
    ng = hs
    f1 = 0
    o1 = 0
    o2 = n + hs
else:
    ng = n - hs
    f1 = 1
    o1 = n
    o2 = hs - n
# all strings swing on and grow quiet; what moves in their column makes them louder
w = ((k2 * k2) * 0.5363 + 3558) * (fs >> 1)
if s9 < 0:
    w = w + w
dw = w * 0.00293
w = w * 0.86
q = 9612 - k3 * 0.271
dc = 32767 - q * fs
dq = wp >> 4
if i >= 3:
    dq = dq + dq
j = 0
c = 0
sg_a = 0
while j < n:
    ph[j] = ph[j] + w
    sg_d = ph[j]
    w = w + dw
    q = ep[j] * dc
    k = c >> 10
    e = pu[k]
    if e > q:
        q = q + ((e - q) >> 2)
    ep[j] = q
    sg_d = q
    c = c + dq
    j = j + 1
c = 31
# how round they look; the glow
s0 = g5 * 0.000275
s1 = 17 - s0
h0 = k4 * 0.00664 + 146
q = 0
if k4 >= 640:
    q = (g12 >> 12) + 6
ka = q
# the first line is painted, the second one worked out
y = (lp >> 3) - 17280
dy = lp >> 2
yn = y
r = 8192
pr = 0
calc()
send()
while True:
    """ + make.CPU_PRE + """
    # the numbers of the line that comes next, for the pixels
    d1 = sc0 * r
    d5 = ms * r
    q = n8 >> 1
    d6 = q - ((q * r) << 2) - (d5 >> 5) + 8
    d2 = s0
    d3 = s1
    d4 = 0
    q = abs(y) + -16768
    if q >= 0:
        # the bridges
        d4 = 110 - abs(q + -256) * 0.3
        d2 = 0
        d3 = 0
    calc()
    wait()
""" + make.ind(make.CPU_OUT) + """
    wy = y
    by = d4
    r0 = d2
    r1 = d3
    sc = d1
    m_0 = d6
    m_s = d5
    send()
    # what moved on the line before, in the column that was its turn
    pu[c] = max(pu[c] * 0.97, ext)
    c = c + 1
    if c >= 32:
        c = 0
    y = y + dy
def calc():
    # the numbers of the line after it, for the painter
    global v, r, yn, e1, e2, e3, e4, e5, e6, e7
    p = yn * 0.948 + 16384
    yn = yn + dy
    f = 32767
    if s8 < 0:
        f = 32767 - p * 0.66
    r = (((8192 - f * r) * r) << 2) + r
    if s9 < 0:
        p = p + p
    q = sin(p)
    e1 = (q * m1) * f
    e4 = min(max(abs(q) + -1600, 0) * hk, 1536)
    e2 = (sin(p + p) * m2) * f
    t = (q * q) * q
    q = q + (q >> 1) - t - t
    e3 = (q * m3) * f
    e5 = wp * f
    e6 = w2 - w2 * f + (e5 >> 7)
    e7 = hw0 * f
def send():
    global pr
    a1 = e1
    a2 = e2
    a3 = e3
    hl = e4
    pf = e5
    xf = e6
    hw = e7
    go = pr
    pr = 1 - pr
""" + cpu38.DIV + cpu38.SIN.replace("25733", "25724")
