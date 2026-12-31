"""WHIPLASH: somebody cracks the picture like a whip"""
from pipe import *
import base38, make, cpu38
TITLE, VERSION = "Whiplash", "0.1.1"
DESC = "Somebody cracks the picture like a whip: the wave runs down it line by line, swings and dies away."
CATS = ["Warp", "Glitch"]
ABOUT = """
The picture cracked like a whip. The hand at its top jerks to one side, again and again, and the bend runs down the picture as a wave that swings and dies
away. Every line keeps its full sharpness; it is only moved sideways.

Engine:
  picture  the line before the one that is drawn, in block RAM, read at any place (every pixel's brightness; colour and a softer brightness by groups of four)
  whip     the hand is a spring that gets a blow: two numbers turned and damped 30 times a second. Its last 128 places are kept in the processor's memory. A line
           lies where the hand was a moment ago: the further down, the longer ago. Smooth curves (quadratic B-splines) between the samples
  split    red travels a little slower than the rest; blue is read as far to the other side
"""
KNOBS = [("Tempo", 58, "how often it is cracked", None),
         ("Wave Speed", 56, "a slow wave that winds down the picture, or a stiff one that is through in a moment", None),
         ("Ringing", 50, "one soft swing, or a fast one that goes on and on", None),
         ("Colour Split", 45, "red and blue run down slower and faster than the rest", None),
         ("Loose End", 30, "held alike everywhere, or loose at the far end", None)]
SWITCHES = [("Hand", "Above", "Below", "where the hand is"),
            ("Bands", "One Strip", "Crosswise", "every other band of the picture swings the other way"),
            ("Follow", "Cracks Only", "Movement", "whatever moves in the picture shakes the hand"),
            ("Shiver", "Off", "On", "small ripples run down all the time")]
SLIDER = ("Crack", 52, "how hard it is cracked")
PRESETS = [("Init", {}),
           ("Bullwhip", dict(k1=52, k2=66, k3=22, k4=70, k5=100, p12=88)),
           ("Torn Apart", dict(k1=62, k2=60, k3=45, k4=0, k5=10, s8=1, p12=62)),
           ("Jelly", dict(k1=40, k2=62, k3=72, k4=45, k5=0, s10=1, p12=66)),
           ("From Below", dict(k1=48, k2=74, k3=42, k4=85, k5=45, s7=1, p12=96)),
           ("Loose Film", dict(k1=30, k2=35, k3=70, k4=25, k5=50, s10=1, p12=14))]
NOTES = dict(mark="Approve",
    history="v0.1.1 (the same day): the last pixel column took a quarter of the left edge's brightness and colour, because the pixel counter went back to 0 too early. Nothing else changed.",
    what="""The picture cracked like a whip. The hand at its top jerks to one side, again and again, and the bend runs down the picture as a wave that swings and dies away. Red and blue run down at speeds of their own, the bend catches the light, and every other band of the picture can swing the other way. Every line keeps its full sharpness: it is only moved sideways.""",
    law=dict(K1="0.24 to 2.2 cracks a second, square law; each one to a side and with a strength (62 to 100 %) of its own", K2="the wave runs down at 0.42 to 3.2 picture heights a second, square law",
             K3="1.3 to 4.8 swings a second; the swing dies away with a time of 0.19 to 0.9 s", K4="red runs up to 16 % slower than the rest, blue is read as far to the other side",
             K5="from the same swing everywhere to 30 % at the hand and 180 % at the far end", S7="Above / Below: the hand holds the top or the bottom", S8="One Strip / Crosswise: bands of 20 units, every other one the other way, a shadow along their upper edges",
             S9="Cracks Only / Movement: how much moves in the picture shakes the hand at 2.7 swings a second", S10="Off / On: the hand trembles all the time (2.3 and 4.1 times a second)",
             P12="3 to 833 units (a picture is 1,920 wide), held back softly where the wave is too short for it"),
    engine="""
  picture    two lines in block RAM: one is written while the one before it is read at any place, with straight lines between the pixels. Colour and a softer brightness by groups of four pixels.
             The top line of the picture has no line before it and stays black
  whip       the hand is a spring: two numbers turned and damped 30 times a second, a blow for every crack. Its last 128 places are kept in the processor's memory. A line lies where the hand was
             a moment ago, the further down the longer ago; between the samples runs a smooth curve (quadratic B-spline), whose slope also gives the light on the bend
  split      red (even pixels) and blue (odd ones) are read at places of their own from the softer brightness
  movement   means of 16 pixels in 30 places on 8 lines against those of two fields before (one block RAM)
  processor  956 of 1,024 words. A line needs 510 clocks, 562 at most, of 858 at NTSC""",
    learned=["A wave that runs down the picture needs no wave equation: it is the history of the hand, read at an age that grows with the distance. The knob for the speed only changes how fast the lines go back in time.",
             "The first version kept the history at 60 samples a second and worked out red, green and blue each on its own: 1,546 words. Half as many samples with a smoother curve and a mirrored blue brought it to 956."],
    sketch=["Blue is read as far to one side as red lies to the other (sketch: a wave of its own, faster than the rest).", "The shiver travels at the speed of the whip (sketch: at slow speeds of its own).",
            "The limit for short waves is a softer curve: a little less swing in the middle of the slider, up to 30 % more at its end.", "The bands have a shadow along their upper edge only.", "The picture's top line is black."],
    checked="""Six presets beside the sketch's six looks in the exact simulation; every control at 0 / 50 / 100 % and six sizes from 1080p to NTSC and PAL in numbers; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC and two at 1080p (0 differences); the syncs clock by clock. Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 10.4 to 10.7 in the picture; averaged over 4 x 4 pixels 5.7 becomes 4.1 to 4.3. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period. Not checked: how strongly a real camera's movement shakes the hand (S9).""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "Colour Split at high settings makes many hard colour edges in motion."])
WORDS, XBITS, SMALL, EXTV = 1024, 7, True, 2000
WRAPS = ("sqv", "rn", "rm", "pa1", "pa2", "sht", "srt")


def pipe(P, b):
    b.mix()
    sd = P.ext("s_sdv", 0, 1)
    u = P.dda("u", 13, 3, 3, signed=True)
    y = b.sharp(b.fold(u, "fu"))
    # red (even pixels) and blue (odd ones) at places of their own
    x = b.pixel()
    o = P.reg(mux(b.odd[0], P.par("pb", -2047, 2047, 2), P.par("pr", -2047, 2047, 2)), "po")
    c, yc = b.groups(b.fold(P.reg(x + o, "ua").lim(-1920, 3839).up(3), "fa"), True, True)
    e = P.reg(yc - y, "ce")
    e = P.mul(e, P.par("kf", 0, .94, 4), "cm", f=0)
    c = P.reg(clamp(c + e, -128, 127), "cs")
    y = P.reg(clamp(y + (P.reg(e + e.px(1), "cl") >> 2).q(0), 0, 255), "yc")            # (red and blue take their share of the brightness along)
    # beyond the ends of the strip it is darker
    ov = P.reg(mux(u.neg, (~u).u().f_(3).q(0), P.c(0)), "o0")
    dn = b.fd.neg
    ov = P.reg(mux(dn, (~b.fd).u().f_(3).q(0), ov), "o1")
    ov = P.reg(clamp(mux(sd, ov.up(1).f_(0), ov), 0, 63)[5, 1], "o2")
    g = P.reg(P.par("g", 0, 1.99, 7) - P.mul(ov, P.par("gk", 0, 3.9, 3), "og", f=0, rows=3).f_(7), "gg").lim(0, 1.99)
    y = P.reg(clamp(P.mul(y, g, "yg", f=0) + P.par("hl", 0, 63), 0, 255), "yo")
    c = P.reg(clamp(P.mul(c, g.q(6), "cg", f=0), -128, 127), "co")
    b.out(y, c)


EXTRA_D, EXTRA_B, RAMS = base38.MOVE_D, base38.MOVE_B, ["r_mv"]
CPU = make.CPU_HEAD + """
hist = [0] * 128
pxt = [32767, 32767, 21845, 12288, 12288, 12288, 12288]
px = pxt[i]
""" + make.glide("k1", "k2", "k3", "k4", "k5", "p12", k=2) + """
# the hand: a spring. How far it turns in 1/30 s (32768: half a turn), what is left of it after that
an = g3 * 0.23343 + 2782
q = g3 * 0.1231 + 27554
sn = sin(an) * q
cn = sin(16384 - an) * q
ka = 5120 - g3 * 0.02812
ci = (g1 * g1) * 0.06534 + 262
mv = 0
if s9 < 0:
    mv = min(ext, 3277)
ts = ts + (fs >> 1)
while ts >= 10240:
    ts = ts - 10240
    p = sa * cn + sb * sn
    sb = sb * cn - sa * sn
    sa = p
    rp = rp + ci
    if rp >= 16384:
        rp = rp + -32768
        rn = raw(rn + 25173)
        z = (abs(rn) * 0.38 + 20316) * ka
        if rn < 0:
            z = 0 - z
        sb = sb + z
    rm = raw(rm + 5910)
    z = sin(rm) * mv + sa
    if s10 < 0:
        # the hand trembles
        ph1 = raw(ph1 + 5024)
        ph2 = raw(ph2 + 8956)
        z = sin(ph1) * 0.022 + z
        z = sin(ph2) * 0.01 + z
    hp = hp + 1
    hist[hp] = z
# the wave: its speed (32768: 3.2 heights a second), samples a line (x 32768)
c = (g2 * g2) * 0.86875 + 4301
d1 = div(lp * 2.2227, c)
d0 = (d1 * g4) * 0.1905 + d1
tl = div(2400, c)
tf = ts * 3.2
if s7 < 0:
    dr = 1
    w0 = below((tl * g4) * 0.1905 + tl)
    i0 = j
    w1 = below(tl)
    i1 = j
else:
    dr = 0 - 1
    i0 = hp
    i1 = hp
    w0 = 0 - tf
    w1 = w0
w0 = w0 + (d0 >> 1)
w1 = w1 + (d1 >> 1)
# how far it swings (x 16): hardly more than the length of its wave allows; then in pixels x 32
q = ((g12 * 0.30274 + 3360) * g12 + 48) >> 1
p = div(c * 0.20543, g3 * 0.6875 + 8192)
am = (div(q, q + (p >> 1)) * p) * 1.3
kg = (am * tl) * 1.8207                # (and the light on the bend: the slope of the strip)
am = (am * px) << 1
lim = px * 0.23193
lin = 0 - lim
k5a = g5 * 0.75
k5b = 16384 - g5 * 0.35
bl = lp >> 1
sg = 1
y = (lp >> 3) - 17280
dy = lp >> 2
while True:
    v = y * 0.94815 + 16383
    if dr >= 0:
        v = 32767 - v
    v = (v * v) * k5a + k5b
    e = 128
    if s8 < 0:
        # bands of 20 units, every other one the other way; a shadow along their upper edges
        if sg < 0:
            v = 0 - v
        if bl < 256:
            e = 72
        bl = bl + lp
        if bl >= 2560:
            bl = bl - 2560
            sg = 0 - sg
    a = v * am
    s0 = whip(i0, w0)
    s1 = whip(i1, w1)
    w0 = w0 + d0
    if w0 >= 0:
        w0 = w0 + -32768
        i0 = i0 + dr
    w1 = w1 + d1
    if w1 >= 0:
        w1 = w1 + -32768
        i1 = i1 + dr
    q = ((z + z) * v) * kg
    h = abs(abs(q) - 38)
    h = max(44 - h - h - h, 0)
    q = max(min(0 - q, 58), -54) + e
    p = q * 0.1161
    f = min(abs(s1 - s0) * 0.55, 11)
    """ + make.CPU_PRE + """
    wait()
""" + make.ind(make.CPU_OUT) + """
    u_0 = -16 - s1 - s1
    u_s = 8
    pr = 0 - s0
    pb = (s0 - s1) - s1
    g = q
    gk = p
    hl = h
    kf = f
    y = y + dy
def whip(i, w):
    # where the strip is at sample i and w (-32768 .. 0) after it; z: half its slope
    global z
    p = hist[i]
    i = i + dr
    q = hist[i]
    i = i + dr
    r = hist[i]
    f = r - q
    z = (p - q + f) * w + f
    return max(min(((z + f) * w + q + r) * a, lim), lin)
def below(t):
    # t samples (x 256) before the newest one -> sample j, w after it
    global j
    k = t >> 8
    j = hp - 3 - k
    w = tf - ((t - (k << 8)) << 7)
    if w >= 0:
        w = w + -32768
        j = j + 1
    return w
""" + cpu38.DIV + cpu38.SIN.replace("25733", "25724")
