"""COMPOUND: the eye of a fly"""
import math
from pipe import *
import make, cpu38
TITLE, VERSION = "Compound", "0.1.0"
DESC = "The eye of a fly. Each lens takes in more and more, until every one of them holds the whole picture."
CATS = ["Warp", "Pattern", "Mirror"]
ABOUT = """
The picture through the eye of a fly: rows of lenses, from four to twenty-two of them down the screen. Each lens shows its own piece of the picture, and the
further the slider goes the more every one takes in, until each holds the whole picture. A wave of zooming runs over the eye all the time.

Engine:
  picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
  lenses   a counter along the line gives the place inside a lens and the lens's number. Two rows of lenses mesh; the nearer middle wins. The lens's
           magnification comes from a table over the wave's phase and the lens's class, written by the processor
  glass    a bent profile (1 + k r r), light from above, beetle colours from a second table, a rim and a small bright spot
"""
KNOBS = [("Lenses", 38, "from four rows of big lenses to twenty-two rows of small ones", None),
         ("Wave", 35, "how much the wave of zooming that runs over the eye changes the lenses", None),
         ("Lens Curve", 40, "flat glass to fisheyes", None),
         ("Beetle Colours", 30, "the shimmer of a beetle's back", None),
         ("Rims", 45, "how thick the rims are, how round the light makes the lenses, how bright their spot is", None)]
SWITCHES = [("Lens Shape", "Six-Sided", "Square", "a honeycomb, or a wall of squares"),
            ("Picture", "Upright", "Upside Down", "as real lenses show it: upside down"),
            ("Strengths", "All Alike", "Three", "every lens is one of three strengths, thrown together"),
            ("Rim", "Black", "Silver", "dark rims or a silver net")]
SLIDER = ("Zoom Out", 60, "from a picture that only shows the rims of the lenses to the whole picture in every lens")
PRESETS = [("Init", {}),
           ("Beetle", dict(k1=50, k2=40, k3=70, k4=100, k5=60, p12=78)),
           ("Whole Picture", dict(k1=22, k2=20, k3=30, k4=0, k5=40, p12=100)),
           ("Television Wall", dict(k1=45, k2=60, k3=25, k4=0, k5=20, s7=1, s9=1, p12=92)),
           ("Silver Net", dict(k1=70, k2=50, k3=60, k4=45, k5=70, s10=1, p12=88)),
           ("First Facets", dict(k1=30, k2=30, k3=80, k4=20, k5=35, p12=14))]
NOTES = dict(mark="Approve",
    what="""The picture through the eye of a fly: rows of six-sided (or square) lenses. At the bottom of the slider each lens shows its own small piece of the picture, so the picture still holds together; pushed up, every lens takes in more and more, until each holds the whole picture. A wave of zooming runs over the eye all the time, and the glass has a beetle's colours, a rim and a small bright spot.""",
    law=dict(K1="4 to 22 lenses down the screen, square law; it grows smoothly", K2="how much the wave (about one wave from the middle to the side, 0.12 to 3.8 rad/s) adds to or takes from each lens's zoom",
             K3="how much more a lens takes in towards its rim: 1 + k r r, k up to 1.9", K4="a rainbow over the eye and inside each lens, turning slowly; it also lifts the blacks a little",
             K5="the rim's width, the roundness of the light and the bright spot", S7="Six-Sided / Square", S8="Upright / Upside Down", S9="All Alike / Three: each lens is one of three strengths", S10="Black / Silver rims",
             P12="a lens takes in its own piece of the picture at 0 and 1500 units (more than the picture's height) at 100 %, with a power of 2.3; the lenses' middles draw together to a quarter"),
    engine="""
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  lenses     one counter along the line in lens widths. Two rows of lenses mesh; the nearer middle wins (six-sided cells from two compares). Place in the lens times its magnification times
             the bent glass (1 + k r r), added to the lens's own place in the picture
  wave       the distance squared from the wave's middle by a running sum along the line; every lens keeps the value it had at its left edge
  tables     magnification over wave phase and lens class, light and tint of the beetle colours over their phase: both in block RAM, written by the processor, one entry of each a line
  glass      the place in the lens once more, from a second counter that starts later, so it need not be carried along beside the picture
  processor  749 of 768 words. A line 810 clocks on average, 860 at most, of 858 at NTSC; it catches up""",
    learned=["A value needed again thirty stages later is cheaper from a second counter started later than carried in flip-flops (about 250 cells here).",
             "Tables that the processor writes one entry a line follow the controls within a quarter of a second and cost nothing at the pixel.",
             "In the processor a shift right is a rounded product: a negative number can come out one off. Never address a table with it.",
             "The rim is drawn as paint under the lens's light, not as light of its own: one multiply for both.",
             "The first build hung in the router, three seeds of 300 s each on HD Analog: squares of the lens place put one wire on both inputs of an adder (four times). The compiler now makes squares from half the rows and never lets that happen; it also saved 120 cells."],
    sketch=["The picture comes from a store of 128 x 128 points (sketch: 160 x 90).",
            "At the bottom of the slider the sketch faded to the live picture. Here 0 % shows the stored picture cut into facets, each a little out of place.",
            "The lenses' own places in the picture follow the slider alone (sketch: also the wave and the three strengths).",
            "Rings of the zooming wave get closer outwards, because the wave runs over the distance squared.",
            "The three strengths come from a fixed pattern of thirty-two lenses.",
            "Rims have a hard edge with one step between; the bright spot is an oval."],
    seed="SD Standalone took 415 s: its first seed ran into the 300 s limit (the known stall of the core's own sync generator) and the stock fallback finished on the next one. It is not a property of this program.",
    checked="""Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences); no overflow in any preset. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period. Not checked: flicker from camera noise (the same store adds none in latex and globule), a full-size 1080p picture by eye.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "Whether twenty-two rows of lenses with the slider up shimmer: each lens is then about 48 lines high and holds a whole picture."])

WORDS, SYNC_FF, SMALL = 768, True, True
WRAPS = ("sqv", "tw", "tci", "tm1", "tm2", "jj", "wo", "co2")


def pipe(P, b):
    b.mix()
    f = lambda n, lo, hi, k: P.par(n, lo, hi, k)
    sq, up, silver, sd = f("square", 0, 1, 0), P.ext("s_ups", 0, 1), P.ext("s_silver", 0, 1), P.ext("s_sdv", 0, 1)
    tz, pa, pb = f("th", -1, 1, 10), P.par("pa", -.875, .875, 9, drop=1), P.par("pb", -.875, .875, 9, drop=1)

    def lens(z):
        """where in which lens: rows a (middles at whole numbers) and b (at halves) mesh, the nearer middle wins"""
        fr, fl = z.u()[18, 9], z.u()[24, 19]
        isb = P.reg(~lt(fr[8, 0].flip(fr[9]).f_(10), tz), "isb")
        fr1 = P.reg(fr, "fr")
        return fr, fr1, fl, isb, P.reg(cat(fr1[9] ^ isb, fr1[8, 1]).s_(9), "px").lim(-.5, .499), P.reg(mux(isb, pb, pa), "py").lim(-.62, .62)
    lx = P.dda("lx", 6, 19, 9, signed=True, still=True)
    fr, fr1, fl, isb, px, py = lens(lx)
    fl1 = P.reg(fl, "fl")
    i2 = P.reg(cat((fl1 + (fr1[9] & ~isb)).wrap(6).u(), isb).s_(1), "i2")  # the lens's middle in lens widths
    cy = P.reg(mux(isb, P.par("cb", -63.9, 63.9, 3, drop=5), P.par("ca", -63.9, 63.9, 3, drop=5)), "cy")
    rn = P.reg(mux(isb, f("rb", 0, 31, 0), f("ra", 0, 31, 0)), "rn")
    cx = P.mul(i2, f("lh", 0, 15.99, 5), "cx", f=3).lim(-80, 80)            # and in points of the store
    # the wave: distance squared from its middle, 1.1 waves in 1100 units; every lens keeps what it had at the lens's left edge
    P.par("wd", -8191, 8191, 0)

    def emit(t, q):
        return ["signal %s_d : unsigned(13 downto 0) := (others => '0');" % q], ["if p_ax(%d) = '1' then" % t, "    %s <= %s + f_sx(%s_d, 20);" % (q, q, q),
                "    if s_sd = '1' then %s_d <= %s_d + 8; elsif s_md = '1' then %s_d <= %s_d + 4; else %s_d <= %s_d + 2; end if;" % ((q,) * 6),
                "else", "    %s <= (others => '0');" % q, "    %s_d <= p_wd;" % q, "end if;"], []
    wq = P.gen("wq", 0, (1 << 20) - 1, 0, emit, 20)[19, 11]
    ha = P.hold(wq, fr[9] & ~fr.px(1)[9], "ha")
    hb = P.hold(wq, ~fr[9] & fr.px(1)[9], "hb")
    ph = P.reg((mux(isb, hb, ha) + mux(isb, f("tb", 0, 511, 0), f("ta", 0, 511, 0))).wrap(9), "wp")
    cl = P.lut([0, 1, 2, 2, 1, 0, 1, 2, 0, 2, 1, 0, 0, 1, 2, 1, 2, 0, 0, 2, 1, 1, 0, 2, 1, 0, 2, 0, 2, 1, 0, 1], (i2.u()[4, 0] ^ rn), "cls")
    w = P.table("mt", cat(cl, ph[7, 2].flip(ph[8] ^ cl[0])), 13).f_(5).lim(0, 144)                                     # how much of the picture a lens is wide
    # the glass bends more towards its edge: 1 + k r r
    ax, ay = P.reg(px.mag, "ax").q(8), P.reg(py.mag, "ay").q(8)
    r2 = P.reg((P.mul(ax, ax, "xx", f=8) + P.mul(ay, ay, "yy", f=8)).lim(0, .5), "r2")
    bn = P.reg(P.mul(f("kb", 0, 7.7, 4), r2, "kr", f=5) + 1, "bn").lim(1, 4.8)
    wb = P.mul(w, bn, "wb", f=3).lim(0, 600)
    # the place in the picture
    qx, qy = P.mul(px, wb, "qx", f=4), P.mul(py, wb, "qy", f=4)
    u = P.reg(cx.add(qx.flip(up), up) + 63.5, "u1").swrap(9).q(4)
    v = P.reg(cy.add(qy.flip(up), up), "v0").swrap(9)
    v1 = P.reg(v + mux(sd, (v >> 2).q(5), (v >> 1).q(5)), "v1")
    v = P.reg(v1 + mux(sd, (v >> 4).q(5), (v >> 2).q(5)) + 63.5, "v2").swrap(9).q(4)
    y, k = b.copy(u, v)
    # what lies on the glass: the same place once more, from a counter that starts later
    *_, px, py = lens(P.again(lx))
    # beetle colours: a table over the phase; light and by turns the two colours

    def emit2(t, q):
        return [], ["if p_ax(%d) = '0' then %s <= (others => '0'); elsif s_sd = '1' then %s <= %s + 20; elsif s_md = '1' then %s <= %s + 15; else %s <= %s + 10; end if;" % ((t,) + (q,) * 7)], []
    xi = P.gen("xi", 0, (1 << 14) - 1, 14, emit2, 14)
    it = P.reg(xi.q(9) + (px >> 1).q(9), "irx")
    iu = P.reg((py - (py >> 2)).q(9) + f("tl", 0, .998, 9), "iry")
    it = P.reg((it + iu).wrap(0).u(), "irp")
    gy, tc = P.table("ir", cat(it[8, 2], b.odd[0]), 16, [(8, 7, False), (8, 7, True)], port="mt")
    y1 = P.reg(clamp(y + f("y0", 0, 31, 0), 0, 255), "yl")
    k1 = P.reg(clamp(k + P.mul(y1, tc.q(6), "yt", f=1), -64, 63.5), "kt")
    y1 = P.reg(clamp(P.mul(y1, gy.q(6), "yg", f=0), 0, 255), "yi")
    # the rim is part of the picture: black or white paint, under the same light
    ax, ay = P.reg(px.mag, "gx"), P.reg(py.mag, "gy")
    hy = P.reg(mux(sq, ay, (ay - (ay >> 3) - (ay >> 7) + (ax >> 1)).q(9)), "hy")
    rt = P.reg(mux(lt(hy, ax), ax, hy) - f("r0", .25, .625, 9), "rt")
    r1 = P.reg(~lt(rt.f_(0), f("rk", 0, 31, 0)), "r1")
    r2 = P.reg(~rt.neg, "r2e")
    y1 = P.reg(mux(r1, cat(silver, silver, silver, P.k(0), silver, silver, P.k(0), P.k(0)), mux(r2, cat(silver, y1[7, 1]), y1)), "yr")
    k1 = P.reg(mux(r1, P.k(0, 1), mux(r2, (k1 >> 1).q(1), k1)), "kr2")
    # light from above, darker towards the corners
    yy = P.mul(ay.q(8), ay.q(8), "gyy", f=10)
    r2 = P.reg((P.mul(ax.q(8), ax.q(8), "gxx", f=10) + yy).lim(0, .5), "gr")
    a1 = P.reg(P.c(.952, 7) - ((px >> 1) + (px >> 4)).q(7), "la")
    a1 = P.reg(clamp(a1 - ((py >> 1) + (py >> 3) + (py >> 4)).q(7), 0, 1.2), "lb")
    sr = P.lut([round(64 * math.sqrt(max(0, 1 - 2.296 * (i + .5) / 64))) for i in range(32)], r2.q(6).u()[4, 0], "sr").f_(6)
    li = P.reg(P.mul(a1.q(6), sr, "ls", f=6) - 1, "li")
    g = P.reg(P.mul(li, f("gs", 0, .97, 5), "lg", f=6) + 1, "lt")
    # a bright spot
    s1 = P.reg((r2 + yy).q(10) + ((px >> 2) + (px >> 3)).q(10), "sp0")
    s2 = P.reg(P.c(-.1359, 10) - s1 - (py - (py >> 4)).q(10), "sp1")
    sp = P.mul(P.reg(clamp(s2, 0, 7 / 1024), "sp2").f_(0), f("sk", 0, 31, 0), "sp", f=0)
    b.out(*b.shade(y1, k1, g, sp))


EXTRA_D = "\n    signal s_sdv, s_ups, s_silver : unsigned(0 downto 0) := \"0\";\n"
EXTRA_B = "\n    s_sdv(0) <= s_sd;\n    s_ups(0) <= registers_in(6)(1) when rising_edge(clk);\n    s_silver(0) <= registers_in(6)(3) when rising_edge(clk);\n"
CPU = make.CPU_HEAD + '''
ust = [15534, 15534, 23302, 31069, 31069, 31069, 31069]
us = ust[i]
''' + make.glide("k1", "k2", "k3", "k4", "k5", "p12", k=2) + '''
# lenses down the screen (x 1024), their width in 1/32 units and in points (x 512)
n = 4096 + (g1 * g1) * 0.5625
lz = div(1080, n)
kc = 17476
x4 = 0 - 3846
if tc >= 3:
    kc = 23302
    x4 = 0 - 2892
lx_0 = ((x4 << 3) * n) * 0.474
lx_s = n * us
lx0 = (lz * kc) >> 3
wm = kc * 0.18311 - lx0
# the lenses look at points nearer and nearer to the middle
e = 32767 - min(g12, 20480) * 1.216
kc = kc * e
lh = (lx0 >> 1) * e
rk = (n * us) >> 10
n1 = n * 0.474
pit = lz
lm = 512
stp = pit
kst = 7
square = 1
if s7 >= 0:
    lm = 887
    pit = pit * 0.86603
    stp = pit + pit
    kst = 14
    square = 0
# the clocks: the wave, its middle, the colours
r = ((k2 * k2) * 0.0628 + 66) * fs
tw = raw(tw + r)
tm1 = raw(tm1 + r * 0.2583)
tm2 = raw(tm2 + r * 0.19167)
tci = raw(tci + r * 0.3665)
tl0 = tci >> 7
z = x4 + (lz >> 4) - sin(tm1) * 0.036621
wd = z * us
tx = z * z - (tw >> 7)
wy = sin(raw(tm2 + 16384)) * 0.036621
# strengths
q = min(g12, 5898)
a = q + (q << 2) + 3277
kb = (g3 * a) * 0.003711
ka = g4 * a
y0 = ka * 0.000611
gs = ((g5 * 0.6 + 8192) * a) >> 10
sk = (g5 * a) * 0.00072
r0 = 257 - (g5 * 0.001 + n * 0.0009) * a
wa = ((g2 * 0.34) * min(g12, 8191)) << 2
co = 0
if s9 < 0:
    co = g12 * 0.3
cya = 0
kr = 0
while cya >= 0 - 17280:
    cya = cya - stp
    kr = kr - kst
y = (lp >> 3) - 17280
dy = lp >> 2
while True:
    p1 = ((y - cya) << 1) * n1
    if p1 >= lm:
        cya = cya + stp
        kr = kr + kst
        p1 = ((y - cya) << 1) * n1
    if p1 >= 0:
        cyb = cya + pit
        p2 = p1 - 887
        kq = kr + 7
    else:
        cyb = cya - pit
        p2 = p1 + 887
        kq = kr - 7
    t1 = 1023
    if s7 >= 0:
        t1 = 1023 - abs(p1) - abs(p1) * 0.73205
    c1 = cya * kc
    c2 = cyb * kc
    z = (cya >> 3) - wy
    a1 = z * z + tx
    z = (cyb >> 3) - wy
    b1 = z * z + tx
    t2 = tl0 + y * 0.0136
    # one entry of the lenses' table: the wave's height, the lens's strength
    p = sin(raw(jj + jj - 16128)) * wa
    if jj < 0:
        p = p + co
    elif jj < 16384:
        p = p - co
    p = max(min(p + g12, 32767), 0)
    wo = ((p * p) * (p * 0.38 + 20316)) * wm + lx0
    # one entry of the colours' table
    e = 12508
    if io < 0:
        e = 0 - 3532
    q = (sin(raw(e + jj)) * 0.7) * ka
    co2 = (((sin(raw(jj - 31463)) * 0.3613 + 492) * ka) >> 8) + 128
    co2 = (co2 << 8) + (q >> 8)
    if q < 0:
        co2 = co2 + 256
    ''' + make.CPU_PRE + '''
    wait()
    pa = p1
    pb = p2
    th = t1
    ca = c1
    cb = c2
    ra = kr
    rb = kq
    ta = a1
    tb = b1
''' + make.ind(make.CPU_OUT) + '''
    tl = t2
    mt_a = nn
    mt_d = wo
    ir_d = co2
    jj = raw(jj + 256)
    nn = raw(nn + 1)
    io = 0 - 1 - io
    y = y + dy
def div(a, b):
    q = 0
    i = 15
    while i > 0:
        q = q + q
        t = a + a - b
        if t >= 0:
            a = t
            q = q + 1
        else:
            a = a + a
        i = i - 1
    return q
''' + cpu38.SIN.replace("25733", "25724")
