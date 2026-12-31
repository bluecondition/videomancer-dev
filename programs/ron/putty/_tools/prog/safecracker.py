"""SAFECRACKER: the picture cut into dial rings"""
import math
from pipe import *
import make, cpu38, polar
TITLE, VERSION = "Safecracker", "0.1.1"
DESC = "The picture is cut into dial rings. They turn to their stops, click, and now and then come home."
CATS = ["Warp", "Glitch", "Pattern"]
ABOUT = """
The picture is cut into rings like the dials of a safe. Every ring turns to a stop of its own, clicks into place, waits and goes on to the next. With Solves
Itself they all come home from time to time and the picture is whole for a moment. The edges of the rings are bevelled metal, and they can carry a scale.

Engine:
  picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
  rings    the distance from the middle is followed from pixel to pixel by counting: it grows or shrinks by one or stays. Two sums go up and down with it, one in
           widths of a ring (whole part: which ring, rest: how far into it), one in points of the stored picture. No multiplication
  turning  angle of the pixel (a logarithm, an arc tangent table) less the ring's angle, back to a place in the picture through one sine and one product,
           sine and cosine by turns. The rings' angles, the width of their marks and their colours stand in a table; the processor writes it
  spiral   the angle is added to the sum in widths of a ring, so the rings join into one band; a wave runs along it
"""
KNOBS = [("Rings", 45, "how many rings, three to twenty-four", None),
         ("Speed", 35, "how often a ring moves on", None),
         ("Click", 45, "from rings that glide all the time to rings that snap to their stop and tremble", None),
         ("Tint", 0, "every other ring in a colour", None),
         ("Metal Edge", 45, "the bevel of the rings and its light, thin to broad", None)]
SWITCHES = [("Lock", "Scrambled", "Solves Itself", "the rings stay out of place, or all come home from time to time"),
            ("Motion", "Own Stops", "Swing", "every ring to stops of its own, or neighbours swing against each other"),
            ("Dial Marks", "Off", "On", "a scale on every ring"),
            ("Shape", "Rings", "One Spiral", "separate rings, or one long spiral like a clock spring")]
SLIDER = ("Scramble", 38, "how far the rings turn: from a hair to all the way round")
PRESETS = [("Init", {}),
           ("Combination", dict(k1=40, k2=40, k3=100, k4=14, k5=70, s7=1, s9=1, p12=82)),
           ("Vinyl", dict(k1=90, k2=35, k3=20, k4=0, k5=30, s8=1, p12=60)),
           ("Clock Spring", dict(k1=62, k2=36, k3=30, k4=60, k5=55, s10=1, p12=72)),
           ("Bank Vault", dict(k1=55, k2=50, k3=85, k4=12, k5=100, s9=1, p12=100)),
           ("One Click Off", dict(k1=48, k2=30, k3=60, k4=0, k5=40, s7=1, p12=14))]
NOTES = dict(mark="Maybe",
    what="""The picture is cut into rings like the dials of a safe. Every ring turns to a stop of its own, clicks into place, trembles, waits and goes on to the next. With Solves Itself they all come home from time to time and the picture is whole for a moment. Between the rings lies bevelled metal with a cross of light on it, and every ring can carry a scale. One Spiral joins the rings into one long band with waves running along it, like the spring of a clock.""",
    law=dict(K1="3 to 24 rings from the middle to the corner (368 to 46 units wide; a picture is 1,080 units high), square law, with a dead band", K2="a ring moves on every 10 s, up to every 0.6 s, square law; every ring at a pace of its own (30 % either way)",
             K3="share of that time spent turning: 95 % (they glide all the time) down to 10 % (they snap). From 30 % on they also tremble at the stop", K4="every other ring in a colour: the hue of the first one, once round the wheel; it drifts a little from ring to ring. Below 1 % off",
             K5="the bevel on both edges of a ring, from a line to an eighth of the ring, with its shine and the cross of light", S7="Scrambled / Solves Itself: every 14 s all rings come home and stay for a while", S8="Own Stops / Swing: neighbours swing against each other, all in one rhythm",
             S9="Off / On: a scale of 128 marks a turn on every ring, every eighth one long", S10="Rings / One Spiral", P12="how far from home the stops lie: up to 4 degrees at 0 %, up to 137 degrees either way at 100 %"),
    engine="""
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  rings      the distance from the middle is followed by counting: from pixel to pixel it grows by one, shrinks by one or stays, and a running remainder says which. Two sums go up and down with
             it: one in widths of a ring (which ring, how far into it), one in points of the stored picture. No multiplication, no root
  turning    the angle from a logarithm and an arc tangent table, less the ring's angle; back to a place in the picture through one sine and one product (height on even pixels, width on odd)
  table      the rings' angles, the width of their marks and sixteen colours, written by the processor; one read a pixel, angle and colour by turns
  spiral     the angle is added to the sum in widths of a ring. The wave along it is a parabola each way
  processor  975 of 1,024 words. A line needs 381 clocks on average, 568 at most (a line of standard video has 858)""",
    history="v0.1.1 (2026-12-31): the first and the last pixel column took a quarter of their brightness and colour from wrong places just outside the picture. Now the edge pixel itself is repeated there. Every other pixel is the same as before.",
    learned=["The first version was too big (8,053 cells). Following the distance by counting, and letting sums go up and down with it, replaced a square root and three products: 1,360 cells less.",
             "Rounding in a number carried from line to line adds up: a thin streak ran from the middle to the right on one line. One more in the operand and a floor at zero took it away.",
             "A table that two things read by turns can serve both a pixel's angle and, 24 pixels later, its colour, if the colour's place is held back by the same amount.",
             "Hue steps of 0.03 of a turn from ring to ring looked like a rainbow target; 0.01, up over eight rings and back, looks like one colour."],
    formats="The same picture at all of them; every size is a share of the picture's height. The finest marks near three and nine o'clock break into dashes on 480i and 576i.",
    sketch=["The picture comes from a store of 128 x 128 points (sketch: 160 x 90). A ring that is home shows the stored picture too, not the sharp camera.",
            "The spiral is truly one band without a cut; its wave is a parabola with a period of four turns (sketch: a sine, 3.2 turns).",
            "128 marks a turn on every ring, every eighth long, fewer near the middle; the sketch had 100, 60 or 40 with every fifth long. The marks' width is fixed for each ring.",
            "Tinted rings keep their brightness; the sketch darkened them a little.",
            "The number of rings is not whole: the outermost one is cut by the picture's corner."],
    checked="""Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences). Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period. Not checked: flicker from camera noise (the same store adds none in latex and globule).""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "Whether the click reads as a click at 60 fields a second."])
WORDS, SYNC_FF = 1024, True
WRAPS = ("sqv", "ph1", "ph8", "ph10", "tt", "hh", "hs", "co", "h", "rn")
LATE = 24                                                                # the colours are read this many pixels later than the angles


def pipe(P, b):
    b.mix()
    f = lambda n, lo, hi, k: P.par(n, lo, hi, k)
    sp, mk, sd = P.ext("s_sp", 0, 1), P.ext("s_mk", 0, 1), P.ext("s_sdv", 0, 1)
    # the distance from the middle, in widths of a ring and in points of the picture
    up, dn = polar.tracker(P)
    ro = P.acc("ro", 5, 14, 9, up, dn, 10)
    rs = P.acc("rs", 7, 10, 7, up, dn, 8).q(5).lim(0, 82)

    # the angle
    def emit(t, q):
        return [], ["if p_ax(%d) = '1' then %s <= %s + 2; elsif s_sd = '1' then %s <= to_unsigned(4096 - 723, 12); elsif s_md = '1' then %s <= to_unsigned(4096 - 1283, 12); else %s <= to_unsigned(4096 - 1923, 12); end if;" % ((t,) + (q,) * 5)], []
    dx = P.gen("dx", -2048, 2047, 0, emit, 12)
    la = polar.log2(P, P.reg(mux(P.av, dx.mag, f("ya", 0, 2047, 0)), "xl"), "la")          # the line's own logarithm comes first, on the two pixels before the picture
    t = P.reg(P.hold(la, P.k(0), "ly") - la, "lt")
    an = polar.angle(P, t, dx.neg, f("yn", 0, 1, 0), "an")
    # which ring, how far into it (1/1024 of its width). One spiral: the place moves on with the angle
    es = P.reg((ro.q(10) + P.reg(mux(sp, cat(~an[13], an[12, 4]), P.k(0)), "af").f_(10)).wrap(5), "es").u()
    ii = es[14, 10]
    fe = P.reg(es[8, 0].flip(es[9]), "fe")                               # from the nearer edge
    outer = P.reg(es[9], "eo")

    # the table: on even pixels the ring's angle and the width of its marks, on odd ones a colour, for the pixel LATE places to the left
    def emit2(t, q):
        return [], ["if p_ax(%d) = '0' and p_ax(%d) = '1' then %s <= \"0\"; else %s <= not %s; end if;" % (t, t - 1, q, q, q)], []
    run = P.gen("run", 0, 1, 0, emit2, 1)
    x = cat(~ii, ~an[13], an[12, 0]).f_(14)                             # along the spiral, in turns
    bd = P.reg((x.q(8) + (x >> 1).q(8)).wrap(4), "b1")
    bd = P.reg((bd - P.par("t2", 0, 15.999, 8, drop=4)).wrap(4).u()[11, 8], "b2")
    bd = P.reg(mux(sp, bd, ii[3, 0]), "bd")
    q = P.table("mt", mux(run, cat(P.k(1), P.k(0), bd.px(LATE)), cat(P.k(0), ii)), 16)
    qh = P.hold(q, ~b.odd[0], "qh")
    # how far the ring has turned; on the spiral a wave (a parabola each way) along it
    ph = P.reg(((x >> 2).q(14).wrap(0) - f("tp", 0, .99999, 14)).wrap(0).u(), "p2")
    sn = P.reg(P.k(1023) - P.sq(ph[11, 2].flip(~ph[12]), "sq").u()[19, 10], "sw").f_(10)
    sw = P.mul(sn, f("am", 0, .99, 7), "sm", f=13)
    th = P.reg(mux(sp, sw.lim(0, .9999).wide(14).u().flip(ph[13]), cat(qh[15, 4], P.k(0), P.k(0))), "th")
    a = P.reg((an - th).wrap(14).u(), "at")
    # back to a place in the picture: height on even pixels, width on odd ones
    o = b.odd[0]
    sn, sg = polar.sine(P, P.reg(cat((a[13, 12] + o).wrap(2), a[11, 0]), "aq"), "sn")
    p = P.mul(rs, sn, "pr", f=5)
    n = lambda z: X(P, "same", (z.wide(z.w + 1).flip(sg),), -z.hi - 1, z.hi, z.f, z.w + 1, True)
    u = P.reg(n(p) + 63.5, "u0")
    v = P.reg(p + mux(sd, (p >> 2).q(5), (p >> 1).q(5)), "v0")
    v = P.reg(v + mux(sd, (p >> 4).q(5), (p >> 2).q(5)), "v1")
    v = P.reg(n(v) + 63.5, "v2")
    o = b.odd[0]
    U = P.reg(mux(o, u, u.px(-1)).swrap(9).q(4), "uu")
    V = P.reg(mux(o, v.px(1), v).swrap(9).q(4), "vv")
    y, k = b.copy(U, V)
    # the rings' colours: Cr, Cb, on / off
    o = b.odd[0]
    cw = P.reg(mux(o, q.px(-LATE), q.px(1 - LATE)), "cw")
    ta = P.reg(mux(b.odd[0], cw[10, 6], cw[15, 11]), "ta").s_(5)
    k0 = P.reg(mux(cw[0], (k >> 3).q(1), k), "k0")
    k1 = P.reg(clamp(k0 + P.mul(y[7, 3].f_(-3), ta, "yt", f=1), -64, 63.5), "k1")
    # metal: a bevel on both sides of every ring, light from the upper left; on the flat part a cross of light
    zb = P.reg(lt(fe, f("bw", 0, 511, 0)), "zb")
    li = P.reg((an[13, 7] - 83).wrap(7).u(), "li")
    lx = P.reg((an[12, 7] + 13).wrap(6).u(), "lx")
    lv = P.reg(mux(zb, li[5, 1].flip(li[6] ^ ~outer), lx[4, 0].flip(lx[5])), "lv")
    cut = P.reg(lt(fe, f("cu", 0, 63, 0)), "cut")
    co = [math.cos((i + .5) / 32 * math.pi) for i in range(32)]
    c14 = [math.cos((i + .5) / 64 * math.pi) ** 14 for i in range(32)]
    tb = P.lut([round(31 * z) for z in c14] + [round(31 * max(0, z)) for z in co], cat(zb, lv), "tb")
    m = P.mul(tb, P.reg(mux(zb, f("ks", 0, 31, 0), f("kx", 0, 31, 0)), "kk"), "ml")
    gb = P.lut([round(64 * .7 * (1 - .62 * max(0, -z))) for z in co], lv, "gb").f_(6)
    gl = P.reg(mux(zb, gb, f("g0", 0, 1.1, 6) + m.f_(12).q(6)), "gl")
    gl = P.reg(mux(cut, gl >> 1, gl).q(6), "gm")
    s = P.reg(mux(zb, m.f_(2).q(0), P.k(0)), "sl")
    y1, k1 = b.shade(y, k1, gl, s, gl)
    # the scale: 128 marks a turn, every eighth long; nearer to the middle every second one, then only the long ones
    w, lg = qh[3, 0], P.reg(eq(a[9, 7], 0), "lg")
    fd = P.reg(a[5, 0].flip(~a[6]), "fd")
    hit = P.reg(lt(mux(lg, fd >> 1, fd).q(0), w), "mh")
    zn = P.reg(outer & ~zb & lt(fe[8, 4], mux(lg, f("m2", 0, 31, 0), f("m1", 0, 31, 0))) & (lg | ~(eq(w, 15) | w[3] & a[7])), "zn")
    ma = P.reg(hit & zn & mk, "ma")
    b.out(P.reg(mux(ma, P.k(230), y1), "ye"), P.reg(mux(ma, P.k(0, 1), k1), "ke"), edge=True)


EXTRA_D = "\n    signal s_sdv, s_sp, s_mk : unsigned(0 downto 0) := \"0\";\n"
EXTRA_B = "\n    s_sdv(0) <= s_sd;\n    s_mk(0) <= registers_in(6)(2) when rising_edge(clk);\n    s_sp(0) <= registers_in(6)(3) when rising_edge(clk);\n"
G = lambda k, i: ((i + 1) * k + 0.37) % 1.0                                 # evenly strewn numbers
CONST = dict(PH_=[int(32767 * G(.7548777, i)) for i in range(25)], A_=[int(50000 * (G(.5698403, i) - .5)) for i in range(25)], B_=[int(50000 * (G(.2914147, i) - .5)) for i in range(25)], **polar.start())
CPU = make.CPU_HEAD + '''
RH = RH_
EE = E_
KD = D_
KY = Y_
SC = [68, 68, 102, 182, 182, 182, 182]
PH = PH_
A = A_
B = B_
sc = SC[i]
kdi = KD[i]
kyi = KY[i]
rh = RH[i]
ee = EE[i]
''' + make.glide("k3", "k4", "k5", "p12", k=2) + "\n" + make.hold("k1") + '''
# the rings: 2^20 / their width in pixels at 1080 lines (three to twenty-four rings)
h = (h1 * h1) * 0.609 + 2847
# what one pixel is, in widths of a ring and in points; the same for a line's start (rz: the distance x 16 or 32)
rk = 32
sr = h >> 5
if tc < 2:
    rk = 16
    sr = h >> 6
if tc >= 2:
    if tc < 3:
        sr = (h * 0.75) >> 5
ro_s = sr
rs_s = sc
st = sr << 5
sf = sc << 7
if rk < 32:
    st = st + st
    sf = sf + sf
# the bevel, the dark line between two rings (2 pixels at 1080 lines), the marks: in 1/1024 of a ring
q = h >> 8
z = q >> 1
cu = z
z = (q + 128) * g5 + z
bw = z
m1 = z + 164
m2 = min(z + 307, 511)
ks = g5 * 0.00067 + 9
kx = g5 * 0.0008
g0 = 64 - g5 * 0.000122
hi = 655
if s10 < 0:
    hi = 1966
# how far they turn; home from time to time
a = g12 * 0.97 + 983
ph1 = raw(ph1 + fs * 0.00762)
if s7 < 0:
    q = sin(ph1) * 0.5 - 3932
    if q >= 0:
        q = min(q * 3.5714, 32767)
        q = (q * q) * (24576 - (q >> 1))
        a = a - (a * q) * 3.999
am = a >> 8
r = ((k2 * k2) * 0.0853 + 175) * fs
ph8 = raw(ph8 + r * 0.2546)
ph10 = raw(ph10 + r * 0.35)
tp = raw(ph10) >> 2
tt = raw(tt + r * 0.0219)
t2 = tt
# where every ring stands. w: half a mark's width in 1/16384 turn, 1.4 pixels at the ring's outer edge; wr = w x (j + 1) - 3.3 x the number of rings
sw = sin(ph8) * a
ln = 31130 - g3 * 0.85
iv = div(2048, ln)
kc = (g3 - 9830) * 0.45
l8 = ln * 0.8
hh = 5000
w = 15
wr = 960 - h * 0.22256
j = 0
while j < 25:
    hh = raw(hh + 40503)
    p = PH[j] - 32767 + r + r * (hh * 0.3)
    if p >= 0:
        A[j] = B[j]
        rn = raw(rn + 25173)
        q = rn * 0.76
        B[j] = q
    else:
        p = p + 32767
    PH[j] = p
    e = 16384
    if p < ln:
        q = (p * iv) << 4
        e = ((q * q) * (24576 - (q >> 1))) << 1
    if kc > 0:
        q = p - l8
        if q > 0:
            if q < 2941:
                z = q * 11.14
                q = 32767 - z
                e = e + (((q * q) * kc) * sin(raw(z + z)) >> 1)
    q = A[j] * (16384 - e)
    q = (q + B[j] * e) << 1
    if s8 < 0:
        sw = 0 - sw
        q = sw
    else:
        q = q * a
    j = j + 1
    while wr >= 0:
        w = w - 1
        wr = wr - (j << 6)
    wr = wr + (w << 6)
    mt_a = j - 1
    q = q >> 4
    mt_d = (q << 4) + w
rz = rh << 4
if rk >= 32:
    rz = rz + rz
aa = (rh << 4) + 16
y = (lp >> 3) - 17280
dy = lp >> 2
dh = dy >> 1
c = 0
hs = 0
odd = 0
while True:
    # a colour: Cr, Cb, on
    q = 0
    if odd < 0:
        if g4 >= 328:
            h = raw(g4 + g4 + hs)
            q = sin(raw(h + 36409)) * 0.000458
            if q < 0:
                q = q + 32
            z = (q << 6) + 1
            q = sin(raw(h + 19479)) * 0.000458
            q = (q << 11) + z
    co = raw(q)
    ys = 0
    if y < 0:
        ys = 1
    ya2 = abs(y) * kyi
    ro2 = rz * st
    rs2 = rz * sf
    ''' + make.CPU_PRE + '''
    wait()
    e0 = ee >> 3
    r0 = rh
    ro_0 = ro2
    rs_0 = rs2
    ya = ya2
    yn = ys
''' + make.ind(make.CPU_OUT) + '''
    mt_a = c + 32
    mt_d = co
    # the next colour
    odd = 0 - 1 - odd
    c = c + 1
    if c < 9:
        hs = hs + hi
    else:
        hs = hs - hi
    if c >= 16:
        c = 0
        hs = 0
        odd = 0
    # the next line's start
    ee = ee + (y + dh + 1) * kdi
    while ee < 0:
        aa = aa - 16
        rh = rh - 1
        rz = rz - rk
        ee = ee + aa
    while ee >= aa:
        ee = ee - aa
        aa = aa + 16
        rh = rh + 1
        rz = rz + rk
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
