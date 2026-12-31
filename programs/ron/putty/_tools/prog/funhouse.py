"""FUNHOUSE: a row of bent mirrors"""
import math
from pipe import *
import base38, make, cpu38
TITLE, VERSION = "Funhouse", "0.1.0"
DESC = "A row of bent mirrors: every one of them pulls the picture wide in one place and narrow in another, and never stands still."
CATS = ["Warp", "Mirror"]
ABOUT = """
A row of one to six bent mirrors. Every one of them pulls the picture wide in one place and narrow in another, and leans it over; the bends wander. Light lies
in long shines on them. Every line keeps its full sharpness: it is only read faster, slower or backwards.

Engine:
  picture  the line before the one that is drawn, in block RAM, read at any place (every pixel's brightness; colour and a softer brightness by groups of four)
  mirrors  for every mirror two numbers a line: how much of the picture lies in its width, and how far it is pushed to the side. The processor works them out for every
           fourth line, one knot ahead, in turns; the pipeline reads two knots by turns and goes from one to the other in four steps
  light    a shine and a thin second one that follow the bend and grow thin where the picture is squeezed; dark where the mirror turns away
  frames   the distance to the edge of the mirror picks the gap, the gilt moulding (a table) and the shadow beside it
"""
KNOBS = [("Mirrors", 40, "one to six of them", None),
         ("Wobble Speed", 32, "how fast the bends wander", None),
         ("Curves", 32, "half a bend from top to bottom, or three", None),
         ("Tints", 0, "clear glass, or coloured glass: another colour for every mirror, the knob turns them", None),
         ("Sheen", 55, "light and shade on the bends", None)]
SWITCHES = [("Each Shows", "Its Part", "All", "every mirror shows its own part of the picture, or the whole of it"),
            ("Every Other", "Alike", "Reversed", "every other mirror shows left and right the other way round"),
            ("Frames", "Plain", "Gilt", "gilt frames"),
            ("Middle", "Flat", "Bulging", "every mirror also bulges in the middle")]
SLIDER = ("Bend", 48, "how much the mirrors are bent")
PRESETS = [("Init", {}),
           ("Hall of Mirrors", dict(k1=100, k2=35, k3=45, k5=65, s7=1, s8=1, s9=1, p12=62)),
           ("One Big Mirror", dict(k1=0, k2=25, k3=40, k5=70, s9=1, p12=70)),
           ("Coloured Glass", dict(k1=58, k2=40, k3=25, k4=50, k5=60, s7=1, p12=55)),
           ("Melted", dict(k1=22, k2=45, k3=100, k5=80, s8=1, s10=1, p12=100)),
           ("Nearly Flat", dict(k1=55, k2=30, k3=15, k4=88, k5=50, s9=1, p12=15))]
NOTES = dict(mark="Approve",
    what="""A row of one to six bent mirrors. Every one of them pulls the picture wide in one place and narrow in another and leans it over, and the bends wander. Long shines follow the bends, dark lies where a mirror turns away. The mirrors can stand in gilt frames, be of coloured glass, show the whole picture each, or bulge in the middle. Every line keeps its full sharpness: it is only read faster, slower or backwards.""",
    law=dict(K1="one to six mirrors, in equal steps, with a hold", K2="the bends wander at 0.15 to 3 radians a second, square law", K3="0.55 to 2.9 waves from top to bottom; a smaller wave 1.73 times as fine and a lean 0.62 times as fine go with it",
             K4="under 2 % clear glass; above it every mirror has a hue of its own, 0.17 of a turn from the next one, and the knob turns them all by 0.9 of a turn", K5="the shines and the shade, none to full",
             S7="Its Part / All: every mirror shows its own part of the picture, or the whole of it", S8="Alike / Reversed: every other mirror shows left and right the other way round", S9="Plain / Gilt: gilt frames, 26 units wide",
             S10="Flat / Bulging: every mirror also bulges in the middle, more with the slider", P12="how much the mirrors are bent: at 100 % up to 8 times narrower or wider, and pushed sideways by up to 0.8 of half a mirror"),
    engine="""
  picture    two lines in block RAM: one is written while the one before it is read at any place, with straight lines between the pixels. Colour and a softer brightness by groups of four pixels;
             the softer one takes over where the picture is squeezed. The picture goes on mirrored beyond its ends. Its top line has no line before it and stays black
  mirrors    for every mirror and every fourth line two numbers: how much of the picture lies in its width (a power of 2 of two sines) and how far it is pushed. The processor works them out one
             knot ahead, in turns; the pipeline reads two knots of the table by turns and goes from one to the other in four steps
  light      a wide shine and a thin one, from a table, at a place that follows the bend; thin where the picture is squeezed. Shade from the distance to the middle
  frames     distance to the mirror's edge: gap, gilt moulding (a table with a carved rope), shadow beside it
  processor  955 of 1,024 words. A line needs 514 clocks, 734 at most, of 858 at NTSC""",
    learned=["Straight lines between knots belong in the pipeline, not in the processor: adding eighteen numbers on every line cost 170 words and a third of its time. Two knots of one table read by turns cost about 150 cells.",
             "A number that is steady across a whole mirror needs no delay line to be used again later in the pipeline: hold it until the later counter gets to the next mirror."],
    sketch=["The six mirrors' waves are quarter turns apart (sketch: 109 degrees from one to the next).", "The faint third shine near the right edge of a mirror is left out.",
            "Coloured glass keeps three eighths of the picture's own colours under its hue.", "The picture's top line is black."],
    checked="""Six presets beside the sketch's six looks in the exact simulation; every control at 0 / 50 / 100 % and six sizes from 1080p to NTSC and PAL in numbers; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC and two at 1080p (0 differences); the syncs clock by clock. Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 9.5 in the picture; averaged over 4 x 4 pixels 5.7 becomes 4.0 to 4.1. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "The upright edges of the gilt frames and the thin shine are sharp and light."])
WORDS, XBITS, SMALL, SYNC_FF = 1024, 6, True, True
WRAPS = ("sqv", "sht", "srt", "a1", "a2", "a3", "ph1", "ph2", "ph3", "f", "kb")
LATE = ("ts_a", "ts_d", "ta_d", "tm_d")
EXT = {"s_k0": lambda E: (E.lines >> 2) & 3, "s_k1": lambda E: ((E.lines >> 2) + 1) & 3, "s_kf": lambda E: E.lines & 3}
EXTRA_D = """
    -- the line's number: four lines from knot to knot
    signal s_kl   : unsigned(3 downto 0) := (others => '0');
    signal s_k0, s_k1, s_kf : unsigned(1 downto 0);
"""
EXTRA_B = """
    p_kl : process(clk)
    begin
        if rising_edge(clk) then
            if s_fld = '1' then s_kl <= (others => '0'); elsif s_tick = '1' then s_kl <= s_kl + 1; end if;
        end if;
    end process;
    s_k0 <= s_kl(3 downto 2);
    s_k1 <= s_kl(3 downto 2) + 1;
    s_kf <= s_kl(1 downto 0);
"""

ss = lambda x: (lambda t: t * t * (3 - 2 * t))(min(max(x, 0), 1))
T3 = [round(2048 * (k / 256 - (k / 256) ** 3)) for k in range(257)]
BULGE = [(T3[k] << 5) + ((T3[k + 1] - T3[k]) & 31) for k in range(256)]
SHINE = [round(460 * (.40 * math.exp(-p * p / 2) + .55 * math.exp(-(p - 3.1) ** 2 / .22))) for p in [(k - 109.5) * .0355 for k in range(256)]]
SHADOW = [round(32 * (.75 * ss(e / 9) + .25 * ss(e / 44))) for e in range(64)]


def gilt():
    t = []
    for e in range(32):
        for y in range(8):
            k = (e - 5.5) / 26
            if k < 0:
                t.append(0)
                continue
            a = .20 + .8 * max(math.sin(math.pi * k), 0) ** .8 * (.86 + .14 * math.sin(math.pi * y / 4 + 3 * k))
            w = .5 * max(math.sin(2 * math.pi * k - .7), 0) ** 18
            t.append((min(255, round(255 * (.731 * a + w))) << 8) + round(71 * a))
    return t


def pipe(P, b):
    b.mix()
    sd, md = P.ext("s_sdv", 0, 1), P.ext("s_mdv", 0, 1)
    # which mirror, and the place in it: -1 .. 1
    m = P.dda("m", 3, 20, 20, still=True)
    i = m[22, 20]
    u = (m[19, 8] ^ 2048).s_(11)
    # its two numbers, from the table of knots (one on every fourth line): two of them by turns, straight lines in between
    kn = mux(b.odd[0], P.ext("s_k1", 0, 3), P.ext("s_k0", 0, 3))
    kf = P.ext("s_kf", 0, 3).f_(2)

    def knots(x, f, sg, lo, hi, n):
        x = x.s_(f) if sg else x.f_(f)
        o = b.odd[0]
        a, c = P.hold(x, ~o, n + "0"), P.hold(x, o, n + "1")
        return P.reg((a + P.mul(P.reg(c - a, n + "d"), kf, n + "m", f=f)).lim(lo, hi), n)
    sc = knots(P.table("ts", cat(kn, i), 16), 14, False, 0, 3.9999, "sq")            # how much of the picture lies in its width (1 = all of it, across half the mirror)
    ln = knots(P.table("ta", cat(kn, i), 16, port="ts")[15, 3], 12, True, -.46, .46, "ln")   # how far it is pushed
    # the bulge: u - B (u - u^3)
    a = P.reg(u.mag, "ua").u()
    tb = P.rom(BULGE, a[10, 3], "tb", w=15)
    t3 = P.reg((tb[14, 5].f_(11) + P.mul(tb[4, 0].s_(14), a[2, 0], "tm3")).q(11).lim(0, .386), "t3")
    bt = P.mul(t3, P.par("bb", 0, .99, 6), "bt", f=11)
    pos = ~u.neg
    w = P.reg(u.add(cat(P.c(0), bt).s_(11).flip(pos), pos).lim(-1, 1 - 2 ** -11), "w")
    # how much of the picture lies in the mirror's width, and where its middle is (1 = the picture's width); the picture goes on mirrored for ever
    q = P.mul(P.reg(w + ln.q(11), "wa").lim(-1.5, 1.5), sc, "q", f=14)
    fl = P.par("rv", 0, 1) & i[0]
    t = P.reg(P.table("tc", i, 14).f_(14).add(q.wrap(1).flip(fl), fl).wrap(1), "t")
    x = t[13, 0].flip(t[14]).f_(14)
    # in pixels: 1920 = 15 x 128, 1280 = 5 x 256, 720 = 45 x 16
    x = P.reg(mux(sd, x + (x << 3), x), "x9")
    x = P.reg(mux(sd | md, (x << 2) + x, (x << 4) - x), "x45")
    x = P.reg(mux(sd, (x << 4).q(3).lim(0, 1919.9), mux(md, (x << 8).q(3).lim(0, 1919.9), (x << 7).q(3).lim(0, 1919.9))), "xr")
    r = P.reg((x - (x >> 9).q(3)).lim(0, 1919), "r").u().f_(3)
    y = b.sharp(r)
    c, yk = b.groups(r, True, True)
    # where the picture is squeezed: the softer brightness
    st = P.reg(r.px(-1) - r, "st")
    st = P.lut([0, 0, 1, 3, 4, 4, 4, 4], P.reg(clamp(st.mag.q(0), 0, 7), "sm"), "sk", f=2)
    y = P.reg((y + P.mul(P.reg(yk - y, "ye"), st, "ym", f=0, rows=3)).lim(0, 255), "ys")

    # ---- later: the light. The mirror's numbers are held over from the early look into the tables
    K = 24
    g = P.again(m)
    j = g[22, 20]
    v = (g[19, 9] ^ 1024).s_(10)
    en = P.reg(eq(i.px(-K), j), "en")
    la = P.hold(ln.q(9).px(-K), en, "la")
    sl = P.hold(sc.q(10).px(-K), en, "sl")
    wr = P.reg(P.mul(sl, P.par("kw", 0, 7.9, 3), "wm", f=7).lim(0, 5.5) + P.c(.35, 7), "wr")            # .35 + .65 x (how much the picture is squeezed)
    h = P.reg(v - P.reg(la + (la >> 3).q(9), "l9"), "h")
    w2 = P.reg(clamp(wr, 0, 2 - 2 ** -7).q(6), "w2")
    h1 = P.reg(h + P.reg(P.c(.71, 9) - ((w2 + (w2 << 1)) >> 4).q(9), "ho"), "h1").q(9)
    p = P.mul(h1, wr, "p", f=9).f_(0)
    p = P.reg(clamp(p + 110, 0, 255), "pa").u()
    tm = P.table("tm", cat(P.ext("s_k0", 0, 3), j), 16, port="ts", auto=True)
    hl = P.mul(P.rom(SHINE, p, "hr", w=8), tm[15, 8].f_(8), "hl", f=0)
    dk = P.mul(P.sq(P.reg(clamp(h.mag, 0, 1 - 2 ** -10).q(7), "hq").u().f_(7), "h2").q(8), P.par("kd", 0, .249, 7), "dk", f=7)
    bd = P.reg((tm[7, 0].f_(7) - dk).lim(.4, 1), "bd")
    # the frame: units from the mirror's edge, less gap and moulding
    e = P.mul(g[18, 9].flip(g[19]).f_(8), P.par("kn", 0, 255), "e", f=0)
    e = P.reg(e - P.par("fo", -64, 36), "es")
    gain = P.mul(bd, P.lut(SHADOW, P.reg(clamp(e, 0, 63), "ec").u(), "sh", f=5), "gn", f=7)
    y = P.mul(y, gain, "yg", f=0)
    c = P.mul(c, gain, "cg", f=0)
    # coloured glass
    tt = P.table("tt", cat(j, b.odd[0]), 16)
    kt = P.par("kt", 0, 1)
    gy, gc = P.reg(mux(kt, tt[15, 8], P.c(128)), "gy").f_(7), P.reg(mux(kt, tt[7, 0].s_(0), P.c(0)), "gt").f_(8)
    c = P.reg(mux(kt, ((c + (c << 1)) >> 3).q(0), c), "ck") + P.mul(y, gc, "ct", f=0)
    y = P.reg(clamp(P.mul(y, gy, "yt", f=0) + hl, 0, 255), "yo")
    c = P.reg(clamp(c, -128, 127), "co")
    # gilt
    gr = P.rom(gilt(), cat(e.u()[4, 0], P.par("rp", 0, 7)), "gr", w=16)
    o = b.odd[0]
    d = gr[6, 0].f_(0)
    gc = P.reg(mux(o, P.c(0) - d, (d >> 1).q(0) + (d >> 3).q(0)), "gc")
    ng, gd = P.reg(e.neg, "ng"), P.reg(eq(e[e.w - 1, 5], (1 << (e.w - 5)) - 1) & P.par("gf", 0, 1), "gd")
    y = P.reg(mux(ng, mux(gd, gr[15, 8], P.c(0)), y), "yf")
    c = P.reg(mux(ng, mux(gd, gc, P.c(0)), c), "cf")
    b.out(y, c)


# the mirrors' bends: quarter turns between them, for the big wave, the small one and the lean
P1, P2, P3 = [0, 1, 2, 3, 1, 2], [0, 2, 1, 3, 1, 0], [0, 1, 2, 0, 3, 1]
NM = {"x": ("x%s", "y%s", "x%s", "y%s")}


def term(n, k, sg):
    """+- the wave n (x: sine, y: cosine) k quarter turns on"""
    a = ("x" if k % 2 == 0 else "y") + n
    return (" + " if (k < 2) == (sg > 0) else " - ") + a


def mirror(i):
    return "    ts_d = mir(24576%s%s)\n    ta_d = %s\n    tm_d = q%d\n" % (
        term("1", P1[i], -1), term("2", P2[i], -1), ("0" + term("3", P3[i], 1) + term("4", P2[i], 1)).replace("0 + ", ""), P1[i])


CPU = make.CPU_HEAD + """
pw = [0, 0, 0, 0, 0, 0, 0, 256, 512, 1024, 2048, 4096, 8192, 16384, 32767]
stp = [544, 544, 816, 1448, 1448, 1448, 1448]
kst = [16384, 8192, 5461, 4096, 3277, 2731]
kwt = [10, 21, 31, 42, 52, 62]
knt = [240, 120, 80, 60, 48, 40]
TY = [77, 227, 150, 179, 29, 106, 77]
TR = [124, 21, -107, -124, -21, 107, 124]
TB = [-43, -124, -85, 43, 124, 85, -43]
""" + make.glide("k2", "k3", "k4", "k5", "p12") + "\n" + make.hold("k1") + """
# how many mirrors there are, how wide they are
st = stp[i]
n = (h1 * 0.18685) >> 10
q = knt[n]
if i >= 3:
    q = q * 0.75
kn = q
q = 0
k = n
if n >= 1:
    q = 10
if s9 < 0:
    q = q + 26
elif n < 1:
    q = 0 - 64
fo = q
gf = 0
if s9 < 0:
    gf = 1
rv = 0
if s8 < 0:
    rv = 1
if s7 < 0:
    k = 0
ks = kst[k]
kw = kwt[k]
q = 0
if s10 < 0:
    q = g12 * 0.001075 + 14
bb = q
kd = g5 * 0.00096
# every mirror's middle and colour (the glass lets .39 + .82 x a pure colour through)
kt = 0
if g4 >= 640:
    kt = 1
hu = g4 * 0.9
md = ks >> 1
sp = 0
z = 0
while z < 6:
    sp = sp + st
    if z <= n:
        m_s = sp
        m_0 = sp >> 1
    tc_a = z
    tc_d = md
    if s7 >= 0:
        md = md + ks
    q = hu * 0.375
    j = q >> 11
    q = frac(q)
    k = j + 1
    gy = tint(TY[j], TY[k]) * 0.4116 + 50
    tt_a = z + z
    tt_d = pack(gy, tint(TR[j], TR[k]) * 0.823)
    tt_a = z + z + 1
    tt_d = pack(gy, tint(TB[j], TB[k]) * 0.823)
    hu = hu + 5571
    if hu >= 32767:
        hu = hu - 32767
    z = z + 1
# time
t = ((g2 * g2) * 0.0967 + 167) * (fs >> 1)
ph1 = ph1 + t
ph2 = ph2 - t * 0.7
ph3 = ph3 - t * 0.8
# the bends: turns in four lines, strengths
t = lp << 5
d1 = (t * (g3 * 0.5875 + 4506)) * 0.23704
d2 = d1 * 1.73
d3 = d1 * 0.62
a1 = ph1 - d1
a2 = ph2 - d2 + 10430
a3 = ph3 - d3
b1 = g12 * 0.1306
b2 = g12 * 0.05676
b3 = g12 * 0.341
b4 = g12 * 0.11
k5a = g5 * 0.0039 + 1
k5b = g5 * 0.00239
k5c = g5 * 0.0063
# the first two knots, then one while four lines are drawn
kb = 0
while kb < 16:
    waves()
    wavet()
    mira()
    mirb()
j = 0
y = (lp >> 3) - 17280
dy = lp >> 2
while True:
    """ + make.CPU_PRE + """
    wait()
""" + make.ind(make.CPU_OUT) + """
    rp = y * 0.00833
    y = y + dy
    j = j + 1
    if j < 3:
        if j < 2:
            waves()
        else:
            wavet()
    elif j < 4:
        mira()
    else:
        mirb()
        j = 0
def waves():
    global a1, a2, s1, c1, s2, c2
    a1 = a1 + d1
    s1 = sin(a1)
    c1 = sin(a1 + 16384)
    a2 = a2 + d2
    s2 = sin(a2)
def wavet():
    global a3, x1, y1, x2, y2, x3, y3, x4, y4, q0, q1, q2, q3
    c = sin(a2 + 16384)
    x2 = s2 * b2
    y2 = c * b2
    x4 = s2 * b4
    y4 = c * b4
    a3 = a3 + d3
    x3 = sin(a3) * b3
    y3 = sin(a3 + 16384) * b3
    x1 = s1 * b1
    y1 = c1 * b1
    z = s1 * k5b
    e = 128 - abs(y1) * k5c
    q0 = pack(k5a + z, e)
    q2 = pack(k5a - z, e)
    z = c1 * k5b
    e = 128 - abs(x1) * k5c
    q1 = pack(k5a + z, e)
    q3 = pack(k5a - z, e)
def mira():
    ts_a = kb
""" + "".join(mirror(i) for i in range(3)) + """def mirb():
    global kb
""" + "".join(mirror(i) for i in range(3, 6)) + """    kb = kb + 8
def mir(v):
    # how much of the picture lies in the mirror's width: 2 to the power of v / 2048 - 12, by the mirror's width
    f = frac(v)
    f = (f * 0.17171 + 10757) * f + 16384
    i = v >> 11
    return ((f * pw[i]) * ks) << 2
def frac(v):
    # what v / 2048 has behind the point
    f = raw(v << 4)
    if f < 0:
        f = f + -32768
    return f
def tint(a, b):
    return (b - a) * q + a
def pack(a, b):
    return (a << 8) + b
""" + cpu38.SIN.replace("25733", "25724")
