"""PLANETOID: the picture as the whole surface of a small world"""
import math
from pipe import *
import make, cpu38, polar
TITLE, VERSION = "Planetoid", "0.1.1"
DESC = "The camera lifts off and looks down, until the picture is the whole surface of a small world with a sky around it."
CATS = ["Warp", "Scene"]
ABOUT = """
The camera lifts off, looks down, and the picture bends round until it is the surface of a small world, with a glowing sky and stars. The other way round it
is a tunnel, with the sky at the end.

Engine:
  picture   stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
  the world a ball seen from above its south pole (stereographic: circles stay circles). Where the camera looks is a matter of where that pole lies on the
            screen; seen from the pole two sums of the second order along the line hold everything: the distance squared, and how far a place lies "ahead"
  round it  atan2 of two such numbers; up: log of the distance squared less log of the two numbers' own distance (a small table), then the same arc tangent table.
            Logarithms by shift and small tables, no block RAM. Round on even pixels, up on odd ones, through one table and one multiplier
  sky       brightness halves with the height above the horizon (a shift and straight lines), the same glow lies on the ground; stars from the bits of the place
"""
KNOBS = [("Copies", 30, "how many times the picture goes round the world, one to five (each time with its mirror image)", None),
         ("Spin", 32, "how fast the world turns", None),
         ("Closeness", 62, "from a small world far away to one that fills the screen", None),
         ("Sky", 55, "colour of the sky and the glow of the horizon. At 0 a pale grey-blue", None),
         ("Height", 50, "how high the picture reaches up into the sky", None)]
SWITCHES = [("View", "Look Down", "Look Up", "the world below, or a tunnel with the sky at its end"),
            ("Tumble", "Steady", "Tumble", "the camera sways and rolls"),
            ("Corkscrew", "Off", "On", "the world is wound up like a screw"),
            ("Sun", "Day", "Night Side", "daylight everywhere, or a sun that goes round")]
SLIDER = ("Lift Off", 90, "from a hand's width above the picture to high over the world")
PRESETS = [("Init", {}),
           ("Tunnel of Trees", dict(k1=30, k2=30, k3=62, k4=28, k5=70, s7=1, p12=100)),
           ("Night Side", dict(k1=48, k2=35, k3=55, k4=60, k5=60, s10=1, p12=100)),
           ("Corkscrew World", dict(k1=65, k2=40, k3=72, k4=88, k5=80, s8=1, s9=1, p12=100)),
           ("Taking Off", dict(k1=20, k2=40, k3=45, k4=52, k5=40, p12=52)),
           ("Two Feet Up", dict(k1=0, k2=28, k3=40, k4=60, k5=45, p12=14))]
NOTES = dict(mark="Approve",
    what="""The camera lifts off, looks down, and the picture bends round until it is the whole surface of a small world: streets run to the pole, people stand on the horizon, and above them glows a sky with stars. Looking up instead, it is a tunnel with the sky at its end. The world turns, and it can tumble, be wound up like a screw, or have a sun that goes round it.""",
    law=dict(K1="1 to 5 copies round the world (each with its mirror image), with a dead band", K2="0.9 to 36 degrees a second, square law", K3="radius of the horizon 190 to 860 units (a picture is 1,080 units high)",
             K4="hue of the sky, the glow and the light on the ground, once round the wheel. Below 1 % a pale grey-blue", K5="how far up the picture reaches: from 14 degrees below the horizon to 60 degrees above it",
             S7="Look Down / Look Up", S8="Steady / Tumble: the camera rolls up to 46 degrees and nods up to 32 degrees either way", S9="Off / On: the world is wound up like a screw, 207 degrees from pole to pole", S10="Day / Night Side: a sun goes round once in 26 s; the dark side is blue",
             P12="eased: from the plain picture with a slight bend, through the bird's eye, to high over the pole"),
    engine="""
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  world      a ball seen from above its south pole (stereographic: circles stay circles). Counted from the place of that pole on the screen, two sums of the second order along the line hold
             everything: the distance squared, and how far a place lies ahead of the pole. No multiplication for either
  round it   the arc tangent of ahead and sideways; up: log of the distance squared less log of those two numbers' own distance, through the same arc tangent table. Round on even pixels, up on
             odd ones, one table and one multiplier for both. Logarithms without block RAM
  sky        brightness halves every so many degrees above the horizon (a shift and straight lines); the same glow lies on the ground. Stars from the bits of the place in the sky
  processor  993 of 1,024 words. A line needs 238 clocks""",
    history="v0.1.1 (2026-12-31): the first and the last pixel column took a quarter of their brightness and colour from wrong places just outside the picture. Now the edge pixel itself is repeated there. Every other pixel is the same as before.",
    learned=["With the pole as the origin, a tilted ball needs no turning in space: pitch only moves the pole across the screen, and what was a 3D rotation becomes two sums.",
             "A sum that should be zero at the pole came out at -114 there: it wrapped round and drew a dot of sky in the middle of the world. An offset, and the pole's own row inside a small disc, took it away.",
             "At 720p a step of one and a half pixels was one too small when halved from a negative number; over 640 pixels that alone made 160.",
             "Ranges given to the compiler are real values, not raw ones: half the range for the sky's colour made it violet and green.",
             "The slowest path was not in this program's own part but in the store's writer, which all of these programs share: a mean, an addition and a clamp in one clock gave 72.79 MHz on HD Analog. One register between them gave 92.95."],
    sketch=["The picture comes from a store of 128 x 128 points (sketch: 160 x 90), so it is a little crisper up and down and softer sideways.",
            "Low down the pole is held within 2,190 units of the middle of the screen, so the first bend with the copies knob high is a little stronger than in the sketch.",
            "The sun lights by longitude only: day and night meet in a line through both poles. In the sketch the light came slightly from below.",
            "The night is a dark blue tint of the picture, not an extra blue light. Stars are single points, always white."],
    checked="""Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; one full-size 1080p picture and its pole enlarged; the distance sum's lowest value over 84 settings in six formats; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences). Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period. Not checked: flicker from camera noise (the same store adds none in latex and globule).""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "How restless the far ground near the pole is on a live camera."])
WORDS, SYNC_FF = 1024, True
WRAPS = ("sqv", "pha", "phb", "phs", "u16")


def pipe(P, b):
    b.mix()
    f = lambda n, lo, hi, k: P.par(n, lo, hi, k)
    look, night = P.ext("s_up", 0, 1), P.ext("s_nt", 0, 1)
    # from the pole below the camera: the distance squared; m: how far ahead (longitude 0), x: how far to the side
    n = P.quad("n", 23, 2, -5, 15, 2, 2, "s_dd").q(0)
    f("tq", -32768, 32767, 0)
    m = P.quad("m", 13, 10, 3, 24, 20, 14, "f_sx(p_tq, 24)", signed=True).q(3)
    x = P.dda("x", 12, 12, 3, signed=True).q(3)
    ln = polar.log2(P, n, "la")
    lb = polar.log2(P, P.reg(mux(b.odd[0], m.mag, x.mag).lim(0, (1 << 15) - 1 >> 0).f_(0), "xb"), "lb")
    t = polar.turned(P, lb, b.odd[0], "dt")
    # odd pixels: log2 of the tangent of half the angle from the pole = log distance squared - log sqrt(m m + x x)
    lh = P.reg(mux(t.neg, lb, lb.px(1)), "lh")
    g = P.rom([min(255, round(256 * math.log2(1 + 2 ** (-i / 64)))) for i in range(512)], clamp(t.mag.q(7), 0, 4 - 1 / 128).u(), "gt", f=9, w=8)
    l2 = P.reg(P.reg(ln - lh, "l1") - P.reg(g + f("lc", 0, 31.99, 10), "gl"), "l2")
    o = b.odd[0]
    mn, xn = P.reg(m.neg, "ms"), P.reg(x.neg, "xs")
    near = P.reg(eq(n[22, 9], 0), "nr")                             # at the pole itself the rounding of the sums would decide
    an = polar.angle(P, P.reg(mux(o, mux(near, P.k(-8), l2), t), "tt"), mn & ~b.odd[0], xn & ~b.odd[0], "an", x=1)
    # even pixels: round the world (a turn = 2^15), odd ones: up from the pole (2^14 = to the other pole); the screw
    th = an.u()[13, 0]
    ia = P.reg((an.u() + P.mul(th, f("tw", 0, 3.98, 6), "tm", f=0).px(-1)).wrap(15).u(), "ia")
    aa = P.reg(mux(b.odd[0], th.wide(15).u().s_(0), ia.s_(0)), "aa")
    bb = P.reg(mux(b.odd[0], f("bv", -2047, 2047, 0), f("bu", 0, 2047, 0)), "bb")
    pr = P.mul(aa, bb, "pr", f=-9)
    v = P.reg(pr.f_(4).lim(-1024, 1023.9) + f("v0", -1024, 1023.9, 4), "v1").lim(-1024, 1023.9)
    u = P.reg((pr.f_(6).q(4) + P.par("u0", 0, 255.99, 4, drop=4)).wrap(8), "u1")
    o = b.odd[0]
    U = P.reg(mux(o, u.px(1), u), "uu")
    V = P.reg(mux(o, v, v.px(-1)), "vv")
    y, k = b.copy(U, clamp(V, 0, 127.9375))
    # above the picture's upper edge (in the tunnel: beyond its lower one) the sky; w: how far, in points
    w = P.reg(V.flip(look) + mux(look, P.k(128), P.k(0)), "ww")
    sky, far = P.reg(w.neg, "sk"), P.reg(~eq(w.mag[9, 7], 0), "fa")
    w3 = P.reg(w.mag.q(2) + (w.mag.q(2) << 1), "w3")
    e = P.reg(mux(sky, w3 >> 6, (w3 >> 4) + 1.5).q(7), "we")
    a = cat(P.k(1), ~e[6, 0])
    a = mux(e[7], a[7, 1], a)
    a = P.reg(mux(e[8], a[7, 2], a), "e1")
    a = mux(e[9], a[7, 4], a)
    E = P.reg(mux(eq(e[e.w - 1, 10], 0), a, P.k(0)), "e2")
    # stars
    h = lambda *q: P.reg(cat(*q), "sh")
    cu, cv = U.u()[11, 6], V.u()[10, 6]
    r = P.reg(cat(*[cu[i] ^ cv[(i + 1) % 5] ^ (cu[(i + 2) % 6] & cv[(i + 3) % 5]) ^ (cu[(i + 1) % 6] & cu[(i + 4) % 6]) for i in range(6)], *[cv[i] ^ cu[(i + 3) % 6] ^ (cv[(i + 2) % 5] | cu[(i + 1) % 6]) for i in range(4)]), "sr")
    st = P.reg(eq(U.u()[5, 2] ^ r[9, 6], 0) & eq(V.u()[5, 2] ^ r[3, 0], 0) & r[4] & far, "st")
    gy = P.mul(E, f("ky", 0, .97, 5), "gy", f=0)
    gc = P.mul(E.f_(8), P.reg(mux(b.odd[0], f("kb", -64, 62, -1), f("kr", -64, 62, -1)), "kc"), "gc", f=1)
    y = P.reg(clamp(mux(sky, mux(st, P.k(190), P.k(0)), y) + gy, 0, 255), "y1")
    k = P.reg(clamp(mux(sky, P.k(0, 1), k) + gc, -64, 63.5), "k1")
    # day and night
    z = P.reg((P.reg(mux(b.odd[0], an.px(1), an)[14, 7], "ih") - f("sn", 0, 255, 0)).wrap(8).u(), "zn")
    g = P.reg(mux(night, clamp(77 - z[6, 0].flip(z[7]), 3, 32), P.k(32)), "ng")
    y, k = b.shade(y, k, g.f_(5))
    b.out(y, P.reg(clamp(k + mux(night & b.odd[0], (32 - g) >> 2, P.k(0)).q(1), -64, 63.5), "nk"), edge=True)      # night is blue


EXTRA_D = "\n    signal s_up, s_nt : unsigned(0 downto 0) := \"0\";\n    signal s_dd : unsigned(14 downto 0) := (others => '0');      -- the second step of the distance squared\n"
EXTRA_B = "\n    s_up(0) <= registers_in(6)(0) when rising_edge(clk);\n    s_nt(0) <= registers_in(6)(3) when rising_edge(clk);\n    s_dd <= to_unsigned(32, 15) when s_sd = '1' else to_unsigned(18, 15) when s_md = '1' else to_unsigned(8, 15);\n"
CPU = make.CPU_HEAD + '''
XS = [-30768, -30768, -30792, -23136, -23136, -23136, -23136]
QC = [28890, 28890, 28935, 16335, 16335, 16335, 16335]
LN = [0, 2048, 3246, 4096, 4755]
LR = [15503, 17371, 18506, 19324, 19964]
SX = [27034, 27034, 27034, 19661, 19661]
NP = [6553, 13107, 19660, 26214, 32767]
TY = [77, 227, 150, 179, 29, 106, 77]
TR = [124, 21, -107, -124, -21, 107, 124]
TB = [-43, -124, -85, 43, 124, 85, -43]
xs = XS[i]
qc = QC[i]
''' + make.glide("k3", "k4", "k5", "p12", k=2) + "\n" + make.hold("k1") + '''
# e: how far the camera has lifted off (32768 = all the way). ln: log2 of the copies round the world (2048 = an octave), at the start only one
j = (h1 * 0.1559) >> 10
p = g12 * 0.998
e = ((p * p) * (24574 - (p >> 1))) << 2
s = min((e * SX[j]) << 1, 16383) << 1
ln = LN[j] * s
# lr: log2 of the world's radius in units
z = g3 * 0.05105 - 586 - (g3 * g3) * 0.0095
l0 = 21003 + z + ln
j = g3 >> 13
l1 = LR[j]
l1 = l1 + (LR[j + 1] - l1) * ((g3 - (j << 13)) << 2)
lr = l0 + (l1 - l0) * e
# the camera's pitch a and roll
a = e >> 1
ro = 0
pha = raw(pha + fs * 0.00458)
phb = raw(phb + fs * 0.003209)
phs = raw(phs + fs * 0.00407)
if s8 < 0:
    a = a + (sin(phb) * e) * 0.17508
    ro = sin(pha) * (e * 0.85 + 4915) * 0.25465
sa = sin(a)
ca = sin(raw(a + 16384))
sr = sin(ro)
cr = sin(raw(ro + 16384))
# where the pole lies: rd from the middle of the screen (1/8 unit)
t = div(abs(ca) >> 1, (sa >> 1) + 16384)
rd = ex(lr + 6144) * t
if ca < 0:
    rd = 0 - rd
kk = (ca * ex(22528 - lr + 22528)) << 2
lc = (lr >> 1) + 6144 - sa * 0.04208 + (sa * sa) * 0.01083
px = 0 - rd * sr
px = (px >> 1) << 1
py = rd * cr
w = (xs >> 2) - px
q = px << 2
qh = (qc >> 1) - (xs * q) + ((q * q) >> 1) + 1
dn = w + 4
sx = cr >> 3
z = sr >> 1
tq = 0 - (kk >> 4)
if tc >= 2:
    dn = w + ((w + 1) >> 1) + 9
    sx = cr * 0.1875
    z = sr * 0.75
    tq = 0 - kk * 0.140625
    if tc >= 3:
        dn = w + w + 16
        sx = cr >> 2
        z = sr
        tq = 0 - (kk >> 2)
wx = w * cr
wm = w * sr
md = z
dk = dn * kk
# up: v = A - B x height; round: copies
l1 = 0 - 822 - g5 * 0.0825 + (g5 * g5) * 0.02069
q = ex(l1 + 30006)
if s7 >= 0:
    q = 16384 - q
z = 8192 + (q - 8192) * e
q = ln - 1682
q = ex(q + (l1 - q) * e + 17717)
if s7 >= 0:
    q = 0 - q
bv = q
v0 = (z >> 3) - 8 - (q << 3)
bu = ex(ln + 16384)
q = 0
if s9 < 0:
    q = e * 0.0045
tw = q
# it turns
r = (((k2 * k2) * 0.411 + 333) * fs) * NP[j]
fr = fr + r
q = fr >> 3
fr = fr - (q << 3)
u16 = raw(u16 + q)
u0 = raw(u16 + 16256)
sn = (phs >> 8)
# the colour of the sky
if g4 >= 328:
    q = g4 * 0.1874
    j = q >> 10
    q = (q - (j << 10)) << 5
    m = j + 1
    z = TY[j]
    ky = (z + (TY[m] - z) * q) >> 3
    z = TR[j]
    kr = (z + (TR[m] - z) * q) >> 2
    z = TB[j]
    kb = (z + (TB[m] - z) * q) >> 2
else:
    ky = 22
    kr = 0 - 3
    kb = 4
y = (lp >> 3) - 17280
dy = lp >> 2
yg = y
dg = dy
if s7 < 0:
    yg = 0 - y
    dg = 0 - dy
while True:
    yy = (yg >> 2) - py
    q = abs(yy)
    if q < 8190:
        q = q << 2
        q = q * q
        n1 = q
        n8 = 0
        q = q >> 3
    else:
        q = (q * q) << 1
        n1 = 0
        n8 = q
    q = ((qh >> 2) + q) * kk
    m1 = wm - q - q - yy * cr
    x1 = wx + yy * sr
    ''' + make.CPU_PRE + '''
    wait()
''' + make.ind(make.CPU_OUT) + '''
    n_0 = qh + qh + n1 + n8 + n8 + n8 + n8 + n8 + n8 + n8 + n8 + 7
    n_d = dn
    m_0 = m1
    m_d = md - dk - dk - dk - dk
    x_0 = x1
    x_s = sx
    y = y + dy
    yg = yg + dg
def ex(v):
    # 2 to the power of v / 2048
    i = v >> 11
    f = (v - (i << 11)) << 4
    m = f * 0.32829 + (f * f) * 0.17171 + 16384
    while i < 14:
        m = m >> 1
        i = i + 1
    return m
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
