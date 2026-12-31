"""SIPHON: the picture pours out of one point and into another"""
import math
from pipe import *
import make, cpu38, polar
TITLE, VERSION = "Siphon", "0.1.0"
DESC = "The picture pours out of one point and into another, copy after copy."
CATS = ["Warp", "Pattern"]
ABOUT = """
The picture pours out of one point of the screen and disappears into another. Between the two it is bent along the lines of force of a magnet: copy
follows copy, tiny at the source, large in the open, tiny again at the drain. The source shines, the drain is black.

Engine:
  picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
  bending  how far along: the logarithm of (distance to the one point) / (distance to the other). Which line of force: the angle under which the two are
           seen. The squares are running sums along the line; two logarithm units, each shared by two numbers on even and odd pixels, one arc tangent table
  copies   a frame round each, a colour for each, every other one negative
"""
KNOBS = [("Copies", 30, "how many copies fit round a point: one to four", None),
         ("Flow", 32, "how fast the picture pours", None),
         ("Spiral", 0, "the lines of force wind up into spirals", None),
         ("Colour Drift", 0, "every copy in its own colour; how strong, and which", None),
         ("Frames", 38, "the frame round every copy, none to very thick", None)]
SWITCHES = [("Direction", "Onwards", "Other Way", "the light point gives and the dark one takes, or the other way round"),
            ("Points", "Stand Still", "Circle", "the two points go round each other"),
            ("Frame Colour", "White", "Black", "the colour of the frames"),
            ("Copies", "All Alike", "Negative", "every other copy is a negative")]
SLIDER = ("Pull", 74, "from the straight picture to two whirlpools close together")
PRESETS = [("Init", {}),
           ("Spiral Stair", dict(k1=55, k2=40, k3=80, k4=45, k5=45, p12=100)),
           ("Dipole", dict(k1=55, k2=35, k3=25, k4=70, k5=30, s8=1, p12=82)),
           ("Black Frames", dict(k1=55, k2=38, k3=45, k4=0, k5=80, s7=1, s9=1, p12=92)),
           ("Every Second", dict(k1=80, k2=45, k3=60, k4=0, k5=30, s10=1, p12=84)),
           ("Leaning In", dict(k1=0, k2=30, k3=20, k4=0, k5=25, p12=24))]
NOTES = dict(mark="Approve",
    what="""The picture pours out of one point of the screen and disappears into another. Between the two it is bent along the lines of force of a magnet: copy follows copy, tiny at the source, large in the open, tiny again at the drain. The source shines, the drain is black, and a frame goes round every copy.""",
    law=dict(K1="1 to 4 copies round each point, with a dead band", K2="22 to 620 units a second (a picture is 1,080 units high), square law", K3="the lines of force turn into spirals: 0 to 1.25 units along for one across",
             K4="tint of every copy: strength 41 to 95 % and the colour it starts from. Below 1 % off", K5="0 = no frames, then 6 to 95 units wide, square law",
             S7="Onwards / Other Way: the flow turns round, and light and dark change places", S8="Stand Still / Circle: the points go round each other, one turn in 26 s", S9="White / Black frames", S10="All Alike / Negative: every other copy is a negative",
             P12="at 0 the points stand far outside the picture and it is almost straight; from 40 % on they are inside, and at 100 % they stand 500 units apart"),
    engine="""
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  distances  the square of the distance to each point: a running sum along the line plus and minus one product that is a counter as well. No multiplication per pixel
  bending    along: log of one distance over the other. Across: the angle under which the two points are seen. Two logarithm units (10 fraction bits, no block RAM), each shared by two numbers
             on even and odd pixels, and one arc tangent table
  copies     two products (copies round the points, points an octave), one for the spiral; frames, tint and negative from the bits above the store's address
  processor  533 of 768 words. A line needs 104 clocks""",
    learned=["The conformal map log((z + a) / (z - a)) needs no division and no square root: distances squared come from counters, their logs are subtracted, the angle comes from the log of two sides.",
             "A logarithm with 8 fraction bits shows: the edges of big copies are serrated by 3 to 6 pixels. 10 fraction bits (a second small table for the slope) take it away for 130 cells a unit.",
             "Numbers that decide where a pole is must be sent with more bits than the steps along the line need, or the picture near the pole shakes from line to line.",
             "A clamp to 3.99 with 3 fraction bits rounds up to 4 and turns over. Clamp to the largest number that exists (3.875)."],
    sketch=["The picture comes from a store of 128 x 128 points (sketch: 160 x 90).",
            "At low slider settings the sketch faded from the straight picture to the bent one. Here the bend itself grows: the two points come in from far outside, so nothing is ever mixed.",
            "The spiral, the flow and the tint follow the slider everywhere, also at 0 %.",
            "The tint has eight colours a round and is a zigzag, not an exact colour wheel; white frames have two steps of light instead of a gradient."],
    checked="""Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; one full-size 1080p picture (Black Frames); the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences). Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period. Not checked: flicker from camera noise (the same store adds none in latex and globule).""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "How restless the tiny copies next to the two points are on a live camera."])

WORDS, SYNC_FF = 768, True
WRAPS = ("sqv", "aa", "ph", "fl2")


def dipole(P, b, a2):
    """p, r: twice a X', twice a Y', q: the distance squared from the middle, all / 8 -> log2 (distance to -a / distance to +a) x 2, the angle, both logs by turns"""
    def emit(t, q):
        return ["signal r_q0 : unsigned(21 downto 0) := (others => '0');", "signal %s_d : unsigned(13 downto 0) := (others => '0');" % q], [
            "if o_q_0 = '1' then r_q0 <= f_put(c_a, 22, 6); end if;",
            "if p_ax(%d) = '1' then" % t, "    %s <= %s + f_sx(%s_d, 22);" % (q, q, q),
            "    if s_sd = '1' then %s_d <= %s_d + 16; elsif s_md = '1' then %s_d <= %s_d + 9; else %s_d <= %s_d + 4; end if;" % ((q,) * 6),
            "else", "    %s <= r_q0;" % q,
            "    if s_sd = '1' then %s_d <= to_unsigned(16384 - 5776, 14); elsif s_md = '1' then %s_d <= to_unsigned(16384 - 5769, 14); else %s_d <= to_unsigned(16384 - 3844, 14); end if;" % (q, q, q),
            "end if;"], []
    P.ports.append("q_0")
    q = P.gen("q", 0, (1 << 22) - 1, 4, emit, 22).q(0)
    p = P.dda("p", 21, 4, -3, signed=True, still=True).q(0)
    r = P.reg(P.dda("r", 21, 4, -3, signed=True, still=True).q(0), "rr")
    qa = P.reg(q + a2.q(0), "qa")
    o = b.odd[0]
    na = P.reg(qa.add(p.flip(o), o), "na")                                # even: to -a, odd: to +a
    na = P.reg(mux(na.neg, P.k(1), na).lim(0, (1 << 21) - 1), "nb")
    t2 = P.reg(a2.q(0) - q, "nt")                                         # a a - distance squared
    o = b.odd[0]
    nb = P.reg(mux(o, t2.mag, r.mag).lim(0, (1 << 20) - 1), "nc")
    la, lb = polar.log2(P, na, "la"), polar.log2(P, nb, "lb")
    return polar.turned(P, la, b.odd[0], "du"), polar.angle(P, polar.turned(P, lb, b.odd[0], "dt"), t2.neg, r.neg), la


def pipe(P, b):
    b.mix()
    f = lambda n, lo, hi, k: P.par(n, lo, hi, k)
    sw, neg, black = P.ext("s_sw", 0, 1), P.ext("s_ng", 0, 1), P.ext("s_bk", 0, 1)
    d, im, la = dipole(P, b, f("a2", 0, 65535, 0).f_(-4))
    u0 = P.mul(d.lim(-21, 21), f("cu", 0, 63.75, 2), "u0", f=4).lim(-900, 900)
    v0 = P.mul(im.s_(14), f("cv", 0, 1024, -2), "v0", f=4)
    tw = P.mul(u0.q(2), f("kt", 0, 2.23, 6), "tw", f=4)
    u = P.reg((u0 - P.par("fl", 0, 1023.9, 4, drop=2) + 63.5).wrap(10), "u1")
    v = P.reg((v0 + tw + 63.5).swrap(9), "v1")
    y, k = b.copy(u.swrap(9), v)
    # a colour for every copy: brightness and the two colours as zigzags over the wheel
    o = b.odd[0]
    h = P.reg((cat(u[13, 11], P.k(0), P.k(0), P.k(0), P.k(0), P.k(0)) + f("hb", 0, 255, 0)).wrap(8), "h")
    zz = P.reg(cat(h[6] ^ o, h[5, 0]).flip(h[7] ^ (h[6] & o)), "zz")
    lz = P.reg(~cat(~h[6], h[5, 0]).flip(~(h[7] ^ h[6])), "zl")
    a4 = f("a4", 0, .94, 4)
    ta = P.mul((zz.f_(7) - .5), a4, "ta", f=6)
    gy = P.reg(P.c(1, 6) - P.mul((lz.f_(7) - (lz.f_(7) >> 3)).q(6), a4, "tg", f=6), "gy")
    k1 = P.reg(clamp(P.mul(k, P.reg(P.c(1, 4) - a4, "a5"), "ka", f=1) + P.mul(y, ta, "kb", f=1), -64, 63.5), "k1")
    y1 = P.mul(y, gy, "yg", f=0)
    n = P.reg((u[11] ^ v[11]) & neg, "nx")
    y1 = P.reg(mux(n, clamp(219 - y1, 0, 255), y1.lim(0, 255)), "y1")
    k1 = P.reg(k1.flip(n), "k1n")
    # the frames
    ed = lambda z: z[9, 0].flip(z[10]).f_(4)
    fr = P.reg(lt(ed(u), f("wu", 0, 9, 4)) | lt(ed(v), f("wv", 0, 12, 4)), "fr")
    sm = P.reg(eq(ed(u).u()[9, 3], 0) | eq(ed(v).u()[9, 3], 0), "sm")
    y1 = P.reg(mux(fr, mux(black, P.k(4), mux(sm, P.k(150), P.k(208))), y1), "y2")
    k1 = P.reg(mux(fr, mux(b.odd[0], P.c(-7, 1), P.c(3, 1)), k1), "k2")
    # light at the source, dark at the drain
    x = P.reg(clamp(P.reg(la.q(8) - f("lc", 0, 31.99, 8), "gx").q(3), -4, 3.875), "gi")
    e = P.lut([round(31 * math.exp(-2 ** (((i ^ 32) - 32 + .5) / 8))) for i in range(64)], x.u(), "ge")
    o = b.odd[0] ^ sw
    s1, s2 = P.reg(mux(o, e.px(1), e), "gs"), P.reg(mux(o, e, e.px(1)), "gd")
    b.out(*b.shade(y1, k1, P.reg(P.k(32) - s2, "gg").f_(5), P.reg(s1.f_(-3), "gl")))


EXTRA_D = "\n    signal s_sw, s_ng, s_bk : unsigned(0 downto 0) := \"0\";\n"
EXTRA_B = "\n    s_sw(0) <= registers_in(6)(0) when rising_edge(clk);\n    s_bk(0) <= registers_in(6)(2) when rising_edge(clk);\n    s_ng(0) <= registers_in(6)(3) when rising_edge(clk);\n"
CPU = make.CPU_HEAD + '''
XS = [-30768, -30768, -30792, -23136, -23136, -23136, -23136]
US = [16384, 16384, 24576, 32767, 32767, 32767, 32767]
QC = [28890, 28890, 28935, 16335, 16335, 16335, 16335]
xs = XS[i]
uk = US[i]
qc = QC[i]
''' + make.glide("k3", "k4", "k5", "p12", k=2) + "\n" + make.hold("k1") + '''
# where the two points stand (a8 = 8 x their distance from the middle) and how many copies go round one (s = 8192 a copy)
s = (((h1 * 0.998) >> 13) << 13) + 8191
if g12 >= 13107:
    z = (g12 - 7209) * 1.28205
    a8 = 8480 - ((z * z) * (24576 - (z >> 1))) * 0.79102
else:
    w = g12 * 2.5
    a8 = 21120 - w * 0.4126
    z = a8 * 1.48927
    s = z + (s - z) * (w * w)
cv = (s >> 7) + 1
# along the lines of force: points an octave; the spiral; the flow, 1/512 point a field
q = s * 0.12410
kt = g3 * 0.00434
r = ((k2 * k2) * 0.03322 + 40) * fs
wd = ((g5 * g5) * 0.00272 + 6) << 3
wu = wd * 0.13333
wv = wd * 0.23704
if tc >= 3:
    q = q * 1.33333
    kt = g3 * 0.003255
    r = r * 1.33333
    wu = wd * 0.17778
if g5 < 328:
    wu = 0
    wv = 0
cu = q >> 5
fr = fr + r
q = fr >> 3
fr = fr - (q << 3)
if s7 < 0:
    q = 0 - q
fl2 = raw(fl2 + q)
fl = fl2
# a colour for every copy
hb = g4 * 0.00703 + 5
q = 0
if g4 >= 328:
    q = g4 * 0.000293 + 6
a4 = q
# the light round the source and the dark round the drain
lc = a8 * 0.2752 + 4326 - (a8 * a8) * 0.4456
# the points go round each other, or back to their places
if s8 < 0:
    ph = raw(ph + fs * 0.00407)
else:
    ph = ph - (ph >> 3)
q = (a8 * a8) << 2
if a8 < 16384:
    q = (a8 << 1) * (a8 << 1)
a2 = q
z = a8
co = 0 - 1
if a8 < 8190:
    z = a8 << 2
    uk = uk >> 2
    co = 0
ac = z * sin(raw(ph + 16384))
an = z * sin(ph)
p_s = ac * uk
r_s = 0 - an * uk
ax = ac * xs
bx = an * xs
y = (lp >> 3) - 17280
dy = lp >> 2
while True:
    t1 = an * y
    t3 = ac * y
    yy = y * y
    ''' + make.CPU_PRE + '''
    wait()
    q_0 = yy + qc
    if co < 0:
        p_0 = t1 + t1 + t1 + t1 + ax + ax + ax + ax
        r_0 = t3 + t3 + t3 + t3 - bx - bx - bx - bx
    else:
        p_0 = t1 + ax
        r_0 = t3 - bx
''' + make.ind(make.CPU_OUT) + '''
    y = y + dy
''' + cpu38.SIN.replace("25733", "25724")
