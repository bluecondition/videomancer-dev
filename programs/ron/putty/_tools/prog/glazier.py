"""GLAZIER: patterned glass slides past in front of the picture. Eight kinds, all made by one engine"""
import math
import numpy as np
from pipe import *
import make, cpu38
TITLE, VERSION = "Glazier", "0.1.0"
DESC = "Patterned glass slides past in front of the picture: ribs, dimples, pyramids, bullseyes, raindrops, cracks."
CATS = ["Warp", "Material"]
ABOUT = """
Patterned glass slides past in front of the picture. Eight kinds: ribbed, hammered, pyramids, bullseye, raindrops, basket weave, wavy and cracked.

Engine:
  picture  the last 32 rows of a picture of 480 x 360 points (4 bits, sharpened, dithered; colour 60 x 30 for the whole picture), read up to 1024 units to the side and 37 up or down
  glass    a map of 32 x 32 places names the two nearest of 16 scattered points; the pixel measures both and takes the nearer one: dimples, drops, shards (and the cracks between them).
           The other patterns have their point in the middle of every cell
  slope    how steep the glass is at a distance from its point: one table with a part for every pattern. Two pixels side by side can look at two panes
  light    from the slope: shadow, a small bright spot, and the colour of the glass
"""
KNOBS = [("Pattern", 5, "ribbed, hammered, pyramids, bullseye, raindrops, basket weave, wavy, cracked: an eighth of the knob each", None),
         ("Size", 45, "how big the pattern is", None),
         ("Slide", 30, "how fast the glass moves past", None),
         ("Stain", 0, "the colour of the glass: clear at 0 %, then round the colour wheel", None),
         ("Light", 45, "how deep the shadows are and how bright the glints", None)]
SWITCHES = [("Second Pane", "Off", "On", "another sheet of the same glass behind it, turned, sliding the other way"),
            ("Glass Is", "Everywhere", "Sliding Door", "all over the picture, or a door that slides to and fro in front of it"),
            ("Fringes", "Off", "On", "red is bent less, blue more"),
            ("Turned", "Straight", "45 Degrees", "the pattern lies straight, or on its corner")]
SLIDER = ("Thickness", 34, "how far the glass bends the picture")
PRESETS = [("Init", {}),
           ("Shattered", dict(k1=95, k2=62, k3=25, k4=56, k5=60, p12=60)),
           ("Rain On Window", dict(k1=56, k2=55, k3=5, k4=0, k5=70, p12=66)),
           ("Old Pub Door", dict(k1=42, k2=60, k3=40, k4=10, k5=60, s8=1, p12=58)),
           ("Pyramids", dict(k1=30, k2=40, k3=35, k4=0, k5=40, s9=1, s10=1, p12=48)),
           ("Two Panes", dict(k1=68, k2=50, k3=45, k4=48, k5=55, s7=1, p12=100))]
NOTES = dict(mark="Approve",
    what="""A sheet of patterned glass slides past in front of the picture. There are eight kinds of glass: ribbed, hammered, pyramids, bullseyes, raindrops, basket weave, wavy and cracked. Every rib, dimple, drop or shard bends the piece of picture behind it, throws a shadow and catches a small bright spot of light. The glass can be stained, a second sheet can slide past behind the first, and the whole thing can be a door that slides to and fro in front of the untouched picture.""",
    law=dict(K1="eight kinds, an eighth of the knob each, in this order: ribbed, hammered, pyramids, bullseye, raindrops, basket weave, wavy, cracked", K2="how big the pattern is: a rib 44 to 206 units wide, a shard 88 to 412, a bullseye 167 to 786 (a picture is 1,080 units high)",
             K3="how fast the glass slides: 6 to 266 units a second, square law", K4="clear glass below 3 %, then once round the colour wheel: red, yellow, green, cyan, blue, magenta, red. Every shard, pyramid and bullseye has a hue of its own near the knob's",
             K5="how deep the shadows are and how bright the glints; also how strong the white line of a crack is", S7="Off / On: another sheet of the same glass behind it, turned by 24 degrees, sliding the other way at 0.6 of the pace. (Raindrops: the small drops lie on it, and bend what the big ones show)",
             S8="Everywhere / Sliding Door: the glass covers the picture, or it is a door with a wooden frame, 1,024 units wide, that slides to and fro in front of it", S9="Off / On: red is bent half as far, blue half as far again, so every bend gets coloured edges",
             S10="Straight / 45 Degrees: the pattern lies straight, or on its corner", P12="how thick the glass is, so how far it bends the picture: the bend grows a little faster than the slider and also with the size of the pattern"),
    engine="""
  picture    the last 32 rows of a picture of 480 x 360 points (4 bits, sharpened and dithered when written), straight lines between the points; colour 60 x 30 for the whole picture. A
             pixel is fetched from up to 1,024 units to the side and 37 units up or down. So the picture on the screen stands 15 rows lower than the camera's
  points     dimples, drops and shards belong to 16 scattered points. A map of 32 x 32 places names the two points that can be the nearest there; the pixel measures the way to both,
             squares it and takes the nearer one. Where both are equally far lies a crack. The other patterns have their point in the middle of every cell
  slope      how steep the glass is = the way to the point times a factor that depends on the squared distance: one table of 256 words (straight lines between them) with a part for ribs,
             dimples, bullseyes, big and middle drops and waves. No root and no division anywhere. Pyramids and shards have a fixed slope for each face
  panes      with a second pane (and always with drops and waves) two pixels side by side look at two layers, and their slopes are added
  light      shadow from the slope along the lamp's direction, a small bright spot where the slope is the lamp's mirror angle; the lamp swings slowly. The stain is a small colour wheel
  processor  760 of 768 words. The field part needs 1,600 clocks, a line about 390 of 858""",
    learned=["The nearest of many scattered points costs two distances a pixel when a small map names the two that matter. 0.18 % of the pixels take the wrong one, all of them where three cracks meet.",
             "Round glass needs no root: slope = way to the middle x F(distance squared), and F comes from a table.",
             "Two layers on alternate pixels, with their slopes added, look like two layers: glass bends the picture smoothly enough.",
             "A place with one fraction bit where the store wanted two showed the picture at twice its size with a dark first column. The store's function now refuses it.",
             "The processor's compiler took == for >=. That gave the second pane half its size here, and SD the wrong widths in Latex (put right in its v0.1.1)."],
    sketch=["Dimples, drops and shards repeat after four cells (sketch: never).", "Raindrops come in three sizes on two layers (sketch: any size).", "Wavy glass is two crossing waves that wind to and fro (sketch: random hills). With a second pane both bend the picture sideways only.",
            "The second pane is turned by 24 degrees and 0.8 as strong (sketch: 31 degrees, 0.7).", "Up and down the picture moves up to 37 units (sketch: 48).", "The door is 1,024 units wide (sketch: 960). In SD it covers more of the picture, because that is only 1,440 units wide.",
            "Sixteen hues, mixed by neighbouring pixels (sketch: any hue). A bullseye has one hue all over.", "Shadows never go below a quarter of the picture's brightness; the lamp swings less far.", "At some places where three cracks meet a small chip of the line is missing."],
    checked="""Six presets on moving clips in the exact simulation of the chip, beside the sketch's; every control at 0 / 50 / 100 %, sixteen extreme settings (all eight patterns at full thickness, smallest and largest size, all switches) and six sizes from 1080p to NTSC and PAL in numbers; the numbers against the exact simulation of the chip, seven whole pictures at 1080p, 720p, 1080i, 480p and NTSC: the same but for 0 to 3 pixels in a thousand; the processor on the simulated chip against its emulator, word by word, in all six presets at NTSC (0 differences). Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 7.7 to 8.5 in the picture; averaged over 4 x 4 pixels 5.7 becomes 5.7 to 6.9. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "Raindrops, bullseyes and cracks have hard edges, one pixel wide; whether they shimmer while the glass slides slowly.",
          "The first 29 rows of the screen show the first 14 rows of the picture at twice their height, because the store needs a few rows before it can reach up and down."])
WORDS, XBITS, SMALL, SYNC_FF = 768, 6, True, True
WRAPS = ("sqv", "p1", "p2", "p3", "p4", "t1", "t2", "t3", "t4", "pl", "pr")

# the sixteen points (row j, column i; 1/32 of a cell) that serve the dimples, the drops and the shards; the pattern repeats after four cells
J = np.array([[[27, 5], [15, 14], [22, 21], [23, 19]], [[12, 11], [19, 15], [22, 26], [12, 13]], [[25, 3], [15, 3], [12, 25], [26, 20]], [[19, 8], [19, 24], [24, 28], [10, 23]]])


def near2():
    """for each of 32 x 32 places (8 x 8 in a cell) the two points that matter there: the nearest ones for most of it. 4 + 4 bits: row, column of the cell a point belongs to"""
    n, s = 32, 6
    p = (np.arange(n * s) + .5) / (8 * s)
    x, y = np.meshgrid(p, p)
    ci, cj = np.floor(x).astype(int), np.floor(y).astype(int)
    D = []
    for k in range(9):
        q = J[(cj + k // 3 - 1) % 4, (ci + k % 3 - 1) % 4] / 32.
        D.append((ci + k % 3 - 1 + q[..., 0] - x) ** 2 + (cj + k // 3 - 1 + q[..., 1] - y) ** 2)
    o = np.argsort(D, 0)
    w = np.stack([((o[0] == k) * 1. + (o[1] == k) * .04).reshape(n, s, n, s).sum((1, 3)) for k in range(9)])
    b = np.argsort(-w, 0)
    r = []
    for j in range(n):
        for i in range(n):
            c = [((j // 8 + b[m, j, i] // 3 - 1) % 4) * 4 + (i // 8 + b[m, j, i] % 3 - 1) % 4 for m in (0, 1)]
            r.append(int(c[0] * 16 + c[1]))
    return r


MAP = near2()
JX, JY = [int(J[k // 4, k % 4, 0]) for k in range(16)], [int(J[k // 4, k % 4, 1]) for k in range(16)]
DROP = [2, 0, 0, 0, 0, 2, 1, 1, 1, 2, 0, 1, 0, 2, 1, 2]                   # how big its drop is: .433, .306, .217 of a cell
TILT = [(27, 0), (-27, 0), (0, 27), (0, -27), (-19, -31), (-22, 29), (29, -28), (-28, -13), (17, 26), (5, -19), (20, 8), (-25, 17), (-16, -22), (-10, 23), (20, -19), (29, 29)]     # 1/256
HUES = [3, 0, 4, 1, 5, 2, 1, 3, 0, 4, 5, 2, 2, 1, 3, 5]                    # how far its colour is from the knob's, sixteenths of the wheel

# how steep the glass is, as a factor of the way to the point (q, in cells): slope = C q F(q^2), F at most 1. The sketch's formulas; slopes are held back: g / (1 + .12 g)
cp = lambda g: g / (1 + .12 * abs(g))


def part(fn, step, n=32):
    """fn(square of the distance) -> the slope there; -> factors"""
    r = []
    for i in range(n):
        d = max(i * step, 1e-4)
        r.append(cp(fn(d)) / math.sqrt(d))
    return r


def bull(d):
    r = 2 * math.sqrt(d)
    if r >= .94:
        return 0.
    return -1.68 / 2 * (-.26 * 26 * r * math.sin(13 * r * r) * (1 - .45 * r) - .55 * r / math.sqrt(1 - r * r))


water = lambda r0: (lambda d: 2 * math.sqrt(d) / r0 / math.sqrt(1 - min(d / r0 ** 2, .985)))
F0 = part(lambda d: 3.571 * math.sqrt(d) / math.sqrt(1 - 3.6 * d), 1 / 128)                 # ribs (and the strips of the basket)
F1 = part(lambda d: -1.023 * math.sqrt(d) / math.sqrt(max(1 - 1.1 * d, .2)), 1 / 32)         # dimples
F2 = part(bull, 1 / 256, 64)
F4 = part(water(.433), 1 / 128)
F5 = part(water(.306), 1 / 256)
F6 = part(lambda d: 1.2 * math.sin(2 * math.pi * math.sqrt(d)), 1 / 128)
top = lambda *t: max(abs(v) for s in t for v in s)
CW = top(F4[:24], F5[:24])
CC = [top(F0) * 1.003, top(F1[:24]), 1.18 * 256 / 27, top(F2) * 1.003, CW * 1.003, 5.0, top(F6) * 1.003, 1.24 * 256 / 31]      # C of every pattern


def words(t, c, rim=99):
    """value (9 bits, 1/256) and the way to the next one (7 bits, 1/256)"""
    v = [max(-255, min(255, round(256 * x / c))) if i < rim else 0 for i, x in enumerate(t)]
    r = []
    for i, x in enumerate(v):
        n = v[i + 1] if i + 1 < min(len(v), rim) else x + (x - v[i - 1] if 0 < i < rim else 0)
        d = max(-64, min(63, n - x))
        d = min(d, 255 - x) if x >= 0 else max(d, -255 - x)
        r.append(((x & 511) << 7) + (d & 127))
    return r


FT = words(F0, CC[0]) + words(F1, CC[1]) + words(F2, CC[3]) + words(F4, CC[4], 24) + words(F5, CC[4], 24) + words(F6, CC[6]) + [255 << 7] * 32
SPOT = [min(15, round(((i if i < 16 else i - 32) + .5) ** 2 / 5)) for i in range(32)]        # the glint: how far from its middle, squared
# the colour wheel: how bright, how colourful (a part of the brightness): Cr, Cb
def wheel(h):
    c = [max(0., min(1., abs((h * 6 + s) % 6 - 3) - 1)) for s in (0, 4, 2)]
    r, g, b = [.286 + .782 * v for v in c]
    y = .299 * r + .587 * g + .114 * b
    return y, .713 * (r - y) / y, .564 * (b - y) / y


WY = [min(31, round(32 * wheel(i / 32)[0])) for i in range(32)]
WR, WB = [[max(-16, min(15, round(16 * wheel(i / 16)[j]))) for i in range(16)] for j in (1, 2)]


def tab(P, t, a, f=0):
    return X(P, "tab", (a, tuple(int(v) for v in t)), min(t), max(t), f)


def pipe(P, b):
    b.mix()
    f = lambda n, lo, hi, k=0: P.par(n, lo, hi, k)
    s7, s8, s9, s10 = [P.ext("s_" + n, 0, 1) for n in ("s7", "s8", "s9", "s10")]
    z = P.k(0)
    mo = f("mo", 0, (1 << 14) - 1)
    free, flat, pyr, bask, wav, bul, oned, drop, hv = [mo[i] for i in range(9)]
    base, sc = mo[11, 9], mo[13, 12]
    two = s7 | drop | wav                                                # pixels in pairs: the even one looks at one pane (or at big drops), the odd one at the other (small drops)
    # where the pixel lies in the glass: cells (four, then it repeats), 1/256
    c = [P.dda(n, 2, 18, 14, fs=17).u() for n in ("pa", "pb", "pc", "pd")]
    par = b.odd[0]
    a1 = P.reg(mux(two & par, c[2][19, 10], c[0][19, 10]), "a1")
    b1 = P.reg(mux(two & par, c[3][19, 10], c[1][19, 10]), "b1")
    # basket: the strips run up in every other cell and across in the others
    sw = bask & ~(a1[8] ^ b1[8])
    a2 = P.reg(cat(a1[9, 8], mux(sw, b1[7, 0], a1[7, 0])), "a2")
    b2 = P.reg(cat(b1[9, 8], mux(sw, a1[7, 0], b1[7, 0])), "b2")
    # three strips in a cell; waves that wind to and fro (parabolas); every other row of bullseyes half a cell further on
    m = P.sq(P.reg(b1[6, 0].flip(~b1[7]), "wm"), "wq").u()[13, 7]
    wv = P.reg((P.k(128) - m).wide(10).flip(b1[8]), "wv").u()
    w = P.reg(mux(bask, cat(z, z, a2[6, 0], z), mux(wav, wv, cat(z, z, b2[8] & bul, P.k(0).wide(7)))), "wa")
    a3 = P.reg(a2.add(w, P.reg(wav & b1[8], "ws")).wrap(10), "a3").u()
    # the two points that matter here, and how far away they are
    M = P.rom(MAP, cat(b2[9, 5], a3[9, 5]), "mp", w=8)
    c1, c2 = mux(free, M[7, 4], cat(b2[9, 8], a3[9, 8])), M[3, 0]
    k1, k2 = P.reg(c1, "k1").u(), P.reg(c2, "k2").u()
    at = lambda t, k, n: P.lut(([16] * 16 + t) if k is c1 else t, cat(free, k) if k is c1 else k, n).wide(5).u()
    off = lambda k, j, p, n: P.reg((cat(k, j, z, z, z) - p).swrap(10), n).f_(8)
    x1, y1 = off(k1[1, 0], at(JX, c1, "j1x"), a3, "x1"), off(k1[3, 2], at(JY, c1, "j1y"), b2, "y1")
    x2, y2 = off(k2[1, 0], at(JX, c2, "j2x"), a3, "x2"), off(k2[3, 2], at(JY, c2, "j2y"), b2, "y2")

    def sq(v, n, off=None):                                              # (one cell at most: the further point is never the nearer one there)
        v = v.wide(10).u()
        m = v[7, 0].flip(v[9]).u() | cat(*[v[8] ^ v[9]] * 8)
        m = P.reg(m if off is None else mux(off, P.k(0).wide(8), m), n + "m")
        return m, P.sq(m.f_(8), n + "q", f=12)
    (mx, sx1), (my, sy1), (_, sx2), (_, sy2) = sq(x1, "x1"), sq(y1, "y1", oned), sq(x2, "x2"), sq(y2, "y2")
    d1, d2 = P.reg(sx1 + sy1, "d1"), P.reg(sx2 + sy2, "d2")
    e = P.reg((d1 - d2).wide(14), "dd").u()                              # its sign: which one is nearer. About 0: the crack between two shards
    pk = free & ~e[13]
    qx, qy = P.reg(mux(pk, x2, x1).swrap(1), "qx"), P.reg(mux(pk, y2, y1).swrap(1), "qy")
    d = P.reg(mux(pk, d2, d1).lim(0, 1.999), "dn").u()
    id_ = P.reg(mux(pk, k2, k1), "id").u()
    cr = P.reg((~e[6, 5]).flip(e[13]).u() & cat(*[free & flat & eq(e[12, 7].flip(e[13]), 0)] * 2), "cr").u()
    # the factor from the table
    dom = lt(my, mx)
    fc = P.reg(cat(~dom, mux(dom, x1.neg, y1.neg)), "fc").u()                # pyramids: the face
    sh = P.reg(mux(drop, tab(P, [k + 1 for k in DROP], id_), sc), "sh").u()   # d x 32, 128, 256, 512
    ia = mux(pyr, cat(z, z, fc), id_)
    tx, ty = P.lut([t[0] for t in TILT], ia, "tx", f=8), P.lut([t[1] for t in TILT], ia, "ty", f=8)
    over = d[12] | ((sh[0] | sh[1]) & (d[11] | d[10])) | (sh[1] & d[9] & ~bul) | (sh[1] & sh[0] & d[8])
    ix = P.reg(mux(over, P.k(511), mux(sh[1], mux(sh[0], cat(d[7, 0], z), d[8, 0]), mux(sh[0], d[9, 1], d[11, 3]))), "ix").u()
    sl = P.reg(base | cat(z, z, (bul & d[9]) | (drop & sh[1] & ~sh[0])), "sl").u()
    r = P.rom(FT, cat(sl, ix[8, 4]), "ft", w=16)
    F = P.reg((r[15, 7].s_(8) + P.mul(r[6, 0].s_(8), ix[3, 0].f_(4), "fm")).q(7).lim(-1, .9999), "fv")
    big = sh[1] & sh[0]
    vx = P.reg(mux(flat, tx, mux(big, (qx << 1).swrap(1), qx)), "vx")
    vy = P.reg(mux(flat, ty, mux(oned & ~bask, P.c(0, 8), mux(big, (qy << 1).swrap(1), qy))), "vy")
    gx, gy = P.mul(vx, F, "gx", f=8), P.mul(vy, F, "gy", f=8)
    # the second pane's slope is added (the small drops only where there is no big one)
    par = b.odd[0]
    first = ~two | ~par
    o = P.reg(sw, "so") | (wav & ~s7 & par)
    gx, gy = P.reg(mux(o, gy, gx).lim(-.75, .75), "hx"), P.reg(mux(o, gx, gy).lim(-.75, .75), "hy")
    more = P.reg(two & ~(drop & ~s7 & ~eq(r[15, 7], 0)), "more")
    gx, gy = [P.hold(g + mux(more, g.px(-1), P.c(0)), first, n) for g, n in ((gx, "ix2"), (gy, "iy2"))]
    # only inside the door; turned back when the pattern lies on its corner
    xd = P.reg(b.across().q(0) - P.par("dl", -1024, 1023, 0, drop=5), "xd").wide(12).u()
    in_ = eq(xd[11, 10], 0)
    cov = P.reg(~s8 | in_, "cov")
    gx, gy = P.reg(mux(cov, gx + mux(s10, gy, P.c(0)), P.c(0)).lim(-2, 1.999), "rx"), P.reg(mux(cov, gy - mux(s10, gx, P.c(0)), P.c(0)).lim(-2, 1.999), "ry")
    # how far the picture is moved. Fringes: red pixels half as far, blue ones half as far again
    dx = P.reg(clamp(P.mul(gx, f("wax", 0, 511), "dxm", f=6).f_(3).q(0), -1024, 1023), "dx")
    par = b.odd[0]
    dx = P.reg(dx.add(mux(s9, (dx >> 1).q(0), P.c(0)).wide(12).flip(~par), ~par), "dxf")
    u = P.reg((b.along() + dx.up(2)).lim(-1600, 3500), "c_u")             # (the store wants quarters of a unit)
    # up and down: in 1/16 rows, as far as the store reaches on this line
    e = P.reg(clamp((P.mul(P.reg(gy.mag.q(7), "ym"), f("way", 0, 255), "eym")).u()[15, 3], 0, 255), "ey").u()
    lm = f("lm", 0, 255)
    dy = P.reg(mux(lt(e, lm), e, lm).wide(9).flip(gy.neg).s_(4).lim(-13.5, 13.5), "dy")
    y, k = b.ring(dx, dy, u=u)
    # light: shadow on the slopes that turn away, a glint where the lamp is mirrored
    dk = P.reg(clamp(P.reg(P.mul(gx.q(6), f("cx", 0, 3.9375, 4), "lx", f=6) + P.mul(gy.q(6), f("cy", 0, 3.9375, 4), "ly", f=6), "ls").flip(P.c(1)), 0, 63 / 64), "dk").u()
    sh = ~(dk & cat(P.k(3), *[~(dk[5] & dk[4])] * 4))                     # (never darker than a quarter)
    gl = [P.lut(SPOT, clamp(P.reg(g - h, "e" + n), -16 / 256, 15 / 256).u(), "s" + n) for g, h, n in ((gx, f("hx", -.25, .249, 8), "gx"), (gy, P.c(17 / 256, 8), "gy"))]
    gl = P.reg(clamp(P.k(15) - P.reg(gl[0] + gl[1], "gq"), 0, 15), "gl").u()
    cr = P.hold(cr | (cat(more, more) & cr.px(-1)), first, "crh").u()
    li = P.reg(mux(cov, gl | cat(cr, z, z), P.c(0)), "li").u()
    # the colour of the glass; every shard, pyramid and bullseye has its own
    hb = f("hb", 0, 127)
    st = ~eq(hb[6, 2], 0)                                                # (below 3 % the glass is clear)
    of = P.hold(P.reg(mux(hv, tab(P, HUES, id_), P.c(0)), "of").wide(3).u(), first, "ofh").u()
    h = P.reg(cat((hb[6, 3] + of).wrap(4).u(), hb[2, 0]), "hh").u()
    od = b.odd
    h4 = P.reg((h + cat(od[1] ^ b.lp, b.lp, z)).wrap(7), "h4").u()[6, 3]     # (sixteen colours, mixed by neighbouring pairs of pixels)
    fl = P.reg(s8 & in_ & (eq(xd[9, 4], 0) | eq(xd[9, 4], 63)), "fl")       # the door's frame
    on = st & cov & ~fl
    yt = P.reg(mux(on, tab(P, WY, h[6, 2], 5), P.c(31 / 32, 5)), "yt")
    ct = P.reg(mux(on, tab(P, WR + WB, cat(b.odd[0], h4), 4), mux(fl, mux(b.odd[0], P.c(-3 / 16, 4), P.c(2 / 16, 4)), P.c(0))), "ct")
    g = P.reg(mux(fl, P.c(0), P.mul(sh.f_(6), yt, "gn", f=6)), "gm")
    s = P.mul(li, f("kl", 0, 15), "sl2")
    s = P.reg(mux(fl, mux(fl.px(2) & fl.px(-2), P.c(120), P.c(40)), s), "sm")
    # the picture behind it
    fr = P.reg(mux(s9, y - y.px(1), P.c(0)), "fr")
    k = P.reg(clamp(k + (fr >> 2).q(1), -64, 63.5), "k1f")
    y1 = P.mul(y, g, "sh_y", f=0).lim(0, 255)
    y = P.reg(clamp(y1 + s.q(0), 0, 255), "ys")
    t = P.mul(cat(y1.u()[7] | fl, y1.u()[6, 3]), ct, "tc").f_(1).q(0)                       # (light is white)
    k = P.reg(clamp(P.mul(k.q(0), g.q(4), "sh_c", f=0) + t, -128, 127), "ks")
    b.out(y, k)


EXTRA_D = "\n    signal s_s7, s_s8, s_s9, s_s10 : unsigned(0 downto 0) := \"0\";\n"
EXTRA_B = "\n" + "".join("    s_s%d(0) <= registers_in(6)(%d) when rising_edge(clk);\n" % (i + 7, i) for i in range(4))
fl_ = lambda *n: sum({"free": 1, "flat": 2, "pyr": 4, "bask": 8, "wav": 16, "bull": 32, "oned": 64, "drop": 128, "hv": 256}[k] for k in n)
MO = [fl_("oned") + (0 << 9) + (1 << 12), fl_("free") + (1 << 9), fl_("flat", "pyr", "hv") + (7 << 9), fl_("bull", "hv") + (2 << 9) + (2 << 12), fl_("free", "drop") + (4 << 9),
      fl_("bask", "oned") + (1 << 12), fl_("wav", "oned") + (6 << 9) + (1 << 12), fl_("free", "flat", "hv") + (7 << 9)]
FX, FY = [1.6, 1.5, 1.15, .42, 1.064, 1.05, 1.1, .8], [1.6, 1.5, 1.15, .42, .836, 1.05, .42, .8]
CPU = "mot = %s\nfxt = %s\nfyt = %s\nct = %s\n" % (MO, [round(7490 * v) for v in FX], [round(7490 * v) for v in FY], [round(1024 * v) for v in CC]) + \
    make.CPU_HEAD.replace("x0t = [28800, 28800, 28800, 16200, 16200, 16200, 16200]\n", "").replace("x0 = x0t[i]\n", "x0 = 28800\n") + make.RING_HEAD + make.glide("k2", "k4", "k5", "p12", k=2) + "\n" + make.hold("k1") + '''
ud = 8192
xl = -30720
if i == 2:
    ud = 12288
if i >= 3:
    ud = 16384
    xl = -23040
    x0 = 16200
m = h1 >> 12
# cells a unit (x 524288) of the first pane and of the second (or of the small drops, the second wave). v: 70 units / size, on two parabolas
s = 32767 - g2
s = s * s
v = (s * 0.362 + 13959) * s + 6947
u = fxt[m] * v
v = fyt[m] * v
c = 32767
s = 0
if s10 < 0:
    c = 23170
    s = c
w = c
ca = u * c
ma = u * s * -1.0
cb = v * s
mb = v * c
if m == 4:
    u = u * 2.3
    v = v * 2.3
if m == 6:
    c = 3277
    s = 32600
    u = u * 0.8
if s7 < 0:
    w = w * 0.8
    c = 29920
    s = -13362
cc = u * c
mc = u * s * -1.0
cd = v * s
md = v * c
# how far it bends, and how the light sees the slopes
s = ct[m] * w
v = min(((g12 * (g2 * 0.5083 + 4480)) * (g12 * 0.38 + 20316)) * s, 7100)
wax = v * 0.0719
way = min((v * xl) * -0.1422, 255)
u = (((g12 * 0.37 + 8192) * (g5 * 0.7143 + 9362)) * (g5 * 0.65 + 11469)) * s
cy = min(u * 0.0135, 63)
# the lamp and the door swing, the glass slides
w = (k3 * 0.01425 + 195) * fs
pl = raw(pl + w)
pr = raw(w * 0.7143 + pr)
s = sin(pl)
cx = min((u * (s * 0.23 + 25199)) * 0.0135, 63)
hx = s * 0.00039 + 13
v = ((k3 * k3) * -0.4336 - 326) * fs
if s8 < 0:
    u = sin(pr) * (xl + 16384) - 16384
    v = (lo - u) << 5
    lo = u
    dl = u
p1 = raw(v * ca + p1)
p2 = raw(v * cb + p2)
if s7 < 0:
    v = v * -0.6
p3 = raw(v * cc + p3)
p4 = raw(v * cd + p4)
qa = ca * xl
qb = cb * xl
qc = cc * xl
qd = cd * xl
ca = ca * ud
cb = cb * ud
cc = cc * ud
cd = cd * ud
kl = g5 * 0.00037 + 3
hb = g4 * 0.003672
mo = mot[m]
y = (lp >> 3) - 17280
while True:
    ''' + make.CPU_PRE + "\n" + make.ind(make.RING_PRE) + '''
    wq = min(d * 0.33334, cf * -0.147 + 334)
    fo = (p - o) * 0.33334
    ga = max(p * cf - 5, 4)
    t1 = raw(((y * ma + qa) << 5) + p1)
    t2 = raw(((y * mb + qb) << 5) + p2)
    t3 = raw(((y * mc + qc) << 5) + p3)
    t4 = raw(((y * md + qd) << 5) + p4)
    wait()
    pa_0 = t1
    pa_s = ca
    pb_0 = t2
    pb_s = cb
    pc_0 = t3
    pc_s = cc
    pd_0 = t4
    pd_s = cd
    ''' + make.CPU_OUT.replace("\n", "\n    ") + '''
    bl = b
    vb = fo
    vc = ga
    lm = wq
    y = y + (lp >> 2)
''' + cpu38.SIN.replace("25733", "25724")
