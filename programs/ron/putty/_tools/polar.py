"""polar.py: logarithms and angles for the pixel pipeline.

log2(P, x, n)      base-2 logarithm of an unsigned whole number: 10 fraction bits (error 0.0005 rms, 0.002 at most), a constant left out (only differences
                   count: log2(x) + 32 - w for w = 17 .. 32 bits, log2(x) + 16 - w for w = 9 .. 16). About 5 clocks, no block RAM
turned(L, odd)     two numbers by turns through one log unit (even pixels a, odd pixels b): log a - log b on every pixel
angle(P, t, xn, yn)  atan2 from t = log2 |y| - log2 |x| and the two signs, 14 bits = a full turn. One block RAM"""
import math
from pipe import *


def log2(P, x, n="lg", F=10):
    w, x = x.w, x.u()
    s, W = [], w
    ks = [k for k in (16, 8, 4, 2, 1) if k < w]
    for j, k in enumerate(ks):
        c = eq(x[W - 1, W - k], 0)
        z = P.k(0)
        x = mux(c, X(P, "cat", (x[W - 1 - k, 0], X(P, "const", (0,), 0, 0, 0, k)), 0, (1 << W) - 1, 0, W), x)
        s.append(c)
        keep = F + k                                                 # what can still be shifted into the F + 1 bits that count
        if W > keep:
            x = x[W - 1, W - keep]
            W = keep
        if j % 2 == 1 or j == len(ks) - 1:
            x = P.reg(x.wide(W), n + "_x%d" % j)
            s[-2 if j % 2 else -1:] = [P.reg(cat(*s[-2 if j % 2 else -1:]), n + "_s%d" % j)]
    e = ~cat(*s)
    m = x[F - 1, 0]                                                  # behind the leading one
    lo = F - 6
    tab = [round(2 ** F * (math.log2(1 + (i + .5) / 64) - (i + .5) / 64)) for i in range(64)]
    k = P.lut(tab, m[F - 1, lo], n + "_k")
    if lo >= 3:                                                      # and its slope between two entries
        dt = [round((1 / (math.log(2) * (1 + (z + .5) / 8)) - 1) * ((l + .5) * 2 ** (lo - 3) - 2 ** (lo - 1))) for z in range(8) for l in range(8)]
        k = P.reg(k + P.lut(dt, cat(m[F - 1, F - 3], m[lo - 1, lo - 3]), n + "_c"), n + "_kc")
    v = P.reg(cat(e, m), n + "_v")
    return P.reg((v + k).lim(0, 2 ** v.w - 1).f_(F), n)


def turned(P, L, o, n="dl"):
    """L: log a on even pixels, log b on odd ones -> log a - log b"""
    d = P.reg(L - L.px(1), n + "_d")
    return P.reg(d.flip(o), n)


def hyp(P, t, n="hy"):
    """t: the difference of the logs of two sides (signed, 10 fraction bits) -> what has to be added to the longer side's log to get the hypotenuse's: log2 sqrt(1 + 4 ** -|t|), 0 .. 0.5.
    No block RAM, 4 clocks"""
    h = lambda z: 512 * math.log2(1 + 4 ** -z)
    a = P.reg(clamp(t.mag.q(9), 0, 4 - 2 ** -9), n + "_a").u()                       # 5 bits: an eighth of an octave, 6 bits between
    v = P.lut([round(h(i / 8)) for i in range(32)], a[10, 6], n + "_v")
    s = P.lut([round(h(i / 8)) - round(h((i + 1) / 8)) for i in range(32)], a[10, 6], n + "_s")
    m = P.mul(P.reg(a[5, 0], n + "_f").f_(6), s, n + "_m", f=0)
    return P.reg((v - m).lim(0, 512), n).f_(10)


def exp2(P, e, lo, f, n="ex"):
    """2 to the power of e (10 fraction bits, unsigned) for e = lo .. lo + 7.999, with f fraction bits. 2^x = 1 + x - 5/16 (1/4 - (x - 1/2)^2): good to 0.6 %, without steps.
    No block RAM, 6 clocks"""
    x = e.u()[9, 0]
    q = P.sq(P.reg(x[8, 3].flip(~x[9]), n + "_q"), n + "_s").u().f_(14)            # (x - 1/2)^2, 0 .. 1/4
    t = P.reg((q + (q << 2)).q(6), n + "_t") >> 4                                  # x 5/16
    m = P.reg(P.reg(P.reg(x, n + "_r").f_(10) + P.c(1 - 5 / 64, 10), n + "_b") + t, n + "_m").lim(1, 2 - 2 ** -10).u()
    k = P.reg((e.u()[e.w - 1, 10] + ((-lo) & 7)).wrap(3).u(), n + "_k")
    up = lambda x, z: x.up(x.f + z).u().f_(x.f)
    a = mux(k[2], up(m, 4), m)
    a = P.reg(mux(k[1], up(a, 2), a), n + "_a")
    return P.reg(mux(k[0], up(a, 1), a).u().f_(10 - lo).q(f), n)


def pow2(P, e, n="pw"):
    """2 to the power of e (10 fraction bits, 0 .. 11.999), a whole number of 12 bits (rounded down): the same curve as exp2, shifted down in four steps. No block RAM, 6 clocks"""
    x = e.u()[9, 0]
    q = P.sq(P.reg(x[8, 3].flip(~x[9]), n + "_q"), n + "_s").u().f_(14)            # (x - 1/2)^2, 0 .. 1/4
    t = P.reg((q + (q << 2)).q(6), n + "_t") >> 4                                  # x 5/16
    m = P.reg(P.reg(P.reg(x, n + "_r").f_(10) + P.c(1 - 5 / 64, 10), n + "_b") + t, n + "_m").lim(1, 2 - 2 ** -10).u()
    k = P.reg((P.k(11) - e.u()[e.w - 1, 10]).wrap(4).u(), n + "_k")
    r = cat(m, P.k(0))
    dn = lambda r, c, z: mux(c, r[11, z].wide(12), r).u()
    r = P.reg(dn(dn(r, k[3], 8), k[2], 4), n + "_a")
    return P.reg(dn(dn(r, k[1], 2), k[0], 1), n)


def angle(P, t, xn, yn, n="an", x=0):
    """t: signed, 10 fraction bits. xn, yn: x / y is negative. x: more bits below the 14 (the table's straight lines go on between its steps)"""
    a = P.reg(clamp(t.mag, 0, 8 - 2 ** -t.f), n + "_m").u()              # 0 .. 8 octaves
    lo = t.f - 5
    f = lambda i: math.atan(2 ** (i / 32)) / (2 * math.pi) * 16384      # 2048 .. 4096
    tab = [(min(2047, round(f(i)) - 2048) << 5) + min(31, round(f(i + 1) - f(i))) for i in range(256)]
    r = P.rom(tab, a[a.w - 1, lo], n + "_r", w=16)
    m = P.reg(X(P, "row", (r[4, 0], a[lo - 1, 0]), 0, 31 * ((1 << lo) - 1), lo), n + "_i")
    v = P.reg((r[15, 5].up(x) + m.q(x)).lim(0, 2048).wide(12 + x), n + "_q").u()
    k = v.w - 1
    q = cat(P.k(0), v[k], ~v[k], v[k - 1, 0])                            # 2048 more
    return _quad(P, X(P, "same", (q,), 2048 << x, 4096 << x, 0, 14 + x, False), t.neg, xn, yn, n, x)


def _quad(P, q, low, xn, yn, n, x=0):
    th = P.reg(mux(low, P.k(4096 << x) - q, q).lim(0, 4096 << x), n + "_t").wide(14 + x).u()             # atan |y| / |x|
    z = th.flip(xn)
    z = cat(z[13 + x] ^ xn, z[12 + x, 0])                            # 180 degrees less the angle
    return P.reg(z.flip(yn), n)


def sine(P, x, n="sn", F=10):
    """x: 14 bits = a full turn -> (size with F fraction bits, unsigned, 0 .. 1; 1 where it is negative). 16 pieces of a quarter turn, straight lines between. No block RAM, 4 clocks"""
    q = x[11, 0].flip(x[12])
    v = [math.sin(i * math.pi / 32) * (2 ** F - 1) for i in range(17)]
    a = P.lut([round(z) for z in v[:16]], q[11, 8], n + "_a")
    s = P.lut([round(v[i + 1] - v[i]) for i in range(16)], q[11, 8], n + "_s")
    m = P.mul(s, P.reg(q[7, 2], n + "_f").f_(6), n + "_m", f=0)
    return P.reg((a + m).lim(0, 2 ** F - 1), n).f_(F), P.reg(x[13], n + "_n")


def tracker(P, name="trk"):
    """the circle followed pixel by pixel: -> (up, down), 1 where the distance from the middle of the picture is one pixel more / less than at the pixel to the left (it never changes by
    more). No multiplication, no root. Whatever depends on the distance is counted with it: P.acc(.., up, down, ..).
    From the processor for every line, for the pixel two before the first: r0, a whole number, and e0 = distance squared - r0 squared - r0, with 0 <= e0 < 2 r0 + 2
    (so the true distance is r0 + 0.5 .. r0 + 1.5)"""
    P.par("e0", 0, 4095), P.par("r0", 0, 2047)

    def emit(t, q):
        D = ["signal tk_e, tk_s, tk_v : signed(13 downto 0) := (others => '0');   -- distance squared - r squared - r; with the next pixel's step; with r moved by one as well",
             "signal tk_w : unsigned(10 downto 0);", "signal tk_d : signed(12 downto 0) := (others => '0');                   -- by how much the distance squared grows",
             "signal tk_r : unsigned(10 downto 0) := (others => '0');", "signal tk_dn : std_logic;"]
        C = ["%s <= \"00\";" % q, "if p_ax(%d) = '1' then" % t, "    tk_d <= tk_d + 2;", "    if tk_s(13) = '1' or tk_v(13) = '0' then tk_e <= tk_v; else tk_e <= tk_s; end if;",
             "    if tk_dn = '1' then tk_r <= tk_r - 1; elsif tk_v(13) = '0' then tk_r <= tk_r + 1; end if;",
             "    %s <= (not tk_s(13) and not tk_v(13)) & tk_dn;" % q,
             "else", "    tk_e <= signed(\"00\" & p_e0); tk_r <= p_r0;",
             "    if s_sd = '1' then tk_d <= to_signed(-722, 13); elsif s_md = '1' then tk_d <= to_signed(-1282, 13); else tk_d <= to_signed(-1922, 13); end if;", "end if;"]
        W = ["tk_s <= tk_e + tk_d;", "tk_dn <= '1' when tk_s(13) = '1' and tk_r /= 0 else '0';                  -- never below 0 (the start is a little rounded)", "tk_w <= tk_r when tk_s(13) = '1' else not tk_r;", "tk_v <= tk_s + signed((1 downto 0 => not tk_s(13)) & tk_w & \"0\");"]
        return D, C, W
    x = P.gen(name, 0, 3, 0, emit, 2)
    return x[1], x[0]


# what the processor needs for the tracker, for the seven timings (1080p 1080i 720p 480p 480i 576p 576i): units a pixel, units a line
DU, LI = [1, 1, 1.5, 2, 2, 2, 2], [1, 2, 1.5, 2.25, 4.5, 1.875, 3.75]


def start():
    """RH_, E_: the first line's r0 and 8 x e0. D_: the square grows by (y + half a line) x D_ from line to line (8 x). Y_: twice the line's
    distance from the middle in pixels = |y| x Y_"""
    r = []
    for u, l in zip(DU, LI):
        x, y = -(1920 if u < 1.4 else 1280 if u < 1.9 else 720) / 2 + .5 - 2, (-540 + l / 2) / u
        s = x * x + y * y
        h = int(math.sqrt(s + .25) - .5)
        r.append((h, round(8 * (s - h * h - h)), min(32767, round(32768 * l / (2 * u * u))), round(32768 / (16 * u))))
    return dict(RH_=[q[0] for q in r], E_=[q[1] for q in r], D_=[q[2] for q in r], Y_=[q[3] for q in r])
