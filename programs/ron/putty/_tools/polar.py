"""polar.py: logarithms and angles for the pixel pipeline.

log2(P, x, n)      base-2 logarithm of an unsigned whole number: 10 fraction bits (error 0.0005 rms, 0.002 at most), a constant left out (only differences
                   count: log2(x) + 32 - w). About 5 clocks, no block RAM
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


def angle(P, t, xn, yn, n="an"):
    """t: signed, 10 fraction bits. xn, yn: x / y is negative"""
    a = P.reg(clamp(t.mag, 0, 8 - 2 ** -t.f), n + "_m").u()              # 0 .. 8 octaves
    lo = t.f - 5
    f = lambda i: math.atan(2 ** (i / 32)) / (2 * math.pi) * 16384      # 2048 .. 4096
    tab = [(min(2047, round(f(i)) - 2048) << 5) + min(31, round(f(i + 1) - f(i))) for i in range(256)]
    r = P.rom(tab, a[a.w - 1, lo], n + "_r", w=16)
    m = P.reg(X(P, "row", (r[4, 0], a[lo - 1, 0]), 0, 31 * ((1 << lo) - 1), lo), n + "_i")
    v = P.reg((r[15, 5] + m.q(0)).lim(0, 2048).wide(12), n + "_q").u()
    q = cat(P.k(0), v[11], ~v[11], v[10, 0])                             # 2048 more
    return _quad(P, X(P, "same", (q,), 2048, 4096, 0, 14, False), t.neg, xn, yn, n)


def _quad(P, q, low, xn, yn, n):
    th = P.reg(mux(low, P.k(4096) - q, q).lim(0, 4096), n + "_t").wide(14).u()                       # atan |y| / |x|
    z = th.flip(xn)
    z = cat(z[13] ^ xn, z[12, 0])                                    # 180 degrees less the angle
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
    """the circle followed pixel by pixel (all in pixels): the distance r from the middle of the picture (it changes by one at most from pixel to pixel), the ring it lies in
    (rings of wm + 1 pixels) and how far from the ring's inner edge. No multiplication, no root.
    From the processor for every line, for the pixel two before the first: r0 (whole part of the distance), e0 (distance squared - r0 squared), ri (ring), re (place in the ring)"""
    e0, r0, re, ri, wm = P.par("e0", 0, 4095), P.par("r0", 0, 2047), P.par("re", 0, 1023), P.par("ri", 0, 31), P.par("wm", 0, 1023)

    def emit(t, q):
        D = ["signal tk_e, tk_s, tk_u, tk_n : signed(13 downto 0) := (others => '0');   -- distance squared - r squared; with the next pixel's step; one ring further; one nearer",
             "signal tk_d : signed(12 downto 0) := (others => '0');                   -- by how much the distance squared grows",
             "signal tk_r, tk_m, tk_q : unsigned(10 downto 0) := (others => '0');       -- r, r - 1; r a clock later", "signal tk_up, tk_dn : std_logic := '0';",
             "signal tk_i : unsigned(4 downto 0) := (others => '0');", "signal tk_a : unsigned(9 downto 0) := (others => '0');"]
        C = ["tk_up <= '0'; tk_dn <= '0';", "if p_ax(%d) = '1' then" % (t - 1), "    tk_d <= tk_d + 2;",
             "    if tk_s(13) = '1' then tk_e <= tk_n; tk_r <= tk_r - 1; tk_m <= tk_m - 1; tk_dn <= '1';",
             "    elsif tk_u(13) = '0' then tk_e <= tk_u; tk_r <= tk_r + 1; tk_m <= tk_m + 1; tk_up <= '1';",
             "    else tk_e <= tk_s; end if;",
             "else", "    tk_e <= signed(\"00\" & p_e0); tk_r <= p_r0; tk_m <= p_r0 - 1;",
             "    if s_sd = '1' then tk_d <= to_signed(-722, 13); elsif s_md = '1' then tk_d <= to_signed(-1282, 13); else tk_d <= to_signed(-1922, 13); end if;", "end if;",
             "tk_q <= tk_r;", "if p_ax(%d) = '1' then" % t,
             "    if tk_up = '1' then", "        if tk_a = p_wm then tk_a <= (others => '0'); tk_i <= tk_i + 1; else tk_a <= tk_a + 1; end if;",
             "    elsif tk_dn = '1' then", "        if tk_a = 0 then tk_a <= p_wm; tk_i <= tk_i - 1; else tk_a <= tk_a - 1; end if;", "    end if;",
             "else", "    tk_a <= p_re; tk_i <= p_ri;", "end if;"]
        W = ["tk_s <= tk_e + tk_d;", "tk_u <= tk_s - signed(\"00\" & tk_r & \"1\");", "tk_n <= tk_s + signed(\"00\" & tk_m & \"1\");", "%s <= tk_q & tk_i & tk_a;" % q]
        return D, C, W
    x = P.gen(name, 0, (1 << 26) - 1, 0, emit, 26)
    return x[25, 15], x[14, 10], x[9, 0]


# what the processor needs for the tracker, for the seven timings (1080p 1080i 720p 480p 480i 576p 576i): units a pixel, units a line
DU, LI = [1, 1, 1.5, 2, 2, 2, 2], [1, 2, 1.5, 2.25, 4.5, 1.875, 3.75]


def start():
    """RH_, E_: distance of the first line's start (whole part; 8 x the rest of its square). D_: the square grows by (y + half a line) x D_ from line to line (8 x). Y_: twice the line's
    distance from the middle in pixels = |y| x Y_"""
    r = []
    for u, l in zip(DU, LI):
        x, y = -(1920 if u < 1.4 else 1280 if u < 1.9 else 720) / 2 + .5 - 2, (-540 + l / 2) / u
        s = x * x + y * y
        r.append((int(math.sqrt(s)), round(8 * (s - int(math.sqrt(s)) ** 2)), min(32767, round(32768 * l / (2 * u * u))), round(32768 / (16 * u))))
    return dict(RH_=[q[0] for q in r], E_=[q[1] for q in r], D_=[q[2] for q in r], Y_=[q[3] for q in r])
