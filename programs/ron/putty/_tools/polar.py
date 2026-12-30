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
