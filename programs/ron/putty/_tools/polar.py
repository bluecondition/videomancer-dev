"""polar.py: logarithms and angles for the pixel pipeline.

log2(P, x, n)      base-2 logarithm of an unsigned whole number: 8 fraction bits, a constant left out (only differences count). About 4 clocks, no block RAM
turned(L, odd)     two numbers by turns through one log unit (even pixels a, odd pixels b): log a - log b on every pixel
angle(P, t, xn, yn)  atan2 from t = log2 |y| - log2 |x| and the two signs, 4096 = a full turn. One block RAM"""
import math
from pipe import *


def log2(P, x, n="lg"):
    w, x = x.w, x.u()
    s, W = [], w
    ks = [k for k in (16, 8, 4, 2, 1) if k < w]
    for j, k in enumerate(ks):
        c = eq(x[W - 1, W - k], 0)
        z = P.k(0)
        x = mux(c, X(P, "cat", (x[W - 1 - k, 0], X(P, "const", (0,), 0, 0, 0, k)), 0, (1 << W) - 1, 0, W), x)
        s.append(c)
        keep = 9 + k - 1                                             # what can still be shifted into the 9 bits that count
        if W > keep:
            x = x[W - 1, W - keep]
            W = keep
        if j % 2 == 1 or j == len(ks) - 1:
            x = P.reg(x.wide(W), n + "_x%d" % j)
            s[-2 if j % 2 else -1:] = [P.reg(cat(*s[-2 if j % 2 else -1:]), n + "_s%d" % j)]
    e = ~cat(*s)
    m = x[7, 0]                                                      # behind the leading one
    tab = [round(256 * (math.log2(1 + (i + .5) / 64) - (i + .5) / 64)) for i in range(64)]
    k = P.lut(tab, m[7, 2], n + "_k")
    v = P.reg(cat(e, m), n + "_v")
    return P.reg((v + k).f_(8), n)


def turned(P, L, o, n="dl"):
    """L: log a on even pixels, log b on odd ones -> log a - log b"""
    d = P.reg(L - L.px(1), n + "_d")
    return P.reg(d.flip(o), n)


def angle(P, t, xn, yn, n="an"):
    """t: signed, 8 fraction bits. xn, yn: x / y is negative"""
    a = P.reg(clamp(t.mag, 0, 2047 / 256), n + "_m").u()                 # 0 .. 8 octaves
    f = lambda i: math.atan(2 ** (i / 32)) / (2 * math.pi) * 4096       # 512 .. 1024
    tab = [(min(1023, round(f(i))) << 6) + min(63, round((f(i + 1) - f(i)) * 2)) for i in range(256)]
    r = P.rom(tab, a[10, 3], n + "_r", w=16)
    m = P.reg(X(P, "row", (r[5, 0], a[2, 0]), 0, 63 * 7, 4), n + "_i")
    q = P.reg((r[15, 6] + m.q(0)).lim(0, 1024), n + "_q").wide(12)
    return _quad(P, q, t.neg, xn, yn, n)


def _quad(P, q, low, xn, yn, n):
    th = P.reg(mux(low, P.k(1024) - q, q).lim(0, 1024), n + "_t").wide(12).u()                       # atan |y| / |x|
    z = th.flip(xn)
    z = cat(z[11] ^ xn, z[10, 0])                                    # 180 degrees less the angle
    return P.reg(z.flip(yn), n)
