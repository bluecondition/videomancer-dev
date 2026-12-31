"""elem.py: several things that act on the whole picture (blasts, fingers, blobs), seen by turns.

Every pixel looks at one of N of them, at its own true place on the screen. ramp() adds the N numbers of a block of N pixels up and draws straight lines from block to block: the sum
over all of them on every pixel, but 2 N pixels late. So place() and turn() run that far ahead of the picture (and start that much later in the pipeline).

    t = turn(P, 4)                      which one (0 .. 3)
    x = place(P, 4)                     the pixel's place, half units from the middle of the screen
    s = ramp(P, x_of_t, 4, "sx", -511, 511)     the sum, with two more fraction bits

root(P, q)      square root of a whole number of up to 22 bits, one block RAM"""
import math
import numpy as np
from pipe import *
from base38 import step


def _on(t, L):
    return "p_ax(%d) = '1' or p_ax(%d) = '1'" % (t - L, t)


def turn(P, N, name="tn", ahead=None):
    """whose turn it is: 0 .. N - 1 (N a power of two). A counter of its own for every place in the pipeline that asks. ahead: how many pixels it runs ahead (2 x the block's length)"""
    L, n = ahead or 2 * N, (N - 1).bit_length()
    x = P.gen(name, 0, N - 1, 0, lambda t, q: ([], ["if %s then %s <= %s + 1; else %s <= (others => '0'); end if;" % (_on(t, L), q, q, q)], []), n, num=lambda E: (E.x + 2 + L).clip(0) & (N - 1))
    x.a[0].tmin = L + 3
    return x


def place(P, N, name="pl"):
    """half units from the middle of the picture, 2 N pixels ahead (12 bits, signed). SD starts where the others do, 476 (238 units) too far to the left: the processor moves the things there"""
    L = 2 * N

    def emit(t, q):
        return ["signal %s_i : unsigned(2 downto 0) := \"010\";" % q], [step("%s_i" % q, 3, 4, 3, 2), "if %s then %s <= %s + %s_i; else %s <= to_unsigned(4096 - 1924, 12); end if;" % (_on(t, L), q, q, q, q)], []
    x = P.gen(name, -1924, 1957, 1, emit, 12, num=lambda E: -1924 + (E.x + 2 + L).clip(0) * (4 if E.sd else 3 if E.md else 2))
    x.a[0].tmin = L + 3
    return x


def count(P, N, name, ib, f, step):
    """from 0, two pixels before the line, on by the parameter step (P.par, f fraction bits) a pixel; 2 N pixels ahead. ib whole bits"""
    L, W = 2 * N, ib + f
    x = P.gen(name, 0, (1 << W) - 1, f, lambda t, q: ([], ["if %s then %s <= %s + p_%s; else %s <= (others => '0'); end if;" % (_on(t, L), q, q, step, q)], []), W,
              num=lambda E: (E.x + 2 + L).clip(0) * E.par(step))
    x.a[0].tmin = L + 3
    return x


class Ring:
    """a word (w bits, processor ports) for each of N things, in N registers that go round while the line is drawn: at every place in the pipeline one of the N registers holds the word of the thing
    whose turn it is there, so a second reader costs nothing. All rings of a program turn together, a whole number of rounds a line. tap(hi, lo, name) -> these bits.
    serial: the words come in through one entry, always all N of them and in their order, and the ring turns by one with each: one enable for all its registers instead of N (small groups of
    registers with an enable of their own are what the placer finds hardest)"""
    def __init__(s, P, ports, w, serial=False):
        s.P, s.ports, s.w, s.N, s.taps, s.one = P, list(ports), w, len(ports), [], None
        P.ports += s.ports
        if serial:
            s.one = s.ports[0].rstrip("0123456789") + "_in"
            P.alias = {**getattr(P, "alias", {}), **{p: s.one for p in s.ports}}
        P.rings = getattr(P, "rings", []) + [s]

    def tap(s, hi, lo, name, f=0, signed=False):
        N, L, n = s.N, 2 * s.N, hi - lo + 1
        me = len(s.taps)
        reg = lambda k: "r_%s_%d" % (s.ports[0], k)

        def emit(t, q):
            T = [z.t for r in s.P.rings for z in r.taps]
            a, b = min(T), max(T)
            while (b - a + 4 + L) % N:
                b += 1
            D, C = [], []
            if me == 0:
                D = ["signal %s : unsigned(%d downto 0) := (others => '0');" % (reg(k), s.w - 1) for k in range(N)]
                C = ["if o_%s = '1' then %s <= f_put(c_a, %d, 0); elsif p_ax(%d) = '1' or p_ax(%d) = '1' then %s <= %s; end if;" % (p, reg(k), s.w, a - L, b, reg(k), reg((k + 1) % N)) for k, p in enumerate(s.ports)]
                if s.one:
                    C = ["if o_%s = '1' or p_ax(%d) = '1' or p_ax(%d) = '1' then" % (s.one, a - L, b)] + ["    %s <= %s;" % (reg(k), reg(k + 1)) for k in range(N - 1)] + [
                         "    if o_%s = '1' then %s <= f_put(c_a, %d, 0); else %s <= %s; end if;" % (s.one, reg(N - 1), s.w, reg(N - 1), reg(0)), "end if;"]
            return D, C, ["%s <= %s(%d downto %d);" % (q, reg((a - t) % N), hi, lo)]

        def num(E):
            j = (E.x[0] + 2 + L).clip(0) % N
            return (np.stack([E.ports[p][E.lines] for p in s.ports], 1)[:, j] >> lo) & ((1 << n) - 1)
        x = s.P.gen(name, -(1 << (n - 1)) if signed else 0, (1 << (n - 1)) - 1 if signed else (1 << n) - 1, f, emit, n, num=num)
        x.a[0].tmin = L + 3
        s.taps.append(x.a[0])
        return x


def ramp(P, x, N, name, lo, hi, part=None):
    """the sum of N numbers in a row (a block), from block to block on a straight line. lo, hi: what the sum can be. N need not be a power of two: the result is the sum times N / 2^k.
    part = (0, 2) or (1, 2): only the even or the odd numbers of a block"""
    L, k = 2 * N, (N - 1).bit_length()
    l, h = math.floor(lo * 2 ** x.f), math.ceil(hi * 2 ** x.f)
    w = bits(l, h)[0] + (0 if l < 0 else 1)
    sg = "s" if x.s else "z"

    def emit(t, q, x="x"):
        v = dict(q=q, w=w - 1, k=k - 1, W=w + k - 1, n=w, c=_on(t - 1, L), x="f_%sx(%s, %d)" % (sg, x, w), V=w + k, N=N - 1, f=part[0] if part else 0)
        d = ["signal %(q)s_a, %(q)s_p : unsigned(%(w)d downto 0) := (others => '0');      -- the sum so far, the block before",
             "signal %(q)s_g : unsigned(%(n)d downto 0) := (others => '0');            -- how much more the block had than the one before it",
             "signal %(q)s_n : unsigned(%(k)d downto 0) := (others => '0');"]
        c = ["if %(c)s then",
             "    %(q)s_n <= %(q)s_n + 1;" if N == 1 << k else "    if %(q)s_n = %(N)d then %(q)s_n <= (others => '0'); else %(q)s_n <= %(q)s_n + 1; end if;",
             "    %(q)s <= %(q)s + f_sx(%(q)s_g, %(V)d);",
             "    if %(q)s_n = 0 then",
             "        %(q)s_g <= f_sx(%(q)s_a, %(n)d + 1) - f_sx(%(q)s_p, %(n)d + 1);",
             "        %(q)s_p <= %(q)s_a;",
             "    end if;",
             "    if %(q)s_n = %(f)d then",
             "        %(q)s_a <= %(x)s;",
             "    els" + ("e" if part is None else "if %%(q)s_n(0) = '%d' then" % part[0]),
             "        %(q)s_a <= %(q)s_a + %(x)s;",
             "    end if;",
             "else",
             "    %(q)s_n <= (others => '0');", "    %(q)s <= (others => '0');", "    %(q)s_g <= (others => '0');", "    %(q)s_a <= (others => '0');", "    %(q)s_p <= (others => '0');",
             "end if;"]
        return [z % v for z in d], [z % v for z in c], []

    def num(E):
        v = np.broadcast_to(E.val(x), (len(E.lines), E.x.shape[1]))
        c0 = E.M - 2 - L
        assert c0 >= 0, "num.M too small"
        n = (v.shape[1] - c0) // N
        s = v[:, c0:c0 + n * N].reshape(len(E.lines), n, N)[:, :, part[0] if part else 0::part[1] if part else 1].sum(2)
        s = np.concatenate([np.zeros((len(E.lines), 2), np.int64), s], 1)                 # s[:, b + 2] = the sum of block b
        m = np.arange(v.shape[1]) - c0
        b, j = (m - 1) // N, (m - 1) % N + 1
        b = b.clip(0, n - 1)
        r = N * s[:, b] + j * (s[:, b + 1] - s[:, b])
        return np.where(m >= 1, r, 0)
    top = max(abs(l), abs(h)) * N
    g = P.gen(name, -top if l < 0 else 0, top, x.f + k, emit, w + k, dict(x=x), 1, num=num)
    g.a[0].tmin = L + 4
    return g


def root(P, q, n="rt", f=1):
    """the square root of an unsigned whole number of up to 22 bits: f fraction bits (0 .. 2). One block RAM, 7 clocks. Right to 1 in 4000"""
    W, F = 22, 12
    x, s = q.u().wide(W), []
    if x.w > W:
        x = x[W - 1, 0]
    w = W
    for i, k in enumerate((16, 8, 4, 2)):
        c = eq(x[w - 1, w - k], 0) if w > k else P.c(0)
        z = X(P, "const", (0,), 0, 0, 0, k)
        x = mux(c, X(P, "cat", (x[w - 1 - k, 0], z), 0, (1 << w) - 1, 0, w), x).u()
        s.append(c)
        keep = F + sum((16, 8, 4, 2)[i + 1:])
        if w > keep:
            x = x[w - 1, w - keep]
            w = keep
        if i % 2:
            x = P.reg(x.wide(w), n + "_x%d" % i)
            s[-2:] = [P.reg(cat(*s[-2:]), n + "_k%d" % i)]
    k = cat(*s)                                                         # how many pairs of zeros were in front
    v = [math.sqrt(i / 64) * 1024 for i in range(257)]
    tab = [0 if i < 64 else ((min(1023, round(v[i]) - 1024) << 6) + min(63, round(4 * (v[i + 1] - v[i])))) for i in range(256)]
    r = P.rom(tab, x[F - 1, F - 8], n + "_r", w=16)
    m = P.reg(X(P, "row", (r[5, 0], x[F - 9, 0]), 0, 63 * 15, 6), n + "_m")
    one = ~eq(x[F - 1, F - 2], 0)
    y = P.reg(cat(P.reg(one, n + "_1"), P.reg(r[15, 6], n + "_v")).f_(0) + m.q(0), n + "_y").lim(0, 2047).u()                     # 1024 .. 2047 (0 when there is nothing)
    y = cat(y.wide(11), P.k(0, 0)) if f == 1 else y.wide(11) if f == 0 else cat(y.wide(11), P.k(0), P.k(0))
    dn = lambda y, c, z: mux(c, y[y.w - 1, z].wide(y.w), y).u()
    y = P.reg(dn(dn(y, k[3], 8), k[2], 4), n + "_a")
    return P.reg(dn(dn(y, k[1], 2), k[0], 1), n).f_(f)
