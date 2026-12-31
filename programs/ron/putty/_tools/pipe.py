"""pipe.py: a pixel pipeline written in Python, turned into VHDL.

Numbers are whole numbers with f fraction bits and a known range (lo .. hi, in units of the last bit), so every width comes out by itself.
A register is one clock. The compiler places every register in time (least delay flip-flops, by a linear programme) and adds the delays.

    P = Pipe()
    x  = P.dda("u", ibits=8, f=14, f0=6)         an accumulator along the line: start and step are written by the processor (ports u_0, u_s)
    g  = P.par("gain", 0, 1, 7)                  a number the processor writes between two lines (port gain)
    s  = P.reg(x + g)                             a register
    m  = P.mul(x, g, f=8)                         a product, as many clocks as it needs
    r  = P.rom(table, addr, f=8)                  block RAM table (2 clocks)
Expressions: + - * by a power of two (<< >>: only the point moves), & | ^ ~ on equal widths, x[hi, lo], x[i], x.q(f) drop fraction bits, x.wrap(n) the low n whole bits,
mux(c, a, b), lt ge eq, clamp(x, lo, hi), cat(a, b), x.px(k): the same signal k pixels to the left (k < 0: to the right)."""
import math
import numpy as np


def bits(lo, hi):
    """width of the range, and whether it is signed"""
    if lo >= 0:
        return max(1, int(hi).bit_length()), False
    return max(int(hi).bit_length(), int(-lo - 1).bit_length()) + 1, True


class X:
    __slots__ = ("k", "a", "lo", "hi", "f", "w", "s", "P")

    def __init__(s, P, k, a, lo, hi, f=0, w=None, sg=None):
        lo, hi = int(lo), int(hi)
        assert lo <= hi, (k, lo, hi)
        s.P, s.k, s.a, s.lo, s.hi, s.f = P, k, a, lo, hi, f
        s.w, s.s = bits(lo, hi)
        if w is not None:
            assert w >= s.w, (k, w, s.w)
            s.w = w
        if sg is not None:
            if sg and not s.s:
                s.w = max(s.w + 1, w or 0)
            s.s = sg

    # ---- arithmetic
    def _al(s, o):
        o = s.P.c(o, s.f) if not isinstance(o, X) else o
        f = max(s.f, o.f)
        return s.up(f), o.up(f), f

    def up(s, f):
        """more fraction bits (zeros)"""
        if f == s.f:
            return s
        assert f > s.f, "up"
        d = f - s.f
        if s.k == "const":
            return X(s.P, "const", (s.a[0] << d,), s.lo << d, s.hi << d, f)
        return X(s.P, "pad", (s, d), s.lo << d, s.hi << d, f, s.w + d, s.s)

    def q(s, f):
        """drop fraction bits (towards minus infinity)"""
        if f >= s.f:
            return s.up(f)
        d = s.f - f
        if s.k == "const":
            return X(s.P, "const", (s.a[0] >> d,), s.lo >> d, s.hi >> d, f)
        return X(s.P, "bits", (s, s.w - 1, d), s.lo >> d, s.hi >> d, f, None, s.s) if s.w > d else s.P.c(0, f)

    def __add__(s, o):
        a, b, f = s._al(o)
        return X(s.P, "add", (a, b), a.lo + b.lo, a.hi + b.hi, f)
    __radd__ = __add__

    def __sub__(s, o):
        a, b, f = s._al(o)
        return X(s.P, "sub", (a, b), a.lo - b.hi, a.hi - b.lo, f)

    def __rsub__(s, o):
        return s.P.c(o, s.f) - s

    def __neg__(s):
        return s.P.c(0, s.f) - s

    def __lshift__(s, n):
        return X(s.P, "same", (s,), s.lo, s.hi, s.f - n, s.w, s.s)

    def __rshift__(s, n):
        return X(s.P, "same", (s,), s.lo, s.hi, s.f + n, s.w, s.s)

    def add(s, o, c):
        """s + o + carry bit c (one adder)"""
        a, b, f = s._al(o)
        return X(s.P, "addc", (a, b, c), a.lo + b.lo, a.hi + b.hi + 1, f)

    # ---- bits
    def __getitem__(s, i):
        hi, lo = i if isinstance(i, tuple) else (i, i)
        assert s.w > hi >= lo >= 0, ("slice", hi, lo, s.w)
        return X(s.P, "bits", (s, hi, lo), 0, (1 << (hi - lo + 1)) - 1)

    @property
    def neg(s):
        """the sign bit"""
        return s[s.w - 1] if s.s else s.P.c(0)

    def _bit(s, o, k):
        o = s.P.c(o) if not isinstance(o, X) else o
        w = max(s.w, o.w)
        return X(s.P, k, (s, o), 0, (1 << w) - 1, 0)

    def __and__(s, o): return s._bit(o, "and")
    def __or__(s, o): return s._bit(o, "or")
    def __xor__(s, o): return s._bit(o, "xor")
    def __invert__(s): return X(s.P, "not", (s,), 0, (1 << s.w) - 1, 0)

    def flip(s, c):
        """all bits turned over where c is 1 (the same width; for a signed number this is -x-1)"""
        return X(s.P, "flip", (s, c), min(s.lo, -s.hi - 1) if s.s else 0, max(s.hi, -s.lo - 1) if s.s else (1 << s.w) - 1, s.f, s.w, s.s)

    def wrap(s, n):
        """modulo 2^n whole units, unsigned"""
        w = n + s.f
        if s.w <= w and not s.s:
            return s
        t = s if s.w >= w else X(s.P, "ext", (s,), -(1 << (w - 1)), (1 << (w - 1)) - 1, s.f)
        return X(s.P, "bits", (t, w - 1, 0), 0, (1 << w) - 1, s.f)

    def swrap(s, n):
        """modulo 2^n whole units, signed: -2^(n-1) .. 2^(n-1)"""
        w = n + s.f
        if s.w <= w:
            return s
        return X(s.P, "bits", (s, w - 1, 0), -(1 << (w - 1)), (1 << (w - 1)) - 1, s.f)

    def lim(s, lo, hi):
        """a promise that the number stays inside lo .. hi (in its own units, real numbers)"""
        lo, hi = max(s.lo, math.floor(lo * 2 ** s.f)), min(s.hi, math.ceil(hi * 2 ** s.f))
        w, sg = bits(lo, hi)
        return X(s.P, "bits", (s, w - 1, 0), lo, hi, s.f) if w < s.w else X(s.P, "same", (s,), lo, hi, s.f, s.w, s.s)

    def wide(s, w):
        """at least w bits"""
        return s if s.w >= w else X(s.P, "ext", (s,), s.lo, s.hi, s.f, w, s.s)

    @property
    def mag(s):
        """how far from 0, without the sign (one step less on the negative side)"""
        if not s.s:
            return s
        z = s.flip(s.neg)
        return X(s.P, "bits", (z, s.w - 2, 0), 0, max(s.hi, -s.lo - 1), s.f)

    def u(s):
        """the bits as an unsigned whole number"""
        return X(s.P, "same", (s,), 0, (1 << s.w) - 1, 0, s.w, False)

    def f_(s, f):
        """the same bits, the point somewhere else"""
        return X(s.P, "same", (s,), s.lo, s.hi, f, s.w, s.s)

    def s_(s, f=0):
        """the same bits read as a signed number with f fraction bits"""
        return X(s.P, "same", (s,), -(1 << (s.w - 1)), (1 << (s.w - 1)) - 1, f, s.w, True)

    def px(s, k):
        """the value this signal has k pixels to the left"""
        if s.k == "reg" or s.k == "av":
            return X(s.P, s.k, (s.a[0], s.a[1] + k), s.lo, s.hi, s.f, s.w, s.s)
        if s.k in ("const", "par"):
            return s
        r = X(s.P, s.k, tuple(y.px(k) if isinstance(y, X) else y for y in s.a), s.lo, s.hi, s.f, s.w)
        r.s = s.s
        return r


def cat(*a):
    w = sum(x.w for x in a)
    return X(a[0].P, "cat", a, 0, (1 << w) - 1, 0, w)


def mux(c, a, b):
    P = c.P
    if not isinstance(a, X):
        a = P.c(a, b.f if isinstance(b, X) else 0)
    if not isinstance(b, X):
        b = P.c(b, a.f)
    f = max(a.f, b.f)
    a, b = a.up(f), b.up(f)
    if c.k == "const":
        return a if c.a[0] else b
    return X(P, "mux", (c, a, b), min(a.lo, b.lo), max(a.hi, b.hi), f)


def lt(a, b):
    if not isinstance(b, X):
        b = a.P.c(b, a.f)
    f = max(a.f, b.f)
    return X(a.P, "lt", (a.up(f), b.up(f)), 0, 1)


def ge(a, b):
    return ~lt(a, b)


def eq(a, b):
    if not isinstance(b, X):
        b = a.P.c(b, a.f)
    f = max(a.f, b.f)
    return X(a.P, "eq", (a.up(f), b.up(f)), 0, 1)


def clamp(x, lo, hi):
    """lo, hi real numbers. A range 0 .. 2^n - 1 (in the last bit) costs only a glance at the top bits"""
    l, h = math.floor(lo * 2 ** x.f + .5), math.floor(hi * 2 ** x.f + .5)
    P = x.P
    if x.lo >= l and x.hi <= h:
        return x
    n = (h + 1).bit_length() - 1
    if l == 0 and h + 1 == 1 << n:
        if x.s:
            top = x[x.w - 1]
            if x.w - 1 > n:
                over = X(P, "any", (x[x.w - 2, n],), 0, 1)
                return X(P, "sat0", (x, n, top, over), 0, h, x.f)
            return X(P, "sat0", (x, n, top, P.c(0)), 0, h, x.f)
        over = X(P, "any", (x[x.w - 1, n],), 0, 1)
        return X(P, "sat0", (x, n, P.c(0), over), 0, h, x.f)
    if l == -h - 1 and h + 1 == 1 << n and x.s:
        return X(P, "sats", (x, n), l, h, x.f)
    r = x
    if x.hi > h:
        r = mux(lt(P.k(h, x.f), x), P.k(h, x.f), r)
    if x.lo < l:
        r = mux(lt(x, P.k(l, x.f)), P.k(l, x.f), r)
    return X(P, "cut", (r,), max(l, x.lo), min(h, x.hi), x.f)


def net(x, i, memo={}):
    """a name for the wire that carries bit i of x: (register, pixels to the left, bit), "0" / "1", or something of its own. Registers that only hand a bit on do not
    count: the synthesis merges them. Above the top: the sign bit, or 0"""
    if i >= x.w:
        if not x.s:
            return "0"
        i = x.w - 1
    key = (id(x), i)
    if key in memo and memo[key][1] is x:
        return memo[key][0]
    k, a = x.k, x.a
    if k == "const":
        r = str((a[0] >> i) & 1)
    elif k == "reg":
        n, d = a
        r = (n.name, d, i)
        if n.kind == "reg" and getattr(n, "e", None) is not None and not getattr(n, "held", False):
            q = net(n.e, i)
            r = q if isinstance(q, str) else (q[0], q[1] + d, q[2]) if len(q) == 3 else r
    elif k == "par":
        r = (a[0], 0, i, "par")
    elif k in ("same", "cut", "ext"):
        r = net(a[0], i)
    elif k == "pad":
        r = "0" if i < a[1] else net(a[0], i - a[1])
    elif k == "bits":
        r = net(a[0], a[2] + i)
    elif k == "cat":
        j = i
        for y in reversed(a):
            if j < y.w:
                r = net(y, j)
                break
            j -= y.w
    elif k == "mux" and net(a[1], i) == net(a[2], i):
        r = net(a[1], i)
    elif k == "add" and _twins(x) is not None and i > _twins(x):
        r = net(a[0], a[0].w)
    else:
        r = (id(x), 0, i, "x")
    memo[key] = (r, x)
    return r


def _twins(x):
    """a sum of two signed numbers with the same sign wire: the place from which on both hold only that wire (None: no such thing). Any other wire that
    stands on both sides at the same place would send the stock router round in circles for ever: stop here"""
    a, b = x.a[:2]
    A, B = [net(a, i) for i in range(x.w)], [net(b, i) for i in range(x.w)]
    d = [i for i in range(x.w) if A[i] == B[i] and not isinstance(A[i], str)]
    if not d:
        return None
    m = d[0]
    assert d == list(range(m, x.w)) and len(set(A[m:])) == 1 and m > 0, ("one wire on both sides of an adder", d, x.w, A[d[0]])
    return m


class Node:
    def __init__(s, name, kind, lat=1):
        s.name, s.kind, s.lat, s.refs, s.t, s.D, s.fix, s.tmin = name, kind, lat, [], None, 0, None, 0


class Pipe:
    def __init__(s, late=0, pre="n_", wp="w"):
        """pre, wp: how the names of its registers and wires start (a second pipeline beside the first needs others)"""
        s.pre, s.wp = pre, wp
        s.nodes, s.names, s.pars, s.ports, s.roms, s.code, s.decl, s.outs = [], set(), {}, [], [], [], [], []
        s.sinks, s.same, s.after, s.pairs = [], [], [], []

    # ---- constants, parameters
    def k(s, v, f=0):
        return X(s, "const", (int(v),), int(v), int(v), f)

    def c(s, v, f=0):
        """a real constant with (at least) f fraction bits"""
        if isinstance(v, X):
            return v
        if float(v) == int(v):
            while f > 0 and int(v) == 0:
                f = 0
            return X(s, "const", (int(v) << max(f, 0),), int(v) << max(f, 0), int(v) << max(f, 0), max(f, 0))
        q = math.floor(v * 2 ** f + .5)
        return X(s, "const", (q,), q, q, f)

    def nm(s, n, d="n"):
        if n is None:
            n = "%s%d" % (d, len(s.nodes))
        while n in s.names:
            n += "x"
        s.names.add(n)
        return n

    def par(s, name, lo, hi, f=0, init=None, drop=0):
        """a number from the processor (port <name>), steady while a line is drawn. drop: the processor sends that many more bits below, which are not kept"""
        l, h = math.floor(lo * 2 ** f), math.ceil(hi * 2 ** f)
        name = s.nm(name)
        x = X(s, "par", ("p_" + name,), l, h, f)
        s.pars[name] = x
        s.ports.append(name)
        s.decl.append("signal p_%s : unsigned(%d downto 0) := to_unsigned(%d, %d);" % (name, x.w - 1, (0 if init is None else int(round(init * 2 ** f))) & ((1 << x.w) - 1), x.w))
        s.code.append(("par", name, x.w, drop))
        return x

    def ext(s, name, lo, hi, f=0):
        """a steady signal of the frame around the pipeline (unsigned vector of the right width)"""
        return X(s, "par", (name,), math.floor(lo * 2 ** f), math.ceil(hi * 2 ** f), f)

    # ---- registers
    def hold(s, x, en, name=None, strict=False, by=1):
        """follows x where en is 1, else keeps what it had one pixel to the left (by=2: two pixels, for colours in pairs). It also follows x outside the picture, unless strict (for two numbers that share a wire by the pixel's parity)"""
        r = s.reg(x, name)
        n = r.a[0]
        n.e = mux(en | ~s.av if s.pre == "n_" and not strict else en, x, r.px(by))
        n.held = by
        n.refs = []
        s._refs(n.e, n, 1, set())
        return r

    def _leaf(s, n, x):
        n.w, n.x = x.w, x
        return X(s, "reg", (n, 0), x.lo, x.hi, x.f, x.w, x.s)

    def reg(s, x, name=None):
        if not isinstance(x, X):
            x = s.c(x)
        n = Node(s.nm(name), "reg")
        n.e = x
        s._refs(x, n, 1, set())
        s.nodes.append(n)
        return s._leaf(n, x)

    def _refs(s, x, n, lat, seen):
        if id(x) in seen:
            return
        seen.add(id(x))
        if x.k == "reg":
            n.refs.append((x.a[0], x.a[1], lat))
        elif x.k == "av":
            n.refs.append((None, x.a[1], lat))
        else:
            for y in x.a:
                if isinstance(y, X):
                    s._refs(y, n, lat, seen)

    @property
    def av(s):
        """1 where the pixel lies inside the picture (the pipeline also carries two pixels on either side)"""
        return X(s, "av", (None, 0), 0, 1)

    def inp(s, name, w, t, f=0, signed=False):
        """a signal of the frame around the pipeline that belongs to time t"""
        n = Node(name, "inp")
        n.fix = t
        s.names.add(name)
        s.nodes.append(n)
        n.w = w
        lo, hi = (-(1 << (w - 1)), (1 << (w - 1)) - 1) if signed else (0, (1 << w) - 1)
        return X(s, "reg", (n, 0), lo, hi, f, w, signed)

    def gen(s, name, lo, hi, f, emit, w=None, uses=None, lat=1, num=None, early=False):
        """a source that can stand at any time: emit(t, signal name) -> (declarations, statements inside the clocked process, other code).
        uses: {name: expression} from the pipeline, handed to emit by these names as they are at time t - lat"""
        n = Node(s.nm(name), "gen", lat)
        n.emit, n.uses, n.num = emit, uses or {}, num              # num(E): the same source as an array of lines x pixels (num.py)
        n.early = early                                             # started by p_av (its first value stays before the first pixel), so it can stand at time 0
        for x in n.uses.values():
            s._refs(x, n, lat, set())
        s.nodes.append(n)
        x = X(s, "const", (0,), lo, hi, f, w)
        return s._leaf(n, x)

    def cells(s, name, regs, addr, data_w, f=0, signed=False, lat=2, hold=None, sel=None):
        """block RAM of the frame around the pipeline: addr = {signal: expression} at time t - 2, its output register <name> (data_w bits) at t - 1, a second register here"""
        n = Node(s.nm(name), "ram", lat)
        n.addr, n.q, n.hold, n.sel = addr, regs, hold, sel
        for x in addr.values():
            s._refs(x, n, lat, set())
        if sel is not None:                             # regs = (where the bit is 1, where it is 0)
            s._refs(sel, n, 1, set())
        s.nodes.append(n)
        lo, hi = (-(1 << (data_w - 1)), (1 << (data_w - 1)) - 1) if signed else (0, (1 << data_w) - 1)
        return s._leaf(n, X(s, "const", (0,), lo, hi, f, data_w))

    def rom(s, table, addr, name=None, f=0, w=None):
        """a table in block RAM: whole numbers, 2 clocks"""
        n = Node(s.nm(name, "rom"), "rom", 2)
        t = [int(v) for v in table]
        lo, hi = min(t), max(t)
        x = X(s, "const", (0,), lo, hi, f, w)
        assert addr.w <= int(math.ceil(math.log2(len(t)))) and not addr.s, ("rom address", addr.w, len(t))
        n.table, n.addr = t, addr
        s._refs(addr, n, 2, set())
        s.nodes.append(n)
        return s._leaf(n, x)

    def rom2a(s, table, a, name=None, w=None, even=False):
        """one table in block RAM read twice for each pair of pixels (odd pixel p and the even one after it) -> (result a, a function that takes the second address b and gives its result).
        Both addresses are looked at on odd pixels, at times an odd number of clocks apart (the solver sees to that); both results stay for the pixels p and p + 1. b may depend on result a.
        even: the pairs begin with an even pixel (so the pixel left of the picture, which the output's colour filter looks at, has its own)"""
        nm = s.nm(name, "rom")
        t = [int(v) for v in table]
        x = X(s, "const", (0,), min(t), max(t), 0, w)

        def node(q, y):
            n = Node(s.nm(nm + "_" + q), "rom2", 2)
            assert y.w <= int(math.ceil(math.log2(len(t)))) and not y.s, ("rom2 address", y.w)
            n.table, n.addr, n.base, n.first, n.even = t, y, nm, q == "a", even
            s._refs(y, n, 2, set())
            s.nodes.append(n)
            return n
        na = node("a", a)

        def second(y):
            nb = node("b", y)
            s.pairs.append((na, nb))
            na.other = nb
            return s._leaf(nb, x)
        return s._leaf(na, x), second

    def table(s, name, addr, w=16, fields=None, port=None, auto=False):
        """block RAM written by the processor: port <name>_a (address, kept), then <name>_d (word). Write only right after wait(), before the pixels
        of the line come. Read like a rom (2 clocks). port: another table's address port, used by both. fields: [(bits, f, signed), ..] from the top: the word in parts.
        auto: the address goes on by one after this table's word"""
        n = Node(s.nm(name), "tabl", 2)
        n.auto = auto
        n.size = 1 << addr.w
        n.addr = addr
        s._refs(addr, n, 2, set())
        s.nodes.append(n)
        n.port = port or name
        s.ports += [name + "_a", name + "_d"] if port is None else [name + "_d"]
        r = s._leaf(n, X(s, "const", (0,), 0, (1 << w) - 1, 0, w))
        if fields is None:
            return r
        out, hi = [], w
        for b, f, sg in fields:
            x = r[hi - 1, hi - b]
            out.append(x.s_(f) if sg else x.f_(f))
            hi -= b
        return out

    def given(s, name, addr, w=16, fields=None):
        """block RAM written by the frame around the pipeline: signals k_<name>_we (1 bit), k_<name>_wa, k_<name>_wd. Read like a rom (2 clocks)"""
        assert name not in s.names, ("name taken", name)
        n = Node(s.nm(name), "tabl", 2)
        n.auto, n.given, n.size, n.addr, n.port = False, True, 1 << addr.w, addr, name
        s._refs(addr, n, 2, set())
        s.nodes.append(n)
        r = s._leaf(n, X(s, "const", (0,), 0, (1 << w) - 1, 0, w))
        return r if fields is None else s._fields(r, w, fields)

    def _fields(s, r, w, fields):
        out, hi = [], w
        for b, f, sg in fields:
            x = r[hi - 1, hi - b]
            out.append(x.s_(f) if sg else x.f_(f))
            hi -= b
        return out

    def lut(s, table, addr, name=None, f=0):
        """a small table in logic, registered"""
        t = [int(v) for v in table]
        return s.reg(X(s, "tab", (addr, tuple(t)), min(t), max(t), f), name)

    # ---- multiplication: a (any) x b (the narrower one), rows of b in groups
    def mul(s, a, b, name=None, f=None, rows=4, last=True):
        if a.k == "const" or b.k == "const":
            return s.cmul(b if a.k == "const" else a, a if a.k == "const" else b, name, f)
        if b.w > a.w:
            a, b = b, a
        if a.w == b.w and all(net(a, i) == net(b, i) for i in range(a.w)) and not (a.s or b.s):
            return s.sq(a, name, f)
        name = s.nm(name, "m")
        s.names.discard(name)
        fp = a.f + b.f
        part, sh, i = [], [], 0
        n = b.w
        while i < n:
            g = min(rows, n - i)
            top = i + g == n
            sg = b.s and top
            lo, hi = (-(1 << (g - 1)), (1 << (g - 1)) - 1) if sg else (0, (1 << g) - 1)
            bb = X(s, "bits", (b, i + g - 1, i), lo, hi, 0)
            c = [a.lo * lo, a.lo * hi, a.hi * lo, a.hi * hi]
            part.append(s.reg(X(s, "row", (a, bb), min(c), max(c), fp - i), name + "_%d" % len(part)))
            i += g
        c = [a.lo * b.lo, a.lo * b.hi, a.hi * b.lo, a.hi * b.hi]
        while len(part) > 1:
            nx = []
            for j in range(0, len(part) - 1, 2):
                e = part[j] + part[j + 1]
                fin = len(part) == 2
                if fin:
                    e = X(s, "same", (e,), max(e.lo, min(c)), min(e.hi, max(c)), e.f, e.w, e.s)
                    e = e if f is None or f >= e.f else e.q(f)
                nx.append(s.reg(e, (name if fin else name + "_s%d" % len(s.nodes))))
            if len(part) & 1:
                nx.append(part[-1])
            part = nx
        r = part[0]
        return r if f is None or f >= r.f else r.q(f)

    def sq(s, a, name=None, f=None):
        """the square of an unsigned number: every pair of its bits once (half the rows of a product), 2 clocks (8 bits at most: 4 rows each)"""
        assert not a.s and a.w <= 12, "square"
        name, w = s.nm(name, "sq"), a.w
        s.names.discard(name)
        full = lambda l, m, v: sum((1 << 2 * (i - l)) * (1 + sum((v >> j & 1) << (j - i + 1) for j in range(i + 1, w))) for i in range(l, m) if v >> i & 1)
        c = min(4, w)
        top = (1 << w) - 1
        g = [(0, c)] + ([(c, w)] if w > c else [])
        if w > 10:
            g = [(0, 4), (4, 8), (8, w)]
        P = [s.reg(X(s, "sqr", (a, l, m - 1), 0, full(l, m, top), 2 * a.f - 2 * l), name + "_%d" % i) for i, (l, m) in enumerate(g)]
        if len(P) == 3:
            P = [P[0], s.reg(P[1] + P[2], name + "_h")]
        e = P[0] if len(P) == 1 else P[0] + P[1]
        e = X(s, "same", (e,), a.lo * a.lo, min(e.hi, a.hi * a.hi), e.f, e.w, False)
        e = e if f is None or f >= e.f else e.q(f)
        return s.reg(e, name)

    def cmul(s, a, c, name=None, f=None):
        """times a constant: shifted adds (signed digits), three terms a clock"""
        v, fc = c.a[0], c.f
        d, i, m = [], 0, abs(v)
        while m:
            if m & 1:
                z = 2 - (m & 3)
                d.append((z, i))
                m -= z
            m >>= 1
            i += 1
        sg = -1 if v < 0 else 1
        t = [(z * sg, a << i) for z, i in d]
        if not t:
            return s.c(0)
        t.sort(key=lambda q: -q[0])
        e = t[0][1] if t[0][0] > 0 else -t[0][1]
        for j, (z, x) in enumerate(t[1:]):
            e = e + x if z > 0 else e - x
            if j % 2 == 1 and j < len(t) - 2:
                e = s.reg(e)
        r = X(s, "same", (e,), e.lo, e.hi, e.f + fc, e.w, e.s)
        if f is not None and f < r.f:
            r = r.q(f)
        return s.reg(r, name)

    # ---- sources
    def dda(s, name, ibits, f, f0, signed=False, fs=None, still=False):
        """start + step x (pixel number, from -2): processor ports <name>_0 (f0 fraction bits) and <name>_s (fs = f fraction bits). The start must be written before the step,
        both for every line. still: start and step have registers of their own and stay as they are until they are written again"""
        W, fs = ibits + f, f if fs is None else fs
        r = "r_" + name

        def emit2(t, q):
            d = ["signal %s, %s0 : unsigned(%d downto 0) := (others => '0');" % (r, r, W - 1)]
            c = ["if o_%s_0 = '1' then %s0 <= f_put(c_a, %d, %d); end if;" % (name, r, W, f - f0), "if o_%s_s = '1' then %s <= f_put(c_a, %d, %d); end if;" % (name, r, W, f - fs),
                 "if p_ax(%d) = '1' then %s <= %s + %s; else %s <= %s0; end if;" % (t, q, q, r, q, r)]
            return d, c, []

        def emit(t, q):
            d = ["signal %s : unsigned(%d downto 0) := (others => '0');" % (r, W - 1), "signal %s_l : std_logic := '0';" % r]
            c = ["%s_l <= o_%s_0;" % (r, name),
                 "if o_%s_0 = '1' then" % name, "    %s <= f_put(c_a, %d, %d);" % (r, W, f - f0),
                 "elsif o_%s_s = '1' then" % name, "    %s <= f_put(c_a, %d, %d);" % (r, W, f - fs), "end if;",
                 "if %s_l = '1' or p_ax(%d) = '1' then" % (r, t),
                 "    if %s_l = '1' then" % r, "        %s <= %s;" % (q, r), "    else", "        %s <= %s + %s;" % (q, q, r), "    end if;", "end if;"]
            return d, c, []
        s.ports += [name + "_0", name + "_s"]
        lo, hi = (-(1 << (W - 1)), (1 << (W - 1)) - 1) if signed else (0, (1 << W) - 1)
        return s.gen(name, lo, hi, f, emit2 if still else emit, W, num=lambda E: E.put(name + "_0", W, f - f0) + E.put(name + "_s", W, f - fs) * E.n)

    def again(s, x):
        """the same counter once more, at another time of the pipeline: a second accumulator with the first one's start and step (still counters only)"""
        n0 = x.a[0]

        def emit(t, q):
            r = "r_" + n0.name
            return ["signal %s_r : unsigned(%d downto 0) := (others => '0');" % (q, n0.w - 1)][:0], ["if p_ax(%d) = '1' then %s <= %s + %s; else %s <= %s0; end if;" % (t, q, q, r, q, r)], []
        return s.gen(n0.name + "g", x.lo, x.hi, x.f, emit, n0.w, num=n0.num)

    def acc(s, name, ibits, f, f0, up, dn, sbits):
        """a number that goes up by a step where up is 1 and down by it where dn is 1, from pixel to pixel (2 cells a bit). Ports: <name>_0, its value two pixels before the picture
        (f0 fraction bits, for every line), and <name>_s, the step (f fraction bits, sbits bits, stays)"""
        W, r = ibits + f, "r_" + name

        def emit(t, q, up="u", dn="d"):
            d = ["signal %s_s : unsigned(%d downto 0) := (others => '0');" % (r, sbits - 1), "signal %s_i : unsigned(%d downto 0) := (others => '0');" % (r, W - 1),
                 "signal %s_v : unsigned(%d downto 0);" % (r, W), "signal %s_e, %s_c, %s_l : std_logic := '0';" % (r, r, r)]
            c = ["if o_%s_s = '1' then %s_s <= f_put(c_a, %d, 0); end if;" % (name, r, sbits), "%s_l <= o_%s_0;" % (r, name),
                 "%s_e <= %s(0) or %s(0);" % (r, up, dn), "%s_c <= %s(0);" % (r, dn),
                 "if o_%s_0 = '1' then %s_i <= f_put(c_a, %d, %d); else %s_i <= f_zx(%s_s, %d) xor (%d downto 0 => %s(0)); end if;" % (name, r, W, f - f0, r, r, W, W - 1, dn),
                 "if o_%s_0 = '1' then %s <= (others => '0'); elsif %s_l = '1' or %s_e = '1' then %s <= %s_v(%d downto 1); end if;" % (name, q, r, r, q, r, W)]
            return d, c, ["%s_v <= (%s & \"1\") + (%s_i & %s_c);" % (r, q, r, r)]
        s.ports += [name + "_0", name + "_s"]
        return s.gen(name, 0, (1 << W) - 1, f, emit, W, dict(up=up, dn=dn), 2)

    def quad(s, name, ibits, f, f0, dbits, df, d0f, dd, signed=False):
        """a sum of the second order along the line: value += step, step += dd, from two pixels before the picture on. Ports, both for every line (they go straight into the sums):
        <name>_0 the value (f0 fraction bits), <name>_d its first step (d0f). The value has ibits + f bits, the step dbits with df fraction bits.
        dd: the second step, the name of a signal of the frame with dbits bits, or (a parameter's name, how many bits its last one lies above the step's last)"""
        W = ibits + f
        ddn, dd = dd, dd if isinstance(dd, str) else "f_sx(p_%s%s, %d)" % (dd[0], ' & "%s"' % ("0" * dd[1]) if dd[1] else "", dbits)

        def emit(t, q):
            sh = df - f
            r = "r_%s" % name
            return ["signal %s : unsigned(%d downto 0) := (others => '0');" % (r, dbits - 1)], [
                "if o_%s_0 = '1' then %s <= f_put(c_a, %d, %d); elsif p_ax(%d) = '1' then %s <= %s + f_sx(%s, %d); end if;" % (name, q, W, f - f0, t, q, q, "%s(%d downto %d)" % (r, dbits - 1, sh), W),
                "if o_%s_d = '1' then %s <= f_put(c_a, %d, %d); elsif p_ax(%d) = '1' then %s <= %s + %s; end if;" % (name, r, dbits, df - d0f, t, r, r, dd)], []
        s.ports += [name + "_0", name + "_d"]
        lo, hi = (-(1 << (W - 1)), (1 << (W - 1)) - 1) if signed else (0, (1 << W) - 1)
        def num(E):
            r = E.sx(E.put(name + "_d", dbits, df - d0f) + (E.sig(dd) if isinstance(ddn, str) else E.par(ddn[0]) << ddn[1]) * E.n, dbits) >> (df - f)
            c = np.cumsum(r, 1)
            c = np.concatenate([np.zeros_like(c[:, :1]), c[:, :-1]], 1)
            c = c - c[:, E.M - 2:E.M - 1]                           # (the first step counts from pixel -2 on)
            c[:, :E.M - 2] = 0
            return E.put(name + "_0", W, f - f0) + c
        return s.gen(name, lo, hi, f, emit, W, num=num)

    def xbits(s, n=2, name=None, early=False):
        """the low bits of the pixel number. early: 0 before the first pixel, so it can stand at time 0"""
        def emit(t, q):
            return [], ["if p_a%s(%d) = '1' then" % ("v" if early else "x", t), "    %s <= %s + 1;" % (q, q), "else", "    %s <= to_unsigned(%d, %d);" % (q, 0 if early else (-2) & ((1 << n) - 1), n), "end if;"], []
        return s.gen(name or "xb%d" % len(s.nodes), 0, (1 << n) - 1, 0, emit, n, num=lambda E: (E.x.clip(0) if early else E.x) & ((1 << n) - 1), early=early)

    # ---- placing in time
    def solve(s, wav=1.0, T4=None):
        t = s._solve(wav, None)
        fix = None
        for k in range(12):
            if T4 is not None and (t + T4) % 4:
                fix = t + 4 - (t + T4) % 4
                t = s._solve(wav, fix)
            bad = [(a, b) for a, b in s.pairs if (b.t - a.t) % 2 == 0]           # two readers of one table must come at different clocks
            if not bad:
                return t
            a, b = bad[0]
            s.after.append((b, a, b.t - a.t + 1))
            t = s._solve(wav, fix)
        raise SystemExit("no places for the tables with two readers")

    def _solve(s, wav, Tfix):
        from scipy.optimize import linprog
        from scipy.sparse import coo_matrix
        N = {n: i for i, n in enumerate(s.nodes)}
        nv = 2 * len(s.nodes) + 1                     # t of each node, D of each node, T (length of the avid chain)
        r, c, v, b = [], [], [], []

        def le(terms, rhs):
            for i, x in terms:
                r.append(len(b)); c.append(i); v.append(x)
            b.append(rhs)
        T = nv - 1
        for n in s.nodes:
            i = N[n]
            le([(i, 1), (T, -1)], 0)
            for m, k, lat in n.refs:
                if m is None:                          # avid at time t - lat + k .. inside the chain
                    le([(i, 1), (T, -1)], lat - k)
                    le([(i, -1)], -lat + k - 0)
                    continue
                j = N[m]
                le([(j, 1), (i, -1)], k - lat)       # t_i - lat - t_j + k >= 0
                le([(i, 1), (j, -1), (len(s.nodes) + j, -1)], lat - k)
        for a, b_, k in s.same:                         # t_a = t_b + k
            le([(N[a], 1), (N[b_], -1)], k)
            le([(N[a], -1), (N[b_], 1)], -k)
        for a, b_, k in s.after:                        # t_a >= t_b + k
            le([(N[a], -1), (N[b_], 1)], -k)
        for n, t in s.sinks:
            le([(N[n], 1), (T, -1)], -t)
            le([(N[n], -1), (T, 1)], t)
        cost = np.zeros(nv)
        for n in s.nodes:
            cost[len(s.nodes) + N[n]] = n.w + .01
            cost[N[n]] = 1e-5
        cost[T] = wav
        bd = [((n.fix, n.fix) if n.fix is not None else (max(n.tmin, 3 if n.kind == "gen" and not n.early else 0), None)) for n in s.nodes] + [(0, None)] * len(s.nodes) + [(Tfix, Tfix) if Tfix else (0, None)]
        q = linprog(cost, A_ub=coo_matrix((v, (r, c)), shape=(len(b), nv)).tocsr(), b_ub=b, bounds=bd, method="highs-ds")
        assert q.status == 0, q.message
        for n in s.nodes:
            n.t = int(round(q.x[N[n]]))
            assert abs(n.t - q.x[N[n]]) < 1e-4, "not a whole number"
            n.D = 0
        s.T = int(round(q.x[T]))
        for n in s.nodes:
            for m, k, lat in n.refs:
                if m is None:
                    assert 0 <= n.t - lat + k <= s.T
                    continue
                d = n.t - lat - m.t + k
                assert d >= 0
                m.D = max(m.D, d)
        s.ff = sum(n.w * (n.D + 1) for n in s.nodes if n.kind != "inp") + sum(n.w * n.D for n in s.nodes if n.kind == "inp")
        s.delay = sum(n.w * n.D for n in s.nodes)
        return s.T

    def due(s):
        """{port: the pipeline time at which it is first looked at}"""
        d = {}

        def put(p, t):
            d[p] = min(d.get(p, 999), t)

        def walk(x, t, seen):
            if id(x) in seen:
                return
            seen.add(id(x))
            if x.k == "par" and x.a[0][:2] == "p_":
                put(x.a[0][2:], t)
            for y in x.a:
                if isinstance(y, X):
                    walk(y, t, seen)
        for n in s.nodes:
            if n.kind == "reg":
                walk(n.e, n.t, set())
            elif n.kind == "gen":
                txt = " ".join(" ".join(q) for q in n.emit(n.t, s.pre + n.name, **{k: "zz" for k in n.uses}))
                for p in s.ports:
                    if "o_%s " % p in txt or "p_%s;" % p in txt or "p_%s " % p in txt:
                        put(p, n.t - (getattr(n, "lead", 0) if "o_%s " % p in txt else 0))      # (lead: a source that needs its start values that many clocks earlier)
            elif n.kind in ("ram", "rom", "tabl", "rom2"):
                for x in (n.addr.values() if isinstance(n.addr, dict) else [n.addr]):
                    walk(x, n.t - 2, set())
                if n.kind == "tabl" and not getattr(n, "given", False):
                    put(n.name + "_d", n.t - 1)
                    put(n.port + "_a", n.t - 1)
        R = getattr(s, "rings", [])
        for r in R:                                                     # (a ring starts to turn that much earlier than its words are looked at)
            for p in r.ports:
                d[p] = d[getattr(s, "alias", {}).get(p, p)] = min(z.t for q in R for z in q.taps) - 2 * r.N
        return d

    # ---- VHDL
    def vhdl(s):
        """-> (declarations, statements of the clocked process, concurrent code)"""
        D, C, W = list(s.decl), [], []
        memo = {}
        s.nw = 0

        def wire(txt, w):
            n = "%s%d" % (s.wp, s.nw)
            s.nw += 1
            D.append("signal %s : unsigned(%d downto 0);" % (n, w - 1))
            W.append("%s <= %s;" % (n, txt))
            return n

        def ref(x, t):
            """a name (indexable) for the bits of x at time t"""
            key = (id(x), t if s._timed(x) else 0)
            if key in memo:
                return memo[key][0]
            v = _ref(x, t)
            memo[key] = (v, x)
            return v

        def ex(x, w, t):
            """x at time t brought to w bits"""
            n = ref(x, t)
            if x.w == w:
                return n
            return "f_%sx(%s, %d)" % ("s" if x.s else "z", n, w)

        def bit(x, t):
            return "%s(0)" % ref(x, t)

        def _ref(x, t):
            k, a = x.k, x.a
            if k == "reg":
                d = t - a[0].t + a[1]
                assert 0 <= d <= a[0].D, (a[0].name, d, a[0].D)
                b = a[0].name if a[0].kind == "inp" else s.pre + a[0].name
                return b if d == 0 else "%s_d%d" % (b, d)
            if k == "av":
                return wire("(0 => p_av(%d))" % (t + a[1]), 1)
            if k == "par":
                return a[0]
            if k == "const":
                return wire('"%s"' % format(a[0] & ((1 << x.w) - 1), "0%db" % x.w), x.w)
            if k == "same" or k == "cut":
                return ref(a[0], t) if a[0].w == x.w else wire(ex(a[0], x.w, t), x.w)
            if k == "ext":
                return wire(ex(a[0], x.w, t), x.w)
            if k == "pad":
                return wire('%s & "%s"' % (ref(a[0], t), "0" * a[1]), x.w)
            if k == "bits":
                y, hi, lo = a
                hh = min(hi, y.w - 1)
                if lo == 0 and hh == y.w - 1 and x.w == y.w:
                    return ref(y, t)
                if hh == hi and x.w == hi - lo + 1:
                    return wire("%s(%d downto %d)" % (ref(y, t), hi, lo), x.w)
                g = "%s(%d downto %d)" % (ref(y, t), hh, lo)
                return wire("f_%sx(%s, %d)" % ("s" if y.s and hh == y.w - 1 else "z", g, x.w), x.w)
            if k == "add":
                m = _twins(x)
                if m is not None:                       # the same sign on both sides: the sum's bit m is the carry, everything above is the sign
                    lo = lambda y: "%s(%d downto 0)" % (ref(y, t), m - 1) if y.w >= m else ex(y, m, t)
                    q = wire('("0" & %s) + ("0" & %s)' % (lo(a[0]), lo(a[1])), m + 1)
                    return q if x.w == m + 1 else wire("(%d downto 0 => %s(%d)) & %s" % (x.w - m - 2, ref(a[0], t), a[0].w - 1, q), x.w)
                return wire("%s + %s" % (ex(a[0], x.w, t), ex(a[1], x.w, t)), x.w)
            if k == "sub":
                return wire("%s - %s" % (ex(a[0], x.w, t), ex(a[1], x.w, t)), x.w)
            if k == "addc":
                q = wire('(%s & "1") + (%s & %s)' % (ex(a[0], x.w, t), ex(a[1], x.w, t), ref(a[2], t)), x.w + 1)
                return wire("%s(%d downto 1)" % (q, x.w), x.w)
            if k in ("and", "or", "xor"):
                return wire("%s %s %s" % (ex(a[0], x.w, t), k, ex(a[1], x.w, t)), x.w)
            if k == "not":
                return wire("not %s" % ref(a[0], t), x.w)
            if k == "flip":
                return wire("%s xor (%d downto 0 => %s)" % (ref(a[0], t), x.w - 1, bit(a[1], t)), x.w)
            if k == "cat":
                return wire(" & ".join(ref(y, t) for y in a), x.w)
            if k == "mux":
                return wire("%s when %s = '1' else %s" % (ex(a[1], x.w, t), bit(a[0], t), ex(a[2], x.w, t)), x.w)
            if k == "lt" or k == "eq":
                w = max(bits(min(a[0].lo, a[1].lo), max(a[0].hi, a[1].hi))[0], 1)
                sg = min(a[0].lo, a[1].lo) < 0
                w = max(w, a[0].w + (sg and not a[0].s), a[1].w + (sg and not a[1].s))
                p, q = ex(a[0], w, t), ex(a[1], w, t)
                if k == "eq":
                    return wire('"1" when %s = %s else "0"' % (p, q), 1)
                return wire('"1" when %s < %s else "0"' % (("signed(%s)" % p, "signed(%s)" % q) if sg else (p, q)), 1)
            if k == "any":
                return wire('"0" when %s = 0 else "1"' % ref(a[0], t), 1)
            if k == "sat0":
                y, n, neg, over = a
                return wire("(others => '0') when %s = '1' else (others => '1') when %s = '1' else %s" % (bit(neg, t), bit(over, t), ex(y, n, t)), x.w)
            if k == "sats":
                y, n = a
                m = ref(y, t)
                top = y.w - 1
                if top == n:
                    return m
                g = wire('"0" when %s(%d downto %d) = 0 or %s(%d downto %d) = %d else "1"' % (m, top, n, m, top, n, (1 << (top - n + 1)) - 1) if top - n < 30 else "", 1)
                return wire("%s when %s = \"0\" else %s(%d) & (%d downto 0 => not %s(%d))" % (ex(y, n + 1, t), g, m, top, n - 1, m, top), n + 1)
            if k == "row":
                y, b = a
                return wire("f_row(%s, '%d', %s, '%d', %d)" % (ref(y, t), y.s, ref(b, t), b.s, x.w), x.w)
            if k == "sqr":
                return wire("f_sqr(%s, %d, %d, %d)" % (ref(a[0], t), a[1], a[2], x.w), x.w)
            if k == "tab":
                y, tb = a
                q = 'with %s select __ <= ' % ref(y, t)
                n = "%s%d" % (s.wp, s.nw)
                s.nw += 1
                D.append("signal %s : unsigned(%d downto 0);" % (n, x.w - 1))
                f = lambda v: '"%s"' % format(v & ((1 << x.w) - 1), "0%db" % x.w)
                W.append(q.replace("__", n) + ", ".join('%s when "%s"' % (f(v), format(i, "0%db" % y.w)) for i, v in enumerate(tb) if i < (1 << y.w)) + ", (others => '0') when others;")
                return n
            raise SystemExit("no VHDL for " + k)

        for p in s.code:
            C += ["if o_%s = '1' then p_%s <= f_put(%s, %d, 0); end if;" % (p[1], p[1], "c_a(17 downto %d)" % p[3] if p[3] else "c_a", p[2])]
        for n in sorted(s.nodes, key=lambda q: q.t):
            b = n.name if n.kind == "inp" else s.pre + n.name
            if n.kind != "inp":
                D.append("signal %s : unsigned(%d downto 0) := (others => '0');" % (b, n.w - 1))
            if n.kind == "reg":
                C.append("%s <= %s;" % (b, ex(n.e, n.w, n.t - 1)))
            elif n.kind == "gen":
                d, c, w = n.emit(n.t, b, **{k: ref(x, n.t - n.lat) for k, x in n.uses.items()})
                D += d
                C += c
                W += w
            elif n.kind == "ram":
                for g, x in n.addr.items():
                    if (g, 0) not in memo:
                        memo[(g, 0)] = (g, x)
                        W.append("%s <= %s;" % (g, ref(x, n.t - n.lat)))
                if n.sel is not None:
                    C.append("if %s%s = '1' then %s <= %s; elsif %s%s = '0' then %s <= %s; end if;" % (
                        "%s = '0' and " % n.hold if n.hold else "", bit(n.sel, n.t - 1), b, n.q[0], "%s = '0' and " % n.hold if n.hold else "", bit(n.sel, n.t - 1), b, n.q[1]))
                elif n.hold:
                    C.append("if %s = '0' then %s <= %s; end if;" % (n.hold, b, n.q))
                else:
                    C.append("%s <= %s;" % (b, n.q))
            elif n.kind == "rom":
                m = len(n.table)
                size = 1 << int(math.ceil(math.log2(m)))
                D.append("type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);" % (n.name, size - 1, n.w - 1))
                f = lambda v: '"%s"' % format(v & ((1 << n.w) - 1), "0%db" % n.w)
                L = [f(v) for v in n.table + [0] * (size - m)]
                per = max(1, 120 // (n.w + 4))
                D.append("constant C_%s : t_%s := (\n        %s);" % (n.name, n.name, ",\n        ".join(", ".join(L[i:i + per]) for i in range(0, size, per))))
                D.append("signal q_%s : unsigned(%d downto 0) := (others => '0');" % (n.name, n.w - 1))
                C.append("q_%s <= unsigned(C_%s(to_integer(%s)));" % (n.name, n.name, ref(n.addr, n.t - 2)))
                C.append("%s <= q_%s;" % (b, n.name))
            elif n.kind == "rom2":
                if n.first:
                    m, o_ = len(n.table), n.other
                    size, g = 1 << int(math.ceil(math.log2(m))), n.base
                    D.append("type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);" % (g, size - 1, n.w - 1))
                    f = lambda v: '"%s"' % format(v & ((1 << n.w) - 1), "0%db" % n.w)
                    L = [f(v) for v in n.table + [0] * (size - m)]
                    per = max(1, 120 // (n.w + 4))
                    D.append("constant C_%s : t_%s := (\n        %s);" % (g, g, ",\n        ".join(", ".join(L[i:i + per]) for i in range(0, size, per))))
                    D.append("signal q_%s : unsigned(%d downto 0) := (others => '0');" % (g, n.w - 1))
                    D.append("signal g_%s, h_%s : std_logic := '0';" % (g, g))
                    aw = size.bit_length() - 1
                    pa = wire("%s when g_%s = '1' else %s" % (ex(n.addr, aw, n.t - 2), g, ex(o_.addr, aw, o_.t - 2)), aw)
                    C.append("if p_ax(%d) = '0' and p_ax(%d) = '1' then g_%s <= '%d'; else g_%s <= not g_%s; end if;" % (n.t - 2, n.t - 3, g, n.even, g, g))      # (it goes on after the line: the second reader comes later)
                    C.append("h_%s <= g_%s;" % (g, g))
                    C.append("q_%s <= unsigned(C_%s(to_integer(%s)));" % (g, g, pa))
                    C.append("if h_%s = '1' then %s <= q_%s; else %s <= q_%s; end if;" % (g, b, g, s.pre + o_.name, g))
            elif n.kind == "tabl":
                m, aw = n.name, n.size.bit_length() - 1
                D.append("type t_%s is array (0 to %d) of std_logic_vector(%d downto 0);" % (m, n.size - 1, n.w - 1))
                D.append("signal r_%s : t_%s := (others => (others => '0'));" % (m, m))
                D.append("attribute no_rw_check of r_%s : signal is true;" % m)
                D.append("signal q_%s : unsigned(%d downto 0) := (others => '0');" % (m, n.w - 1))
                if getattr(n, "given", False):
                    C.append("if k_%s_we(0) = '1' then r_%s(to_integer(k_%s_wa)) <= std_logic_vector(k_%s_wd); end if;" % (m, m, m, m))
                    C.append("q_%s <= unsigned(r_%s(to_integer(%s)));" % (m, m, ref(n.addr, n.t - 2)))
                    C.append("%s <= q_%s;" % (b, m))
                    for i in range(1, n.D + 1):
                        D.append("signal %s_d%d : unsigned(%d downto 0) := (others => '0');" % (b, i, n.w - 1))
                        C.append("%s_d%d <= %s;" % (b, i, b if i == 1 else "%s_d%d" % (b, i - 1)))
                    continue
                if n.port == m:
                    D.append("signal a_%s : unsigned(%d downto 0) := (others => '0');" % (m, aw - 1))
                    step = [q.name for q in s.nodes if q.kind == "tabl" and q.port == m and q.auto]
                    C.append("if o_%s_a = '1' then a_%s <= f_put(c_a, %d, 0); %send if;" % (m, m, aw, "elsif o_%s_d = '1' then a_%s <= a_%s + 1; " % (step[0], m, m) if step else ""))
                C.append("if o_%s_d = '1' then r_%s(to_integer(a_%s)) <= std_logic_vector(c_a(%d downto 0)); end if;" % (m, m, n.port, n.w - 1))
                C.append("q_%s <= unsigned(r_%s(to_integer(%s)));" % (m, m, ref(n.addr, n.t - 2)))
                C.append("%s <= q_%s;" % (b, m))
            for i in range(1, n.D + 1):
                D.append("signal %s_d%d : unsigned(%d downto 0) := (others => '0');" % (b, i, n.w - 1))
                C.append("%s_d%d <= %s;" % (b, i, b if i == 1 else "%s_d%d" % (b, i - 1)))
        return D, C, W

    def _timed(s, x):
        if x.k in ("reg", "av"):
            return True
        return any(s._timed(y) for y in x.a if isinstance(y, X))

    def report(s):
        L = sorted(s.nodes, key=lambda q: -q.w * q.D)
        return "T = %d, %d flip-flops, %d of them delays; longest: %s" % (s.T, s.ff, s.delay, ", ".join("%s %dx%d" % (n.name, n.w, n.D) for n in L[:8]))


HELP = """
    -- a number brought to n bits: sign kept / zeros in front / a processor word shifted up by sh bits
    function f_sx(a : unsigned; n : natural) return unsigned is
        variable v : unsigned(a'length - 1 downto 0);
        variable r : unsigned(n - 1 downto 0);
    begin
        v := a;
        for i in 0 to n - 1 loop
            if i < a'length then r(i) := v(i); else r(i) := v(a'length - 1); end if;
        end loop;
        return r;
    end function;
    function f_zx(a : unsigned; n : natural) return unsigned is
        variable v : unsigned(a'length - 1 downto 0);
        variable r : unsigned(n - 1 downto 0);
    begin
        v := a;
        for i in 0 to n - 1 loop
            if i < a'length then r(i) := v(i); else r(i) := '0'; end if;
        end loop;
        return r;
    end function;
    function f_put(a : unsigned; n : natural; sh : natural) return unsigned is
        variable v : unsigned(a'length - 1 downto 0);
        variable r : unsigned(n - 1 downto 0);
    begin
        v := a;
        for i in 0 to n - 1 loop
            if i < sh then r(i) := '0';
            elsif i - sh < a'length then r(i) := v(i - sh);
            else r(i) := v(a'length - 1); end if;
        end loop;
        return r;
    end function;
    -- a x g, a row of adders for each bit of g (sa, sg: signed); n bits of the product
    function f_row(a : unsigned; sa : std_logic; g : unsigned; sg : std_logic; n : natural) return unsigned is
        constant m : natural := g'length;
        constant k : natural := a'length + 2 - boolean'pos(sa = '1');          -- room for twice a
        variable av, gv : unsigned(a'length - 1 downto 0);
        variable gg  : unsigned(m - 1 downto 0);
        variable aa, acc, sh : signed(k - 1 downto 0);
        variable p   : signed(k + m - 2 downto 0);
    begin
        av := a;
        gg := g;
        aa := signed(f_sx((sa and av(a'length - 1)) & av, k));
        acc := (others => '0');
        if gg(0) = '1' then
            if m = 1 and sg = '1' then acc := -aa; else acc := aa; end if;
        end if;
        for i in 1 to m - 1 loop
            p(i - 1) := acc(0);
            sh := shift_right(acc, 1);
            if gg(i) = '1' then
                if i = m - 1 and sg = '1' then acc := sh - aa; else acc := sh + aa; end if;
            else
                acc := sh;
            end if;
        end loop;
        p(k + m - 2 downto m - 1) := acc;
        return f_sx(unsigned(p), n);
    end function;
@SQR@"""


SQR = """    -- rows l .. m of a's square (each pair of bits once), n bits from bit 2 l on
    function f_sqr(a : unsigned; l, m, n : natural) return unsigned is
        variable av : unsigned(a'length - 1 downto 0);
        variable s, r : unsigned(n - 1 downto 0);
    begin
        av := a;
        s := (others => '0');
        for i in l to m loop
            r := (others => '0');
            r(2 * (i - l)) := '1';
            for j in i + 1 to a'length - 1 loop
                if i + j + 1 - 2 * l < n then r(i + j + 1 - 2 * l) := av(j); end if;
            end loop;
            if av(i) = '1' then s(n - 1 downto 2 * (i - l)) := s(n - 1 downto 2 * (i - l)) + r(n - 1 downto 2 * (i - l)); end if;
        end loop;
        return s;
    end function;
"""


def helpers(code):
    return HELP.replace("@SQR@", SQR if "f_sqr(" in code else "")
