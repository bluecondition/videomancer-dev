"""num.py: a program's pixel path worked out in numbers, whole pictures at once: every register, table and store as the VHDL has them, fed by the emulated processor.
Seconds instead of minutes, and any inner number can be looked at.

    num.py <name> [preset ..] [k1=.. s7=.. p12=..] [tid=7] [n=24] [clip=street] [t=5]     pictures: view/num_<name>.jpg (all six side by side) or view/num_<name>_<preset>.png (one, full size)
    num.py <name> knobs|sizes|film [pre=0] [k1 s7 ..] [gap=6]                              every control at 0 / 50 / 100 %; six formats; eight moments
From Python: r = num.Run(name, pre, tid, n, ov, clip, t);  r.get("uu") -> array of lines x pixels of the node n_uu (real values), r.picture() -> PIL image, r.o: the processor's ports per line"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make, cpu38, emu, p38, r34t, r24t, vsim
from PIL import Image
M = 34                                                                  # columns before and after the picture (elem.py runs up to 32 pixels ahead)


def sx(v, w):
    return ((v + (1 << (w - 1))) & ((1 << w) - 1)) - (1 << (w - 1))


class Env:
    def __init__(E, P, W, tid, ports, frame, store, tabs, lines, prev):
        E.P, E.W, E.tid, E.ports, E.store, E.tabs, E.lines, E.prev, E.M = P, W, tid, ports, store, tabs, lines, prev, M
        E.x = np.arange(-M, W + M, dtype=np.int64)[None, :]
        E.n = (E.x + 2).clip(0)
        c = emu.LINES[tid][1]
        E.sd, E.md, E.hd, E.cls = c >= 3, c == 2, c < 2, c
        E.sx = sx
        f = frame[lines]
        k = E.x[0].clip(0, W - 1)
        y = ((f[..., 0] >> 2) - 16).clip(0, 255)
        cr, cb = (f[..., 1] - 512) >> 2, (f[..., 2] - 512) >> 2
        E.iy = y[:, k]
        E.ic = np.where(E.x & 1, cb[:, k], cr[:, k])
        E.inp = {"i3_y": E.iy, "i3_c": E.ic}
        E.memo, E.ab = {}, {}

    # ---- what the sources ask for
    def put(E, name, w, sh):
        return sx(E.ports[name][E.lines][:, None] << sh, w)

    def par(E, name):
        x = E.P.pars[name]
        v = E.ports[name][E.lines][:, None] >> E.drop.get(name, 0)
        return sx(v, x.w) if x.s else v & ((1 << x.w) - 1)

    def sig(E, name):
        return E.P.sigs[name](E)

    def above(E, name, w):
        """the value found on the line above, kept every 16 pixels, straight lines between"""
        if name not in E.ab:
            return np.zeros((len(E.lines), E.x.shape[1]), np.int64)
        v = E.ab[name]
        k = np.arange(0, E.W + 1, 16) + M
        a = v[:, k]
        i = E.x[0].clip(0, E.W - 1)
        j, fr = i >> 4, i & 15
        r = ((a[:, j] << 4) + (a[:, np.minimum(j + 1, a.shape[1] - 1)] - a[:, j]) * fr) >> 4
        return r

    def close(E, keep=5):
        """lets the numbers that are carried from line to line settle"""
        for name, y in getattr(E.P, "found", {}).items():
            first = E.prev.get(name)
            for i in range(keep if first is not None else 14):
                v = E.val(y)
                E.ab[name] = np.concatenate([first if first is not None else v[:1], v[:-1]])
                E.memo.clear()
            E.prev[name] = None
        if E.ab:
            for name, y in E.P.found.items():
                E.prev[name] = E.val(y)[-1:]

    # ---- expressions
    def val(E, x):
        key = id(x)
        r = E.memo.get(key)
        if r is None:
            v = E._val(x)
            v = v & ((1 << x.w) - 1)
            if x.s:
                v = sx(v, x.w)
            r = E.memo[key] = (v, x)
        return r[0]

    def raw(E, x):
        return E.val(x) & ((1 << x.w) - 1)

    def node(E, n):
        key = ("n", id(n))
        r = E.memo.get(key)
        if r is None:
            r = E.memo[key] = np.broadcast_to(np.asarray(E._node(n)), (len(E.lines), E.x.shape[1]))
        return r

    def _val(E, x):
        k, a = x.k, x.a
        V = E.val
        if k == "reg":
            v = E.node(a[0])
            d = a[1]
            if d == 0:
                return v
            i = (np.arange(v.shape[1]) - d).clip(0, v.shape[1] - 1)
            return v[:, i]
        if k == "av":
            p = E.x - a[1]
            return ((p >= 0) & (p < E.W)).astype(np.int64)
        if k == "par":
            n = a[0]
            if n[:2] == "p_":
                return E.ports[n[2:]][E.lines][:, None] >> E.drop.get(n[2:], 0)
            if n == "s_lp":
                return (E.lines & 1)[:, None].astype(np.int64)
            if n == "s_l0":
                return (E.lines == 0)[:, None].astype(np.int64)
            if n == "s_wm1":
                return np.array([[E.W - 1]], np.int64)
            return np.asarray(E.ext[n](E) if callable(E.ext.get(n)) else E.ext[n], np.int64).reshape(-1, 1)
        if k == "const":
            return np.array([[a[0]]], np.int64)
        if k in ("same", "cut", "ext"):
            return V(a[0])
        if k == "pad":
            return V(a[0]) << a[1]
        if k == "bits":
            return V(a[0]) >> a[2]
        if k == "add":
            return V(a[0]) + V(a[1])
        if k == "sub":
            return V(a[0]) - V(a[1])
        if k == "addc":
            return V(a[0]) + V(a[1]) + V(a[2])
        if k == "and":
            return V(a[0]) & V(a[1])
        if k == "or":
            return V(a[0]) | V(a[1])
        if k == "xor":
            return V(a[0]) ^ V(a[1])
        if k == "not":
            return ~V(a[0])
        if k == "flip":
            return V(a[0]) ^ -(E.raw(a[1]) & 1)
        if k == "cat":
            v = np.zeros((1, 1), np.int64)
            for y in a:
                v = (v << y.w) | E.raw(y)
            return v
        if k == "mux":
            return np.where(E.raw(a[0]) & 1, V(a[1]), V(a[2]))
        if k == "lt":
            return (V(a[0]) < V(a[1])).astype(np.int64)
        if k == "eq":
            return (V(a[0]) == V(a[1])).astype(np.int64)
        if k == "any":
            return (E.raw(a[0]) != 0).astype(np.int64)
        if k == "sat0":
            y, n, neg, over = a
            return np.where(E.raw(neg) & 1, 0, np.where(E.raw(over) & 1, (1 << n) - 1, E.raw(y) & ((1 << n) - 1)))
        if k == "sats":
            y, n = a
            return V(y).clip(-(1 << n), (1 << n) - 1)
        if k == "row":
            return V(a[0]) * V(a[1])
        if k == "sqr":
            v, l, m, w = E.raw(a[0]), a[1], a[2], a[0].w
            r = 0
            for i in range(l, m + 1):
                z = 1
                for j in range(i + 1, w):
                    z = z + (((v >> j) & 1) << (j - i + 1))
                r = r + ((v >> i) & 1) * (z << (2 * (i - l)))
            return r
        if k == "tab":
            t = np.array(list(a[1]) + [0] * max(0, (1 << a[0].w) - len(a[1])), np.int64)
            return t[E.raw(a[0])]
        raise SystemExit("no number for " + k)

    def _node(E, n):
        if n.kind == "inp":
            return E.inp[n.name]
        if n.kind == "reg":
            if getattr(n, "held", False):                                  # follows where enabled (or outside the picture), else keeps the pixel's before
                en = np.broadcast_to(E.raw(n.e.a[0]) & 1, (len(E.lines), E.x.shape[1]))
                v = np.broadcast_to(E.val(n.e.a[1]), en.shape)
                i = np.where(en, np.arange(en.shape[1])[None, :], 0)
                for q in range(n.held):                                    # (by=2: every other pixel for itself)
                    i[:, q::n.held] = np.maximum.accumulate(i[:, q::n.held], 1)
                return np.take_along_axis(v, i, 1)
            return E.val(n.e)
        if n.kind == "gen":
            if n.num is None:
                raise SystemExit("no numbers for source " + n.name)
            v = n.num(E)
            return sx(v, n.w) if n.x.s else v & ((1 << n.w) - 1)
        if n.kind == "rom":
            t = np.array(n.table + [0] * (4096 - len(n.table)), np.int64)
            return t[E.raw(n.addr)]
        if n.kind == "rom2":
            t = np.array(n.table + [0] * (4096 - len(n.table)), np.int64)
            v = np.broadcast_to(t[E.raw(n.addr)], (len(E.lines), E.x.shape[1]))
            i = np.arange(v.shape[1])
            return v[:, np.where((E.x[0] & 1) ^ int(n.even), i, (i - 1).clip(0))]
        if n.kind == "tabl":
            t = E.tabs[n.name]
            v = E.raw(n.addr)
            v = np.broadcast_to(v, (len(E.lines), v.shape[1]))
            r = t[v] if t.ndim == 1 else t[E.lines[:, None], v]
            return sx(r, n.w) if n.x.s else r
        if n.kind == "ram" and len(n.addr) == 1:                               # the line store
            a = np.broadcast_to(E.raw(list(n.addr.values())[0]), (len(E.lines), E.x.shape[1]))
            q = n.q if isinstance(n.q, str) else n.q[0]
            a = a * 2 + int(q[q.index("q_") + 3])
            row = (E.lines - 1)[:, None]
            if "q_l" in q:
                v = E.ly[row, a]
            else:
                k = lambda q: E.lk[0 if "(23" in q else 1 if "(15" in q else 2][row, a]
                v = k(q) if isinstance(n.q, str) else np.where(E.raw(n.sel) & 1, k(n.q[0]), k(n.q[1]))
            return np.where(row < 0, 0, v)
        if n.kind == "ram":
            r, c = [E.raw(x) for x in n.addr.values()]
            q = n.q if isinstance(n.q, str) else n.q[0]
            g = "sc" if "q_c" in q else "st"
            s = E.store[g]
            i, j = int(q[q.index("q_") + 3]), int(q[q.index("q_") + 4])
            if g == "st" and "ring" in E.store:
                return s[E.store["ring"][E.lines[:, None], r * 2 + i], c * 2 + j]
            v = s[r * 2 + i, c * 2 + j] if g == "st" else np.where(E.raw(n.sel) & 1, s[1][r * 2 + i, c * 2 + j], s[0][r * 2 + i, c * 2 + j])
            return v
        raise SystemExit("no numbers for a node of kind " + n.kind)


class QEnv(Env):
    """the painter's pipeline: x = the clocks since its start, one row a line"""
    def __init__(E, Q, tid, ports, inp, lines, X):
        E.P, E.W, E.tid, E.ports, E.lines, E.M = Q, X, tid, ports, lines, 0
        E.x = np.arange(X, dtype=np.int64)[None, :]
        E.n = E.x
        E.inp, E.sx, E.memo, E.ab, E.tabs = inp, sx, {}, {}, {}
        c = emu.LINES[tid][1]
        E.sd, E.md, E.hd, E.cls = c >= 3, c == 2, c < 2, c
        E.drop = {c[1]: c[3] for c in Q.code if c[0] == "par"}


def store(f, W, H, cls):
    """the 128 x 128 points of 4 bits and the 64 x 32 of colour (two of 4 bits, signed) from a frame, exactly like the writer (base38.COPY_B): sums of some of a point's pixels and lines, sharpened, dithered"""
    y = ((f[..., 0] >> 2) - 16).clip(0, 255).astype(np.int64)
    cr, cb = ((f[..., 1] - 512) >> 2).astype(np.int64), ((f[..., 2] - 512) >> 2).astype(np.int64)
    sd, md = cls >= 3, cls == 2
    ph, k, col, use = 0, 0, np.zeros(W, np.int64), np.zeros(W, bool)
    for x in range(W):
        col[x], use[x] = k, not ph & (32 if sd else 8 if md else 2)
        ph += 8 if sd else 1
        n = 45 if sd else 10 if md else 15
        if ph >= n:
            ph, k = ph - n, k + 1
    L = np.arange(H)
    row = (L * {1: 971, 2: 728, 3: 1092, 4: 2184, 5: 910, 6: 1820}.get(cls, 485)) >> 12
    ln = L - np.searchsorted(row, row)
    cn = L - np.searchsorted(row >> 2, row >> 2)
    tl = ln & {1: 4, 2: 4, 5: 4, 3: 2, 6: 2, 4: 1}.get(cls, 8) == 0
    tc = cn & ({1: 16, 2: 16, 5: 16, 3: 8, 6: 8, 4: 4}.get(cls, 32) | 3) == 0
    sh = {1: 5, 2: 5, 3: 3, 6: 3, 4: 2, 5: 4}.get(cls, 6)

    def sums(a, ok, c, nc, ok2, r, nr):
        t = np.zeros((nr, nc), np.int64)
        np.add.at(t, (r[ok2][:, None], c[ok][None, :]), a[ok2][:, ok])
        return t >> sh
    m = sums(y, use, col, 128, tl, row, 128) & 255
    p = np.pad(m, 1, mode="edge")
    d = 4 * m - (p[:-2, 1:-1] + p[2:, 1:-1] + p[1:-1, :-2] + p[1:-1, 2:])
    s = m + (d >> 1)
    s[0], s[-1], s[:, 0], s[:, -1] = m[0], m[-1], m[:, 0], m[:, -1]
    r, c = np.mgrid[0:128, 0:128]
    dt = (((c ^ r) & 1) << 3) + ((r & 1) << 2) + 2
    st = ((s + dt) >> 4).clip(0, 15)
    r, c = np.mgrid[0:32, 0:64]
    dt = (((c ^ r) & 1) << 2) + ((r & 1) << 1) + 1
    odd = np.arange(W) & 1 == 1
    q = [((sums(a, use & o, col >> 1, 64, tc, row >> 2, 32) + dt) >> 3).clip(-8, 7) for a, o in ((cr, ~odd), (cb, odd))]
    return dict(st=st, sc=q)


def ringstore(f, W, H, cls):
    """the sharp store (base38.RING_B) from a frame, exactly like the writer: every row of the picture (rows x 512 places of 4 bits), which of them stands in a place of the ring on every line, colour"""
    y = ((f[..., 0] >> 2) - 16).clip(0, 255).astype(np.int64)
    cr, cb = ((f[..., 1] - 512) >> 2).astype(np.int64), ((f[..., 2] - 512) >> 2).astype(np.int64)
    sd, md = cls >= 3, cls == 2
    h = {0: 3, 4: 1, 6: 1}.get(cls, 2)
    K = {0: 12, 2: 12, 3: 8, 4: 8}.get(cls, 9)
    if md:
        ph, k, L = 0, 0, [[]]
        for x in range(W):
            L[k].append(x)
            ph += 3
            if ph >= 8:
                ph, k = ph - 8, k + 1
                L.append([])
        L = np.array([q[-2:] for q in L if len(q) > 1])
        m, first = y[:, L].sum(2) >> 1, [-(-64 * i // 3) for i in range(len(L) // 8)]
    else:
        z = 2 if sd else 4
        m, first = y.reshape(H, W // z, z).sum(2) // z, [8 * z * i for i in range(W // z // 8)]
    N, n = m.shape[1], H // h
    a = m[0:n * h:h]
    for j in range(1, h):
        a = (a + m[j:n * h:h]) >> 1
    p = np.pad(a, ((0, 0), (1, 1)), mode="edge")
    r, c = np.mgrid[0:n, 0:N]
    st = np.zeros((n, 512), np.int64)
    st[:, 1:N + 1] = ((2 * a - ((p[:, :-2] + p[:, 2:]) >> 1) + ((((c + 1) ^ r) & 1) << 3) + ((r & 1) << 2) + 2) >> 4).clip(0, 15)
    sc = [np.zeros((32, 64), np.int64) for i in range(2)]
    for k, x in enumerate(first):
        x += x & 1
        for q, i in enumerate(range(0, n - 7, K)):
            for z, t in enumerate((cr, cb)):
                v = t[np.arange(i, i + 8) * h][:, x + z:x + 16:2].sum() >> 6
                j = k + 1 if k else 0
                v = min(7, max(-8, (v + (((j ^ q) & 1) << 2) + ((q & 1) << 1) + 1) >> 3))
                sc[z][q, j] = v
                if k == 0: sc[z][q, 1] = v
                if k == len(first) - 1: sc[z][q, j + 1] = v
    T = np.zeros((H, 32), np.int64)
    done = np.arange(H) // h                                                # whole rows above every line
    for i in range(32):
        q = done - 1 - (done - 1 - i) % 30                                  # the last row = i (mod 30) among them
        T[:, i] = i if i < 2 else np.where((q >= 2) & (done > i), q, n - 1 - (n - 1 - i) % 30)
    return dict(st=st, sc=sc, ring=T)


class Run:
    def __init__(R, name, pre=0, tid=7, n=24, ov=None, clip="street", t=5.0, m=None, ext=None, built=None):
        R.m = m or make.load(name)
        R.tid = tid
        R.W, R.H = vsim.TIMING[tid][:2]
        _, R.lat, R.P, R.c, R.b = built or make.build(R.m, name, True)
        R.lines = emu.LINES[tid][0]
        ov = ov or {}
        e = cpu38.Emu(R.c)
        g = emu.regs(R.m, pre, tid, ov)
        g["ext"] = getattr(R.m, "EXTV", 0)                                 # (what a source outside the pipeline would tell the processor)
        keep, tabs = {}, [q for q in R.P.nodes + (R.P.Q.nodes if R.P.Q else []) if q.kind == "tabl" and not getattr(q, "given", False)]
        for f in range(n - 1):
            e.field(g, 1)
            R.write(tabs, keep, e.order)                                    # (a table may be filled over several fields)
        R.keep = keep
        R.o = e.field(g, R.lines)
        R.e = e
        R.ports = {p: np.array([q.get(p, 0) for q in R.o], np.int64) for p in R.P.ports}
        cam = r34t.moment(clip, t, tid) if clip != "osc" else r34t.moment("street", t, tid)
        R.f = fr = cam.astype(np.int64)
        mk = ringstore if R.b.ringed else store
        R.store = mk(R.f, R.W, R.f.shape[0], emu.LINES[tid][1]) if not R.b.lined else None
        R.tabs = R.tables()
        R.prev = {}
        sw = {"s_rb": "s8", "s_li": "s7", "s_sdv": None}
        R.ext = {"s_%s" % k: (1 if g[k] else 0) for k in ("s7", "s8", "s9", "s10", "s11")}
        R.ext.update({"s_sd": int(emu.LINES[tid][1] >= 3), "s_md": int(emu.LINES[tid][1] == 2), "s_sdv": int(emu.LINES[tid][1] >= 3), "s_mdv": int(emu.LINES[tid][1] == 2), "s_rb": int(g["s8"] != 0), "s_li": int(g["s7"] != 0)})
        R.ext.update(s_rw=1436 if R.ext["s_sdv"] else 1916, s_rw4=1440 if R.ext["s_sdv"] else 1920, s_k12=int(emu.LINES[tid][1] in (0, 2)))
        R.ext.update(getattr(R.m, "EXT", {}))
        R.ext.update(ext or {})
        R.ly = R.lk = None
        R.bank = None
        if R.P.Q:
            R.paint()
        if R.b.lined:                                                      # two lines of what comes out of the mixer
            q = R.blocks({"y": R.b.wy, "c": R.b.wc})
            y, c, H = q["y"] & 255, q["c"], R.lines
            R.ly = np.zeros((H, 2048), np.int64); R.ly[:, :R.W] = y
            z = 2 if R.ext["s_sdv"] else 4
            N = R.W // z
            R.lk = np.zeros((3, H, 1024), np.int64)
            R.lk[0, :, 1:N + 1] = y.reshape(H, N, z).sum(2) // z
            for i in (0, 1):
                R.lk[1 + i, :, 1:N + 1] = c.reshape(H, N, z)[:, :, i::2].sum(2) // (z // 2)
            R.lk[:, :, 0], R.lk[:, :, N + 1] = R.lk[:, :, 1], R.lk[:, :, N]
        elif (R.ports["cam"] != 16).any():                                 # the store holds what comes out of the mixer
            q = R.blocks({"y": R.b.wy, "c": R.b.wc})
            f = np.empty(q["y"].shape + (3,), np.int64)
            f[..., 0] = (q["y"] + 16) << 2
            f[:, 0::2, 1] = f[:, 1::2, 1] = (q["c"][:, 0::2] << 2) + 512
            f[:, 0::2, 2] = f[:, 1::2, 2] = (q["c"][:, 1::2] << 2) + 512
            R.store = mk(f, R.W, f.shape[0], emu.LINES[R.tid][1])
            fr = f
        if hasattr(R.m, "prepare"):                                        # (what a program's own hardware makes of the picture)
            R.m.prepare(R, fr, n)

    def write(R, tabs, mem, order):
        """what a field's program writes into the tables: mem = {table: words}"""
        for n in tabs:
            t = mem.setdefault(n.name, np.zeros(4096, np.int64))
            step = [q.name + "_d" for q in tabs if q.auto and q.port == n.port]
            a = 0
            for p, v in order:
                if p == n.port + "_a": a = v & (n.size - 1)
                elif p == n.name + "_d": t[a] = v & 0xFFFF
                if p in step: a = (a + 1) & (n.size - 1)

    def tables(R):
        """the tables the processor writes, as they are at every line (one copy when they are only written before the first)"""
        T, mk = {}, R.e.marks
        tabs = [n for n in R.P.nodes + (R.P.Q.nodes if R.P.Q else []) if n.kind == "tabl" and not getattr(n, "given", False)]
        step = {}
        for n in tabs:
            if n.auto: step.setdefault(n.port, []).append(n.name + "_d")
        for n in tabs:
            t = R.keep[n.name].copy() if n.name in R.keep else np.zeros(4096, np.int64)
            a, k, per = 0, 0, []
            chg = False
            for i, (p, v) in enumerate(R.e.order):
                while k < len(mk) and mk[k] <= i:
                    if k >= 1: per.append(t.copy() if chg or not per else per[-1])
                    k += 1
                    chg = False
                if p == n.port + "_a": a = v & (n.size - 1)
                elif p == n.name + "_d":
                    if t[a] != v & 0xFFFF: chg = True
                    t[a] = v & 0xFFFF
                if p in step.get(n.port, ()): a = (a + 1) & (n.size - 1)
            while len(per) < R.lines:
                per.append(t.copy() if chg or not per else per[-1]); chg = False
            same = all(q is per[0] for q in per)
            T[n.name] = per[-1] if same else np.stack(per[:R.lines])
        return T

    def paint(R):
        """what the painter does: every line's strips from the numbers sent while the line before was shown, painted in their order; and the tables it fills"""
        Q, b, H, m = R.P.Q, R.b, R.lines, R.m
        first = dict(R.e.order[:R.e.marks[0]])
        base = dict(R.o[0])
        ports = {p: np.array([first.get(p, base.get(p, 0))] + [R.o[i].get(p, 0) for i in range(H - 1)], np.int64) for p in Q.ports}
        assert (ports["pit"] == ports["pit"][0]).all()
        many = ports["nit"] & 255                                            # (a line may have fewer strips than another: the others are then not painted)
        pit, nit, step = int(ports["pit"][0]) + 1, int(many.max()), getattr(m, "ORDER", 1)
        order = [i for k in range(step) for i in range(k, nit, step)]
        X = pit * nit
        E = R.QE = QEnv(Q, R.tid, ports, dict(i_slot=np.tile(np.arange(pit), nit)[None, :], i_item=np.repeat(np.array(order, np.int64), pit)[None, :], i_run=(np.repeat(np.array(order, np.int64), pit)[None, :] < many[:, None]).astype(np.int64)), np.arange(H), X)
        E.ext, E.tabs = {**R.ext, "i_half": lambda E: E.lines & 1}, R.tabs
        q = {n.name: n for n in Q.nodes}
        full = lambda n: E.node(q[n])
        bank = np.full((H, 2048), 255, np.int64)
        x0, x1, ident, go = full("sx0"), full("sx1"), full("sid"), full("go")
        px = np.arange(2048)[None, :]
        for x in np.flatnonzero((go & 1).any(0)):
            a, z = x0[:, x, None], np.where(go[:, x] & 1, x1[:, x], -1)[:, None]
            bank = np.where((px >= a) & (px <= z), ident[:, x, None], bank)
        R.bank, R.pitch, R.order = bank, pit, order
        for n in R.P.nodes:
            if n.kind == "tabl" and getattr(n, "given", False):
                t = np.zeros((H, 4096), np.int64)
                we, wa, wd = full(n.name + "_we"), full(n.name + "_wa"), full(n.name + "_wd")
                for x in np.flatnonzero((we & 1).any(0)):
                    l = np.flatnonzero(we[:, x] & 1)
                    t[l, wa[l, x] & (n.size - 1)] = wd[l, x] & ((1 << n.w) - 1)
                R.tabs[n.name] = t

    def strip(R, name, at):
        """real values of a node of the painter's pipeline: lines x strips (in the painter's order), in the strips' clock at"""
        n = [n for n in R.P.Q.nodes if n.name == name][0]
        return R.QE.node(n)[:, at::R.pitch] / 2.0 ** n.x.f

    def blocks(R, want, step=24, rows=None):
        """want: {key: node or expression} -> {key: array}"""
        out = {k: [] for k in want}
        R.prev = {}
        lines = np.arange(R.lines) if rows is None else np.asarray(rows)
        for i in range(0, len(lines), step):
            E = Env(R.P, R.W, R.tid, R.ports, R.f, R.store, R.tabs, lines[i:i + step], R.prev)
            E.drop = {c[1]: c[3] for c in R.P.code if c[0] == "par"}
            E.ly, E.lk, E.bank = R.ly, R.lk, R.bank
            E.ext = R.ext
            E.close()
            for k, x in want.items():
                v = E.val(x) if not hasattr(x, "kind") else E.node(x)
                out[k].append(np.broadcast_to(v, (len(E.lines), E.x.shape[1]))[:, M:-M].copy())
        return {k: np.concatenate(v) for k, v in out.items()}

    def find(R, name):
        q = [n for n in R.P.nodes if n.name == name]
        assert q, ("no node", name)
        return q[0]

    def get(R, *names, rows=None):
        """real values of nodes"""
        q = R.blocks({k: R.find(k) for k in names}, rows=rows)
        r = [q[k] / 2.0 ** R.find(k).x.f for k in names]
        return r[0] if len(r) == 1 else r

    def picture(R):
        q = R.blocks({k: R.find(k) for k in ("oy", "ou", "ov")})
        o = np.stack([q["oy"], q["ou"] & 1023, q["ov"] & 1023], -1)
        return r24t.frame(o, R.tid)


def _one(a):
    """a picture in a process of its own (the compiled program comes with the fork)"""
    name, pre, tid, n, ov, clip, t = a
    return np.asarray(Run(name, pre, tid, n, ov, clip, t, m=JOB[0], built=JOB[1]).picture().convert("RGB"))


JOB = [None, None]


def pictures(jobs, n=8):
    import multiprocessing as mp
    with mp.get_context("fork").Pool(min(n, len(jobs))) as p:
        return [Image.fromarray(a) for a in p.map(_one, jobs, 1)]


def main():
    a = sys.argv[1:]
    name = a[0]
    kw = dict(q.split("=") for q in a[1:] if "=" in q)
    rest = [q for q in a[1:] if "=" not in q]
    cmd = next((q for q in rest if q in ("knobs", "sizes", "film")), None)
    tid, n, clip, t = int(kw.pop("tid", 6 if cmd in ("knobs", "film") else 7)), kw.pop("n", None), kw.pop("clip", None), kw.pop("t", None)
    tag, pre, gap = kw.pop("tag", ""), int(kw.pop("pre", 0)), int(kw.pop("gap", 6))
    ov = {k: float(v) for k, v in kw.items()}
    pres = [int(q) for q in rest if q.isdigit()]
    m = make.load(name)
    looks = p38.SK.get(name, [])
    JOB[:] = [m, make.build(m, name, True)]

    def job(i, tid, **k):
        l = looks[i] if i < len(looks) else dict(c="street", t=1, w=.4, n="")
        nn = int(n) if n else max(24, int(round((l["w"] or .2) * r34t.rate(tid))))
        return (name, i, tid, nn + k.pop("more", 0), {**ov, **k}, clip or l["c"], float(t) if t else l["t"] + 4)
    out = make.W + "/view/num_%s%s%s.jpg" % (name, "_" + cmd if cmd else "", tag)
    if cmd == "knobs":
        ks = [q for q in rest if q[0] in "ksp" and q[1:].isdigit()] or ["k1", "k2", "k3", "k4", "k5", "k6", "p12", "s7", "s8", "s9", "s10", "s11"]
        J = [(k, v) for k in ks for v in ((0, 1) if k[0] == "s" else (0, 50, 100))]
        p = pictures([job(pre, tid, **{k: v}) for k, v in J])
        p38.sheet([("%s = %s" % q, z) for q, z in zip(J, p)], 6 if len(J) > 9 else 3, 420 if len(J) > 9 else 640, out)
    elif cmd == "sizes":
        T = (7, 6, 2, 0, 8, 4)
        p38.sheet([("tid %d  %s" % (q, "x".join(map(str, vsim.TIMING[q][:2]))), z) for q, z in zip(T, pictures([job(pre, q) for q in T]))], 3, 720, out)
    elif cmd == "film":
        p38.sheet([("+%d" % (i * gap), z) for i, z in enumerate(pictures([job(pre, tid, more=i * gap) for i in range(8)]))], 4, 640, out)
    elif len(pres) == 1:
        z = pictures([job(pres[0], tid)])[0]
        f = make.W + "/view/num_%s%s_%d.png" % (name, tag, pres[0])
        z.save(f)
        print(f)
    else:
        p38.sheet([(m.PRESETS[i][0], z) for i, z in zip(pres or range(6), pictures([job(i, tid) for i in pres or range(len(m.PRESETS))]))], 3, 860, out)


if __name__ == "__main__":
    main()
