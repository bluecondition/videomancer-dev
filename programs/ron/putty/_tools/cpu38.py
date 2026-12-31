"""cpu38.py: the little processor of the putty programs: compiler (a small part of Python), emulator.

Machine: 512 (or 1024) words of 16 bits hold program and numbers. Accumulator a (18 bits signed), index register x (6 bits; 8 with xbits=8, for tables up to 256 words), 2 clocks an instruction, mul 10.
    ld m  a = m      add m  a += m      sub m  a -= m      mul m  a = a(15..0) * m >> 15 (both signed)      st m  m = a(15..0)
    jmp l   jn l (a < 0)   jp l (a >= 0)      wait (until the line that is being drawn has ended; the first wait of a field passes at once)
    m: a word, a word with x OR-ed into its address, an input, or a itself (add a: twice, mul a: the square). st also writes the outputs (ports) and x.
A field's run starts at 0 in vertical blanking.

Language: Python syntax, whole numbers.
    v = expr      v += expr      port = expr (a name in ports)      arr[i] = expr
    + - and * ( a * b = a b / 32768; a real constant c in a * c is a factor: any size )   a >> n   a << n   -a
    abs(a) min(a, b) max(a, b)   if / elif / else / while with one comparison ( < <= > >= , or a bare name: "is negative" )   wait()
    def f(a, b): ... return expr      functions (no recursion), arguments and names inside are their own unless declared "global"
    arr = [1, 2, 3]  at the top        a table (its start is lined up so that x can be OR-ed in); arr = [0] * 16 room for numbers
    N.x at the top: v = 5 outside any function before the first statement that runs sets nothing special: it is a normal store.
    const names (python numbers) come in through consts={}; init={} gives words their first value."""
import ast, re

LD, ADD, SUB, MUL, ST, WAIT, JMP, JN, JP = 0, 1, 3, 4, 8, 10, 12, 13, 14
IO, XF = 1 << 11, 1 << 10
NAMES = {LD: "ld", ADD: "add", SUB: "sub", MUL: "mul", ST: "st", WAIT: "wait", JMP: "jmp", JN: "jn", JP: "jp"}
INPUTS = ["k1", "k2", "k3", "k4", "k5", "k6", "p12", "fs", "s7", "s8", "s9", "s10", "s11", "tc", "rnd", "ext"]


def pairs(names):
    """every output gets two of the nine low address bits"""
    p = [(i, j) for i in range(9) for j in range(i)]
    p.sort(key=lambda q: (q[0] + q[1], q))
    assert len(names) + 1 <= len(p), "too many outputs: %d" % len(names)
    return {n: p[i] for i, n in enumerate(["x"] + list(names))}


class Comp:
    def __init__(s, src, ports=(), consts=None, init=None, words=512, ext=(), small=False, xbits=6, alias=None):
        s.words, s.consts, s.init, s.small, s.xbits = words, dict(consts or {}), dict(init or {}), small, xbits
        s.alias = dict(alias or {})        # words that go through one output, always in the order of their names: {name: output} (elem.Ring, serial)
        s.hw = list(dict.fromkeys(s.alias.get(n, n) for n in ports))
        hw = pairs(s.hw)
        s.ports = {**{n: hw[s.alias.get(n, n)] for n in ["x"] + list(ports)}, **{n: hw[n] for n in s.hw}}       # (a ring's entry may also be written by its own name, the words in their order)
        s.group = {h: [n for n in ports if s.alias.get(n) == h] for h in set(s.alias.values())}
        s.code = []                # [op, operand, source line]; operand: ("v", name) ("lit", n) ("arr", name, off, x?) ("lab", name) ("in", n) ("out", name) None
        s.arr, s.vars, s.funs, s.lab = {}, {}, {}, {}
        s.nl, s.fn, s.loc, s.nt, s.xv, s.line = 0, "", set(), 0, None, ""
        s.inputs = {n: i for i, n in enumerate(INPUTS)}
        src = "\n".join(l for l in src.split("\n"))
        s.src = src
        L = src.split("\n")
        t = ast.parse(src)
        body = []
        for n in t.body:
            if isinstance(n, ast.FunctionDef):
                s.funs[n.name] = n
            elif isinstance(n, ast.Assign) and isinstance(n.value, (ast.List, ast.BinOp, ast.Name)) and s._table(n):
                pass
            else:
                body.append(n)
        s.L = L
        s.used = []
        s.block(body)
        s.emit(JMP, ("lab", s.label("halt", True)))
        done = set()
        while True:
            todo = [f for f in s.used if f not in done]
            if not todo:
                break
            for f in todo:
                done.add(f)
                s.function(s.funs[f])
        s.link()

    # ---- helpers
    def _table(s, n):
        v, name = n.value, n.targets[0].id if isinstance(n.targets[0], ast.Name) else None
        if name is None:
            return False
        try:
            t = eval(compile(ast.Expression(v), "", "eval"), {"__builtins__": {"round": round, "int": int, "range": range}}, dict(s.consts))
        except Exception:
            return False
        if not isinstance(t, list):
            return False
        s.arr[name] = [int(round(q)) for q in t]
        return True

    def label(s, n=None, here=False):
        s.nl += 1
        n = "%s_%d" % (n or "l", s.nl)
        if here:
            s.put(n)
        return n

    def put(s, n):
        s.lab[n] = len(s.code)
        s.xv = None

    def emit(s, op, arg=None, keep=False):
        s.code.append([op, arg, s.line, keep])

    def var(s, n):
        if s.fn and n in s.loc:
            n = s.fn + "." + n
        s.vars.setdefault(n, s.init.get(n, 0))
        return ("v", n)

    def tmp(s):
        s.nt += 1
        n = "%s~%d" % (s.fn, s.nt)
        s.vars.setdefault(n, 0)
        return ("v", n)

    def const(s, n):
        """a number known now, or None"""
        try:
            for q in ast.walk(n):
                if isinstance(q, ast.Name) and q.id not in s.consts:
                    return None
                if isinstance(q, (ast.Call, ast.Subscript)):
                    return None
            return eval(compile(ast.Expression(n), "", "eval"), {"__builtins__": {}}, dict(s.consts))
        except Exception:
            return None

    def operand(s, n):
        """something an instruction can take directly, or None"""
        c = s.const(n)
        if c is not None:
            assert abs(c - round(c)) < 1e-9 and -32768 <= round(c) <= 65535, "constant %s in: %s" % (c, s.line)
            return ("lit", int(round(c)) & 0xFFFF)
        if isinstance(n, ast.Name):
            if n.id in s.inputs and not (s.fn and n.id in s.loc):
                return ("in", s.inputs[n.id])
            assert n.id not in s.arr and n.id not in s.ports, n.id
            return s.var(n.id)
        if isinstance(n, ast.Subscript):
            i = s.const(n.slice)
            if i is not None:
                return ("arr", n.value.id, int(i), False)
            if isinstance(n.slice, ast.Name) and s.xv == s.var(n.slice.id)[1]:
                return ("arr", n.value.id, 0, True)
        return None

    def index(s, n):
        """makes x hold the index of arr[i]"""
        i = n.slice
        if isinstance(i, ast.Name):
            v = s.var(i.id)
            if s.xv == v[1]:
                return
            s.emit(LD, v)
            s.emit(ST, ("out", "x"))
            s.xv = v[1]
        else:
            s.ev(i)
            s.emit(ST, ("out", "x"))
            s.xv = None

    # ---- expressions: result in a
    def ev(s, n):
        o = s.operand(n)
        if o is not None:
            s.emit(LD, o)
            return
        if isinstance(n, ast.Subscript):
            s.index(n)
            s.emit(LD, ("arr", n.value.id, 0, True))
            return
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, ast.USub):
            s.neg(n.operand)
            return
        if isinstance(n, ast.BinOp):
            if isinstance(n.op, (ast.Add, ast.Sub, ast.Mult)) and isinstance(n.right, ast.Subscript) and s.const(n.right.slice) is None and isinstance(n.right.slice, ast.Name) and s.plain(n.left) and s.const(n.left) is None:
                s.index(n.right)                        # a op table[i]: the index first, then a, then straight from the table
                s.ev(n.left)
                s.emit(ADD if isinstance(n.op, ast.Add) else SUB if isinstance(n.op, ast.Sub) else MUL, ("arr", n.right.value.id, 0, True))
                return
            if isinstance(n.op, (ast.Add, ast.Sub)):
                sub = isinstance(n.op, ast.Sub)
                r = s.arg(n.right, n.left)
                if r is None:
                    if not sub and s.arg(n.left, n.right) is not None:       # a + (complicated): the other way round
                        s.ev(n.right)
                        s.emit(ADD, s.arg(n.left, n.right))
                        return
                    s.ev(n.right)
                    t = s.tmp()
                    s.emit(ST, t)
                    s.ev(n.left)
                    s.emit(SUB if sub else ADD, t)
                    return
                s.ev(n.left)
                r = s.arg(n.right, None)
                s.emit(SUB if sub else ADD, r)
                return
            if isinstance(n.op, ast.Mult):
                l, r = n.left, n.right
                cl, cr = s.const(l), s.const(r)
                if cl is None and s.operand(l) is None and ast.dump(l) == ast.dump(r):
                    s.ev(l)
                    s.emit(MUL, ("acc",))
                    return
                if cl is not None:
                    l, r, cl, cr = r, l, cr, cl
                if cr is not None:
                    s.factor(l, float(cr))
                    return
                o = s.arg(r, l)
                if o is None and s.arg(l, r) is not None:
                    l, r = r, l
                    o = s.arg(r, l)
                if o is None:
                    s.ev(r)
                    o = s.tmp()
                    s.emit(ST, o)
                s.ev(l)
                s.emit(MUL, s.arg(r, None) if o[0] != "v" or "~" not in o[1] else o)
                return
            if isinstance(n.op, ast.RShift):
                k = int(s.const(n.right))
                s.ev(n.left)
                s.emit(MUL, ("lit", 1 << (15 - k)))
                return
            if isinstance(n.op, ast.LShift):
                k = int(s.const(n.right))
                s.ev(n.left)
                s.double(k)
                return
        if isinstance(n, ast.Call):
            f = n.func.id
            if f == "abs":
                s.ev(n.args[0])
                t, e = s.tmp(), s.label()
                s.emit(JP, ("lab", e))
                if s.small:
                    s.emit(MUL, ("lit", 0x8000))
                else:
                    s.emit(ST, t)
                    s.emit(LD, ("lit", 0))
                    s.emit(SUB, t)
                s.put(e)
                return
            if f in ("min", "max") and s.const(n.args[1]) == 0:
                s.ev(n.args[0])
                e = s.label()
                s.emit(JN if f == "min" else JP, ("lab", e))
                s.emit(LD, ("lit", 0))
                s.put(e)
                return
            if f in ("min", "max"):
                b = s.operand(n.args[1])
                if b is None:
                    s.ev(n.args[1])
                    b = s.tmp()
                    s.emit(ST, b)
                s.ev(n.args[0])
                t, e, g = s.tmp(), s.label(), s.label()
                s.emit(SUB, b)
                s.emit(JN if f == "min" else JP, ("lab", e))
                s.emit(LD, ("lit", 0))
                s.put(e)
                s.emit(ADD, b)
                return
            if f == "raw":                              # raw(a): the low 16 bits of a as a signed number
                s.ev(n.args[0])
                t = s.tmp()
                s.emit(ST, t)
                s.emit(LD, t, True)
                return
            assert f in s.funs, "unknown function %s: %s" % (f, s.line)
            s.call(f, n.args)
            return
        raise SystemExit("can't compile: " + s.line)

    def arg(s, n, other):
        """an operand that can be used after `other` has been worked out"""
        o = s.operand(n)
        if o is None:
            return None
        if o[0] == "arr" and o[3] and other is not None and not s.plain(other):
            return None
        return o

    def plain(s, n):
        return not any(isinstance(q, (ast.Subscript, ast.Call)) for q in ast.walk(n))

    def neg(s, n):
        o = s.operand(n)
        if o is None:
            s.ev(n)
            o = s.tmp()
            s.emit(ST, o)
        s.emit(LD, ("lit", 0))
        s.emit(SUB, o)

    def double(s, k):
        for _ in range(k):
            s.emit(ADD, ("acc",))

    def factor(s, l, c):
        if c < 0:
            if c >= -1:
                s.ev(l)
                s.emit(MUL, ("lit", int(round(c * 32768)) & 0xFFFF))
                return
            s.factor(l, -c)
            t = s.tmp()
            s.emit(ST, t)
            s.emit(LD, ("lit", 0))
            s.emit(SUB, t)
            return
        k = 0
        while c >= 2:
            c /= 2
            k += 1
        if c >= 1 - 1e-9:
            if abs(c - 1) < 1e-9:
                s.ev(l)
            else:
                o = s.operand(l)
                if o is None:
                    s.ev(l)
                    o = s.tmp()
                    s.emit(ST, o)
                else:
                    s.emit(LD, o)
                s.emit(MUL, ("lit", int(round((c - 1) * 32768))))
                s.emit(ADD, o)
        else:
            s.ev(l)
            s.emit(MUL, ("lit", int(round(c * 32768))))
        s.double(k)

    # ---- functions
    def call(s, f, args):
        d = s.funs[f]
        if f not in s.used:
            s.used.append(f)
        P = [q.arg for q in d.args.args]
        assert len(P) == len(args), "arguments: " + s.line
        T = []
        for i, q in enumerate(args):
            s.ev(q)
            if i < len(args) - 1 and not all(s.operand(z) is not None for z in args[i + 1:]):
                t = s.tmp()
                s.emit(ST, t)
                T.append(t)
            else:
                s.vars.setdefault(f + "." + P[i], 0)
                s.emit(ST, ("v", f + "." + P[i]))
                T.append(None)
        for i, t in enumerate(T):
            if t is not None:
                s.vars.setdefault(f + "." + P[i], 0)
                s.emit(LD, t)
                s.emit(ST, ("v", f + "." + P[i]))
        b = s.label("back")
        s.emit(LD, ("jmp", b))
        s.emit(ST, ("ret", f))
        s.emit(JMP, ("lab", "f:" + f))
        s.put(b)

    def function(s, d):
        s.fn = d.name
        g = set()
        for q in ast.walk(d):
            if isinstance(q, ast.Global):
                g |= set(q.names)
        s.loc = {a.arg for a in d.args.args}
        for q in ast.walk(d):
            if isinstance(q, ast.Name) and isinstance(q.ctx, ast.Store) and q.id not in g and q.id not in s.ports and q.id not in s.arr:
                s.loc.add(q.id)
        s.put("f:" + d.name)
        s.rets = []
        s.block([q for q in d.body if not isinstance(q, ast.Global)])
        for r in s.rets:
            s.lab[r] = len(s.code)
        s.xv = None
        s.lab["r:" + d.name] = len(s.code)
        s.emit(JMP, ("lab", "f:" + d.name))            # overwritten by every caller
        s.fn, s.loc = "", set()

    # ---- statements
    def block(s, body):
        for n in body:
            s.line = s.L[n.lineno - 1].strip()
            s.stmt(n)

    def store(s, t):
        if isinstance(t, ast.Name):
            if t.id in s.ports:
                s.emit(ST, ("out", t.id))
            else:
                assert t.id not in s.inputs and t.id not in s.consts and t.id not in s.arr, "can't store: " + s.line
                v = s.var(t.id)
                s.emit(ST, v)
                if s.xv == v[1]:
                    s.xv = None
            return
        i = s.const(t.slice)
        if i is not None:
            s.emit(ST, ("arr", t.value.id, int(i), False))
        else:
            assert isinstance(t.slice, ast.Name) and s.xv == s.var(t.slice.id)[1], "index not ready: " + s.line
            s.emit(ST, ("arr", t.value.id, 0, True))

    def stmt(s, n):
        s.nt = 0                                        # the numbers in between are used up when a statement ends
        if isinstance(n, ast.Assign):
            t = n.targets[0]
            if isinstance(t, ast.Subscript) and s.const(t.slice) is None:
                if s.plain(n.value):
                    s.index(t)
                    s.ev(n.value)
                else:
                    s.ev(n.value)
                    q = s.tmp()
                    s.emit(ST, q)
                    s.xv = None if s.xv != s.var(t.slice.id)[1] else s.xv
                    s.index(t)
                    s.emit(LD, q)
            else:
                s.ev(n.value)
            for t in n.targets:
                s.store(t)
        elif isinstance(n, ast.AugAssign):
            s.stmt(ast.copy_location(ast.Assign([n.target], ast.BinOp(ast.Name(n.target.id, ast.Load()) if isinstance(n.target, ast.Name) else ast.Subscript(n.target.value, n.target.slice, ast.Load()), n.op, n.value)), n))
        elif isinstance(n, ast.If):
            e, z = s.label(), None
            s.cond(n.test, e)
            s.block(n.body)
            if n.orelse:
                z = s.label()
                s.emit(JMP, ("lab", z))
            s.put(e)
            if n.orelse:
                s.block(n.orelse)
                s.put(z)
        elif isinstance(n, ast.While):
            b, e = s.label(None, True), s.label()
            c = s.const(n.test)
            if c is None:
                s.cond(n.test, e)
            s.block(n.body)
            s.line = "(again)"
            s.emit(JMP, ("lab", b))
            s.put(e)
        elif isinstance(n, ast.Expr) and isinstance(n.value, ast.Call):
            if n.value.func.id == "wait":
                s.emit(WAIT)
            else:
                s.ev(n.value)
        elif isinstance(n, ast.Return):
            if n.value is not None:
                s.ev(n.value)
            r = s.label()
            s.rets.append(r)
            s.emit(JMP, ("lab", r))
        elif isinstance(n, (ast.Pass, ast.Global)):
            pass
        else:
            raise SystemExit("can't compile: " + s.line)

    def cond(s, n, e):
        """jumps to e when the test fails"""
        if isinstance(n, ast.Compare):
            a, b, o = n.left, n.comparators[0], n.ops[0]
            if isinstance(o, (ast.Gt, ast.LtE)):
                a, b = b, a
            zero = s.const(b) == 0
            if zero:
                s.ev(a)
            else:
                s.ev(ast.copy_location(ast.BinOp(a, ast.Sub(), b), n))
            if not isinstance(o, (ast.Lt, ast.Gt, ast.LtE, ast.GtE, ast.Eq)):
                raise SystemExit("this comparison is not made: " + s.line)
            s.emit(JP if isinstance(o, (ast.Lt, ast.Gt)) else JN, ("lab", e))         # a < b fails when a - b >= 0
            if isinstance(o, ast.Eq):                                                   # equal: not below, and not above either
                s.emit(SUB, ("lit", 1))
                s.emit(JP, ("lab", e))
            return
        s.ev(n)
        s.emit(JP, ("lab", e))

    # ---- clean-up
    def cut(s, i):
        del s.code[i]
        for k in s.lab:
            if s.lab[k] > i:
                s.lab[k] -= 1

    def tidy(s):
        """loads of what is in the accumulator anyway, stores nobody reads, jumps to the next word"""
        again = True
        while again:
            again = False
            here = {}
            for k, v in s.lab.items():
                here.setdefault(v, []).append(k)
            same, i = set(), 0
            while i < len(s.code):
                op, a, _, keep = s.code[i]
                if i in here:
                    same = set()
                    if any(k.startswith("r:") for k in here[i]):     # a function's way back
                        i += 1
                        continue
                if op == LD:
                    if a in same and not keep:
                        s.cut(i)
                        again = True
                        break
                    same = {a}
                elif op == ST:
                    if a[0] == "v" and a in same and not keep:
                        s.cut(i)
                        again = True
                        break
                    if a[0] == "out" and a[1] == "x":
                        same = {q for q in same if not (q[0] == "arr" and q[3])}
                    elif a[0] == "arr":
                        same = {q for q in same if q[0] != "arr" or q[1] != a[1]} | {a}
                    elif a[0] == "v":
                        same.add(a)
                        if "~" in a[1]:                               # does anybody read it?
                            for op2, a2, _, k2 in s.code[i + 1:]:
                                if a2 == a:
                                    break
                            else:
                                op2 = ST
                            if op2 == ST:
                                s.cut(i)
                                again = True
                                break
                elif op in (JN, JP):
                    pass
                elif op == JMP and a[0] == "lab" and s.lab.get(a[1]) == i + 1:
                    s.cut(i)
                    again = True
                    break
                else:
                    same = set()
                i += 1
        used = {a for _, a, *_ in s.code if a and a[0] == "v"}
        s.vars = {k: v for k, v in s.vars.items() if ("v", k) in used}

    # ---- addresses
    def link(s):
        s.tidy()
        n = len(s.code)
        s.adr, s.val = {}, {}
        lits = []
        for op, a, *_ in s.code:
            if a and a[0] in ("lit", "jmp") and a not in lits:
                lits.append(a)
        items = [("v", k) for k in s.vars] + lits
        A = []
        for k, t in s.arr.items():
            m = 1
            while m < len(t):
                m *= 2
            A.append((m, k, t))
        A.sort(key=lambda q: -q[0])
        top = s.words
        for m, k, t in A:                              # tables from the top down, lined up
            top = (top - m) // m * m
            s.adr[("arr", k)] = top
            for i in range(m):
                s.val[top + i] = (t[i] if i < len(t) else 0) & 0xFFFF
        holes = [s.adr[("arr", k)] + i for m, k, t in A for i in range(len(t), m)]       # unused ends of tables take single numbers
        for q in items:
            if holes:
                h = holes.pop()
                s.adr[q] = h
                s.val[h] = (s.vars[q[1]] if q[0] == "v" else q[1] if q[0] == "lit" else (JMP << 12 | s.lab[q[1]])) & 0xFFFF
                continue
            s.adr[q] = n
            s.val[n] = (s.vars[q[1]] if q[0] == "v" else q[1] if q[0] == "lit" else (JMP << 12 | s.lab[q[1]])) & 0xFFFF
            n += 1
        s.size = (len(s.code), len(s.vars), len(lits), sum(q[0] for q in A))
        # what does not fit below the tables goes into the holes between them
        assert n <= top, "program too long: %d words of %d (%d code, %d names, %d constants, %d tables)" % (n + s.words - top, s.words, *s.size)
        s.free = top - n
        s.mem = [0] * s.words
        s.txt = [""] * s.words
        for i, (op, a, l, _) in enumerate(s.code):
            w = op << 12
            if a:
                k = a[0]
                if k == "lab":
                    w |= s.lab[a[1]]
                elif k == "ret":
                    w |= s.lab["r:" + a[1]]
                elif k == "acc":
                    w |= IO | 16
                elif k == "in":
                    w |= IO | a[1]
                elif k == "out":
                    p = s.ports[a[1]]
                    w |= IO | 1 << p[0] | 1 << p[1]
                elif k == "arr":
                    w |= s.adr[("arr", a[1])] + a[2] | (XF if a[3] else 0)
                else:
                    w |= s.adr[a]
            s.mem[i] = w
            nm = {"acc": lambda: "a", "in": lambda: "<" + INPUTS[a[1]], "out": lambda: ">" + a[1], "arr": lambda: "%s[%s]" % (a[1], "x" if a[3] else a[2]), "lit": lambda: "#%d" % (a[1] - 65536 if a[1] > 32767 else a[1]),
                  "lab": lambda: a[1], "ret": lambda: "ret of " + a[1], "v": lambda: a[1], "jmp": lambda: "#jmp " + a[1]}
            s.txt[i] = "%-4s %s" % (NAMES[op], nm[a[0]]() if a else "")
        for i, v in s.val.items():
            s.mem[i] = v
        for q, i in s.adr.items():
            s.txt[i] = q[1] if q[0] in ("v", "arr") else ("%d" % (q[1] - 65536 if q[1] > 32767 else q[1]) if q[0] == "lit" else "jmp " + str(q[1]))

    def vhdl(s):
        """the table, eight words a line, with the first address of the line"""
        L = []
        n = s.words
        for i in range(0, n, 8):
            L.append("        " + ", ".join('x"%04X"' % v for v in s.mem[i:i + 8]) + ("," if i + 8 < n else " ") + "  -- %03d" % i)
        return "\n".join(L)

    def report(s):
        return "%d words (%d code, %d names, %d constants, %d tables), %d free" % (s.words - s.free, *s.size, s.free)


def sx(v, n):
    v &= (1 << n) - 1
    return v - (1 << n) if v >> (n - 1) else v


class Emu:
    """runs a compiled program. field(inputs, lines) -> list of {port: value} a line; clocks of the field part and of every line"""
    def __init__(s, c):
        s.c, s.m = c, list(c.mem)
        s.a, s.x = 0, 0

    def get(s, n):
        return sx(s.m[s.c.adr[("v", n)]], 16)

    def field(s, inp, lines, rnd=None):
        c, m, pc = s.c, s.m, 0
        out, cur, clk, t0, waits = [], {}, 0, 0, 0
        s.over = getattr(s, "over", {})                 # places where a number was too big for 16 bits: {address: worst}
        s.clocks = []
        s.order, s.stores, s.marks = [], [], []            # marks: how many port writes there were at each wait()
        inp = [int(inp.get(n, 0)) & 0xFFFF for n in INPUTS]
        while True:
            w = m[pc]
            op = w >> 12
            adr = w & ((1 << (c.words - 1).bit_length()) - 1)
            if w & XF and op in (LD, ADD, SUB, MUL, ST) and not w & IO:
                adr |= s.x
            pc += 1
            clk += 2
            if op in (LD, ADD, SUB, MUL):
                v = sx(s.a if w & 16 else inp[w & 15], 16) if w & IO else sx(m[adr], 16)
                if w & IO and w & 16 and v != s.a: s.over[pc - 1] = max(abs(s.a), s.over.get(pc - 1, 0))
                if op == LD: s.a = v
                elif op == ADD: s.a = sx(s.a + v, 18)
                elif op == SUB: s.a = sx(s.a - v, 18)
                else:
                    a = sx(s.a, 16)
                    if a != s.a: s.over[pc - 1] = max(abs(s.a), s.over.get(pc - 1, 0))
                    n = -1 if a < 0 else 0
                    q, p, mm = ((a ^ n) & 0x7FFF) << 1, 0, v ^ n
                    for _ in range(8):
                        z = p + (mm - n if q & 1 else 0)
                        z = (z >> 1) + (mm if q & 2 else 0)
                        p = z >> 1
                        q >>= 2
                    s.a = p
                    clk += 8
            elif op == ST:
                if w & IO:
                    k = c.code[pc - 1][1][1]
                    h = c.alias.get(k, k)
                    if h in c.group:                    # (words of a ring: the emulator sees to it that they come in their order)
                        r = s.__dict__.setdefault("turn", {})
                        n = c.group[h][r.get(h, 0)]
                        assert k in (n, h), "%s out of turn" % k
                        r[h] = (r.get(h, 0) + 1) % len(c.group[h])
                        k = n
                    if k == "x": s.x = s.a & ((1 << c.xbits) - 1)
                    else:
                        cur[k] = s.a
                        s.order.append((k, s.a))
                else:
                    if sx(s.a, 16) != s.a: s.over[pc - 1] = max(abs(s.a), s.over.get(pc - 1, 0))
                    m[adr] = s.a & 0xFFFF
                    s.stores.append((pc - 1, adr, s.a & 0xFFFF))
            elif op == WAIT:
                waits += 1
                s.marks.append(len(s.order))
                if len(out) >= lines:                       # the pass after the last line: never shown, but what it counts stays
                    s.over = keep
                    return out
                if len(out) + 1 < lines or waits == 1:
                    keep = dict(s.over)                     # (what is worked out after the last line is never shown)
                if waits == 1:
                    s.clocks.append(clk); clk = 0
                else:
                    s.clocks.append(clk); clk = 0
                    out.append(dict(cur))
            elif op == JMP: 
                if adr == pc - 1:
                    out.append(dict(cur))
                    return out
                pc = adr
            elif op == JN: pc = adr if s.a < 0 else pc
            elif op == JP: pc = adr if s.a >= 0 else pc
            if clk > 400000:
                raise SystemExit("runs too long, at %s" % c.txt[pc])


def warn(e, wraps=()):
    """prints where numbers overflowed (wraps: names that are meant to go round)"""
    for i, v in sorted(e.over.items()):
        t = (e.c.txt[i] + " -").split(None, 1)
        if t[1].strip(" -") not in wraps and "~" not in t[1] or t[0] == "mul":
            print("  overflow %d at %d: %s   (%s)" % (v, i, e.c.txt[i], e.c.code[i][2]))


SIN = '''
def sin(p):
    if p >= 16384:
        p = 32767 - p
    elif p < -16384:
        p = -32768 - p
    p = p + p
    q = p * p
    r = 25733 - (10539 - q * 0.036355) * q
    return (p * r) << 1
'''
# (sin(pi/2 x) = 2 x (.785313 - x2 (.321615 - x2 .036355)); p = 32768: half a turn; the result 32768 = 1)

DIV = '''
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
'''
# (a / b x 32768 for 0 <= a < b, about 400 clocks)

if __name__ == "__main__":
    import math
    c = Comp('''
tab = [3, 1, 4, 1, 5]
g = g + ((k1 - g) >> 3)
y = 0 - 540
while y < 540:
    i = 2
    t = tab[i] + tab[4]
    s = sin(y * 0.5 + 100)
    wait()
    u_0 = s
    u_s = t * 2.5 + abs(0 - y)
    y += 1
''' + SIN, ["u_0", "u_s"])
    print(c.report())
    e = Emu(c)
    o = e.field(dict(k1=8000), 40)
    print(e.clocks[:6], o[:3])
    c = Comp("u_0 = sin(k1)" + SIN, ["u_0"])
    e = Emu(c)
    w = max(abs(e.field(dict(k1=p), 1)[0]["u_0"] - 32768 * math.sin(p / 32768 * math.pi)) for p in range(-32768, 32768, 37))
    print("sine: worst error %.1f of 32768" % w, c.report())
