"""peek.py <name> [preset] [k1=..] [tid=7] -- v1 v2 ..: the processor's numbers after a field (names as in the program; f.x inside function f)"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import emu, cpu38, make
a = sys.argv[1:]
i = a.index("--")
names, a = a[i + 1:], a[:i]
kw = dict(q.split("=") for q in a if "=" in q)
tid, lines = int(kw.pop("tid", 7)), int(kw.pop("lines", 1))
rest = [q for q in a[1:] if "=" not in q]
m, c, e, o = emu.run(a[0], int(rest[0]) if rest else 0, tid, 1, {k: float(v) for k, v in kw.items()})
if lines > 1:
    o = e.field(emu.regs(m, int(rest[0]) if rest else 0, tid, {k: float(v) for k, v in kw.items()}), lines)
print({n: e.get(n) if ("v", n) in c.adr else [q.get(n) for q in o if n in q][:1] for n in names})
