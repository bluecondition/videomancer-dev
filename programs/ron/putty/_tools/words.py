"""words.py <name>: how many words of the processor's program every source line costs (the dearest first), even when it is too long"""
import collections, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make, cpu38, pipe, base38
m = make.load(sys.argv[1])
P = pipe.Pipe(); b = base38.Base(P, getattr(m, "SHEET_LINE", 16)); m.pipe(P, b)
c = cpu38.Comp(m.CPU, P.ports, None, None, 8192, small=getattr(m, "SMALL", False), xbits=getattr(m, "XBITS", 6))
print(c.report())
n = collections.Counter(q[2] for q in c.code)
for l, k in n.most_common(int(sys.argv[2]) if len(sys.argv) > 2 else 45):
    print("%4d  %s" % (k, l))
