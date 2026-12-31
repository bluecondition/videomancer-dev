"""probe.py <name> [pre=0] [tid=6] [line=300] [n=3] [k1=.. s7=..] sig ..: registers n_<sig> of the pixel pipeline in the simulated chip (a picture of slanted ramps) against the numeric model, one line, value by value"""
import os, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, "/home/ron/videomancer-dev/.r24_work/tools")
import numpy as np
import make, cpu38, emu, vsim, num
W = make.W
a = sys.argv[1:]
name = a[0]
kw = dict(q.split("=") for q in a[1:] if "=" in q)
pre, tid, line, n, at = [int(kw.pop(k, v)) for k, v in (("pre", 0), ("tid", 6), ("line", 300), ("n", 3), ("at", -1))]       # (at: show 24 values from this pixel on)
ov = {k: float(v) for k, v in kw.items()}
sig = [q for q in a[1:] if "=" not in q]
m = make.load(name)
built = make.build(m, name, True)
P = built[2]
nodes = {x.name: x for x in P.nodes}
if not sig:
    sig = [x.name for x in P.nodes if x.kind in ("reg", "gen") and "RAM" not in x.name]
d = make.R + "/programs/ron/putty/" + name
o = W + "/out/v_" + name
if not os.path.exists(o + "/x.v") or os.path.getmtime(o + "/x.v") < os.path.getmtime(d + "/%s.vhd" % name):
    subprocess.run([make.R + "/.r26_work/tools/vsim/build.sh", d, o], check=True, stdout=subprocess.DEVNULL)
xv = open(o + "/x.v").read()
sig = [s for s in sig if " n_%s;" % s in xv or " n_%s =" % s in xv]
src = open(W + "/tools/cosim.cpp").read()
i, j = src.index("    if (r->program_top__DOT__s_fld)"), src.index("    t->clk = 1;")
src = src[:i] + "    static long f = -1, l = -1; if (r->program_top__DOT__s_fld) { f++; l = 0; } if (r->program_top__DOT__s_tick) l++;\n    if (f == %d && l >= %d && l <= %d) printf(\"%%d %%ld%s\\n\", (int)r->program_top__DOT__p_av_0, l%s);\n" % (
    n - 1, line, line + 1, " %ld" * len(sig), "".join(", (long)r->program_top__DOT__n_%s" % s for s in sig)) + src[j:]
PY, PU, PV = "64 + (gx * 3 + gl * 2) % 800", "512 + (((gx >> 4) + (gl >> 3)) % 64 - 32) * 8", "512 + ((gx >> 5) % 32 - 16) * 16"
for z, w in (("y", PY), ("u", PU), ("v", PV)):
    q = "t->data_in__05b%s__05d = %d;" % (z, 64 if z == "y" else 512)
    assert q in src
    src = src.replace(q, "t->data_in__05b%s__05d = av ? %s : %d;" % (z, w, 64 if z == "y" else 512))
src = src.replace("  auto tick = [&]", "  int gx = 0, gl = 0;\n  auto tick = [&]").replace("x < HT; x++) tick(", "x < HT; x++) { gx = x - HA; gl = ln; tick(").replace("ln < -vb + 5));", "ln < -vb + 5)); }")
if "p_av_0" not in xv:
    src = src.replace("(int)r->program_top__DOT__p_av_0", "(int)AV0")
    import re
    q = re.search(r"(input|wire|reg) (\[\S+\]) p_av;", xv) or re.search(r"(\[\S+\]) p_av\b", xv)
    hi, lo = [int(z) for z in q.group(q.lastindex).strip("[]").split(":")]
    b = abs(hi - lo) if hi < lo else hi - lo                                      # p_av(0) is the first bit written = the highest
    w = "r->program_top__DOT__p_av"
    src = src.replace("AV0", "((%s[%d] >> %d) & 1)" % (w, b // 32, b % 32) if b >= 64 else "((%s >> %d) & 1)" % (w, b))
open(o + "/probe.cpp", "w").write(src)
asc = "((31-(i))*10+(b))"
cmd = """source %s/videomancer-sdk/build/oss-cad-suite/environment; cd %s; rm -rf objp; verilator --cc --exe --build -j 4 -O1 --public-flat-rw --x-assign unique --x-initial unique --noassert -Wno-fatal -Wno-lint -Wno-style -Wno-WIDTH -Wno-UNOPTFLAT -Wno-MULTIDRIVEN --top-module program_top -CFLAGS "-O1 '-DREGBIT(i,b)=(%s)'" --Mdir objp x.v probe.cpp > probe.log 2>&1 && cp objp/Vprogram_top probe; r=$?; rm -rf objp; exit $r""" % (make.R, o, asc)
if subprocess.run(["bash", "-c", cmd]).returncode:
    print(subprocess.run("grep -a error %s/probe.log | head" % o, shell=True, capture_output=True, text=True).stdout); raise SystemExit(1)
r = emu.regs(m, pre, tid, ov)
reg = [r["k%d" % (i + 1)] >> 5 for i in range(6)] + [sum((1 << i) for i in range(5) if r["s%d" % (i + 7)]), r["p12"] >> 5, tid]
out = subprocess.run([o + "/probe"] + [str(q) for q in vsim.TIMING[tid][:5]] + [str(n)] + [str(q) for q in reg] + [str(built[1])], capture_output=True, text=True).stdout.split("\n")
v = np.array([[int(z) for z in l.split()] for l in out if l and l[0] in "01"], np.int64)
on = v[:, 0]
c0 = int(np.flatnonzero((on[1:] == 1) & (on[:-1] == 0))[0]) + 1                 # pixel 0 at the pipeline's time 0
R = num.Run(name, pre, tid, n, ov, "osc", 5.0, m=m, built=built)
gl, gx = np.mgrid[0:R.f.shape[0], 0:R.W]
for i, w in enumerate((PY, PU, PV)):
    R.f[..., i] = eval(w)
if R.store:
    R.store = (num.ringstore if R.b.ringed else num.store)(R.f, R.W, R.f.shape[0], emu.LINES[tid][1])
if hasattr(R.m, "prepare"):
    R.m.prepare(R, R.f, n)
E = R.blocks({s: nodes[s] for s in sig}, rows=[line])
if at >= 0:                                                            # (with the columns after the picture)
    z = num.Env(R.P, R.W, R.tid, R.ports, R.f, R.store, R.tabs, np.array([line]), {})
    z.drop, z.ly, z.lk, z.bank, z.ext = {c[1]: c[3] for c in R.P.code if c[0] == "par"}, R.ly, R.lk, R.bank, R.ext
    z.close()
    E = {s: np.broadcast_to(z.node(nodes[s]), (1, z.x.shape[1]))[:, num.M:] for s in sig}
for i, s in enumerate(sig):
    x = nodes[s]
    t = x.t
    h = v[c0 + t:c0 + t + R.W + 8 * (at >= 0), 2 + i]
    e = E[s][0][:len(h)]
    h, e = h & ((1 << x.w) - 1), e & ((1 << x.w) - 1)
    b = np.flatnonzero(h != e)
    sh = lambda q: (num.sx(q, x.w) if x.x.s else q) / 2.0 ** x.x.f
    if at >= 0:
        print("%-6s t %3d from %d:\n  chip  %s\n  model %s" % (s, t, at, " ".join("%g" % z for z in sh(h[at:at + 24])), " ".join("%g" % z for z in sh(e[at:at + 24]))))
    elif len(b) or len(sig) < 12:
        k = b[0] if len(b) else 0
        print("%-6s t %3d: %5d of %d differ%s" % (s, t, len(b), R.W, "" if not len(b) else ", first at %d; chip %s, model %s" % (k, sh(h[k:k + 9]), sh(e[k:k + 9]))))
