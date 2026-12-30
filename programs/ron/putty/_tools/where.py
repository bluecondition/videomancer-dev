"""where.py <name> [n] [dir=<folder of the program>]: full-chip synthesis of HD Analog, then logic cells (LUTs, carries without a LUT, flip-flops) by the signal they work out"""
import collections, json, os, re, shutil, subprocess, sys
R = "/home/ron/videomancer-dev"; W = R + "/.putty_work"
n = sys.argv[1]
O = W + "/abl/where_" + n
J = O + "/bitstreams/hd_analog.json"
DIR = next((a[4:] for a in sys.argv if a.startswith("dir=")), R + "/programs/ron/putty/" + n)
shutil.rmtree(O, ignore_errors=True); os.makedirs(O)
subprocess.run("source %s/videomancer-sdk/build/oss-cad-suite/environment; make -C %s/videomancer-sdk/fpga PROGRAM=%s PROJECT_ROOT=%s/ CONFIG=hd_analog BUILD_ROOT=%s %s" % (R, R, n, DIR, O, J), shell=True, executable="/bin/bash", stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
m = [m for m in json.load(open(J))["modules"].values() if m.get("attributes", {}).get("top")][0]
names = collections.defaultdict(list)
for k, d in m["netnames"].items():
    for b in d["bits"]:
        if isinstance(b, int):
            names[b].append(k)


def base(b):
    c = [k.split(".")[-1] if "program_top_inst" in k else "core" for k in names.get(b, ["?"])]
    c = [re.split(r"_SB_|\[|\$", k)[0] for k in c]
    c.sort(key=lambda k: (not k.startswith("n_"), k.startswith("w"), len(k)))
    k = c[0]
    k = re.sub(r"_d\d+$", "", k)
    return re.sub(r"(_\d+|_s\d+|_x\d+)$", "", k)


L, F, C = collections.Counter(), collections.Counter(), collections.Counter()
lut_of = {}
for c in m["cells"].values():
    t, q = c["type"], c["connections"]
    if t == "SB_LUT4":
        L[base(q["O"][0])] += 1
        lut_of[tuple(map(str, (q["I1"][0], q["I2"][0], q["I3"][0])))] = 1
    elif t.startswith("SB_DFF"):
        F[base(q["Q"][0])] += 1
    elif t == "SB_CARRY":
        C[base(q["CO"][0])] += 1
G = collections.Counter()
for k in set(L) | set(F):
    G[k] = max(L[k], F[k])
print("LUT %d FF %d carry %d" % (sum(L.values()), sum(F.values()), sum(C.values())))
top = next((int(a) for a in sys.argv[2:] if a.isdigit()), 70)
for i, (k, v) in enumerate(sorted(G.items(), key=lambda q: -(L[q[0]] + F[q[0]]))[:top]):
    print("%-14s %4d L %4d F" % (k, L[k], F[k]), end="\n" if i % 4 == 3 else "   ")
print()
shutil.rmtree(O, ignore_errors=True)
