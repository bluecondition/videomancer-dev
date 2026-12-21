#!/usr/bin/env python3
"""Bishop II mesh compiler: the drawn head (mesh.js, beside this file) -> the machine's tables (mesh.json).

The head is stored as one half plus the points that have no mirror image:
  stored vertex order  [ unmoved unpaired | moved unpaired (irises first) | moved paired | unmoved paired ]
                        0 ............ M0   M0 ....................... P0   P0 ...... M1   M1 ........ NV
  index 256 + s is the mirror image (x negated) of stored vertex s, for s >= P0.
  base ROM   (256 x 32): x [9:0], y [19:10], z [29:20] signed px, normal class [31:30] (0 front, 1 back, 2 neck)
  topology   (512 x 24): a [8:0], b [17:9], mirror image too [18], group [20:19] (0 face / iris, 1 facet, 2 skull / neck),
                         fill loop [22:21] (0 none, 1 the eye on the +x side, 2 the other eye, 3 mouth)
  morph ROM  (512 x 16): word (v - M0) * 8 + m = dy [15:8], dx [7:0], signed eighths of a px;
                         m = 0 mouth, 1 eye, 2 happy, 3 sad, 4 angry, 5 surprised, 6 jaw
"""
import json, math, os, sys, collections
HERE = os.path.dirname(os.path.abspath(__file__))
MORPHS = ["mouth", "eye", "happy", "sad", "angry", "surprised"]

def load_page_mesh():
    s = open(os.path.join(HERE, "mesh.js")).read()
    return json.loads(s[s.index("{"):s.rindex("}") + 1])

def compile_mesh(verbose=True):
    M = load_page_mesh()
    V = [(int(round(x)), int(round(y)), int(round(z))) for x, y, z in M["v"]]
    n = len(V); nface = M["nface"]
    E = [(a, b, g) for a, b, g in M["e"]]
    grp_v = [None] * n                               # vertex kind from the edges that use it
    for a, b, g in E:
        for i in (a, b):
            if i < nface: grp_v[i] = "face"
            elif g == 4: grp_v[i] = "iris"
            elif g == 3 and grp_v[i] is None: grp_v[i] = "neck"
            elif g == 2 and grp_v[i] in (None, "neck"): grp_v[i] = grp_v[i] or "shell"
    # neck points: the three neck rings (the top ring's points also carry skull edges)
    neck = set()
    for a, b, g in E:
        if g == 3: neck.add(a); neck.add(b)
    for i in range(nface, n):
        if i in neck: grp_v[i] = "neck"
        elif grp_v[i] is None: grp_v[i] = "shell"
    iris = [i for e in M["eyes"] for i in e["ring"]]
    # ---- per-vertex morph deltas in eighths of a px, and the jaw as a seventh morph
    D = [[(0, 0)] * 8 for _ in range(n)]
    for m, name in enumerate(MORPHS):
        for i, dx, dy in M["morphs"][name]:
            D[i][m] = (int(round(dx * 8)), int(round(dy * 8)))
    for k, e in enumerate(M["eyes"]):                # the irises flatten with the lids: dy = -(y - centre y)
        cy = int(round(e["c"][1]))
        for i in e["ring"]: D[i][1] = (0, -(V[i][1] - cy) * 8)
    for i in range(n):
        j = int(round(M["jw"][i] * 15 * 8))
        if j and grp_v[i] != "neck": D[i][6] = (0, j)
    moved = [any(d != (0, 0) for d in D[i]) or i in iris for i in range(n)]
    # ---- mirror pairs
    pos = {V[i]: i for i in range(n)}
    mu = {}
    for i, (x, y, z) in enumerate(V):
        if i in iris: continue
        if x == 0: mu[i] = i; continue
        for dz in (0, 1, -1):
            j = pos.get((-x, y, z + dz))
            if j is not None and j != i and grp_v[j] == grp_v[i] and j not in iris:
                mir = [(-dx, dy) for dx, dy in D[j]]
                if mir == D[i]: mu[i] = j
                break
    for i in list(mu):                               # keep it symmetric
        if mu.get(mu[i]) != i: del mu[i]
    stored_of = {}                                   # original index -> 9-bit machine index
    kinds = {"uu": [], "mu": [], "mp": [], "up": []}
    for i in range(n):
        if i in mu and mu[i] != i:
            if V[i][0] < 0: continue                 # the -x member is the mirror image
            kinds["mp" if moved[i] else "up"].append(i)
        else:
            kinds["mu" if moved[i] else "uu"].append(i)
    kinds["mu"].sort(key=lambda i: (0 if i in iris else 1, i))
    order = kinds["uu"] + kinds["mu"] + kinds["mp"] + kinds["up"]
    M0 = len(kinds["uu"]); P0 = M0 + len(kinds["mu"]); M1 = P0 + len(kinds["mp"]); NV = len(order)
    for s, i in enumerate(order):
        stored_of[i] = s
        if i in mu and mu[i] != i: stored_of[mu[i]] = 256 + s
    assert len(stored_of) == n
    assert NV <= 256 and (M1 - M0) <= 64, (NV, M1 - M0)
    def ncls(i):
        if grp_v[i] == "neck": return 2
        if grp_v[i] == "shell" and V[i][2] <= 0: return 1
        return 0
    base = [0] * 256
    for s, i in enumerate(order):
        x, y, z = V[i]
        assert -512 <= x < 512 and -512 <= y < 512 and -512 <= z < 512 and x >= 0 or not (i in mu and mu[i] != i)
        base[s] = (x & 1023) | (y & 1023) << 10 | (z & 1023) << 20 | ncls(i) << 30
    morph = [0] * 512
    for s in range(M0, M1):
        i = order[s]
        for m in range(8):
            dx, dy = D[i][m]
            assert -128 <= dx < 128 and -128 <= dy < 128, (i, m, dx, dy)
            morph[(s - M0) * 8 + m] = (dx & 255) | (dy & 255) << 8
    # ---- edges
    fill_of = {}
    for k, loop in enumerate(M["fill"]):             # two eye loops, then the mouth
        if k < 2:
            fid = 1 if sum(V[i][0] for i in loop) > 0 else 2
        else: fid = 3
        for q in range(len(loop)): fill_of[frozenset((loop[q], loop[(q + 1) % len(loop)]))] = fid
    for e in M["eyes"]:
        fid = 1 if e["c"][0] > 0 else 2
        r = e["ring"]
        for q in range(len(r)): fill_of[frozenset((r[q], r[(q + 1) % len(r)]))] = fid
    GM = {0: 0, 1: 1, 2: 2, 3: 2, 4: 0}
    eset = {}
    for a, b, g in E: eset[frozenset((a, b))] = (GM[g], fill_of.get(frozenset((a, b)), 0))
    done = set(); topo = []; nfill_missing = [k for k in fill_of if k not in eset]
    assert not nfill_missing, nfill_missing
    for a, b, g in E:
        k = frozenset((a, b))
        if k in done: continue
        gm, fid = eset[k]
        mir = None
        if a in mu and b in mu:
            km = frozenset((mu[a], mu[b]))
            if km != k and km in eset and km not in done:
                g2, f2 = eset[km]
                fm = {1: 2, 2: 1}.get(fid, fid)
                if g2 == gm and f2 == fm: mir = km
        done.add(k)
        sa, sb = stored_of[a], stored_of[b]
        if mir is not None:
            done.add(mir)
            # store the image whose fill loop number is its own: f_mir flips the eye for the other side
            topo.append(sa | sb << 9 | 1 << 18 | gm << 19 | fid << 21)
        else:
            topo.append(sa | sb << 9 | gm << 19 | fid << 21)
    NE = len(topo)
    assert NE <= 512, NE
    out = dict(NV=NV, M0=M0, P0=P0, M1=M1, NE=NE, IR1=M0 + len(iris), base=base, morph=morph, topo=topo + [0] * (512 - NE),
               order=order, stored_of={str(k): v for k, v in stored_of.items()}, eyes=M["eyes"], V=V, grp=grp_v)
    if verbose:
        print("stored vertices %d (unmoved unpaired %d, moved unpaired %d, moved paired %d, unmoved paired %d); drawn %d" %
              (NV, M0, P0 - M0, M1 - P0, NV - M1, n))
        print("moved (register file) %d   morph words %d" % (M1 - M0, (M1 - M0) * 8))
        print("stored edges %d (%d with a mirror image); drawn %d" % (NE, sum(1 for t in topo if t >> 18 & 1), len(E)))
        print("groups", collections.Counter(t >> 19 & 3 for t in topo), "fill", collections.Counter(t >> 21 & 3 for t in topo))
        print("normal classes", collections.Counter(ncls(i) for i in range(n)))
    return out

if __name__ == "__main__":
    o = compile_mesh()
    json.dump(o, open(os.path.join(HERE, "mesh.json"), "w"))
