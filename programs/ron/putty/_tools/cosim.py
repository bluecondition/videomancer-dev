"""cosim.py <name> [preset ..] [tid=0] [nf=3] [k1=..]: the processor in the simulated chip against its emulator, word by word, over nf fields; also the clock at which the last word of a line arrives"""
import os, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, "/home/ron/videomancer-dev/.r24_work/tools")
import make, cpu38, emu, vsim
W = make.W


def build(name, d):
    o = W + "/out/v_" + name
    if not os.path.exists(o + "/x.v") or os.path.getmtime(o + "/x.v") < os.path.getmtime(d + "/%s.vhd" % name):
        subprocess.run([make.R + "/.r26_work/tools/vsim/build.sh", d, o], check=True, stdout=subprocess.DEVNULL)
    if not os.path.exists(o + "/cosim") or os.path.getmtime(o + "/cosim") < max(os.path.getmtime(o + "/x.v"), os.path.getmtime(W + "/tools/cosim.cpp")):
        asc = "input [0:319] registers_in" in open(o + "/x.v").read()
        cmd = """source %s/videomancer-sdk/build/oss-cad-suite/environment; cd %s; rm -rf objc; verilator --cc --exe --build -j 4 -O3 --public-flat-rw --x-assign unique --x-initial unique --noassert -Wno-fatal -Wno-lint -Wno-style -Wno-WIDTH -Wno-UNOPTFLAT -Wno-MULTIDRIVEN --top-module program_top -CFLAGS "-O2 '-DREGBIT(i,b)=(%s)'" --Mdir objc x.v %s/tools/cosim.cpp > cosim.log 2>&1 && cp objc/Vprogram_top cosim; rm -rf objc""" % (
            make.R, o, "((31-(i))*10+(b))", W)
        subprocess.run(["bash", "-c", cmd], check=True)
    return o + "/cosim"


def main():
    a = sys.argv[1:]
    kw = dict(q.split("=") for q in a if "=" in q)
    kw0 = {k: kw.pop(k) for k in ("mem",) if k in kw}
    tid, nf = int(kw.pop("tid", 0)), int(kw.pop("nf", 3))
    d = kw.pop("dir", make.R + "/programs/ron/putty") + "/" + a[0]
    ov = {k: float(v) for k, v in kw.items()}
    rest = [int(q) for q in a[1:] if "=" not in q]
    m = make.load(a[0])
    v, lat, P, c, b = make.build(m, a[0], True)
    assert v == open(d + "/%s.vhd" % a[0]).read(), "the .vhd is older than its source: run make.py"
    exe = build(a[0], d)
    inv = {(1 << p[0] | 1 << p[1]): n for n, p in c.ports.items()}
    for pre in rest or range(len(m.PRESETS)):
        r = emu.regs(m, pre, tid, ov)
        reg = [r["k%d" % (i + 1)] >> 5 for i in range(6)] + [sum((1 << i) for i in range(5) if r["s%d" % (i + 7)]), r["p12"] >> 5, tid]
        t = vsim.TIMING[tid]
        out = subprocess.run([exe] + [str(q) for q in t[:5]] + [str(nf)] + [str(q) for q in reg] + [str(lat)] + (["mem"] if "mem" in kw0 else []), capture_output=True, text=True).stdout.split("\n")
        hw, ticks = [], 0
        if kw0:
            M, on = [], False
            for l in out:
                if l[:1] == "F":
                    if on: break
                    on = True
                elif l[:1] == "M" and on: M.append(tuple(int(q) for q in l.split()[1:]))
            e = cpu38.Emu(c); e.field(r, emu.LINES[tid][0])
            nb = 0
            for i, ((pc, adr, val), h) in enumerate(zip(e.stores, M)):
                if (adr, val) != h:
                    print("   store %d at %d: %s   emulator [%d] = %d, chip [%d] = %d   (%s)" % (i, pc, c.txt[pc], adr, cpu38.sx(val, 16), h[0], cpu38.sx(h[1], 16), c.code[pc][2]))
                    nb += 1
                    if nb > 5: break
            continue
        for l in out:
            if l[:1] == "F":
                hw.append([])
                ticks = 0
            elif l[:1] == "T":
                ticks = 1
            elif l[:1] == "D":
                print("   " + l[2:])
            elif l[:1] == "S" and l[2:] != "0 0 0":
                print("   syncs and avid against the input %d clocks before: %s clocks differ (hsync, vsync, avid)" % (lat, l[2:]))
            elif l[:1] == "O" and hw:
                _, mk, val, ck = l.split()
                n = inv.get(int(mk), "?%s" % mk)
                if n != "x":
                    hw[-1].append((n, cpu38.sx(int(val), 18), int(ck), ticks))
        e = cpu38.Emu(c)
        bad = 0
        for f in range(nf):
            e.field(r, emu.LINES[tid][0])
            em = [q for q in e.order]
            for i, (q, h) in enumerate(zip(em, hw[f] if f < len(hw) else [])):
                if c.alias.get(q[0], q[0]) != c.alias.get(h[0], h[0]) or cpu38.sx(q[1], 16) != cpu38.sx(h[1], 16):
                    bad += 1
                    if bad <= 6:
                        print("   field %d word %d: emulator %s, chip %s" % (f, i, q, h))
            if len(em) > len(hw[f]):
                print("   field %d: the chip sent %d words, the emulator %d" % (f, len(hw[f]), len(em)))
        due, room = P.due(), {}
        for f in hw:
            for n, _, ck, tk in f:
                if tk and ck < t[2]:                            # clocks left between a word and the first pixel (two left of the picture) that needs it
                    room[n] = min(room.get(n, 999), t[2] - t[0] - (lat - 4) + due.get(n, 0) - 7 - ck)
        late = list(getattr(m, "LATE", ())) + (P.Q.ports + ["go"] if P.Q else [])
        if P.Q:                                                         # the painter: from go on it empties the line and paints; all of it before the next line starts
            st = {}
            for n, v in e.order[:e.marks[t[1]]]:                        # (not what is sent after the last line)
                if n in ("pit", "nit"): st[n] = max(v, st.get(n, 0))
            need = t[0] // 8 + (st["pit"] + 1) * st["nit"] + P.Q.T + (st["pit"] + 1) + 6
            go = max(ck for f in hw for n, _, ck, tk in f if n == "go" and tk)
            print("   painter: starts at clock %d at the latest, needs %d, %d left of the line's %d" % (go, need, t[2] - go - need, t[2]))
        w = sorted([n for n in room if n not in late], key=room.get)           # (LATE: words of tables with two halves, written while the other half is read)
        print("%-16s tid %d: %d differences in %d words; latest words: %s" % (m.PRESETS[pre][0], tid, bad, len(em) * 3, ", ".join("%s %+d" % (n, room[n]) for n in w[:5])))


if __name__ == "__main__":
    main()
