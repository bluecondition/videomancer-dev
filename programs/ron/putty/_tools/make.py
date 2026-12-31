"""make.py <name>: prog/<name>.py -> programs/ron/putty/<name>/<name>.vhd and .toml (out=<dir>: somewhere else)

A program file holds
    TITLE, VERSION, DESC, CATS, ABOUT (the text at the head of the VHDL), COPY (True: the stored picture)
    KNOBS = [(label, default %, what it does, value labels or None)] * 5,  SWITCHES = [(label, off, on, what it does)] * 4,  SLIDER = (label, default %, what it does)
    PRESETS = [(name, {k1: %, .. s7: 0/1, p12: %})]      the first is Init
    pipe(P, b)    builds the pipeline and ends with b.out(y, c)
    CPU           the processor's program (cpu38.py), CONST: its named numbers
    EXTRA_D, EXTRA_B: more VHDL"""
import importlib.util, os, re, sys, textwrap
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import base38, cpu38, pipe
R = "/home/ron/videomancer-dev"
W = R + "/.putty_work"

CIN = {"k1": "'0' & unsigned(registers_in(0)) & \"00000\"", "k2": "'0' & unsigned(registers_in(1)) & \"00000\"", "k3": "'0' & unsigned(registers_in(2)) & \"00000\"", "k4": "'0' & unsigned(registers_in(3)) & \"00000\"",
       "k5": "'0' & unsigned(registers_in(4)) & \"00000\"", "k6": "'0' & unsigned(registers_in(5)) & \"00000\"", "p12": "'0' & unsigned(registers_in(7)) & \"00000\"", "fs": "\"0\" & s_fs & x\"00\"",
       "s7": "registers_in(6)(0) & (14 downto 0 => '0')", "s8": "registers_in(6)(1) & (14 downto 0 => '0')", "s9": "registers_in(6)(2) & (14 downto 0 => '0')", "s10": "registers_in(6)(3) & (14 downto 0 => '0')",
       "s11": "registers_in(6)(4) & (14 downto 0 => '0')", "tc": "(15 downto 3 => '0') & s_cls", "rnd": "s_rnd", "ext": "s_ext"}

# what every processor program starts with: the clock of the line, the camera and the test sheet. y: the line from the middle in 1/32 units (-17280 .. 17280), lp: units a line, x 128
CPU_HEAD = '''
lpt = [128, 256, 192, 288, 576, 240, 480]
x0t = [28800, 28800, 28800, 16200, 16200, 16200, 16200]
i = tc
lp = lpt[i]
x0 = x0t[i]
cam = 0
if s11 >= 0:
    cam = ((k6 >> 1) + 400) >> 10
sht = sht - (fs >> 6)
srt = srt - (fs >> 9)
'''
CPU_PRE = "sqv = y * y + x0 + srt"                      # before wait()
CPU_OUT = "sy = y\nsh = y + sht\nsq = sqv"              # after it

# the sharp store (base38 ring). q: the line's row, p: the row of the store that is shown there, both x 48: 15 rows later, less at the top, where the picture is spread over twice its height.
# o: what is taken off so that the place stays within the store. d: how many rows (x 48) up and down may be read. rs, cf, nc: 48 / lines a row, colour rows to a row, the last row with colour
RING_HEAD = '''
rst = [16, 24, 24, 24, 48, 24, 48]
cft = [910, 1214, 910, 1365, 1365, 1214, 1214]
nct = [16704, 12384, 16704, 10944, 10944, 13248, 13248]
rs = rst[i]
cf = cft[i]
nc = nct[i]
q = (rs >> 1) - 24
o = 0
'''
RING_PRE = '''
p = max((q - 48) >> 1, q - 720)
b = 1
if q < 72:
    b = 0
    p = 0
    if q < 24:
        p = 48
if p - o >= 2208:
    o = o + 1440
d = max(min(min(p - 298, nc - p), 643), 0)
q = q + rs
'''
RING_OUT = '''
bl = b
vb = (p - o) * 0.33334
vc = max(p * cf - 5, 4)
'''


def ind(t, n=1):
    return "\n".join("    " * n + l for l in t.strip("\n").split("\n"))


def glide(*names, k=3):
    """names like "k3": g3 follows the knob, an eighth of the way a field"""
    return "\n".join("g%s = g%s + ((%s - g%s) >> %d)" % (n[1:], n[1:], n, n[1:], k) for n in names)


def hold(n, by=160):
    """h1 follows knob k1 once it has moved by more than 5 counts (for knobs that choose)"""
    return "if abs(%s - h%s) >= %d:\n    h%s = %s" % (n, n[1:], by, n[1:], n)


def load(name):
    spec = importlib.util.spec_from_file_location(name, W + "/prog/%s.py" % name)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def pipes(m):
    """the program's pipelines, placed in time -> (P, b, T, Q). P.all: every port of the processor; P.Q: the painter's own pipeline or None"""
    P = pipe.Pipe()
    b = base38.Base(P, getattr(m, "SHEET_LINE", 16))
    m.pipe(P, b)
    T = P.solve(T4=4)
    Q, extra = None, []
    if b.painted:
        Q = b.Q = pipe.Pipe(pre="k_", wp="v")
        sb, ib = getattr(m, "SLOT_BITS", 6), getattr(m, "ITEM_BITS", 7)
        b.slot, b.item, b.run, b.half = Q.inp("i_slot", sb, 0), Q.inp("i_item", ib, 0), Q.inp("i_run", 1, 0), Q.ext("i_half", 0, 1)
        Q.par("pit", 0, 2 ** sb - 1)
        Q.par("nit", 0, 2 ** ib - 1)
        b.order = getattr(m, "ORDER", 1)
        m.items(Q, b)
        Q.solve(wav=.5)
        assert not set(Q.ports) & set(P.ports), ("ports of both pipelines", set(Q.ports) & set(P.ports))
        extra = Q.ports + ["go"]
    P.Q, P.all = Q, P.ports + extra
    return P, b, T, Q


# LZX's 18 tags (videomancer-sdk/docs/program-categories.md); the converter does not check them
TAGS = "Utility Color Mix Analog Glitch Mosaic Warp Mirror Time Edges Print Material Computer Camera Arcade Scene Pattern Op-Art".split()


def build(m, name, quiet=False):
    assert set(m.CATS) <= set(TAGS) and len(m.CATS) <= 3, m.CATS
    P, b, T, Q = pipes(m)
    lat = T + 4
    assert T < 128, "the sync counters have 7 bits"
    c = cpu38.Comp(m.CPU, P.all, getattr(m, "CONST", None), getattr(m, "INIT", None), getattr(m, "WORDS", 512), small=getattr(m, "SMALL", False), xbits=getattr(m, "XBITS", 6), alias=getattr(P, "alias", None))
    D, C, Wr = P.vhdl()
    D2, C2, W2 = Q.vhdl() if Q else ([], [], [])
    used = sorted({a[1] for op, a, *_ in c.code if a and a[0] == "in"})
    cin = "\n".join("                when %d => c_in <= %s;  -- %s" % (i, CIN[cpu38.INPUTS[i]], cpu38.INPUTS[i]) for i in used)
    ca = (c.words - 1).bit_length() - 1
    tw = b.wy.a[0].t if hasattr(b, "wy") else 0
    copy = getattr(m, "COPY", not b.lined and not b.ringed)
    kw = "23" if b.coarse_y else "15"
    rams = ([] if getattr(m, "SYNC_FF", False) else ["r_sy"]) + ["r_cm"] + (["r_s00", "r_s01", "r_s10", "r_s11", "r_c00", "r_c01", "r_c10", "r_c11", "r_wb"] if copy else []) + (["r_s00", "r_s01", "r_s10", "r_s11", "r_c00", "r_c01", "r_c10", "r_c11", "r_wl", "r_wc"] if b.ringed else []) + (["r_l0", "r_l1", "r_k0", "r_k1"] if b.lined else []) + (["r_p%d" % i for i in range(8)] if Q else []) + list(getattr(m, "RAMS", []))
    h = ["Copyright (C) 2026 czartroniks", "SPDX-License-Identifier: GPL-3.0-only", "", "Program Name:        " + m.TITLE, "Author:              czartroniks", ""]
    h += m.ABOUT.strip("\n").split("\n")
    h += ["", "Latency: %d clocks in every mode. processing_delay_clks = %d." % (lat, lat), "", "Controls:"]
    for i, k in enumerate(m.KNOBS):
        h.append("  registers_in(%d)     K%d  %-13s %s" % (i, i + 1, k[0], k[2]))
    h.append("  registers_in(5)     K6  Camera        strength of the camera over the printed test sheet")
    for i, k in enumerate(m.SWITCHES):
        h.append("  registers_in(6)(%d)  S%-2d %-13s %s / %s: %s" % (i, i + 7, k[0], k[1], k[2], k[3]))
    h.append("  registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone")
    h.append("  registers_in(7)     P12 %-13s %s" % (m.SLIDER[0], m.SLIDER[2]))
    h.append("  registers_in(8)     timing ID (3 downto 0)")
    h += ["", "This file is written by a small compiler (programs/ron/putty/_tools): the pixel pipeline (signals n_*, one register a clock; _dN = N clocks",
          "later) from a list of formulas, the table r_cm from the program of the little processor, which is printed in front of it."]
    head = "\n".join(("-- " + l).rstrip() for l in h) + "\n\n"
    src = "\n".join("    --| " + l if l.strip() else "    --|" for l in c.src.strip("\n").split("\n"))
    v = head + base38.LIB + "\narchitecture %s of program_top is\n\n" % name
    v += "    constant C_PROCESSING_DELAY_CLKS : natural := %d;\n    constant C_T  : natural := %d;    -- the pipeline's last clock\n    constant C_TW : natural := %d;    -- where the picture goes into the stores\n    constant C_CM : natural := %d;\n" % (lat, T, tw, c.words)
    ff = getattr(m, "SYNC_FF", False)
    v += pipe.helpers("".join(C + Wr + C2 + W2)) + (base38.FRAME_D.replace(base38.SYNC_RAM_D, base38.SYNC_FF_D) if ff else base38.FRAME_D)
    v += "\n    -- The processor's program (Python's way of writing; a * b = a b / 32768; it runs once in vertical blanking, then once a line):\n" + src + "\n"
    v += base38.CPU_D.replace("@CM@", c.vhdl()).replace("@CA@", str(ca)).replace("@XB@", str(c.xbits - 1))
    if copy:
        v += base38.COPY_D
    RD, RB = base38.RING_D, base38.RING_B
    for o, n in getattr(m, "RING_EDIT", []):                             # (a program may let something else use the ring's writer as well)
        assert (RD + RB).count(o) == 1, o
        RD, RB = RD.replace(o, n), RB.replace(o, n)
    if b.ringed:
        v += RD
    if b.lined:
        v += base38.LINE_D.replace("@KW@", kw)
    if Q:
        ib, step = getattr(m, "ITEM_BITS", 7), getattr(m, "ORDER", 1)       # ORDER 2: the even strips first, then the odd ones over them; 4: likewise
        v += base38.PAINT_D.replace("@SB@", str(getattr(m, "SLOT_BITS", 6) - 1)).replace("@IB@", str(ib - 1))
        nx = """v_n := ("00" & i_item) + %d;
                    if v_n < ("00" & p_nit) then
                        i_item <= v_n(%d downto 0);
                    %selse
                        i_run <= "0";
                    end if;""" % (step, ib - 1, "" if step == 1 else """elsif i_item(%d downto 0) /= %d then
                        i_item <= to_unsigned(0, %d) & (i_item(%d downto 0) + 1);
                    """ % (step.bit_length() - 2, step - 1, ib - step.bit_length() + 1, step.bit_length() - 2))
    v += getattr(m, "EXTRA_D", "")
    v += "\n    attribute no_rw_check : boolean;\n" + "".join("    attribute no_rw_check of %s : signal is true;\n" % r for r in rams)
    v += "\n    -- outputs of the processor\n    signal o_x : std_logic;\n" + "".join("    signal o_%s : std_logic;\n" % p for p in c.hw)
    v += "\n    -- the pixel pipeline\n" + "".join("    %s\n" % d for d in D)
    if Q:
        v += "\n    -- the strips' pipeline\n" + "".join("    %s\n" % d for d in D2)
    v += "\nbegin\n" + (base38.FRAME_B.replace(base38.SYNC_RAM_B, base38.SYNC_FF_B) if ff else base38.FRAME_B) + base38.CPU_B.replace("@CIN@", cin).replace("@CA@", str(ca)).replace("@XB@", str(c.xbits - 1))
    v += "\n" + "".join("    o_%s <= c_ow and c_ir(%d) and c_ir(%d);\n" % (h, *c.ports[next(n for n in ["x"] + P.all if c.alias.get(n, n) == h)]) for h in ["x"] + c.hw)
    if copy:
        v += base38.COPY_B
    if b.ringed:
        v += RB
    if b.lined:
        v += base38.LINE_B.replace("@KW@", kw)
    if Q:
        v += base38.PAINT_B.replace("@IB@", str(ib - 1)).replace("@NEXT@", nx).replace("@PMEM@", "\n".join(
            """            if p_pwe(%d) = '1' then r_p%d(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(%d) <= unsigned(r_p%d(to_integer(p_pra)));""" % (i, i, i, i) for i in range(8)))
        v += "\n" + "".join("    %s\n" % w for w in W2)
        v += "\n    p_item : process(clk)\n    begin\n        if rising_edge(clk) then\n" + "".join("            %s\n" % x for x in C2) + "        end if;\n    end process;\n"
    v += getattr(m, "EXTRA_B", "")
    v += "\n    ---------------------------------------------------------------------------\n    -- The pixel pipeline\n    ---------------------------------------------------------------------------\n" + "".join("    %s\n" % w for w in Wr)
    v += "\n    p_pipe : process(clk)\n    begin\n        if rising_edge(clk) then\n" + "".join("            %s\n" % x for x in C) + "        end if;\n    end process;\n"
    v += (base38.SYNC_FF_T if ff else "") + base38.TAIL_B + "\nend architecture %s;\n" % name
    if not quiet:
        print("%s: latency %d, %s" % (name, lat, P.report()))
        if Q:
            print("  strips: " + Q.report())
        print("  processor: " + c.report())
    return v, lat, P, c, b


def toml(m, name, lat):
    q = lambda p: int(round(p * 10.23))
    L = ["# %s - putty set, concept round 38, 2026-12-30 (v%s).  %s  See %s.vhd." % (m.TITLE, m.VERSION, m.DESC, name), "", "[program]", "processing_delay_clks = %d" % lat, 'program_id = "com.czartroniks.%s"' % name,
         'program_name = "%s"' % m.TITLE, 'program_version = "%s"' % m.VERSION, 'abi_version = ">=1.0,<2.0"', 'author = "czartroniks"', 'license = "GPL-3.0"', "categories = [%s]" % ", ".join('"%s"' % c for c in m.CATS),
         'program_type = "processing"', 'description = "%s"' % m.DESC, 'hardware_compatibility = ["rev_b"]', 'core = "yuv444_30b"']
    if getattr(m, "SEED", None):
        L += ["", "[firmware]", "seed = %d" % m.SEED]
    assert len(m.DESC.encode()) <= 127, len(m.DESC)
    kn = list(m.KNOBS) + [("Camera", 100, "strength of the camera over the printed test sheet", None)]
    for i, k in enumerate(kn):
        L += ["", "# " + k[2], "[[parameter]]", 'parameter_id = "rotary_potentiometer_%d"' % (i + 1), 'name_label = "%s"' % k[0]]
        if len(k) > 3 and k[3]:
            L += ["value_labels = [%s]" % ", ".join('"%s"' % v for v in k[3]), 'initial_value_label = "%s"' % k[3][k[1]]]
        else:
            L += ['control_mode = "linear"', "min_value = 0", "max_value = 1023", "initial_value = %d" % q(k[1]), "display_min_value = 0", "display_max_value = 100", 'suffix_label = "%"']
    for i, k in enumerate(list(m.SWITCHES) + [("Source", "Video", "Osc", "the camera, or the test sheet alone")]):
        L += ["", "# " + k[3], "[[parameter]]", 'parameter_id = "toggle_switch_%d"' % (i + 7), 'name_label = "%s"' % k[0], 'value_labels = ["%s", "%s"]' % (k[1], k[2]), 'initial_value_label = "%s"' % k[1]]
    L += ["", "# " + m.SLIDER[2], "[[parameter]]", 'parameter_id = "linear_potentiometer_12"', 'name_label = "%s"' % m.SLIDER[0], 'control_mode = "linear"', "min_value = 0", "max_value = 1023", "initial_value = %d" % q(m.SLIDER[1]),
          "display_min_value = 0", "display_max_value = 100", 'suffix_label = "%"']
    ID = {**{"k%d" % i: "rotary_potentiometer_%d" % i for i in range(1, 7)}, **{"s%d" % i: "toggle_switch_%d" % i for i in range(7, 12)}, "p12": "linear_potentiometer_12"}
    for n, d in m.PRESETS:
        assert len(n) <= 15, n
        L += ["", "[[preset]]", 'name = "%s"' % n]
        for k, v in d.items():
            lab = m.KNOBS[int(k[1]) - 1][3] if k[0] == "k" and k != "k6" and len(m.KNOBS[int(k[1]) - 1]) > 3 else None
            L.append("%s = %d" % (ID[k], v if k[0] == "s" else (2 * v + 1) * 512 // len(lab) if lab else q(v)))
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    for name in [a for a in sys.argv[1:] if "=" not in a]:
        m = load(name)
        v, lat, *_ = build(m, name)
        out = next((a[4:] for a in sys.argv if a.startswith("out=")), R + "/programs/ron/putty") + "/" + name
        os.makedirs(out, exist_ok=True)
        open(out + "/%s.vhd" % name, "w").write(v)
        open(out + "/%s.toml" % name, "w").write(toml(m, name, lat))
