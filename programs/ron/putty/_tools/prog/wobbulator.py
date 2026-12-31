"""WOBBULATOR: the picture on an old tube, and somebody holds magnets to it"""
import math, sys
from pipe import *
import numpy as np
import make, cpu38, polar
from base38 import step
TITLE, VERSION = "Wobbulator", "0.1.0"
DESC = "The picture on an old tube while someone holds magnets to it. The beam's own lines show how it bends."
CATS = ["Warp", "Analog"]
ABOUT = """
The picture on an old television tube, and somebody holds magnets to it. Two waves push the beam up and down and from side to side, and the lines it draws,
thicker where the picture is light, show how it bends. The slider curls the whole raster from a sheet into a fan, a ring, and at last a ring in the middle of the screen.

Engine:
  picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
  curl     the raster lies on a circle whose middle is far below a flat picture and in the middle of a closed ring. For every 16th pixel a small unit (CORDIC: 15 turns by
           fixed angles, one a clock) finds how far the pixel lies from that middle and how far round, straight in points of the picture: the table r_kn holds its angles times
           the radius. In between straight lines, as running sums. Further copies of the two sums run where the pipeline needs them again
  waves    two sines by turns up and down (the wave and its fine ripple), two from side to side
  magnet   fixed to the glass: a bell across from block RAM times the bell down from the processor
  beam     lines whose thickness follows the brightness, their mean where they crowd; coloured by the phosphor
"""
KNOBS = [("Side Wave", 38, "how far the lines are pushed to the sides, in long S-curves", None),
         ("Speed", 32, "how fast the waves run", None),
         ("Upright Wave", 36, "how far they are pushed up and down", None),
         ("Phosphor", 0, "colour of the tube. At 0 a colour tube, then once round the wheel", None),
         ("Beam Lines", 48, "from no lines at all, through many fine ones, to a few thick ones", None)]
SWITCHES = [("Turn", "Still", "Turning", "the whole raster turns"),
            ("Magnet", "Off", "On", "a magnet wanders over the tube and drags the picture round"),
            ("Ripple", "Off", "On", "a second wave, three times as fine"),
            ("Raster", "Endless", "Edges", "the picture goes on in mirror images, or the raster ends and the dark tube shows")]
SLIDER = ("Curl", 34, "from a flat sheet through a fan to a closed ring of two mirrored pictures")
PRESETS = [("Init", {}),
           ("Closed Ring", dict(k1=18, k2=35, k3=30, k4=0, k5=50, s7=1, p12=100)),
           ("Green Tube", dict(k1=45, k2=40, k3=55, k4=36, k5=80, s10=1, p12=22)),
           ("Two Magnets", dict(k1=35, k2=36, k3=20, k4=56, k5=60, s8=1, p12=0)),
           ("Flower", dict(k1=30, k2=42, k3=78, k4=88, k5=40, s7=1, s9=1, s10=1, p12=100)),
           ("Hum Bars", dict(k1=55, k2=45, k3=0, k4=0, k5=70, p12=8))]
NOTES = dict(mark="Maybe",
    what="""The picture stands on an old television tube, and the lines of the beam show how it bends. Slow waves push them up and down and from side to side, a magnet can wander over the glass and drag the picture round, and every line is thicker where the picture is light. The slider curls the whole raster: from a flat sheet to a fan, until it closes to a ring of two mirrored pictures, and then the ring moves up into the middle of the screen.""",
    law=dict(K1="two waves down the picture push the lines to the sides, by up to 300 and 105 units (a picture is 1,080 units high), square law", K2="the waves run once in 25 s, up to once in 1.2 s, square law",
             K3="a wave along the lines pushes them up and down by up to 242 units, square law: two to three waves across a picture, seven round the closed ring", K4="below 2 % a colour tube; above, a single phosphor, its hue once round the wheel, white where the beam is strong",
             K5="up to 38 % the lines come in, from there on the picture is made of them alone; at the same time they get fewer and thicker, from 230 to 38 on a picture", S7="Still / Turning: once round in 27 s",
             S8="Off / On: a magnet wanders over the glass, twists what is under it and pushes it apart; it reaches 506 units", S9="Off / On: a ripple of 60 units, three times as fine as the wave of K3",
             S10="Endless / Edges: mirrored pictures without an end, or the raster ends and the dark tube shows, with a glow along the edge", P12="how far the raster is curled, eased: flat, a fan, at 75 % a closed ring below the picture; from there on the ring moves up to the middle"),
    engine="""
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points
  curl       the raster lies on a circle, 32,800 units in radius when it is flat, 611 when it is a ring. For every 16th pixel a unit of shifts and sums (CORDIC, 15 steps) finds the distance from the
             circle's middle and the way round it, both in points of the picture: the 15 angles are stored already multiplied by the radius. Running sums draw straight lines between those pixels
  waves      one sine for four waves: two by turns in each of two places, without block RAM
  magnet     a bell across (block RAM) times a bell down (processor), one of the two times its distance
  beam       the line's thickness from the brightness. Where the pattern moves on by more than an eighth or a quarter of a line from one pixel to the next, its mean
  processor  1,011 of 1,024 words. The field part needs 5,500 clocks, a line 276""",
    learned=["The first version was too big (9,307 cells): a square root, two logarithms and an arc tangent for every pixel. A bent raster is smooth, so every 16th pixel is enough, and a unit that turns the pixel onto an axis in 15 small steps gives the distance and the angle together: 2,440 cells less.",
             "Two numbers that are needed again 14 clocks later would wait in 546 registers. The same two sums run a second time, 14 clocks behind, in 70 cells.",
             "The unit's first step of every line read a word its table had given for the line before: the first 16 columns were bent wrongly. The numbers could not show it, because they do not know of leftovers; comparing the simulated chip with them did at once.",
             "Red and blue difference stand on neighbouring pixels. Where the beam's lines were close, the two saw different parts of the pattern and the picture broke into specks. Now each pair has one gain for both.",
             "The colour of these stores counts in 8-bit steps, so a full phosphor green is about 90 of them. Scaled to 64 it came out pale."],
    formats="The same picture at all of them but for the number of lines: a field of 480i or 576i has too few rows for 138 lines, so there are 60 and 81 of them at the default setting, and they are thicker. 480p, 576p and 1080i have 4 to 11 % fewer than 1080p and 720p.",
    sketch=["The picture comes from a store of 128 x 128 points (sketch: 160 x 90).",
            "The ring closes first and then moves up. In the sketch it came up while it was still open, with a dark seam from its middle to the edge.",
            "The magnet stands on the glass and keeps its round shape. In the sketch it lay on the curled raster and was bent with it.",
            "The number of waves goes over smoothly from a flat picture to the ring; the sketch jumped half way.",
            "Lines that crowd do not get brighter (the sketch: up to a third).",
            "With Beam Lines at 0 the picture has nine tenths of its brightness, not seven."],
    checked="""Six presets on moving clips in the exact simulation of the chip, beside the sketch's; every control at 0 / 50 / 100 %, sixteen places of the slider and six sizes from 1080p to NTSC and PAL in numbers; the raster's place against the exact formula in fourteen places of the slider; the numbers against the exact simulation of the chip, seven whole pictures at 1080p, 720p, 1080i, 480p, 576p, NTSC and PAL: the same but for 0 to 4 pixels in a thousand; the outer columns of the chip's pictures; the processor on the simulated chip against its emulator, word by word, in all six presets at NTSC (0 differences); no number leaves its range over the whole slider in four formats. Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 10.0 to 14.0 in the picture; averaged over 4 x 4 pixels 5.7 becomes 8.7 to 12.4. The edges of the lines tremble with it, because their thickness follows the brightness: 3.2 % of the pixels jump by more than 60 in the third preset (camera 1.3 %). Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues, the camera's colour with this placement, and thin lines or thick bars on HD HDMI: fine bright lines are the kind of picture that has brought bars before.", "How the fine lines look on a real display at 720p and 1080i."])
WORDS, SYNC_FF = 1024, True
WRAPS = ("sqv", "pa", "pb", "pc", "pd", "m1", "m2", "th", "zz", "a1", "a2", "a3", "a4", "rc", "c", "w2")
KNOT = 16


def ring(P):
    """Where a pixel lies on the curled raster: -> (r, u): r = its distance from the ring's middle less the start value rg_c (points of the picture, 10 fraction bits, 9 before the
    point), u = how far round (points, 12 fraction bits, a turn of the closed ring = 256; the raster's left edge is 0), both at time 3; and again(): the two once more, up to 16 clocks later.
    Every 16th pixel is worked out exactly: a unit that turns the vector (a, b) = (up, across) from the ring's middle onto the axis in 15 steps; what is left is r, what it was turned by is u.
    From the processor, for every line, in this order: rg_c = the raster's own radius + 63.5 (6 fraction bits), rg_a = a at pixel 0 (5), rg_b = b at pixel 0 (7), which starts the run-up of 33 clocks.
    For every field: sa, sb = a's and b's step from knot to knot (10), fl = 1: hardly curled (the steps start at 1/16), and the table: 16 words at cn_a, cn_d"""
    for n in ("sa", "sb"):
        P.par(n, -8192, 8191, 10)
    P.par("fl", 0, 1)
    P.ports += ["rg_a", "rg_c", "rg_b", "cn_a", "cn_d"]
    T0 = 3

    def emit(t, q):
        D = ["type t_kn is array (0 to 255) of std_logic_vector(15 downto 0);", "signal r_kn : t_kn := (others => (others => '0'));      -- the steps' angles times the ring's radius",
             "attribute no_rw_check of r_kn : signal is true;",
             "signal kn_wa, kn_c : unsigned(3 downto 0) := \"0001\";         -- kn_c: 0 takes a knot over and starts the next one, 1 .. 15 the steps",
             "signal kn_p : unsigned(1 downto 0) := \"10\";                  -- the run-up: first knot, second knot, ready",
             "signal kn_m : unsigned(4 downto 0) := (others => '0');", "signal kn_a : unsigned(23 downto 0) := (others => '0');", "signal kn_b : unsigned(18 downto 0) := (others => '0');",
             "signal kn_x, kn_y : unsigned(17 downto 0) := (others => '0');  -- the vector: along the axis; beside it, times 2 ** step", "signal kn_s, kn_h : unsigned(17 downto 0);", "signal kn_xn, kn_yn : unsigned(18 downto 0);",
             "signal kn_z, kn_cq, kn_cr : unsigned(15 downto 0) := (others => '0');", "signal kn_zn : unsigned(16 downto 0);",
             "signal kn_vp, kn_dv : unsigned(14 downto 0) := (others => '0');", "signal kn_up, kn_du : unsigned(15 downto 0) := (others => '0');",
             "signal kn_n, kn_o, kn_r : std_logic := '0';", "signal kn_l, kn_e, kn_d, kn_t : std_logic;"]
        W = ["kn_l <= '1' when kn_c = 0 else '0';", "kn_e <= p_av(%d) or not kn_p(1) or kn_l;" % t, "kn_d <= kn_y(17);", "kn_t <= kn_d xor kn_n;",
             "with kn_m select kn_s <= kn_y(16 downto 0) & \"0\" when \"00000\", " + ", ".join("f_sx(kn_y(17 downto %d), 18) when \"%s\"" % (2 * m - 1, format(m, "05b")) for m in range(1, 10)) + ", (others => '0') when others;",
             "kn_h <= \"00000\" & kn_x(17 downto 5) when p_fl(0) = '1' else \"0\" & kn_x(17 downto 1);",
             "kn_xn <= (kn_x & \"1\") + ((kn_s xor (17 downto 0 => kn_d)) & kn_d);", "kn_yn <= (kn_y & \"1\") + ((kn_h xor (17 downto 0 => not kn_d)) & not kn_d);",
             "kn_zn <= (kn_z & \"1\") + ((kn_cr xor (15 downto 0 => kn_t)) & kn_t);"]
        C = ["if o_cn_a = '1' then kn_wa <= c_a(3 downto 0); end if;", "if o_cn_d = '1' then r_kn(to_integer(\"0000\" & kn_wa)) <= std_logic_vector(c_a(15 downto 0)); end if;",
             "if kn_e = '1' or kn_c = 15 then kn_cq <= unsigned(r_kn(to_integer(\"0000\" & kn_c))); kn_cr <= kn_cq; end if;   -- (15: the first step's angle waits there for a line's start)",
             "if o_rg_b = '1' then kn_c <= \"0000\"; kn_p <= \"00\";", "elsif o_rg_c = '1' then kn_c <= \"1111\";", "elsif kn_e = '1' then", "    kn_c <= kn_c + 1;", "    if kn_c = 15 and kn_p(1) = '0' then kn_p <= kn_p + 1; end if;", "end if;",
             "if o_rg_a = '1' then kn_a <= f_put(c_a, 24, 5); elsif kn_l = '1' then kn_a <= kn_a + f_sx(p_sa, 24); end if;",
             "if o_rg_b = '1' then kn_b <= f_put(c_a, 19, 3); elsif kn_l = '1' then kn_b <= kn_b + f_sx(p_sb, 19); end if;",
             "if kn_l = '1' then", "    kn_x <= kn_a(21 downto 4) xor (17 downto 0 => kn_a(23));", "    kn_y <= f_sx(kn_b(18 downto 5), 18);", "    kn_z <= kn_a(23) & \"011111110000000\";      -- half a turn; 63.5 points",
             "    kn_n <= kn_a(23);", "    kn_m <= \"000\" & p_fl & \"0\";", "elsif kn_e = '1' then", "    kn_x <= kn_xn(18 downto 1);", "    kn_y <= kn_yn(17 downto 1) & \"0\";", "    kn_z <= kn_zn(16 downto 1);", "    kn_m <= kn_m + 1;", "end if;",
             "if kn_p = \"00\" then", "    kn_dv <= (others => '0'); kn_du <= (others => '0'); kn_up <= (others => '0');", "elsif kn_l = '1' then",
             "    kn_dv <= kn_x(14 downto 0) - kn_vp; kn_du <= kn_z - kn_up; kn_up <= kn_z;", "end if;",
             "if o_rg_c = '1' then kn_vp <= c_a(14 downto 0); elsif kn_l = '1' and kn_p /= \"00\" then kn_vp <= kn_x(14 downto 0); end if;",
             "kn_o <= not kn_p(1) or (kn_l and not p_av(%d));               -- for the copies: running up / starting, a clock later" % t, "kn_r <= not kn_p(1) and not kn_p(0);",
             "if kn_p = \"00\" then %s <= (others => '0'); elsif kn_e = '1' then %s <= %s + f_sx(kn_dv, 19); end if;" % (q, q, q)]
        return D, C, W

    def emit_u(t, q):
        return [], ["if kn_p = \"00\" then %s <= (others => '0'); elsif kn_e = '1' then %s <= %s + f_sx(kn_du, 20); end if;" % (q, q, q)], []

    def numbers(E):
        """the same in whole numbers, for num.py: (r, u) of every column; the pixels before the picture stand like the first, those after it like the one behind the last"""
        r = E.memo.get("ring")
        if r is not None:
            return r
        sx = E.sx
        n = E.W // KNOT + 2
        k = np.arange(n)[None, :]
        a = sx(E.put("rg_a", 24, 5) + k * E.par("sa"), 24)
        y = sx(E.put("rg_b", 19, 3) + k * E.par("sb"), 19) >> 5
        fl = int(E.par("fl")[0, 0])
        neg = (a < 0).astype(np.int64)
        x, z = (a ^ -neg) >> 4, neg * 32768 + 16256
        for j in range(15):
            d, m = (y < 0).astype(np.int64), j + 2 * fl
            h = x >> (5 if fl else 1)
            if m < 10:
                s = (y * 2) >> (2 * m)
                x = x + np.where(d, -s, s)
            y = 2 * (y + np.where(d, h, -h))
            z = z + np.where(d ^ neg, -1, 1) * E.kn[(j - 1) & 15]
        v = np.concatenate([E.put("rg_c", 15, 0), x], 1)
        u = np.concatenate([np.zeros_like(x[:, :1]), z], 1)
        c = E.x[0].clip(0, E.W)
        i, f = c // KNOT, c % KNOT

        def run(q, w):
            d = sx(np.diff(q, axis=1), w)
            s = np.cumsum(d, 1) * KNOT
            return sx(s[:, i] + d[:, i + 1] * f, w + 4)
        r = E.memo["ring"] = (run(v, 15), run(u, 16))
        return r

    def node(name, em, w, f, which, fix=None):
        x = P.gen(name, -(1 << (w - 1)), (1 << (w - 1)) - 1, f, em, w, num=lambda E: numbers(E)[which])
        x.a[0].fix = fix
        return x
    r, u = node("kv", emit, 19, 10, 0, T0), node("ku", emit_u, 20, 12, 1, T0)
    r.a[0].lead = 32

    def again(name, first):
        dv, w0, w = ("kn_dv", 15, 19) if first is r else ("kn_du", 16, 20)

        def em(t, q):
            d = t - T0
            assert 1 <= d <= 16, (name, d)
            return ["signal %s_s : unsigned(%d downto 0) := (others => '0');" % (q, w0 - 1)], [
                "if kn_o = '1' or kn_c = %d then %s_s <= %s; end if;" % (d % 16, q, dv),
                "if kn_r = '1' then %s <= (others => '0'); elsif kn_o = '1' or p_av(%d) = '1' then %s <= %s + f_sx(%s_s, %d); end if;" % (q, t, q, q, q, w)], []
        x = node(name, em, w, first.f, 0 if first is r else 1)
        P.after.append((x.a[0], first.a[0], 1))
        P.after.append((first.a[0], x.a[0], -16))
        return x
    return r, u, again


def prepare(R, frame, n):
    """the table of angles as the processor left it"""
    t, a = np.zeros(16, np.int64), 0
    for p, v in R.e.order:
        if p == "cn_a": a = v & 15
        elif p == "cn_d": t[a] = v & 65535
    sys.modules[type(R).__module__].Env.kn = t


REACH = 506                                                                  # a magnet reaches that far (units)


def bell():
    """a magnet's pull by the distance across (2 units a step): (1 - x x) ** 4 (1/256), and x times that (1/1024); x = 1 at REACH"""
    t = []
    for i in range(256):
        x = (2 * i + 1) / REACH
        e = max(0, 1 - x * x) ** 4
        t.append((round(255 * e) << 8) + round(1024 * x * e))
    return t


def pipe(P, b):
    b.mix()
    f = P.par
    r, u, again = ring(P)
    bb, cd, fg = f("bb", 0, 65535), f("cd", 0, 65535), f("fg", 0, 7)         # two heights of waves each; what is switched on: edges above and below, edges at the sides, phosphor
    turn = lambda x, n: polar.sine(P, cat(x, P.k(0), P.k(0), P.k(0)), n, F=8)

    def wave(ph, h, n, fz):
        """two waves by turns, added up and evened out"""
        s, sg = turn(ph, n + "s")
        z = P.mul(s, h.f_(3), n + "m", f=fz)
        z = P.reg(z.wide(z.w + 1).s_(fz).flip(sg), n + "z")
        z = P.reg(z + z.px(1), n + "p")
        return P.reg(z + z.px(-1), n + "a") >> 1
    # up and down: the wave (odd pixels) and its ripple, three times as fine (even ones)
    h = P.mul(u[19, 8], f("nw", 0, 255, 0, drop=7), "wn", f=0).u()[16, 6]    # the place along the lines times the number of waves on 256 points: 1/2048 turns
    h3, h1 = P.reg((h + (h << 1)).wrap(11).u(), "h3"), P.reg(h, "h1")
    o = b.odd[0]
    ph = P.reg((mux(o, h1, h3) + mux(o, f("a1", 0, 2047, 0, drop=5), f("a2", 0, 2047, 0, drop=5))).wrap(11).u(), "pa")
    o = b.odd[0]
    w = wave(ph, P.reg(mux(o, bb[15, 8], bb[7, 0]), "bh"), "v", 5)
    v1 = P.reg((~again("kw", r)).s_(10).q(5) - w.q(5), "y1")                 # points below the raster's upper edge
    # from side to side: two waves in the height
    h = (~r).s_(10).q(3).f_(0)
    o = b.odd[0]
    t = P.reg((mux(o, h << 1, h << 3).q(0) + h.flip(~o)).wrap(11).u(), "pc")   # 24 and 56 of 2048 a point
    o = b.odd[0]
    ph = P.reg((t + mux(o, f("a3", 0, 2047, 0, drop=5), f("a4", 0, 2047, 0, drop=5))).wrap(11).u(), "pb")
    o = b.odd[0]
    w = wave(ph, P.reg(mux(o, cd[15, 8], cd[7, 0]), "ch"), "x", 4)
    u1 = P.reg(again("kx", u).q(4) - w.q(4), "x1")
    # the magnet: a bell across times a bell down, one of the two times its distance. Even pixels: from side to side, odd ones: up and down
    P.par("mx", -4096, 4095)

    def emit(t, q):
        return ["signal %s_i : unsigned(2 downto 0) := \"010\";" % q], [step("%s_i" % q, 3, 4, 3, 2), "if p_ax(%d) = '1' then %s <= %s + %s_i; else %s <= p_mx; end if;" % (t, q, q, q, q)], []
    q = P.gen("mq", -4096, 4095, 1, emit, 13, num=lambda E: E.par("mx") + E.n * (4 if E.sd else 3 if E.md else 2))
    a = P.reg(clamp(P.reg(q.mag, "mm").u()[11, 2], 0, 255), "ma").u()
    e = P.rom(bell(), a, "bl", w=16)
    o = b.odd[0]
    z = P.mul(P.reg(mux(o, f("c4", -256, 255, 3), f("c1", -256, 255, 3)), "mc"), e[15, 8].f_(8), "m1", f=5)
    y = P.mul(e[7, 0].f_(8), P.reg(mux(o, f("c3", 0, 255, 3), f("c2", 0, 255, 3)), "md"), "m2", f=5)
    z = P.reg(z + y.wide(y.w + 1).s_(5).flip(P.reg(q.neg, "mn") ^ b.odd[0]), "mz")
    u2 = P.reg(u1 + P.hold(z.q(4), ~b.odd[0], "dx", strict=True), "x2")
    v2 = P.reg(v1 + P.hold(z, b.odd[0], "dy", strict=True), "y2")
    # beyond the raster's edges the dark tube, with a glow along them
    vi = v2.q(0).u()
    top = vi.w - 1
    ot = P.reg((~eq(vi[top, 7], 0) & fg[0]) | (u2.q(0).u()[7] & fg[1]), "ot")
    n = v2.neg
    vf = vi.flip(n)
    gl = P.lut([round(6 + 13 * math.exp(-i * 8.44 / 38)) for i in range(16)] + [6] * 16, P.reg(cat(~eq(cat(vf[8], vf[6, 4]), 0), vf[3, 0]), "ga"), "gl")
    y, k = b.copy(u2, v2.q(4))
    # the lines of the beam: thicker where the picture is light
    l = P.mul(v2, f("nn", 0, 255 / 128, 7), "ln", f=7).wrap(0).u()
    tri = P.reg(l[5, 0].flip(~l[6]), "tr").f_(7)
    th = P.lut([round(128 * (.10 + .34 * math.sqrt(min(1, 1.1 * (i * 8 + 4) / 219)))) for i in range(32)], y[7, 3], "tk", f=7)
    a = P.mul(P.reg(th - tri, "td"), f("sl", 0, 31.5, 1), "tm", f=5)
    # where they crowd sideways (their pattern moves on by more than an eighth, then a quarter of a line from pixel to pixel) their mean
    d = P.reg((l.f_(0) - l.f_(0).px(1)).swrap(7), "dl").u()
    d = P.reg(mux(b.odd[0], d[6] ^ d[5], ~(eq(d[6, 4], 0) | eq(d[6, 4], 7))), "ls")
    a = P.reg(mux(d, (th << 1).q(5).wide(5), clamp(a + .5, 0, 1 - 1 / 32)), "ta").u().f_(5)
    g = P.reg(f("gp", 0, .98, 6) + P.mul(a, f("gq", 0, 1.5, 5), "tg", f=6), "gg")
    # the phosphor: its own colour, by a bent curve of the brightness, and white where the beam is strong
    fl = P.lut([min(127, round(64 * (.05 + 1.25 * l * l + .25 * l))) for l in [(4 * i + 2) / 219 for i in range(64)]], y[7, 2], "pl", f=6)
    tn = fg[2]
    y3 = P.reg(P.mul(fl.f_(0), f("ky", 0, 3.96, 5), "yp", f=0) + clamp(P.reg(y - 100, "yw"), 0, 127), "yq")
    kb, kr = f("kb", -128, 126, -1), f("kr", -128, 126, -1)
    k3 = P.mul(P.reg(mux(b.odd[0], kb, kr), "kh"), fl, "kp", f=0)
    y3, k3 = P.reg(mux(tn, clamp(y3, 0, 255), y), "y3"), P.reg(mux(tn, clamp(k3, -128, 127), k.q(0)), "k3")
    g = P.reg(mux(ot, P.k(0, 6), g), "gh")
    faint = P.reg((mux(b.odd[0], kb, kr) >> 4).q(0), "kf")                    # (the dark tube has a breath of its phosphor)
    gc = P.hold(P.reg(g + g.px(-1), "gs"), ~b.odd[0], "gk", strict=True) >> 1     # (one for the two colours of a pair)
    y, k = b.shade(y3, k3, g, P.reg(mux(ot, gl, P.k(0)), "gm"), gc=gc, cf=0, cm=lambda c: mux(ot, faint, c))
    b.out(y, k, edge=True)


CONST = dict(KA=.94815 * .607253, KB=.94815 * .997403)
CPU = make.CPU_HEAD + '''
XA = [-15352, -15352, -15348, -11504, -11504, -11504, -11504]
KS = [4096, 4096, 6144, 8192, 8192, 8192, 8192]
AT = [25736, 30386, 32110, 32597, 16363, 8189, 4096, 2048]
TY = [77, 227, 150, 179, 29, 106, 77]
TR = [124, 21, -107, -124, -21, 107, 124]
TB = [-43, -124, -85, 43, 124, 85, -43]
xa = XA[i]
ks = KS[i]
''' + make.glide("k1", "k3", "k4", "k5", "p12", k=2) + '''
# e: how far the raster is curled (1 = a closed ring), s: how far the ring's middle still lies off the screen's
e = ease(min(g12 * 1.041 + max(g12 - 16384, 0) * 0.88, 32767)) * 0.98138 + 610
s = 32767 - ease(min(max(g12 - 24552, 0) * 3.99, 32767))
# pk: a point across in 1/15 units (narrower in SD, but for the closed ring), fk = 1/2 / pk
pk = 32767
fk = 16384
if i >= 3:
    pk = 24576 + (e >> 2)
    fk = 21845 - e * 0.1667
# the waves: how strong, how many, how far they have run. gy: the picture is squeezed a little, so that less of its mirror images shows
z = g3 * g3
q = z * 0.00695 + 2
if s9 < 0:
    bb = q * 256 + 57
else:
    bb = q * 256
gy = 32767
if s10 >= 0:
    z = z * 0.2444 + 67
    gy = 32767 - z + ((z * e) >> 1)
qh = (gy >> 1) + (gy * e) * 0.0319
q = ((g1 * g1) * 0.00976 + 4) * fk
cd = q * 256 + q * 0.35
z = 17203 + (g1 >> 2)
q = (z + (28672 - z) * e) * pk
nw = q + 64
zz = raw(q * 3.969)
r = ((k2 * k2) * 0.0840 + 139) * fs
pa = raw(pa + r * 0.8)
pb = raw(pb + r * 1.7)
pc = raw(pc + r)
pd = raw(pd + r * 1.6)
a1 = raw(0 - pa - zz)
a2 = raw(0 - pb - zz - zz - zz)
a3 = pc
a4 = raw(0 - pd)
# the magnet, out of reach when it is off
m1 = raw(m1 + fs * 0.00952)
m2 = raw(m2 + fs * 0.00729)
q = 1500
if s8 < 0:
    q = xa * 0.125 - ks * 0.000977 - sin(m1) * 0.03784
mx = q
my = sin(raw(m2 + 16384)) * 0.3125
f1 = fk * 0.02224
f2 = fk * 0.002264
th = raw(th + fs * 0.003925)
if s7 >= 0:
    th = 0
# the ring: rv its radius (1/8 points down, 1/16 when it is well curled), ru the radius for the angle (1/8, 1/32 points across), kq: points a unit, less what the turning adds
i = 0
kq = qh * KA
q = qh * 0.07074
z = 1304
m = 9949
if e < 2048:
    i = 4
    kq = qh * KB
    q = q >> 1
    z = 326
    m = 32683
rv = div(q, e)
ru = div(z, e * pk)
ar = (rv * m) * s
rc = raw(rv * 4 + 4064)
if i > 0:
    rc = raw(rc + rv * 4)
cl = i >> 2
fl = cl
qc = sin(raw(th + 16384)) * kq
qs = sin(th) * kq
cq = qc >> 2
ax = (xa * qs) >> 1
bx = (xa * qc) * 2
sb = qc * ks
sa = 0 - qs * ks
# the angles of its steps, times the radius
n = 15
j = 0
while j < 15:
    q = i
    if i < 8:
        q = AT[i]
    else:
        q = w2 >> 1
    w2 = q
    c = ru * q
    if i < 3:
        q = i
        while q < 3:
            c = raw(c + c)
            q = q + 1
    if cl > 0:
        c = raw(c * 4)
    cn_a = n
    cn_d = c
    n = j
    j = j + 1
    i = i + 1
# the lines
z = min(320 - lp * 0.417, 230)
q = z - g5 * (z - 38)
nn = q
sl = div(1, (q * 128) * (lp * 32))
m = 32767
if g5 < 12600:
    m = g5 * 2.6
gp = (32767 - m) * 0.0018
gq = (m * (19333 + (g5 >> 3))) >> 9
fg2 = 0
if s10 < 0:
    fg2 = 1
    if e < 31784:
        fg2 = 3
# the phosphor's colour
kr = 0
kb = 0
if g4 >= 655:
    fg2 = fg2 + 4
    q = g4 * 0.1874
    j = q >> 10
    q = raw(q * 32)
    if q < 0:
        q = raw(q - 32768)
    m = j + 1
    z = TY[j]
    ky = (z + (TY[m] - z) * q) * 0.4276
    z = TR[j]
    kr = (z + (TR[m] - z) * q) * 0.357
    z = TB[j]
    kb = (z + (TB[m] - z) * q) * 0.357
fg = fg2
y = (lp >> 3) - 17280
while True:
    a9 = ax + y * cq
    b9 = bx - y * qs
    w = 0
    z = 0
    q = y - my
    if abs(q) < 16190:
        w = q * 2.0237
        z = 32767 - w * w
        z = z * z
        z = z * z
        w = w * z
    v1 = w * f1
    v2 = z * f2
    v3 = z * 0.00494
    v4 = w * 0.00805
    ''' + make.CPU_PRE + '''
    wait()
    rg_c = rc
    rg_a = ar + ar + ar + ar - a9
    rg_b = b9
''' + make.ind(make.CPU_OUT) + '''
    c1 = v1
    c2 = v2
    c3 = v3
    c4 = v4
    y = y + (lp >> 2)
def ease(a):
    return ((a * a) * (24574 - (a >> 1))) << 2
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
''' + cpu38.SIN.replace("25733", "25724")
