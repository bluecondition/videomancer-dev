"""AURA: waves run along the shapes in the picture and bend it as they go"""
import math, os
import numpy as np
from pipe import *
import make, cpu38
TITLE, VERSION = "Aura", "0.1.0"
DESC = "Waves run along the shapes in the picture, line after line round everything bright, and bend it as they go."
CATS = ["Warp", "Op-Art"]
ABOUT = """
Waves run along the shapes in the picture and bend it as they go. Glowing lines ride on them, like the height lines of a map whose hills are the bright parts.

Engine:
  picture  the last 32 rows of a picture of 480 x 360 points (4 bits, sharpened, dithered; colour 60 x 30 for the whole picture)
  map      brightness in 40 x 24 cells of 48 x 45 units, eased from field to field. A small unit with one multiplier mixes three rows of it for every line (weights from the
           processor) and hands the pixels a smooth surface: its height and how steep it is, along and down. Along the line that is counting only
  waves    height x number of waves is the wave's phase; a parabola makes the sine, the slope gives the direction in which the picture is pulled
  light    from the slope and the wave's cosine; line, halo and the dark between the lines come from how far the pixel is from the wave's top
"""
KNOBS = [("Lines", 38, "how many waves lie between black and white: 3 to 17", None),
         ("Speed", 35, "how fast the waves run", None),
         ("Reach", 45, "how far a wave pulls the picture to and fro", None),
         ("Colour", 52, "the colour of the lines: white at 0 %, then round the colour wheel", None),
         ("Glow", 50, "how bright the lines and their halo are", None)]
SWITCHES = [("Other Way", "Off", "On", "the waves run out of the light instead of into it"),
            ("Negative Bands", "Off", "On", "every other half wave shows the picture as a negative"),
            ("Colour By Height", "Off", "On", "the lines change colour from dark to light, nearly once round the wheel"),
            ("Lines Only", "Off", "On", "the picture goes dark between the lines")]
SLIDER = ("Strength", 48, "how strongly the waves bend the picture and light it")
PRESETS = [("Init", {}),
           ("Saint", dict(k1=30, k2=30, k3=80, k4=12, k5=85, s7=1, p12=62)),
           ("Rainbow Skin", dict(k1=55, k2=40, k3=40, k4=0, k5=90, s9=1, p12=74)),
           ("Neon Wire", dict(k1=36, k2=12, k3=30, k4=88, k5=100, s10=1, p12=58)),
           ("Zebra", dict(k1=26, k2=12, k3=60, k4=0, k5=25, s8=1, p12=92)),
           ("Faint Halo", dict(k1=22, k2=30, k3=65, k4=45, k5=45, p12=16))]
NOTES = dict(mark="Approve",
    what="""Waves run along the shapes in the picture and bend it as they go. The program takes the brightness of the picture for a landscape: bright places are hills, dark ones valleys. The waves are the height lines of that landscape, each one a glowing line with a soft halo, and they climb the hills one after the other. Every wave pulls the picture to and fro and is lit from one side, so skin, clothes and leaves look like folded satin.""",
    law=dict(K1="how many waves lie between black and white: 3 to 17", K2="how fast they run: one wave in 8 seconds to nearly two a second, square law", K3="how far a wave pulls the picture to and fro: 14 to 210 units at full strength (a picture is 1,080 units high)",
             K4="the colour of the lines: white below 2 %, then once round the colour wheel: red, yellow, green, cyan, blue, magenta, red. It swings a little with the brightness", K5="how bright the lines and their halo are. At 0 % there is no line, only the bent and lit picture",
             S7="Off / On: the waves run out of the light instead of into it", S8="Off / On: every other half wave shows the picture as a negative, with a touch of the lines' colour", S9="Off / On: the lines change colour from dark to light, nearly once round the wheel. Works at every position of Colour, also at 0",
             S10="Off / On: the picture goes dark between the lines", P12="how strongly the waves bend the picture and light it; the lines come up with its first quarter. At 0 % the picture is untouched but for a faint trace of lines"),
    engine="""
  picture    the last 32 rows of a picture of 480 x 360 points (4 bits, sharpened and dithered when written), straight lines between the points; colour 60 x 30 for the whole picture. A
             pixel is fetched from anywhere to the side and 37 units up or down. So the picture on the screen stands 15 rows lower than the camera's
  landscape  a map of 40 x 24 cells (SD 30 x 24) of 48 x 45 units, 12 bits a cell. Each cell is the mean of 12 points and all its lines, summed in a free half of the colour store's work
             memory, and eased from field to field (a sixteenth a field, so about a quarter of a second). For every line a small unit with one multiplier mixes three rows of the map with
             weights from the processor. Along the line the height is then two running sums, so the pixel gets a smooth hill (quadratic B-spline) with its slope across and down for nothing
  waves      height x number of waves is the phase. Sine and cosine are parabolas. The slope made one unit long (a shift and a table of 32) is the direction of the pull
  light      from the slope along the lamp's direction times the wave's cosine. Line, halo and the dark between the lines are tables over the distance from the wave's top
  processor  499 of 512 words. The field part needs 870 clocks, a line at most 396 of 858""",
    learned=["A whole landscape that follows the picture costs three block RAM and about 700 cells: a map of cell sums, one multiplier that mixes three rows ahead of the line, and two running sums along it. Its slopes come free.",
             "The numeric model did not show that in SD a cell's sum was overwritten two clocks before it was used (points come every second clock there, every fourth in HD). The exact simulation did, in one picture.",
             "Two numbers can share one delay line, one on even and one on odd pixels. But then the pixel before the picture and the one after it must be right too, because the smoothing at the end uses them: at first the outermost column was a tenth too dark.",
             "The picture's white is 219, not 255: a scale made for 255 gave a seventh too few lines."],
    sketch=["Rainbow Skin has rainbow lines now. In the sketch they came out white, because its Colour knob stood at 0 and Colour By Height did nothing there.",
            "The page said the waves run out of the light into the dark; the sketch ran them into the light. The sketch's motion was kept, and Other Way gives the other one.",
            "The landscape is a little coarser (48 x 45 units a cell, sketch 24 x 24 with a softer copy mixed in): waves follow shapes from about a twentieth of the picture's height on.",
            "Negative Bands and Lines Only are full at any slider position (sketch: they came up with it).", "Up and down the picture moves up to 37 units (sketch: 48).", "Lines Only leaves out the light on the waves.",
            "Very dense lines are not faded out.", "With the test sheet the waves follow the sheet's own bars and rings (sketch: two slow hills)."],
    checked="""Six presets on moving clips in the exact simulation of the chip, beside the sketch's; every control at 0 / 50 / 100 %, the slider and Reach at full, and six sizes from 1080p to NTSC and PAL in numbers; the numbers against the exact simulation of the chip, whole pictures at 1080p, 720p, 1080i, 480p, NTSC and PAL: the same but for 4 to 24 pixels in a thousand, by single steps, nearly all of them left over from the simulation's first field, which starts with an empty map; the outer columns and lines of the chip's picture at 1080p, 720p and 480p; the processor on the simulated chip against its emulator, word by word, in all six presets at NTSC (0 differences). Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 11.2 to 13.6 in the picture; averaged over 4 x 4 pixels 5.7 becomes 7.9 to 9.0. The waves follow the brightness, so their lines tremble a little: 1.2 % of the pixels jump by more than 60 in the third preset (camera 1.3 %). Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI (the lines are crisp and move).", "In a large flat area (a wall, a dark background) a passing wave lights the whole area at once, as in the sketch. Whether that is pleasant on a big screen.",
          "Camera noise moves the waves in flat areas; the map's easing should hold them still.", "In SD, PAL and 1080i a hard cut can shift a line by up to a tenth of a wave on nine lines, for a quarter of a second.",
          "The first 29 rows of the screen show the first 14 rows of the picture at twice their height, because the store needs a few rows before it can reach up and down."])
WORDS, XBITS, SMALL, SYNC_FF = 512, 6, True, True
WRAPS = ("sqv", "tq")
RAMS = ["r_mp"]

# ---- the map: its writer sits on the ring's (sums in the colour memory's free half), its reader is a source of the pipeline
LINES = [45, 22, 30, 20, 10, 24, 12]                                       # lines to a row of cells, by class
RING_EDIT = [("    signal w_rq, w_wd : signed(13 downto 0) := (others => '0');", "    signal w_rq, w_wd : signed(15 downto 0) := (others => '0');       -- (16 bits for the map's sums)"),
             ("            if w_cn = 0 then w_rq <= (others => '0'); else w_rq <= signed(w_q(13 downto 0)); end if;\n            w_wd <= w_rq + w_sb;",
              "            if (mp_e(2) = '1' and mp_l0 = '1') or (mp_e(2) = '0' and w_cn = 0) then w_rq <= (others => '0'); else w_rq <= signed(w_q); end if;\n            w_wd <= w_rq + mp_op;"),
             ("            if w_wwe = '1' then r_wc(to_integer('0' & w_wa)) <= \"00\" & std_logic_vector(w_wd); end if;\n            w_q <= r_wc(to_integer('0' & w_ra));",
              "            if w_wwe = '1' or mp_e(4) = '1' then r_wc(to_integer(mp_xw)) <= std_logic_vector(w_wd); end if;\n            w_q <= r_wc(to_integer(mp_xr));")]
EXTRA_D = """
    signal s_s8, s_s9, s_s10 : unsigned(0 downto 0) := "0";

    -- the map of brightness the waves follow: 40 x 24 cells (SD: 30 x 24) of 48 x 45 units, 12 bits. Row r, column c stands in word r & c, from column 32 on in "11" & r & c.
    -- Words 960 .. 975: the weights of three rows (three for the height, three for the slope down) and of old and new, for this line and for the next
    type t_mp is array (0 to 1023) of std_logic_vector(11 downto 0);
    signal r_mp   : t_mp := (others => (others => '0'));
    signal q_mp   : std_logic_vector(11 downto 0) := (others => '0');
    signal mp_ra, mp_ja, mp_wa : unsigned(9 downto 0) := (others => '0');
    signal mp_we  : std_logic;
    signal mp_wd  : unsigned(11 downto 0);
    signal mp_wc  : unsigned(2 downto 0) := (others => '0');
    -- its writer: every cell's sum over 12 points and all lines of the row, for three rows of cells by turns, in the ring's colour memory from word 128 on. On the first line of a
    -- row of cells the sum of three rows before is taken out and handed to the reader (column, row, sum), which eases the map towards it: at 1080p and 720p all three rows a line needs are of one age (elsewhere the picture
    -- hangs lower, and on a row's first half the uppermost of the three, the one that counts least there, is a field ahead)
    signal mp_e   : std_logic_vector(1 to 4) := (others => '0');
    signal mp_pc  : unsigned(3 downto 0) := (others => '0');
    signal mp_sm, mp_sv : unsigned(11 downto 0) := (others => '0');
    signal mp_tot : unsigned(9 downto 0) := (others => '0');
    signal mp_op  : signed(15 downto 0);
    signal mp_xr, mp_xw : unsigned(7 downto 0);
    signal mp_sa  : unsigned(6 downto 0);
    signal mp_cw, mp_jc, mp_ln, mp_lh : unsigned(5 downto 0) := (others => '0');
    signal mp_sl  : unsigned(1 downto 0) := (others => '0');
    signal mp_jr  : unsigned(4 downto 0) := (others => '0');
    signal mp_js  : unsigned(11 downto 0) := (others => '0');
    signal mp_on, mp_l0, mp_jv : std_logic := '0';
"""
EXTRA_B = "\n" + "".join("    s_s%d(0) <= registers_in(6)(%d) when rising_edge(clk);\n" % (i + 7, i) for i in (1, 2, 3)) + """
    ---------------------------------------------------------------------------
    -- The map's writer
    ---------------------------------------------------------------------------
    with s_cls select mp_lh <= "101100" when "000", "010101" when "001", "011101" when "010", "010011" when "011", "001001" when "100", "010111" when "101", "001011" when others;
    mp_l0 <= '1' when mp_ln = 0 else '0';
    mp_sv <= mp_sm + k_y;
    mp_sa <= mp_sl & mp_cw(4 downto 0) when mp_cw(5) = '0' else "11" & mp_sl & mp_cw(2 downto 0);
    mp_xr <= '1' & mp_sa when mp_e(1) = '1' else '0' & w_ra;
    mp_xw <= '1' & mp_sa when mp_e(4) = '1' else '0' & w_wa;
    mp_op <= signed(f_zx(mp_tot, 16)) when mp_e(3) = '1' else resize(w_sb, 16);

    p_mw : process(clk)
    begin
        if rising_edge(clk) then
            mp_e <= '0' & mp_e(1 to 3);
            if w_e(0) = '1' then
                if mp_pc = 11 then
                    mp_tot  <= mp_sv(11 downto 2);                           -- (stands until it is added two clocks on; SD's next point is there by then)
                    mp_pc   <= (others => '0');
                    mp_sm   <= (others => '0');
                    mp_e(1) <= mp_on;
                else
                    mp_pc <= mp_pc + 1;
                    mp_sm <= mp_sv;
                end if;
            end if;
            if mp_e(4) = '1' then mp_cw <= mp_cw + 1; end if;
            if mp_e(2) = '1' and mp_l0 = '1' then
                mp_js <= unsigned(w_q(15 downto 4));
                mp_jc <= mp_cw;
                mp_jv <= '1';
            elsif mp_j = 22 then
                mp_jv <= '0';
            end if;
            if w_av = '1' and w_avq = '0' then
                mp_pc <= (others => '0');
                mp_sm <= (others => '0');
                mp_cw <= (others => '0');
                if w_f = '1' then
                    mp_ln <= (others => '0');
                    mp_sl <= (others => '0');
                    mp_jr <= to_unsigned(21, 5);
                    mp_on <= '1';
                elsif mp_ln /= mp_lh then
                    mp_ln <= mp_ln + 1;
                else
                    mp_ln <= (others => '0');
                    if mp_sl = 2 then mp_sl <= "00"; else mp_sl <= mp_sl + 1; end if;
                    if mp_jr = 23 then mp_jr <= (others => '0'); else mp_jr <= mp_jr + 1; end if;
                    if mp_jr = 20 then mp_on <= '0'; end if;                 -- (24 rows; 1080i has a few lines more)
                end if;
            end if;
        end if;
    end process;
"""
READ_D = """
-- its reader: a pass for every column, the next but one of the cell that is being drawn. Ten slots of two clocks (the weight's address, the cell's address; then half of the weight in
-- each clock): three rows for the height, three for the slope down, old and new for the easing; a slot between them clears the sum
signal mp_j : unsigned(4 downto 0) := (others => '1');
signal mp_k, mp_n1, mp_cc, mp_cl, mp_ac : unsigned(5 downto 0) := (others => '0');
signal mp_r, mp_rn, mp_ar, mp_ro : unsigned(4 downto 0) := (others => '0');
signal mp_go, mp_run, mp_st, mp_bd, mp_rep, mp_first, mp_set, mp_a0, mp_clr, mp_up, mp_dw : std_logic := '0';
signal mp_aw : unsigned(2 downto 0) := (others => '0');
signal mp_z  : std_logic_vector(1 to 5) := (others => '0');
signal mp_w, mp_m : unsigned(11 downto 0) := (others => '0');
signal mp_dg : unsigned(6 downto 0) := (others => '0');
signal mp_p1 : unsigned(14 downto 0) := (others => '0');
signal mp_p2 : unsigned(15 downto 0) := (others => '0');
signal mp_p  : unsigned(18 downto 0) := (others => '0');
signal mp_pa, mp_a : unsigned(17 downto 0) := (others => '0');
-- the walk along the line: height += slope, slope += 2 x bend, the bend new for every cell; the slope down on straight lines
signal mp_vn, mp_vc : unsigned(14 downto 0) := (others => '0');
signal mp_dd, mp_d1 : unsigned(15 downto 0) := (others => '0');
signal mp_ec : unsigned(16 downto 0) := (others => '0');
signal mp_s  : unsigned(21 downto 0) := (others => '0');
signal mp_v  : unsigned(24 downto 0) := (others => '0');
signal mp_dn, mp_dc, mp_dp : unsigned(11 downto 0) := (others => '0');
signal mp_g  : unsigned(12 downto 0) := (others => '0');
signal mp_y  : unsigned(17 downto 0) := (others => '0');
"""
READ_C = """
mp_go <= (p_av(@E@) and not p_av(@T@)) or (mp_first and o_mr);
if s_fld = '1' then
    mp_first <= '1';
    mp_set   <= '0';
elsif p_av(@E@) = '1' and p_av(@T@) = '0' then
    mp_first <= '0';
    mp_set   <= not mp_set;
end if;
if o_mr = '1' then mp_rn <= c_a(4 downto 0); end if;
if s_fld = '1' then mp_wc <= "000"; elsif o_mw = '1' then mp_wc <= mp_wc + 1; end if;
if mp_go = '1' then
    mp_r   <= mp_rn;
    mp_run <= '1';
    mp_rep <= '1';
    mp_k   <= (others => '0');
    mp_cc  <= (others => '0');
elsif mp_bd = '1' then
    mp_rep <= '0';
    mp_k   <= (others => '0');
    if mp_rep = '0' and mp_cc /= mp_cl then mp_cc <= mp_cc + 1; end if;
    if mp_cc = 1 then mp_run <= '0'; end if;
elsif mp_st = '1' then
    mp_k <= mp_k + 1;
end if;
if mp_go = '1' or mp_bd = '1' then mp_j <= (others => '0'); elsif mp_j /= 31 then mp_j <= mp_j + 1; end if;
-- addresses
mp_a0 <= mp_j(0);
case to_integer(mp_j(4 downto 1)) is
    when 1 => mp_aw <= "001";
    when 2 => mp_aw <= "010";
    when 4 => mp_aw <= "011";
    when 5 => mp_aw <= "100";
    when 6 => mp_aw <= "101";
    when 8 => mp_aw <= "110";
    when 9 => mp_aw <= "111";
    when others => mp_aw <= "000";
end case;
if mp_j(4) = '1' then mp_ar <= mp_jr; mp_ac <= mp_jc; else mp_ar <= mp_ro; mp_ac <= mp_cc; end if;
if mp_a0 = '0' then mp_ra <= "111100" & (mp_set or mp_first) & mp_aw;
elsif mp_ac(5) = '1' then mp_ra <= "11" & mp_ar & mp_ac(2 downto 0);
else mp_ra <= mp_ar & mp_ac(4 downto 0); end if;
if mp_j = 19 then mp_ja <= mp_ra; end if;
if mp_we = '1' then r_mp(to_integer(mp_wa)) <= std_logic_vector(mp_wd); end if;
q_mp <= r_mp(to_integer(mp_ra));
-- the multiplier
if mp_j(0) = '1' then
    mp_w  <= unsigned(q_mp);
    mp_dg <= mp_w(11) & mp_w(11 downto 6);
else
    if mp_clr = '1' and mp_j(4) = '1' then mp_m <= mp_js; else mp_m <= unsigned(q_mp); end if;
    mp_dg <= '0' & mp_w(5 downto 0);
end if;
mp_p1 <= f_row(mp_m, '0', mp_dg(2 downto 0), '0', 15);
mp_p2 <= f_row(mp_m, '0', mp_dg(6 downto 3), '1', 16);
mp_p  <= (mp_p2 & "000") + f_zx(mp_p1, 19);
if mp_j(2 downto 0) = 5 and mp_j(4 downto 3) /= 3 then mp_clr <= '1'; else mp_clr <= '0'; end if;
if mp_clr = '1' then mp_a <= (others => '0'); else mp_a <= mp_a + mp_pa; end if;
if mp_j = 13 then mp_vn <= mp_a(16 downto 2); end if;
if mp_j = 21 then mp_dn <= mp_a(17 downto 6); end if;
if mp_j = 22 then mp_z <= mp_jv & mp_z(1 to 4); else mp_z <= '0' & mp_z(1 to 4); end if;
-- the walk
mp_dd <= ('0' & mp_vn) - ('0' & mp_vc);
if mp_go = '1' then
    mp_vc <= (others => '0');
    mp_d1 <= (others => '0');
    mp_ec <= (others => '0');
    mp_dc <= (others => '0');
    mp_dp <= (others => '0');
    mp_g  <= (others => '0');
elsif mp_bd = '1' then
    mp_vc <= mp_vn;
    mp_d1 <= mp_dd;
    mp_ec <= f_sx(mp_dd, 17) - f_sx(mp_d1, 17);
    mp_dc <= mp_dn;
    mp_dp <= mp_dc;
    mp_g  <= f_sx(mp_dn, 13) - f_sx(mp_dp, 13);
end if;
if mp_go = '1' then
    mp_s <= (others => '0');
    mp_v <= (others => '0');
    mp_y <= (others => '0');
elsif mp_st = '1' then
    mp_s <= mp_s + (f_sx(mp_ec, 21) & '0');
    mp_v <= mp_v + f_sx(mp_s, 25);
    mp_y <= mp_y + f_sx(mp_g, 18);
end if;
"""
READ_W = ["mp_st <= mp_run or p_av(@T@);", "mp_n1 <= \"010111\" when s_sd = '1' else \"011111\" when s_md = '1' else \"101111\";", "mp_cl <= \"011101\" when s_sd = '1' else \"100111\";",
          "mp_bd <= mp_st when mp_k = mp_n1 else '0';",
          "mp_up <= '1' when mp_j(2 downto 1) = 0 and mp_r /= 0 else '0';", "mp_dw <= '1' when mp_j(2) = '1' and mp_r /= 23 else '0';", "mp_ro <= mp_r + (mp_up & mp_up & mp_up & mp_up & (mp_up or mp_dw));",
          "mp_pa <= f_sx(mp_p(18 downto 6), 18) when mp_j(0) = '1' else mp_p(17 downto 0);",
          "mp_we <= mp_z(5) or o_mw;", "mp_wa <= mp_ja when mp_z(5) = '1' else \"111100\" & (not mp_set) & mp_wc;", "mp_wd <= mp_a(16 downto 5) when mp_z(5) = '1' else c_a(11 downto 0);",
          "@Q@ <= mp_v(24 downto 13) & mp_s(21 downto 8) & mp_y(17 downto 7);"]


def walk(P):
    """the surface: height (12 bits, 0 .. 1), its slope along (14 bits, 1/256: 512 x the change of brightness in a unit; SD and 720p in their own pixels) and down (11 bits, 1/64)"""
    def emit(t, q):
        assert t <= 5, ("the map's reader must stand early", t)
        z = lambda l: l.replace("@T@", str(t)).replace("@E@", str(t + 1)).replace("@Q@", q)
        return [z(l) for l in READ_D.strip("\n").split("\n")], [z(l) for l in READ_C.strip("\n").split("\n")], [z(l) for l in READ_W]

    def num(E):
        q = E.ext["map"]
        M, w, r = q["M"], ((q["W"][E.lines] & 4095) ^ 2048) - 2048, q["r"][E.lines]
        N = 24 if E.sd else 32 if E.md else 48
        lo, hi = w & 63, w >> 6
        k = np.stack([(r + k).clip(0, 23) for k in (-1, 0, 1)], 1)
        m = np.where((k <= q["done"][E.lines][:, None])[..., None], q["M2"][k], M[k])       # lines x 3 rows x columns
        mac = lambda k: (((m * lo[:, k:k + 3, None]) >> 6) + m * hi[:, k:k + 3, None]).sum(1)
        V, D = (mac(0) >> 2) & 0x7FFF, sx12(mac(3) >> 6)
        V, D = [np.concatenate([a[:, :1], a, a[:, -1:]], 1) for a in (V, D)]
        d1, d2 = V[:, 1:-1] - V[:, :-2], V[:, 2:] - V[:, 1:-1]
        e, s0 = d2 - d1, 2 * N * d1
        v0 = np.concatenate([2 * N * N * V[:, 1:2], N * s0 + e * N * (N - 1)], 1).cumsum(1)
        x = E.x[0].clip(0, E.W - 1)
        c, i = x // N, x % N
        s = s0[:, c] + 2 * e[:, c] * i
        v = v0[:, c] + i * s0[:, c] + e[:, c] * i * (i - 1)
        y = N * (D[:, c] + D[:, c + 1]) + i * (D[:, c + 2] - D[:, c])
        return (((v >> 13) & 4095) << 25) | (((s >> 8) & 0x3FFF) << 11) | ((y >> 7) & 0x7FF)
    P.ports += ["mw", "mr"]
    x = P.gen("map", 0, (1 << 37) - 1, 0, emit, 37, num=num)
    x.a[0].fix = 3
    return x


sx12 = lambda v: ((v & 4095) ^ 2048) - 2048


def prepare(R, f, n):
    """the map after n - 1 fields of a standing picture, and every line's weights, for the numeric model"""
    cls, H, W = {240: 4, 288: 6, 480: 3, 576: 5, 720: 2, 540: 1, 1080: 0}[R.lines], R.lines, R.W
    y = ((f[..., 0] >> 2) - 16).clip(0, 255)
    if cls == 2:
        ph, k, L = 0, 0, [[]]
        for x in range(W):
            L[k].append(x)
            ph += 3
            if ph >= 8:
                ph, k = ph - 8, k + 1
                L.append([])
        m = y[:, np.array([q[-2:] for q in L if len(q) > 1])].sum(2) >> 1
    else:
        z = 2 if cls >= 3 else 4
        m = y.reshape(H, W // z, z).sum(2) // z
    c = m.shape[1] // 12
    h = LINES[cls]
    S = (m.reshape(H, c, 12).sum(2) >> 2)[:24 * h].reshape(24, h, c).sum(1) >> 4
    e, k = R.e, R.e.marks + [len(R.e.order)]
    P = [[v for p, v in e.order[k[i]:k[i + 1]] if p == "mw"] for i in range(R.lines)]
    r = [[v for p, v in e.order[k[i]:k[i + 1]] if p == "mr"][-1] for i in range(R.lines)]
    assert all(len(q) == 8 for q in P)
    w6, w7 = P[0][6:8]
    M = np.zeros((24, c), np.int64)
    ease = lambda M: ((((M * (w6 & 63)) >> 6) + M * (w6 >> 6) + ((S * (w7 & 63)) >> 6) + S * (w7 >> 6)) >> 5) & 4095
    for i in range(int(os.environ.get("SETTLE", n - 1))):                   # (SETTLE=150: as after a few seconds)
        M = ease(M)
    at = np.maximum(np.arange(R.lines) - 1, 0)                              # (a line's weights come with the line before)
    R.ext["map"] = dict(M=M, M2=ease(M), done=np.minimum(at // h, 23) - 3, W=np.array(P, np.int64)[at], r=np.array(r, np.int64)[at])       # rows up to `done` have been eased in this field already


# ---- tables
g_ = lambda x, s: math.exp(-(x / s) ** 2)
FAR = [(i + .5) / 128 for i in range(64)]                                   # how far from the wave's top, in waves
LINE = [min(63, round(63 * 1.18 * (g_(d, .055) + .19 * g_(d, .17)) / 1.19)) for d in FAR]
DARK = [round(64 * (.252 + .85 * g_(d, .2))) for d in FAR]                  # Lines Only
UNIT = [min(255, round(64 * (.65 * min(1, 16 / (i + .5)) + .35 * 16 / (i + .5)))) for i in range(32)]      # what makes the slope one unit long; in flat areas it comes out .35 long


def wheel(h):
    r, g, b = [max(0., min(1., abs((h * 6 + s) % 6 - 3) - 1)) for s in (0, 4, 2)]
    y = .299 * r + .587 * g + .114 * b
    return y, .729 * (r - y), .577 * (b - y)


WY = [min(31, round(32 * wheel(i / 32)[0])) for i in range(32)]
WR, WB = [[max(-32, min(31, round(64 * wheel(i / 32)[j]))) for i in range(32)] for j in (1, 2)]


def tab(P, t, a, f=0):
    return X(P, "tab", (a, tuple(int(v) for v in t)), min(t), max(t), f)


def pipe(P, b):
    b.mix()
    f = lambda n, lo, hi, k=0, **q: P.par(n, lo, hi, k, **q)
    s8, s9, s10 = [P.ext("s_" + n, 0, 1) for n in ("s8", "s9", "s10")]
    sd, md = P.ext("s_sdv", 0, 1), P.ext("s_mdv", 0, 1)
    w = walk(P)
    bb, sx, uy = w[36, 25].f_(12), w[24, 11].s_(8), w[10, 0].s_(6)
    # how steep it is: 512 x the change of brightness in a unit (720p: 15/16 of that, both ways)
    ux = P.reg((mux(sd | md, sx >> 1, sx).q(6) + mux(md, sx >> 3, P.c(0)).q(6)).lim(-16, 15.98), "ux")
    # the wave: 512 steps
    p = P.mul(bb, f("nw", 0, 31.9375, 4), "pw", f=9).u()[8, 0]
    p = P.reg((p + f("ta", 0, 511, 0, drop=7)).wrap(9), "pa").u()
    d = P.reg(p[6, 0].flip(~p[7]).u(), "sd").u()                            # how far from the top of its half wave
    e = P.reg(p[6, 0].flip(p[7]).u(), "cd").u()                             # the same for the cosine
    sn = P.reg(cat(P.k(0), ~P.sq(d, "sq1").u()[13, 7]).s_(7).flip(p[8]), "sn")
    cs = P.reg(cat(P.k(0), ~P.sq(e, "sq2").u()[13, 9]).s_(5).flip(p[8] ^ p[7]), "cs")
    # its direction: the slope, made one unit long (down to a third of that where the surface is nearly flat). First shifted so that the length lies between 1 and 2
    ax, ay = P.reg(ux.mag, "ax"), P.reg(uy.mag, "ay")
    g = lt(ax, ay)
    m = P.reg(P.reg(mux(g, ay, ax), "big") + (P.reg(mux(g, ax, ay), "sml") >> 1).q(6), "len").lim(0, 23.98).wide(11).u()
    hi = m[10] | m[9]
    k1, k0 = P.reg(hi | m[8], "k1"), P.reg(hi | (~m[8] & m[7]), "k0")
    m2 = P.reg(m, "len2").u()
    ms = P.reg(mux(k1, mux(k0, m2[9, 5], m2[8, 4]), mux(k0, m2[7, 3], m2[6, 2])).u() | cat(*[m2[10]] * 5), "ms").u()
    t = P.lut(UNIT, ms, "un", f=6)
    sh = lambda u, n: P.reg(mux(k1, mux(k0, u >> 3, u >> 2), mux(k0, u >> 1, u)).q(6).lim(-2, 1.98), n)
    nx, ny = [P.mul(sh(u, "v" + n), t, "n" + n, f=6).lim(-1.2, 1.2) for u, n in ((ux, "x"), (uy, "y"))]
    # how far the picture is pulled
    q = P.mul(sn, f("am", 0, 255), "qa", f=1).lim(-256, 255.5)
    dx = P.mul(q, nx, "dx", f=2).lim(-318, 318)
    ev = P.mul(q, ny, "dyu", f=2)
    em = P.reg(ev.mag, "em").u()
    em = P.reg(clamp(em + mux(P.ext("s_k12", 0, 1), (em >> 2).q(0), P.k(0)), 0, 255), "ey").u()       # units x 4 -> 1/16 rows (3 units: 5/4, else 1)
    lm = f("lm", 0, 255)
    dy = P.reg(mux(lt(em, lm), em, lm).wide(9).flip(ev.neg).s_(4).lim(-13.5, 13.5), "dy")
    y, k = b.ring(dx, dy, u=P.reg((b.along() + dx).lim(-330, 2250), "c_u"))
    # light on the waves' flanks, from above on the left
    l = P.mul(P.mul(P.reg((nx + ny).q(5), "nl"), cs, "l1", f=5), f("kd", 0, 15 / 32, 5), "l2", f=7)
    fl = P.reg((P.c(1, 7) - l).lim(0, 1.99), "fl").wide(8).u()
    # the colour of the lines, how steep the surface is (four steps), and how far the pixel is from the wave's top
    hv = mux(s9, bb.u()[11, 6], bb.u()[9, 7].flip(bb.u()[10]).u())
    h = P.reg((P.reg(hv, "hv") + f("hb", 0, 63)).wrap(6), "hh").wide(6).u()
    st = P.reg(m[6, 5] | cat(*[hi | m[8] | m[7] | m[6]] * 2), "st").u()
    par = b.odd[0]
    ln = P.reg(mux(par, cat(h, st), fl), "ln").u()
    od = b.odd
    fa = P.reg(clamp(cat(p[8], d.flip(p[8])).u() + cat(od[0] ^ b.lp, b.lp), 0, 255).u()[7, 2], "fa").u()
    # late: with the picture
    fe, he = P.hold(ln, ~b.odd[0], "fe", True).u(), P.hold(ln, b.odd[0], "he", True).u()       # (right on the pixel before and after the picture too: the smoothing at the end uses them)
    neg = s8 & ~fa[5]
    kq = P.mul(tab(P, [9, 11, 14, 16], he[1, 0]), f("kl", 0, 31), "kq", f=0).u()[8, 3]
    li = P.mul(P.lut(LINE, fa, "gt"), kq, "lq", f=0).u()[11, 4]
    co = f("co", 0, 1)
    wy = P.reg(mux(co, tab(P, WY, he[7, 3], 5), P.c(31 / 32, 5)), "wyy")
    wc = P.reg(mux(co, tab(P, WR + WB, cat(b.odd[0], he[7, 3]), 6), P.c(0)), "wcc")
    gm = P.reg(mux(s10, tab(P, DARK, fa, 6), fe.f_(7).q(6)), "gm")
    y1 = P.mul(y, gm, "sh_y", f=0).lim(0, 511)
    k1_ = P.mul(k.q(0), gm.q(4), "sh_c", f=0)
    y2 = P.reg(mux(neg, clamp(P.k(219) - y1, 0, 255), y1), "y2")
    k2 = P.reg(k1_.flip(neg), "k2")
    yg = P.mul(li, wy, "yg", f=0)
    kg = P.mul(cat(li[7], li[6, 5] | cat(neg, neg), li[4, 0]).u(), wc, "kg", f=0)
    b.out(P.reg(clamp(y2 + yg, 0, 255), "ys"), P.reg(clamp(k2 + kg, -128, 127), "ks"))


# ---- the processor
RL = [720, 528, 720, 480, 480, 576, 576]                                    # a row of cells in 1/48 rows of the store
KV = [455, 455, 1024, 1820, 1820, 1820, 1820]
KD = [971, 993, 1365, 1942, 1942, 1942, 1942]
CA = [round(v / 2 * 32768 ** 2 / (32 * r) ** 2) for v, r in zip(KV, RL)]
CD = [round(v * 32768 / (32 * r)) for v, r in zip(KD, RL)]
W7 = [math.floor(256 * 2048 / ((765 * n) >> 4)) for n in LINES]
CPU = "rlt = %s\ncat = %s\ncdt = %s\nw7t = %s\n" % (RL, CA, CD, W7) + \
    make.CPU_HEAD.replace("x0t = [28800, 28800, 28800, 16200, 16200, 16200, 16200]\n", "").replace("x0 = x0t[i]\n", "x0 = 28800\n") + make.RING_HEAD + make.glide("k1", "k3", "k4", "k5", "p12", k=2) + '''
rl = rlt[i]
ca = cat[i]
cd = cdt[i]
w7 = w7t[i]
kv = 455
if i >= 2:
    kv = 1024
if i >= 3:
    kv = 1820
    x0 = 16200
w6 = 1920
if fs >= 20000:
    w6 = 1792
    w7 = w7 << 1
cu = rs + 24
t0 = rl << 5
pb = 0
mn = 0
# the waves
nw = g1 * 0.0079676 + 56
v = ((k2 * k2) * 0.179 + 437) * fs
if s7 >= 0:
    v = v * -1.0
tq = raw(tq + v)
ta = tq
am = ((g12 * (g12 * 0.4 + 19661)) * (g3 * 0.9333 + 2185)) * 0.0064087
kd = min(g12 * 0.000537, 11)
v = (g5 * min(g12 * 0.75 + 983, 8191)) * 0.003784
if s8 < 0:
    v = v >> 1
kl = v
v = g4 * 0.001953
a = 1
if s9 >= 0:
    v = v - 4
    if g4 < 655:
        a = 0
hb = v
co = a
y = (lp >> 3) - 17280
while True:
    ''' + make.CPU_PRE + "\n" + make.ind(make.RING_PRE) + '''
    wq = min(d * 0.33334, cf * -0.147 + 334)
    fo = (p - o) * 0.33334
    ga = max(p * cf - 5, 4)
# the weights of the three rows of cells, for the next line
    v = p + cu - pb
    if v >= rl:
        v = v - rl
        pb = pb + rl
        mn = mn + 1
    t = v << 5
    s = t0 - t
    a = (t * t) * ca
    e = (s * s) * ca
    h = t * cd
    g = s * cd
    wait()
    ''' + make.CPU_OUT.replace("\n", "\n    ") + '''
    bl = b
    vb = fo
    vc = ga
    lm = wq
    mw = e
    mw = kv - e - a
    mw = a
    mw = 0 - g
    mw = g - h
    mw = h
    mw = w6
    mw = w7
    mr = mn
    y = y + (lp >> 2)
'''
