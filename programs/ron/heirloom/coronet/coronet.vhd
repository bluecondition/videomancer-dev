-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Coronet v0.3.0 -- Heirloom photo set 2, program 4, rebuilt from the photo WIN_20220225_23_32_13.
--
-- The photo: a hot-pink crown (a flat-topped dome and two shark fins) on orange, a bell-shaped skirt
-- with two teardrop notches below it, a grey four-point star across the axis, a yellow diamond at the
-- centre and rainbow fishbone chevrons down the star's lower arm; the pink is a two-tone grain that
-- turns into a vertical comb near the bottom.  Everything is a function of a = |x - xc| and b = |y - yc|
-- about one fold centre (canvas 945, 536).  The 4:3 photo is the centre 1440 x 1080 of the 1920 x 1080
-- canvas; the side margins continue the ground, the crown's fins and the star's arms.
--
--   crown    h(a) = hard-synced parabola segments (dome, then fins / petals, each 0.9 as long and 0.81 as
--            tall as the last), capped,
--            rise slew-limited, windowed; generated per field into a 1024-entry table (vblank DDA).
--            Fin: the segment the window cuts sinks so its height at the window is the fins' end level, so
--            a point entering at the window rises from the axis as a round top (never a cut needle)
--   pink     h(a') + push > T(b): T = b above the axis, min(83 + 5.38 b / L, 505 - 1.742 b / L) below
--   star     soft key on GT(|x| / A) + GT(|y| / B), GT(u) = sqrt u + beta (u - sqrt u) (per-field table)
--   diamond  |x| / w + |y| / h through a colouriser ROM (olive glow above the axis, orange below)
--   fishbone bars on the phase of (y - 189 + 0.7 |x|) / 54, hue per 32-px bead, a V under the centre
--   grain    two-octave value noise against a |y| ramp, comb below the seam (the camera leaves it alone)
--
--   K1  Star      reach and pinch: a small soft diamond .. the photo's astroid .. thin arms off-screen
--   K2  Diamond   size: gone .. the photo .. filling the star's body
--   K3  Fishbone  how far the bars flood: none .. the photo's V .. the whole star interior
--   K4  Motion    depth of the LFO bank (fold gain, hue / flecks / seam, crown height, skirt, star pinch,
--                 diamond pulse + hue, fishbone travel, roll bar)
--   K5  Palette   10 steps: Photo, Night, then the shared Vega, Ultra, Moss, Mint, Terra, Ember, Ocean, Gold
--                 (C_KPAL recolours the finished picture just before the output box)
--   K6  Camera    geometry only, gain (K6 + K6^2) / 2: one smooth luma signal (8-px cells, a vertical
--                 one-pole 1/16 per line with a one-sided slew limit, two horizontal one-poles 1/16, AC-
--                 coupled to the field mean) bends the fold coordinate radially (a' = (|x| + q) / 2, q a
--                 slew-limited tracker: bright pulls the drawing in, dark pushes it out; it pinches, never
--                 folds) and pushes the crown and skirt edges (dark raises them); peaks 14 / 34 / 93 px at
--                 25 / 50 / 100 %.  In the S9 window: a contour map of the same signal (diamond-core grey)
--   S7  Points    Fin / Petal       S8  Grain  Split / Comb       S9  Star  Solid / Window
--   S10 Skirt     Bell / Fingers: the lower half's length at the old K4 knob's 512 (the photo's bell) or
--                 1000 (the notches open into long fingers)
--   S11 Source    Video / Osc (default Osc)
--   P12 Crown     fold gain: one low dome .. the photo .. a seven-point crown reaching the top
--
-- Engine: vblank-zone sequencer on one serial multiplier (glide, ~30 field products, the LFO bank for
-- the next field), a table generator (1026 entries x 4 clocks: profile DDA + star curve), a per-line
-- sequencer with its own serial multiplier (skirt threshold, star y term, diamond y term, fishbone
-- phase, grain ramp), a 15-stage pixel path and the 4-stage K5 palette.  Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16
-- (8-sample delay in block RAM, per-line resync), luma [1 2 1]/4, luma capped at 776, blanking gate.
-- Colours in the hardware convention (u = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.coronet_pkg.all;
use work.all;

architecture coronet of program_top is
    constant C_LAT : integer := 20;   -- = processing_delay_clks (v0.3.0: +4 for the K5 palette stage)
    constant C_SK_FF : integer := -48;    -- window sink floor (about the fins' end level)

    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);
            when 4          => return to_unsigned(576, 12);
            when 8          => return to_unsigned(960, 12);
            when 12         => return to_unsigned(480, 12);
            when 5 | 6 | 14 => return to_unsigned(384, 12);
            when 1 | 2 | 10 => return to_unsigned(512, 12);
            when others     => return to_unsigned(256, 12);
        end case;
    end function;
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    function f_oys(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(537, 10);
            when 4          => return to_unsigned(272, 10);
            when 8          => return to_unsigned(453, 10);
            when 12         => return to_unsigned(226, 10);
            when 5 | 6 | 14 => return to_unsigned(181, 10);
            when 1 | 2 | 10 => return to_unsigned(242, 10);
            when others     => return to_unsigned(121, 10);
        end case;
    end function;
    function f_rc(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(49710, 16);
            when 8          => return to_unsigned(41425, 16);
            when 4          => return to_unsigned(24855, 16);
            when 12         => return to_unsigned(20712, 16);
            when 1 | 2 | 10 => return to_unsigned(8285, 16);
            when 5 | 6 | 14 => return to_unsigned(9321, 16);
            when others     => return to_unsigned(4143, 16);
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- ones'-complement magnitude (x xor sign): |x| for x >= 0, |x| - 1 below
    function f_oabs(v : signed) return unsigned is
    begin
        if v(v'high) = '1' then return unsigned(not v); else return unsigned(v); end if;
    end function;
    -- comparisons with a constant as plain logic (no carry chain): x >= k by the LSB-first recurrence
    -- r(i) = x(i..0) >= k(i..0); the others derive from it (signed: the sign bit, then the low bits)
    function f_uge(x : unsigned; k : integer) return boolean is
        variable xv : unsigned(x'length - 1 downto 0) := x;
        variable r  : std_logic := '1';
        variable kk : integer := k;
    begin
        if k <= 0 then return true; end if;
        for i in 0 to x'length - 1 loop
            if kk mod 2 = 1 then r := xv(i) and r; else r := xv(i) or r; end if;
            kk := kk / 2;
        end loop;
        if kk /= 0 then return false; end if;
        return r = '1';
    end function;
    function f_ugt(x : unsigned; k : integer) return boolean is begin return f_uge(x, k + 1); end function;
    function f_ult(x : unsigned; k : integer) return boolean is begin return not f_uge(x, k); end function;
    function f_ule(x : unsigned; k : integer) return boolean is begin return not f_uge(x, k + 1); end function;
    function f_sge(x : signed; k : integer) return boolean is
        variable xv : signed(x'length - 1 downto 0) := x;
    begin
        if k >= 0 then
            return xv(x'length - 1) = '0' and f_uge(unsigned(xv(x'length - 2 downto 0)), k);
        else
            return xv(x'length - 1) = '0' or f_uge(unsigned(xv(x'length - 2 downto 0)), k + 2 ** (x'length - 1));
        end if;
    end function;
    function f_sgt(x : signed; k : integer) return boolean is begin return f_sge(x, k + 1); end function;
    function f_slt(x : signed; k : integer) return boolean is begin return not f_sge(x, k); end function;
    function f_sle(x : signed; k : integer) return boolean is begin return not f_sge(x, k + 1); end function;
    function f_hold(g : unsigned(9 downto 0); r : std_logic_vector(9 downto 0)) return unsigned is
        variable d : signed(10 downto 0);
    begin
        d := signed(resize(unsigned(r), 11)) - signed(resize(g, 11));
        if f_sgt(d, 1) or f_slt(d, -1) then return unsigned(r); else return g; end if;
    end function;
    function f_clamp10(v : signed(11 downto 0)) return unsigned is
    begin
        if v(11) = '1' then return to_unsigned(0, 10);
        elsif v(10) = '1' then return to_unsigned(1023, 10);
        else return unsigned(v(9 downto 0)); end if;
    end function;
    -- grain hash, three stages: x + 32x, ^ >> 7 | + 8x, ^ >> 5 | + 512x, ^ >> 8, bits 11..4
    function f_h1(x : unsigned(15 downto 0)) return unsigned is
        variable y : unsigned(15 downto 0);
    begin
        y := x + shift_left(x, 5);
        return y xor shift_right(y, 7);
    end function;
    function f_h2(x : unsigned(15 downto 0)) return unsigned is
        variable y : unsigned(15 downto 0);
    begin
        y := x + shift_left(x, 3);
        return y xor shift_right(y, 5);
    end function;
    function f_h3(x : unsigned(15 downto 0)) return unsigned is
        variable y : unsigned(15 downto 0);
    begin
        y := x + shift_left(x, 9);
        y := y xor shift_right(y, 8);
        return y(11 downto 4);
    end function;

    constant C_SEED  : unsigned(15 downto 0) := x"3A5C";
    constant C_SEED2 : unsigned(15 downto 0) := x"C5A3";

    attribute no_rw_check : boolean;
    -- camera cell store: the luma state (16 bits) per 8-pixel cell
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => (others => '0'));
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(15 downto 0) := (others => '0');
    type t_ram is array (0 to 255) of std_logic_vector(31 downto 0);
    -- output box delay line (written every clock, read six addresses behind)
    signal bx : t_ram := (others => (others => '0'));
    attribute no_rw_check of bx : signal is true;
    signal s_bwa : unsigned(7 downto 0) := to_unsigned(6, 8);
    signal s_bra : unsigned(7 downto 0) := (others => '0');
    signal s_bx_q : std_logic_vector(31 downto 0) := (others => '0');
    -- per-field tables: crown profile (win | slew | h) and the star curve
    type t_xt is array (0 to 1023) of std_logic_vector(15 downto 0);
    signal xt : t_xt := (others => (others => '0'));
    attribute no_rw_check of xt : signal is true;
    type t_gt is array (0 to 1023) of std_logic_vector(15 downto 0);
    signal gt : t_gt := (others => (others => '0'));
    attribute no_rw_check of gt : signal is true;
    signal r_xt_a, r_gt_a, s_xt_wa, s_gt_wa : unsigned(9 downto 0) := (others => '0');
    signal r_xt_q, s_xt_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal r_gt_q, s_gt_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal s_xt_we, s_gt_we : std_logic := '0';

    -- ROMs (registered address and data)
    signal r_pk_a  : unsigned(8 downto 0) := (others => '0');
    signal r_pk_q  : unsigned(10 downto 0) := (others => '0');
    signal r_ex_a  : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q  : unsigned(15 downto 0) := (others => '0');
    signal r_sq_a  : unsigned(9 downto 0) := (others => '0');
    signal r_sq_q  : unsigned(7 downto 0) := (others => '0');
    signal r_dia_a : unsigned(8 downto 0) := (others => '0');
    signal r_dia_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_stc_a : unsigned(7 downto 0) := (others => '0');
    signal r_stc_q : std_logic_vector(31 downto 0) := (others => '0');

    -- source side: oscillator lattice and camera filters (steeple)
    signal s_ox  : unsigned(11 downto 0) := (others => '0');
    signal s_oy  : unsigned(17 downto 0) := (others => '0');
    signal s_ot  : unsigned(8 downto 0) := (others => '0');   -- 9 bits: 512 x 2 / 512 x 256 whole lattice periods
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_fs    : std_logic_vector(6 downto 0) := (others => '0');
    signal s_mq    : unsigned(10 downto 0) := (others => '0');
    signal s_mk    : unsigned(5 downto 0) := (others => '0');
    signal s_mac   : unsigned(16 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2, s_f3, s_first, s_ffirst : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_curm, s_oldm, s_newm : unsigned(15 downto 0) := (others => '0');
    signal s_dv    : signed(13 downto 0) := (others => '0');
    signal s_pv    : std_logic_vector(1 downto 0) := "11";   -- the read 1 / 2 clocks ago was the pixel side's
    signal s_ncell : unsigned(7 downto 0) := to_unsigned(239, 8);   -- last cell of a line (field-latched)
    signal s_lvm : unsigned(15 downto 0) := (others => '0');
    signal s_hm1, s_hm2 : unsigned(15 downto 0) := (others => '0');
    signal s_dm  : signed(10 downto 0) := (others => '0');
    signal s_tw  : signed(9 downto 0) := (others => '0');     -- warp target (h)
    signal s_cp  : signed(8 downto 0) := (others => '0');     -- crown push (lines; dark raises the crown)
    signal s_cb  : std_logic := '0';                          -- S9 contour line
    signal tq    : signed(9 downto 0) := (others => '0');     -- warp tracker (h)
    signal t_rst : std_logic := '0';
    signal c_twm : unsigned(7 downto 0) := (others => '0');   -- warp clamp 3 k6
    signal s_sum : unsigned(25 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_x0   : unsigned(8 downto 0) := (others => '0');
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs: glided (Q3), switches
    signal s_g1, s_g2, s_g4, s_gp : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_petal, s_comb, s_win, s_night, s_src : std_logic := '0';
    -- K5 Palette (10 steps, v0.3.0): 0 Photo, 1 Night (s_night), 2..9 the shared steps (s_kpon) through C_KPAL
    signal s_pali : unsigned(3 downto 0) := (others => '0');
    signal s_k5p  : unsigned(13 downto 0) := (others => '0');   -- K5 x 10: step = bits 13..10
    signal s_kpon : std_logic := '0';
    signal kp_a : unsigned(8 downto 0) := (others => '0');
    signal kp_q, kp_f : std_logic_vector(15 downto 0) := (others => '0');
    signal kp_y1, kp_y2, kp_y3, kp_yo : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal kp_u1, kp_u2, kp_u3, kp_uo : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal kp_v1, kp_v2, kp_v3, kp_vo : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- field serial multiplier (right-shifting accumulator) and sequencer scratch
    signal f_a   : unsigned(19 downto 0) := (others => '0');
    signal f_b   : unsigned(15 downto 0) := (others => '0');
    signal f_acc : unsigned(35 downto 0) := (others => '0');
    signal z_fa, z_ks : unsigned(19 downto 0) := (others => '0');
    signal z_fb  : unsigned(15 downto 0) := (others => '0');
    signal z_sa  : unsigned(3 downto 0) := (others => '0');
    signal z_neg : std_logic := '0';
    signal z_sel : unsigned(5 downto 0) := (others => '0');
    signal z_pre, z_ld : std_logic := '0';
    signal s_fc  : unsigned(15 downto 0) := (others => '0');     -- field counter (LFO phase = fc * inc)
    signal z_ph  : unsigned(15 downto 0) := (others => '0');
    signal z_y   : unsigned(15 downto 0) := (others => '0');
    type t_o is array (0 to 7) of signed(8 downto 0);
    signal c_o   : t_o := (others => (others => '0'));
    signal z_ep, z_e4, z_e1, z_e2 : unsigned(9 downto 0) := (others => '0');
    signal z_q, z_q4, z_q1, z_q2 : signed(10 downto 0) := (others => '0');
    signal z_qa, z_q1a, z_q2a : unsigned(9 downto 0) := (others => '0');
    signal z_er  : signed(10 downto 0) := (others => '0');
    signal z_mh, z_e7 : signed(12 downto 0) := (others => '0');
    signal z_rbr : signed(11 downto 0) := (others => '0');

    -- field constants
    signal c_eG  : signed(10 downto 0) := (others => '0');
    signal c_eH  : signed(11 downto 0) := (others => '0');
    signal c_eD  : signed(12 downto 0) := (others => '0');
    signal c_Gs  : unsigned(13 downto 0) := to_unsigned(4096, 14);
    signal c_IH  : unsigned(13 downto 0) := to_unsigned(4096, 14);
    signal c_C83 : unsigned(8 downto 0) := to_unsigned(83, 9);
    signal c_C505 : unsigned(11 downto 0) := to_unsigned(505, 12);
    signal c_Wn  : unsigned(10 downto 0) := to_unsigned(677, 11);
    signal z_rst : std_logic := '0';                             -- result strobe (phase 20)
    signal z_vs  : unsigned(36 downto 0);                         -- the product through the shared negation
    signal c_RS  : unsigned(17 downto 0) := to_unsigned(22036, 18);
    signal c_FS  : unsigned(16 downto 0) := to_unsigned(7135, 17);
    signal c_KA  : unsigned(12 downto 0) := to_unsigned(1533, 13);
    signal c_IBu : unsigned(13 downto 0) := to_unsigned(4481, 14);
    signal c_IBd : unsigned(14 downto 0) := to_unsigned(5825, 15);
    signal c_beta : signed(8 downto 0) := to_signed(51, 9);
    signal c_KD  : unsigned(18 downto 0) := to_unsigned(1260, 19);
    signal c_KH  : unsigned(19 downto 0) := to_unsigned(3256, 20);
    signal c_k3sq : unsigned(19 downto 0) := (others => '0');
    signal c_Wf, c_Wfv, c_Wfu : unsigned(9 downto 0) := (others => '0');
    signal c_k6  : unsigned(5 downto 0) := (others => '0');
    signal c_mean : unsigned(7 downto 0) := (others => '0');
    signal c_rb  : signed(11 downto 0) := (others => '0');
    signal c_fho : unsigned(5 downto 0) := (others => '0');
    signal c_gY, c_gU, c_gV : unsigned(7 downto 0) := (others => '0');
    signal c_flk : unsigned(7 downto 0) := to_unsigned(236, 8);
    signal c_seam : signed(11 downto 0) := to_signed(730, 12);
    signal c_gdx : signed(6 downto 0) := (others => '0');
    signal c_dhu : signed(6 downto 0) := (others => '0');
    signal c_trv : signed(8 downto 0) := (others => '0');
    signal c_rimw : unsigned(4 downto 0) := to_unsigned(8, 5);
    signal c_xb0 : unsigned(11 downto 0) := to_unsigned(16, 12);

    -- table generator
    signal g_run, g_go, g_done : std_logic := '0';
    signal g_i   : unsigned(10 downto 0) := (others => '0');
    signal g_ph  : unsigned(1 downto 0) := (others => '0');
    signal g_u   : unsigned(23 downto 0) := (others => '0');      -- u = i G (Q12)
    signal g_n, g_nw : unsigned(2 downto 0) := (others => '0');
    signal g_ta  : unsigned(11 downto 0) := (others => '0');
    signal g_hv  : signed(12 downto 0) := (others => '0');
    signal g_ua  : unsigned(22 downto 0) := (others => '0');      -- star x index, i 2 KA (Q12)
    signal g_uai : unsigned(9 downto 0) := (others => '0');
    signal g_dk  : unsigned(21 downto 0) := (others => '0');      -- diamond x term, (i - 2) 2 KD (Q12)
    signal g_hc, g_h1, g_prev : signed(11 downto 0) := (others => '0');
    signal g_sl, g_win : std_logic := '0';
    signal g_np  : unsigned(2 downto 0) := "111";                -- window sink: the cut segment (last walk)
    signal g_dl  : signed(10 downto 0) := (others => '0');       -- its raw height at the window less the floor
    signal g_sq, g_msq, g_sqr : unsigned(7 downto 0) := (others => '0');
    signal g_mq  : unsigned(7 downto 0) := (others => '0');
    signal g_sg, g_msg, g_rsg : std_logic := '0';
    signal g_b1  : unsigned(7 downto 0) := (others => '0');
    signal g_b3  : unsigned(9 downto 0) := (others => '0');
    signal g_acc, g_res : unsigned(15 downto 0) := (others => '0');
    signal g_ng  : signed(16 downto 0) := (others => '0');

    -- line sequencer (values for the next line), its serial multiplier, and the line's values
    signal e_ny  : unsigned(19 downto 0) := (others => '0');
    signal q_go, q_run, q_ld, q_done : std_logic := '0';
    signal q_k   : unsigned(2 downto 0) := (others => '0');
    signal q_n   : unsigned(3 downto 0) := (others => '0');
    signal q_a   : unsigned(9 downto 0) := (others => '0');
    signal q_b   : unsigned(19 downto 0) := (others => '0');
    signal q_acc : unsigned(29 downto 0) := (others => '0');
    signal q_neg : std_logic := '0';
    signal q_yl  : unsigned(10 downto 0) := (others => '0');
    signal q_bs  : signed(11 downto 0) := (others => '0');
    signal q_ab  : unsigned(9 downto 0) := (others => '0');
    signal q_bl, q_fn : std_logic := '0';
    signal q_fa  : unsigned(9 downto 0) := (others => '0');
    signal q_mt  : unsigned(9 downto 0) := (others => '0');
    signal q_tr  : unsigned(10 downto 0) := (others => '0');
    signal q_tf  : signed(12 downto 0) := (others => '0');
    signal q_sqrd, q_gs : std_logic := '0';
    signal q_sq, q_mg : unsigned(7 downto 0) := (others => '0');
    signal q_l3  : unsigned(1 downto 0) := (others => '0');
    signal nx_T  : signed(11 downto 0) := (others => '0');
    signal nx_ub, nx_jd : unsigned(9 downto 0) := (others => '0');
    signal nx_dy, nx_thr, nx_cw, nx_gy : unsigned(7 downto 0) := (others => '0');
    signal nx_fy : signed(13 downto 0) := (others => '0');
    signal nx_wdn : unsigned(1 downto 0) := (others => '0');
    signal nx_v3 : unsigned(8 downto 0) := (others => '0');
    signal nx_bl, nx_roll, nx_glr, nx_st : std_logic := '0';
    signal nx_hc0, nx_hc1 : unsigned(15 downto 0) := (others => '0');
    signal nx_ty : unsigned(1 downto 0) := (others => '0');
    signal l_T   : signed(11 downto 0) := (others => '0');
    signal l_dy, l_thr, l_cw, l_gy : unsigned(7 downto 0) := (others => '0');
    signal l_fy  : signed(13 downto 0) := (others => '0');
    signal l_wdn : unsigned(1 downto 0) := (others => '0');
    signal l_v3  : unsigned(8 downto 0) := (others => '0');
    signal l_bl, l_roll, l_glr, l_st : std_logic := '0';
    signal l_hc0, l_hc1 : unsigned(15 downto 0) := (others => '0');
    signal l_ty  : unsigned(1 downto 0) := (others => '0');
    signal s_gav_q : std_logic := '0';
    signal s_lrd : std_logic_vector(5 downto 0) := (others => '0');

    -- grain column engine
    signal k_c0, k_c1, k_c2 : unsigned(7 downto 0) := (others => '0');
    signal k_prev, k_ix : unsigned(6 downto 0) := (others => '0');
    signal k_ph  : unsigned(2 downto 0) := (others => '0');
    signal k_run, k_init : std_logic := '0';
    signal k_slot : unsigned(1 downto 0) := (others => '0');
    signal k_hin, k_hs1, k_hs2 : unsigned(15 downto 0) := (others => '0');
    signal k_hout, k_h0 : unsigned(7 downto 0) := (others => '0');
    signal k_ty  : unsigned(1 downto 0) := (others => '0');
    signal k_hca, k_hcb : unsigned(15 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_hp, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start, g_xld, g_xl1 : std_logic := '0';

    -- beams (loaded one clock before the line's first pixel reaches stage 1, free-running)
    signal b_x   : unsigned(11 downto 0) := (others => '0');
    signal b_s5  : unsigned(2 downto 0) := (others => '0');

    -- pixel path (pN = stage N; the generated avid is the stage-1 pixel's)
    signal p1_dx : signed(12 downto 0) := (others => '0');
    signal p1_hg : unsigned(11 downto 0) := (others => '0');
    signal p1_cp : unsigned(7 downto 0) := (others => '0');
    signal p1_st, p1_glc : std_logic := '0';
    signal p2_a, p3_a, p4_a, p5_a : unsigned(9 downto 0) := (others => '0');
    signal p4_dx : unsigned(7 downto 0) := (others => '0');
    signal p2_gix : unsigned(6 downto 0) := (others => '0');
    signal p2_gtx, p3_gtx, p4_gtx : unsigned(2 downto 0) := (others => '0');
    signal p2_cl, p3_cl, p4_cl, p5_cl, p6_cl, p7_cl, p8_cl, p9_cl : std_logic := '0';   -- comb light / dark phase flags
    signal p2_cd, p3_cd, p4_cd2, p5_cd, p6_cd, p7_cd : std_logic := '0';
    signal p2_st, p3_st, p4_st, p5_st, p6_st, p7_st, p8_st : std_logic := '0';
    signal p2_glc, p3_glc, p4_glc, p5_glc, p6_glc, p7_glc : std_logic := '0';
    signal p3_fx1 : unsigned(14 downto 0) := (others => '0');
    signal p3_fx2 : unsigned(12 downto 0) := (others => '0');
    signal p3_ca, p3_cb, p4_ca, p5_ca : unsigned(7 downto 0) := (others => '0');
    signal p4_cd : signed(8 downto 0) := (others => '0');
    signal p4_h  : signed(11 downto 0) := (others => '0');
    signal p4_win, p4_sl, p5_win, p5_sl, p6_sl : std_logic := '0';
    signal p4_gx : unsigned(7 downto 0) := (others => '0');
    signal p4_fxc : unsigned(11 downto 0) := (others => '0');
    signal p5_hb : signed(12 downto 0) := (others => '0');
    signal p5_s  : unsigned(8 downto 0) := (others => '0');
    signal p5_dd : unsigned(8 downto 0) := (others => '0');
    signal p5_ph : signed(14 downto 0) := (others => '0');
    signal p5_v  : unsigned(10 downto 0) := (others => '0');
    signal p5_m  : signed(11 downto 0) := (others => '0');
    signal p6_pink, p7_pink, p8_pink, p9_pink, p10_pink : std_logic := '0';
    signal p6_df : signed(13 downto 0) := (others => '0');
    signal p6_s5 : unsigned(11 downto 0) := (others => '0');
    signal p6_bar : std_logic := '0';
    signal p6_h1, p6_h2 : unsigned(5 downto 0) := (others => '0');
    signal p6_fv, p6_fw, p6_fu : std_logic := '0';
    signal p6_nc : unsigned(7 downto 0) := (others => '0');
    signal p7_rl, p7_rd : std_logic := '0';
    signal p7_als : unsigned(4 downto 0) := (others => '0');
    signal p7_fish : std_logic := '0';
    signal p7_n  : unsigned(7 downto 0) := (others => '0');
    signal p8_cls : unsigned(2 downto 0) := (others => '0');
    signal p8_fl, p8_gl, p8_fish, p9_fish, p10_fish, p9_fl, p9_gl, p10_gl, p11_gl, p12_gl, p13_gl, p14_gl : std_logic := '0';
    signal p9_st : std_logic := '0';
    signal p8_als, p9_als, p10_als : unsigned(4 downto 0) := (others => '0');
    signal p9_dw : std_logic_vector(31 downto 0) := (others => '0');
    signal p6_dd : unsigned(8 downto 0) := (others => '0');
    signal p9_b  : std_logic_vector(23 downto 0) := (others => '0');
    signal p9_stc : std_logic_vector(23 downto 0) := (others => '0');
    signal p10_bY, p10_bU, p10_bV : unsigned(7 downto 0) := (others => '0');
    signal p10_sY, p10_sU, p10_sV : unsigned(7 downto 0) := (others => '0');
    signal p10_dY, p10_dU, p10_dV : unsigned(7 downto 0) := (others => '0');
    signal p10_dal : unsigned(4 downto 0) := (others => '0');
    signal p11_xY, p11_xU, p11_xV, p11_yY, p11_yU, p11_yV : unsigned(7 downto 0) := (others => '0');
    signal p11_al, p12_al : unsigned(4 downto 0) := (others => '0');
    signal p12_xY, p12_xU, p12_xV, p13_xY, p13_xU, p13_xV : unsigned(7 downto 0) := (others => '0');
    signal p12_dY, p12_dU, p12_dV : signed(8 downto 0) := (others => '0');
    signal p13_aY, p13_aU, p13_aV, p13_bY, p13_bU, p13_bV : signed(13 downto 0) := (others => '0');
    signal p14_Y, p14_U, p14_V : unsigned(7 downto 0) := (others => '0');
    signal s_yc  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uc, s_vc : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p_roll : std_logic_vector(14 downto 6) := (others => '0');

    -- output conditioning
    signal s_tap  : std_logic_vector(29 downto 0) := (others => '0');
    signal s_bu, s_bv, s_bud, s_bvd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    type t_yd is array (1 to 6) of unsigned(9 downto 0);
    signal s_yd  : t_yd := (others => to_unsigned(64, 10));
    signal s_yo  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uo, s_vo : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel

begin

    ---------------------------------------------------------------------------
    -- Block RAMs (collision-free where it matters: the tables are written only
    -- in the vertical blank, the camera store and the box ring read away from
    -- the write) and ROMs
    ---------------------------------------------------------------------------
    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    p_bx : process(clk)
    begin
        if rising_edge(clk) then
            s_bx_q <= bx(to_integer(s_bra));
            bx(to_integer(s_bwa)) <= "00" & std_logic_vector(kp_yo) & std_logic_vector(kp_uo) & std_logic_vector(kp_vo);
        end if;
    end process p_bx;

    p_xt : process(clk)
    begin
        if rising_edge(clk) then
            r_xt_q <= xt(to_integer(r_xt_a));
            if s_xt_we = '1' then xt(to_integer(s_xt_wa)) <= s_xt_wd; end if;
        end if;
    end process p_xt;

    p_gt : process(clk)
    begin
        if rising_edge(clk) then
            r_gt_q <= gt(to_integer(r_gt_a));
            if s_gt_we = '1' then gt(to_integer(s_gt_wa)) <= s_gt_wd; end if;
        end if;
    end process p_gt;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q  <= unsigned(C_CR_EXP2(to_integer(r_ex_a)));
            r_pk_q  <= unsigned(C_CR_PK(to_integer(r_pk_a)));
            r_sq_q  <= unsigned(C_CR_SQ(to_integer(r_sq_a)));
            r_dia_q <= C_CR_DIA(to_integer(r_dia_a));
            r_stc_q <= C_CR_STC(to_integer(r_stc_a));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer: shared glide, then 56 serial
    -- products (32-clock slots: operands latched at phase 31, 16 steps in the
    -- next slot, result stored at its phase 20 through one shared negation,
    -- small preparation steps at phases 22..30).  Slots 0..11 feed the table
    -- generator (started at 448); the LFO bank (32..55) runs last and serves the
    -- next field.
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_ph  : unsigned(4 downto 0);
        variable v_sl  : unsigned(6 downto 0);
        variable v_p   : unsigned(35 downto 0);
        variable v_s   : unsigned(36 downto 0);
        variable v_hi  : unsigned(20 downto 0);
        variable v_gn  : unsigned(12 downto 0);
        variable v_e   : signed(12 downto 0);
        variable v_bb  : signed(12 downto 0);
        variable v_t   : signed(12 downto 0);
        variable v_r   : signed(11 downto 0);
        variable v_f   : signed(8 downto 0);
        variable v_ab  : signed(10 downto 0);
        variable v_m8  : unsigned(7 downto 0);
        variable v_rb  : unsigned(10 downto 0);
        variable v_kr  : std_logic_vector(9 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);

            -- vblank zone: no avid for 1024 clocks
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;
            if s_zone = '0' then
                s_zc <= (others => '0');
            elsif s_zc /= 4095 then
                s_zc <= s_zc + 1;
            end if;

            -- width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            -- K5 x 10 (step = the top 4 bits), registered every clock, read at the field start; the Night and
            -- shared-step flags follow the step one clock later (in the blank), so no field reads a stale one
            s_k5p <= shift_left(resize(unsigned(registers_in(4)), 14), 3) + shift_left(resize(unsigned(registers_in(4)), 14), 1);
            if s_pali = 1 then s_night <= '1'; else s_night <= '0'; end if;
            if s_pali >= 2 then s_kpon <= '1'; else s_kpon <= '0'; end if;
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_ncell <= s_wmax(10 downto 3) - 1;
                s_petal <= registers_in(6)(0);
                s_comb  <= registers_in(6)(1);
                s_win   <= registers_in(6)(2);
                s_src   <= registers_in(6)(4);
                -- K5 Palette: ten steps (step = knob x 10 / 1024); a new step is taken only an eighth of a step
                -- (13 counts) inside it, the two ends excepted.  The label index the firmware loads at start
                -- (0 = Photo) reads as step 0.
                if s_k5p(13 downto 10) /= s_pali
                   and (s_k5p(9 downto 7) /= "000" or s_k5p(13 downto 10) = 0)
                   and (s_k5p(9 downto 7) /= "111" or s_k5p(13 downto 10) = 9) then
                    s_pali <= s_k5p(13 downto 10);
                end if;
                s_xs    <= s_xsr;
                case to_integer(s_xsr) is
                    when 4      => s_x0 <= to_unsigned(480, 9);
                    when others => s_x0 <= (others => '0');
                end case;
            end if;

            -- knob hold: a knob moves on once it is 2 counts away (ADC jitter); no easing.  One comparator:
            -- zone clocks 1..4 rotate the four held values through it (K1, K2, skirt, P12; home after four).
            -- The skirt (v0.3.0: the S10 switch, was the K4 knob) is the old knob's 512 (Bell) or 1000 (Fingers),
            -- taken whole (an instant flip)
            if s_zone = '1' and s_zc(11 downto 3) = 0 and s_zc(2 downto 0) /= "000" and f_ule(s_zc(2 downto 0), 4) then
                case s_zc(1 downto 0) is
                    when "01"   => v_kr := registers_in(0);
                    when "10"   => v_kr := registers_in(1);
                    when "11"   =>
                        if registers_in(6)(3) = '1' then v_kr := std_logic_vector(to_unsigned(1000, 10));
                        else v_kr := std_logic_vector(to_unsigned(512, 10)); end if;
                    when others => v_kr := registers_in(7);
                end case;
                s_g1 <= s_g2; s_g2 <= s_g4; s_g4 <= s_gp; s_gp <= f_hold(s_g1, v_kr);
            end if;

            v_ph := s_zc(4 downto 0);
            v_sl := s_zc(11 downto 5);

            -- slot j: z_sel = j from phase 31 of slot j + 1 (operands latched then), product in slot j + 2
            z_pre <= '0';
            if s_zone = '1' and v_ph = 30 and f_uge(v_sl, 1) and f_ule(v_sl, 45) then
                z_sel <= resize(v_sl - 1, 6); z_pre <= '1';
            end if;
            z_ld <= z_pre;
            if z_pre = '1' then
                z_neg <= '0';
                case to_integer(z_sel) is
                    when 0 =>                                             -- eG = q (410 | 217) >> 9
                        z_fa <= resize(z_qa, 20);
                        if z_q(10) = '1' then z_fb <= to_unsigned(410, 16); else z_fb <= to_unsigned(217, 16); end if;
                        z_neg <= z_q(10);
                    when 6 =>                                             -- beta term: |q1| (77 | 90) >> 9
                        z_fa <= resize(z_q1a, 20);
                        if z_q1(10) = '1' then z_fb <= to_unsigned(77, 16); else z_fb <= to_unsigned(90, 16); end if;
                    when 10 =>                                            -- eD: q2^2 >> 7 | -q2 169 >> 8
                        z_fa <= resize(z_q2a, 20);
                        if z_q2(10) = '1' then z_fb <= resize(z_q2a, 16); else z_fb <= to_unsigned(169, 16); end if;
                        z_neg <= not z_q2(10);
                    when 15 => z_fa <= resize(unsigned(registers_in(2)), 20); z_fb <= resize(unsigned(registers_in(2)), 16);
                    when 16 => z_fa <= c_k3sq; z_fb <= to_unsigned(203, 16);
                    when 17 => z_fa <= resize(unsigned(registers_in(5)), 20); z_fb <= "000001" & unsigned(registers_in(5));   -- K6 (K6 + 1024)
                    when 18 => z_fa <= s_sum(25 downto 6); z_fb <= f_rc(s_tid);
                    -- LFO i (slots 21 + 3i ..): phase = fc * inc; parabola; depth x K4 Motion (x 8; v0.3.0: was K5)
                    when 21 => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(27, 16);
                    when 24 => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(38, 16);
                    when 27 => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(44, 16);
                    when 33 => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(65, 16);
                    when 36 => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(79, 16);
                    when 39 => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(99, 16);
                    when 42 => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(106, 16);
                    when 22 | 25 | 28 | 34 | 37 | 40 | 43 =>
                        z_fa <= resize(z_ph(14 downto 0), 20);
                        z_fb <= to_unsigned(32768, 16) - resize(z_ph(14 downto 0), 16);
                    when 23 | 26 | 29 | 35 | 38 | 41 | 44 =>
                        z_fa <= resize(z_y, 20); z_fb <= resize(unsigned(registers_in(3)) & "000", 16);
                        z_neg <= z_ph(15);
                    when others =>                                        -- 1..5, 7..9, 11..14: K 2^(e / 256)
                        z_fa <= z_ks; z_fb <= r_ex_q;
                end case;
            end if;
            if z_ld = '1' then
                f_acc <= (others => '0');
                f_a <= z_fa; f_b <= z_fb;
            elsif f_uge(v_ph, 1) and f_ule(v_ph, 16) then
                if f_b(0) = '1' then v_hi := ('0' & f_acc(35 downto 16)) + ('0' & f_a);
                else v_hi := '0' & f_acc(35 downto 16); end if;
                f_acc <= v_hi & f_acc(15 downto 1);
                f_b <= '0' & f_b(15 downto 1);
            end if;


            g_go <= '0';
            if s_zone = '1' then
                -- fixed steps before slot 0's operands (s_zc 63): mode values, knob + LFO clamps, q values
                case to_integer(s_zc) is
                    when 20 =>                                            -- mode values (x0 + 8 xs, 1890 - that)
                        case to_integer(s_xs) is
                            when 4      => c_xb0 <= to_unsigned(512, 12);
                            when 3      => c_xb0 <= to_unsigned(24, 12);
                            when others => c_xb0 <= to_unsigned(16, 12);
                        end case;
                        c_rimw <= to_unsigned(7, 5) + resize(s_ys(11 downto 8), 5);
                    when 36 =>
                        z_ep <= f_clamp10(signed(resize(s_gp, 12)) + resize(shift_right(c_o(0), 1), 12));
                        z_e4 <= f_clamp10(signed(resize(s_g4, 12)) - resize(c_o(2), 12));
                        z_e1 <= f_clamp10(signed(resize(s_g1, 12)) + resize(c_o(4), 12));
                        z_e2 <= f_clamp10(signed(resize(s_g2, 12)) + resize(c_o(5), 12));
                    when 37 =>
                        z_q  <= signed(resize(z_ep, 11)) - to_signed(512, 11);
                        z_q4 <= signed(resize(z_e4, 11)) - to_signed(512, 11);
                        z_q1 <= signed(resize(z_e1, 11)) - to_signed(512, 11);
                        z_q2 <= signed(resize(z_e2, 11)) - to_signed(512, 11);
                    when 38 =>                                            -- ones'-complement magnitudes, -er = q1 / 4 - q1
                        if z_q(10) = '1'  then z_qa  <= unsigned(not z_q(9 downto 0));  else z_qa  <= unsigned(z_q(9 downto 0));  end if;
                        if z_q1(10) = '1' then z_q1a <= unsigned(not z_q1(9 downto 0)); else z_q1a <= unsigned(z_q1(9 downto 0)); end if;
                        if z_q2(10) = '1' then z_q2a <= unsigned(not z_q2(9 downto 0)); else z_q2a <= unsigned(z_q2(9 downto 0)); end if;
                        z_er <= shift_right(z_q1, 2) - z_q1;
                    when 40 =>                                            -- LFO-driven field values
                        c_fho  <= unsigned(c_o(1)(8 downto 3));
                        c_gdx  <= resize(shift_right(c_o(1), 2), 7);
                        c_dhu  <= resize(-shift_right(c_o(5), 3), 7);
                        c_trv  <= c_o(6);
                        v_f    := to_signed(236, 9) - shift_right(c_o(1), 4);
                        c_flk  <= unsigned(v_f(7 downto 0));
                        c_seam <= to_signed(730, 12) + resize(shift_right(c_o(1), 1), 12);      -- seam - 60
                    when 42 =>                                            -- roll bar line 17 o7 / 4, into -8 .. 1083
                        if z_rbr(11) = '1' then c_rb <= z_rbr + to_signed(1080, 12); else c_rb <= z_rbr; end if;
                    when 41 =>                                            -- ground hue turns with LFO 1
                        -- 17 |o7| / 4 on the ones'-complement magnitude, sign restored by inversion
                        if c_o(7)(8) = '1' then v_m8 := unsigned(not c_o(7)(7 downto 0)); else v_m8 := unsigned(c_o(7)(7 downto 0)); end if;
                        v_rb := shift_left(resize(v_m8, 11), 2) + resize(shift_right(v_m8, 2), 11);
                        if c_o(7)(8) = '1' then z_rbr <= signed(not resize(v_rb, 12)); else z_rbr <= signed(resize(v_rb, 12)); end if;
                        if s_night = '1' then v_r := signed(resize(unsigned(C_CR_GND_N(15 downto 8)), 12));
                        else v_r := signed(resize(unsigned(C_CR_GND_P(15 downto 8)), 12)); end if;
                        v_r := v_r + resize(shift_right(c_o(1), 4), 12);
                        if v_r(11) = '1' then c_gU <= (others => '0');
                        elsif v_r(10 downto 8) /= "000" then c_gU <= (others => '1');
                        else c_gU <= unsigned(v_r(7 downto 0)); end if;
                        if s_night = '1' then v_r := signed(resize(unsigned(C_CR_GND_N(23 downto 16)), 12));
                        else v_r := signed(resize(unsigned(C_CR_GND_P(23 downto 16)), 12)); end if;
                        v_r := v_r + resize(shift_right(c_o(1), 4), 12);
                        if v_r(11) = '1' then c_gV <= (others => '0');
                        elsif v_r(10 downto 8) /= "000" then c_gV <= (others => '1');
                        else c_gV <= unsigned(v_r(7 downto 0)); end if;
                        if s_night = '1' then c_gY <= unsigned(C_CR_GND_N(7 downto 0));
                        else c_gY <= unsigned(C_CR_GND_P(7 downto 0)); end if;
                    when 448 =>
                        g_go <= '1';
                    when 1860 =>
                        s_fc <= s_fc + 1;
                    when others => null;
                end case;

                if f_uge(v_sl, 2) and f_ule(v_sl, 46) then
                    -- results (phase 20 of the slot after the operands), through the shared negation
                    if v_ph = 20 then
                        v_p := f_acc;
                        v_s := z_vs;
                        case to_integer(z_sel) is
                            when 0  => c_eG  <= signed(v_s(19 downto 9));
                            when 1  => c_Gs  <= v_p(28 downto 15);
                            when 2  => c_IH  <= v_p(28 downto 15);
                            when 3  => c_C83 <= v_p(25 downto 17);
                            when 5  => c_C505 <= v_p(28 downto 17);
                            when 6  =>
                                if z_q1(10) = '1' then c_beta <= to_signed(51, 9) + signed(resize(v_p(16 downto 9), 9));
                                else c_beta <= to_signed(51, 9) - signed(resize(v_p(16 downto 9), 9)); end if;
                            when 7  => c_RS  <= v_p(33 downto 16);
                            when 8  => c_FS  <= v_p(34 downto 18);
                            when 9  => c_KA  <= v_p(29 downto 17);
                            when 10 =>
                                if z_q2(10) = '1' then c_eD <= signed(v_s(19 downto 7));
                                else c_eD <= signed(v_s(20 downto 8)); end if;
                            when 11 => c_KD  <= v_p(34 downto 16);
                            when 15 => c_k3sq <= v_p(19 downto 0);
                            when 16 => c_Wf  <= v_p(27 downto 18);
                            when 17 => c_k6  <= v_p(20 downto 15);                -- (K6^2 + 1024 K6) >> 15
                            when 18 =>
                                if v_p(35 downto 32) /= "0000" then c_mean <= (others => '1');
                                else c_mean <= v_p(31 downto 24); end if;
                            when 21 | 24 | 27 | 33 | 36 | 39 | 42 => z_ph <= v_p(15 downto 0);
                            when 22 | 25 | 28 | 34 | 37 | 40 | 43 =>
                                if v_p(35 downto 28) /= "00000000" then z_y <= to_unsigned(32767, 16);
                                else z_y <= v_p(28 downto 13); end if;
                            when 23 => c_o(0) <= signed(v_s(28 downto 20));
                            when 26 => c_o(1) <= signed(v_s(28 downto 20));
                            when 29 => c_o(2) <= signed(v_s(28 downto 20));
                            when 35 => c_o(4) <= signed(v_s(28 downto 20));
                            when 38 => c_o(5) <= signed(v_s(28 downto 20));
                            when 41 => c_o(6) <= signed(v_s(28 downto 20));
                            when others => c_o(7) <= signed(v_s(28 downto 20));
                        end case;
                    end if;

                    -- preparation steps (phases 22..25 of slot z_sel's result slot)
                    case to_integer(z_sel) is
                        when 0 =>                                         -- exponents from eG
                            case to_integer(v_ph) is
                                when 22 => c_eH <= resize(c_eG, 12) - resize(shift_right(c_eG, 2), 12) + resize(shift_right(c_o(2), 2), 12);
                                when 24 =>
                                    z_mh <= -resize(c_eH, 13);
                                    c_Wn <= to_unsigned(677, 11) + resize(unsigned(c_eG(10 downto 1)), 11);
                                when 25 => z_e7 <= z_mh - resize(z_q4, 13);
                                when others => null;
                            end case;
                        when 16 =>
                            if v_ph = 22 then
                                if f_ult(c_Wf, 203) then c_Wfv <= c_Wf; else c_Wfv <= to_unsigned(203, 10); end if;
                                if f_ugt(c_Wf, 185) then c_Wfu <= c_Wf - 185;
                                else c_Wfu <= (others => '0'); end if;
                            end if;
                        when others => null;
                    end case;

                    -- exponent ROM read for slot z_sel + 1 (phase 21) and its operand K, then shifted left
                    -- one bit a clock (phases 22..30) (e >> 8) + bb times
                    if v_ph = 21 then
                        v_e := c_eD; v_bb := to_signed(2, 13); z_ks <= to_unsigned(630, 20);    -- 11 KD
                        case to_integer(z_sel) is
                            when 0  => v_e := resize(c_eG, 13); z_ks <= to_unsigned(1024, 20);     -- 1 Gs
                            when 1  => v_e := z_mh; z_ks <= to_unsigned(1024, 20);                 -- 2 IH
                            when 2  => v_e := z_mh; z_ks <= to_unsigned(83, 20);                   -- 3 C83
                            when 4  => v_e := z_mh; z_ks <= to_unsigned(505, 20);                  -- 5 C505
                            when 6  => v_e := z_e7; z_ks <= to_unsigned(5509, 20); v_bb := to_signed(3, 13);
                            when 7  => v_e := z_e7; z_ks <= to_unsigned(7135, 20); v_bb := to_signed(3, 13);
                            when 8  => v_e := resize(z_er, 13); z_ks <= to_unsigned(1533, 20);    -- 9 KA (z_er = -er)
                            when others => null;
                        end case;
                        r_ex_a <= unsigned(v_e(7 downto 0));
                        v_t := shift_right(v_e, 8) + v_bb;
                        z_sa <= unsigned(v_t(3 downto 0));
                    elsif f_uge(v_ph, 22) and f_ule(v_ph, 30) and z_sa /= 0 then
                        z_ks <= shift_left(z_ks, 1); z_sa <= z_sa - 1;
                    end if;
                end if;
            end if;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n; s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1); s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;
    z_vs <= not resize(f_acc, 37) when z_neg = '1' else resize(f_acc, 37);     -- ones'-complement: -P - 1

    ---------------------------------------------------------------------------
    -- Table generator (vblank, from zone clock 448): 1026 entries x 4 clocks,
    -- entry i = a = |x| in virtual px.
    -- Profile XT(i): u = i G; segment n (dome, then fins / petals of fixed
    -- curvature, each 0.9 as long and 0.81 as tall); h = H(n) - PK(w), w = the
    -- scaled distance from the segment's centre; capped at 475, rise
    -- slew-limited to 9 lines per entry, windowed at Wn = 677 + G / 2; written
    -- one entry behind.  The height scale is in the line threshold.
    -- Window sink (Fin): the last walk latched the segment holding entry
    -- Wn - 1 and its height there less the floor (-48); this walk lowers that
    -- segment by it (when positive) and the segments past it whole (1023, a
    -- one-field state after the window moves on).  eG < 0: no sink.
    -- GT(i): star curve at u = i 2 KA: sq + beta (u / 4 - sq) >> 7 (radix-4
    -- serial multiplier), with the diamond x term min(255, (i 2 KD) >> 12) in
    -- the high byte, written two entries behind.
    ---------------------------------------------------------------------------
    p_gen : process(clk)
        variable v_ui  : unsigned(11 downto 0);
        variable v_t   : signed(12 downto 0);
        variable v_w   : unsigned(12 downto 0);
        variable v_ta  : unsigned(12 downto 0);
        variable v_p9  : signed(12 downto 0);
        variable v_df  : signed(9 downto 0);
        variable v_dm  : signed(9 downto 0);
        variable v_pp  : unsigned(9 downto 0);
        variable v_gt  : signed(10 downto 0);
        variable v_b   : signed(9 downto 0);
        variable v_ua  : unsigned(9 downto 0);
        variable v_dx  : unsigned(7 downto 0);
        variable v_n4  : unsigned(3 downto 0);
        variable v_dl  : unsigned(9 downto 0);
        variable v_d13 : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            s_xt_we <= '0'; s_gt_we <= '0'; g_done <= '0';
            g_b3 <= resize(g_b1, 10) + shift_left(resize(g_b1, 10), 1);
            case g_mq(7 downto 6) is
                when "00"   => v_pp := (others => '0');
                when "01"   => v_pp := resize(g_b1, 10);
                when "10"   => v_pp := shift_left(resize(g_b1, 10), 1);
                when others => v_pp := g_b3;
            end case;
            v_ui := g_u(23 downto 12);
            v_ta := resize(g_ta, 13);
            if g_go = '1' then
                g_run <= '1'; g_i <= (others => '0'); g_ph <= (others => '0');
                g_u <= (others => '0'); g_n <= (others => '0'); g_ua <= (others => '0'); g_dk <= (others => '0');
                g_prev <= (others => '0');
                if c_eG(10) = '1' then g_np <= "111"; g_dl <= (others => '0'); end if;     -- no sink
                v_b := abs(resize(c_beta, 10));
                g_b1 <= unsigned(v_b(7 downto 0));
            elsif g_run = '1' then
                g_ph <= g_ph + 1;
                case to_integer(g_ph) is
                    when 0 =>
                        if g_n /= 7 and v_ui >= f_seg_s(g_n) then g_n <= g_n + 1; end if;
                        v_n4 := s_petal & g_nw;
                        g_hv <= signed(resize(f_seg_h(v_n4), 13)) - signed(resize(r_pk_q, 13));     -- entry i - 1
                        if g_ua(22) = '1' then v_ua := (others => '1'); else v_ua := g_ua(21 downto 12); end if;
                        r_sq_a <= v_ua; g_uai <= v_ua;
                        -- multiplier: entry i - 2's product is complete; first step of entry i - 1's
                        g_res <= g_acc; g_rsg <= g_msg; g_sqr <= g_msq;
                        g_msg <= g_sg; g_msq <= g_sq;
                        g_acc <= resize(v_pp, 16);
                        g_mq  <= shift_left(g_mq, 2);
                    when 1 =>
                        v_n4 := s_petal & g_n;
                        v_t := signed('0' & v_ui) - signed('0' & f_seg_c(v_n4));
                        if v_t(12) = '1' then g_ta <= unsigned(not v_t(11 downto 0)); else g_ta <= unsigned(v_t(11 downto 0)); end if;
                        -- window sink: the segment the window cuts is lowered so its height at the window is the
                        -- floor (an entering point rises from the axis as its own rounded top); segments past it
                        -- (one field after the window moved on) sit at the floor
                        if s_petal = '1' or g_nw < g_np or g_dl(10) = '1' then v_dl := (others => '0');
                        elsif g_nw = g_np then v_dl := unsigned(g_dl(9 downto 0)); else v_dl := (others => '1'); end if;
                        if f_sgt(g_hv, C_CR_CAP) and s_petal = '0' then g_hc <= to_signed(C_CR_CAP, 12);
                        else g_hc <= g_hv(11 downto 0) - signed(resize(v_dl, 12)); end if;
                        if c_eG(10) = '0' and g_i = c_Wn then
                            g_np <= g_nw;
                            v_d13 := g_hv - to_signed(C_SK_FF, 13); g_dl <= v_d13(10 downto 0);
                        end if;
                        if (c_eG(10) = '0' and g_i <= c_Wn) or (c_eG(10) = '1' and f_ule(g_nw, 1)) then g_win <= '1';
                        else g_win <= '0'; end if;
                        g_acc <= shift_left(g_acc, 2) + resize(v_pp, 16);
                        g_mq  <= shift_left(g_mq, 2);
                        if g_rsg = '1' then g_ng <= -signed(resize(g_res(15 downto 7), 17));
                        else g_ng <= signed(resize(g_res(15 downto 7), 17)); end if;
                    when 2 =>
                        -- drop-table address: Fin: dome |t| x 0.75, fin x 1; Petal: every segment x 1.5
                        if s_petal = '1' then v_w := v_ta + shift_right(v_ta, 1);
                        elsif g_n = 0 then v_w := v_ta - shift_right(v_ta, 2);
                        else v_w := v_ta; end if;
                        if f_ugt(v_w, 511) then r_pk_a <= (others => '1'); else r_pk_a <= v_w(8 downto 0); end if;
                        g_nw <= g_n;
                        -- entry i - 1: rise slew
                        v_p9 := resize(g_prev, 13) + to_signed(9, 13);
                        if g_i /= 1 and resize(g_hc, 13) > v_p9 then
                            g_h1 <= v_p9(11 downto 0); g_sl <= '1';
                        else
                            g_h1 <= g_hc; g_sl <= '0';
                        end if;
                        -- entry i - 2: star curve and diamond x term
                        g_sq <= r_sq_q;
                        g_acc <= shift_left(g_acc, 2) + resize(v_pp, 16);
                        g_mq  <= shift_left(g_mq, 2);
                        v_gt := signed(resize(g_sqr, 11)) + resize(g_ng, 11);
                        if g_dk(21 downto 20) /= "00" then v_dx := (others => '1'); else v_dx := g_dk(19 downto 12); end if;
                        s_gt_wd(15 downto 8) <= std_logic_vector(v_dx);
                        if v_gt(10) = '1' then s_gt_wd(7 downto 0) <= (others => '0');
                        elsif v_gt(9 downto 8) /= "00" then s_gt_wd(7 downto 0) <= (others => '1');
                        else s_gt_wd(7 downto 0) <= std_logic_vector(v_gt(7 downto 0)); end if;
                        if f_uge(g_i, 2) then s_gt_we <= '1'; end if;
                        s_gt_wa <= g_i(9 downto 0) - 2;
                    when others =>
                        -- entry i - 1: profile write
                        if g_i /= 0 and f_ule(g_i, 1024) then s_xt_we <= '1'; end if;
                        s_xt_wa <= g_i(9 downto 0) - 1;
                        s_xt_wd <= "00" & g_win & g_sl & std_logic_vector(g_h1);
                        g_prev  <= g_h1;
                        if g_u(23) = '0' then g_u <= g_u + resize(c_Gs, 24); end if;
                        if g_ua(22) = '0' then g_ua <= g_ua + shift_left(resize(c_KA, 23), 1); end if;
                        if f_uge(g_i, 2) and g_dk(20) = '0' then g_dk <= g_dk + shift_left(resize(c_KD, 22), 1); end if;
                        g_acc <= shift_left(g_acc, 2) + resize(v_pp, 16);
                        -- entry i's |u / 4 - sq| for the multiplier (loaded after the last step's read)
                        v_df := signed(resize(g_uai(9 downto 2), 10)) - signed(resize(g_sq, 10));
                        if v_df(9) = '1' then g_mq <= unsigned(not v_df(7 downto 0)); else g_mq <= unsigned(v_df(7 downto 0)); end if;
                        g_sg <= v_df(9) xor c_beta(8);
                        g_i <= g_i + 1;
                        if g_i = 1025 then g_run <= '0'; g_done <= '1'; end if;
                end case;
            end if;
        end if;
    end process p_gen;

    ---------------------------------------------------------------------------
    -- Line sequencer: one clock after each line start (and once in the zone for
    -- line 0) the next line's values, on its own serial multiplier
    -- (A <= 10 bits, LSB first; B <= 20 bits)
    ---------------------------------------------------------------------------
    p_lseq : process(clk)
        variable v_hi : unsigned(20 downto 0);
        variable v_ng : signed(16 downto 0);
        variable v_gt : signed(10 downto 0);
        variable v_df : signed(9 downto 0);
        variable v_b9 : signed(9 downto 0);
        variable v_t17 : signed(16 downto 0);
        variable v_s  : signed(30 downto 0);
        variable v_bs : signed(11 downto 0);
        variable v_ab : signed(11 downto 0);
        variable v_t  : signed(15 downto 0);
        variable v_c  : signed(15 downto 0);
        variable v_dr : signed(12 downto 0);
        variable v_y  : unsigned(10 downto 0);
        variable v_iy : unsigned(15 downto 0);
        variable v_k  : signed(10 downto 0);
        variable v_c13 : signed(12 downto 0);
        variable v_f14 : signed(13 downto 0);
        variable v_c9 : unsigned(8 downto 0);
        variable v_u15 : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then
            q_done <= '0';
            if s_zone = '1' and s_zc = 30 then
                e_ny <= (others => '0');
            elsif g_start = '1' then
                e_ny <= e_ny + s_ys;
            end if;
            q_go <= g_start or g_done;
            if q_go = '1' then
                q_run <= '1'; q_k <= (others => '0'); q_ld <= '1';
                v_y := e_ny(18 downto 8);
                q_yl <= v_y;
                v_bs := signed(resize(v_y, 12)) - to_signed(536, 12);
                q_bs <= v_bs;
                v_ab := abs(v_bs);
                q_ab <= unsigned(v_ab(9 downto 0));
                q_bl <= not v_bs(11);
                v_bs := v_bs - to_signed(189, 12);
                q_fn <= v_bs(11);
                if v_bs(11) = '1' then q_fa <= unsigned(not v_bs(9 downto 0)); else q_fa <= unsigned(v_bs(9 downto 0)); end if;
            elsif q_run = '1' then
                if q_ld = '1' then
                    q_ld <= '0'; q_acc <= (others => '0'); q_n <= (others => '0'); q_neg <= '0';
                    case to_integer(q_k) is
                        when 0 => q_a <= q_ab;
                            if q_bl = '1' then q_b <= resize(c_RS, 20); else q_b <= resize(c_IH, 20); end if;
                        when 1 => q_a <= q_ab; q_b <= resize(c_FS, 20);
                        when 2 => q_a <= q_ab;           -- star y index: b IB / 2 KA
                            if q_bl = '1' then q_b <= to_unsigned(7782, 20); else q_b <= to_unsigned(5986, 20); end if;
                        when 3 => q_a <= q_ab; q_b <= to_unsigned(5292, 20);   -- diamond y index: b KH / 2 KD
                        when 4 => q_a <= q_fa; q_b <= to_unsigned(19418, 20);
                        when others =>
                            q_a <= q_mt;
                            if q_bl = '1' then q_b <= to_unsigned(64, 20); else q_b <= to_unsigned(43, 20); end if;
                    end case;
                elsif q_n /= 10 then
                    if q_a(0) = '1' then v_hi := ('0' & q_acc(29 downto 10)) + ('0' & q_b);
                    else v_hi := '0' & q_acc(29 downto 10); end if;
                    q_acc <= v_hi & q_acc(9 downto 1);
                    q_a <= '0' & q_a(9 downto 1);
                    q_n <= q_n + 1;
                else
                    if q_neg = '1' then v_s := -signed(resize(q_acc, 31));
                    else v_s := signed(resize(q_acc, 31)); end if;
                    case to_integer(q_k) is
                        when 0 =>                        -- (C83 | 0) + b RS' | b IH, in lines at height scale 1
                            if q_bl = '1' then v_c9 := c_C83; else v_c9 := (others => '0'); end if;
                            v_u15 := resize(q_acc(25 downto 12), 15) + resize(v_c9, 15);
                            if q_acc(29 downto 26) /= "0000" or v_u15(14 downto 11) /= "0000" then q_tr <= (others => '1');
                            else q_tr <= v_u15(10 downto 0); end if;
                        when 1 =>
                            v_t17 := signed(resize(c_C505, 17)) - signed(resize(q_acc(27 downto 12), 17));
                            if v_t17(16) = '1' and v_t17(15 downto 11) /= "11111" then q_tf <= to_signed(-2048, 13);
                            else q_tf <= v_t17(12 downto 0); end if;
                        when 2 =>
                            if q_acc(29 downto 22) /= "00000000" then nx_ub <= (others => '1');
                            else nx_ub <= q_acc(21 downto 12); end if;
                        when 3 =>
                            if q_acc(29 downto 22) /= "00000000" then nx_jd <= (others => '1');
                            else nx_jd <= q_acc(21 downto 12); end if;
                        when 4 =>
                            v_f14 := signed(q_acc(25 downto 12));
                            if q_fn = '1' then v_f14 := not v_f14; end if;
                            nx_fy <= resize(c_trv, 14) + v_f14;
                        when others =>
                            if q_bl = '1' then nx_thr <= to_unsigned(196, 8) - q_acc(15 downto 8);
                            else nx_thr <= to_unsigned(204, 8) - q_acc(15 downto 8); end if;
                    end case;
                    q_ld <= '1';
                    q_k <= q_k + 1;
                    if q_k = 5 then q_run <= '0'; q_done <= '1'; end if;
                end if;
                -- multiplier-free values (settle during the products)
                if q_bl = '1' then v_k := to_signed(400, 11); else v_k := to_signed(500, 11); end if;
                v_k := v_k - signed(resize(q_ab, 11));
                if v_k(10) = '1' then q_mt <= (others => '0'); else q_mt <= unsigned(v_k(9 downto 0)); end if;
                if q_k = 2 then                  -- the threshold (tr, tf done)
                    if q_bl = '1' and q_tf < signed(resize(q_tr, 13)) then nx_T <= q_tf(11 downto 0);
                    else nx_T <= signed(resize(q_tr, 12)); end if;
                end if;
                if q_k = 1 then
                    if s_comb = '1' then
                        nx_cw <= (others => '1');
                    else
                        v_c13 := signed(resize(q_yl, 13)) - resize(c_seam, 13);
                        if v_c13(12) = '1' then nx_cw <= (others => '0');
                        elsif v_c13(11 downto 7) /= "00000" then nx_cw <= (others => '1');
                        else nx_cw <= unsigned(v_c13(6 downto 0)) & '0'; end if;
                    end if;
                    v_dr := signed(resize(q_yl, 13)) - resize(c_rb, 13);
                    if v_dr(12) = '1' then v_dr := v_dr + to_signed(1080, 13); end if;
                    if f_slt(v_dr, 20) then nx_roll <= '1'; else nx_roll <= '0'; end if;
                    if f_slt(v_dr, 18) then nx_glr <= '1'; else nx_glr <= '0'; end if;
                end if;
                if q_k = 3 then
                    if f_slt(q_bs, -16) then nx_wdn <= "00";
                    elsif q_bs(11) = '1' then nx_wdn <= "01";
                    elsif f_slt(q_bs, 16) then nx_wdn <= "10";
                    else nx_wdn <= "11"; end if;
                    nx_v3 <= resize(shift_right(resize(q_ab, 12) + shift_left(resize(q_ab, 12), 1), 3), 9);
                    nx_bl <= q_bl;
                end if;
                if q_k = 4 then                  -- grain lattice rows
                    v_iy := resize(q_yl(10 downto 3), 16);
                    nx_hc0 <= shift_left(v_iy, 7) xor C_SEED;
                    nx_hc1 <= shift_left(v_iy + 1, 7) xor C_SEED;
                    nx_ty  <= q_yl(2 downto 1);
                end if;
            end if;

            -- after the line's pixels (generated avid fall), or line 0's values in the zone:
            -- s_lrd(5) starts the next line's grain columns
            s_gav_q <= g_avid;
            s_lrd <= s_lrd(4 downto 0) & ((s_gav_q and not g_avid) or (q_done and s_zone));
            if s_lrd(4) = '1' then nx_gy <= unsigned(r_gt_q(7 downto 0)); end if;      -- GX(jb)
            if s_lrd(5) = '1' then nx_dy <= unsigned(r_gt_q(15 downto 8)); end if;     -- DX(jd)

            -- the line's values switch at its start
            if g_start = '1' then
                l_T <= nx_T; l_dy <= nx_dy; l_thr <= nx_thr; l_cw <= nx_cw; l_gy <= nx_gy;
                l_fy <= nx_fy; l_wdn <= nx_wdn; l_v3 <= nx_v3; l_bl <= nx_bl;
                l_roll <= nx_roll; l_glr <= nx_glr;
                l_hc0 <= nx_hc0; l_hc1 <= nx_hc1; l_ty <= nx_ty;
            end if;
        end if;
    end process p_lseq;

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start 3/4 clocks after the source's avid
    -- rise, field-latched width)
    ---------------------------------------------------------------------------
    p_gavid : process(clk)
    begin
        if rising_edge(clk) then
            g_hsq <= data_in.hsync_n;
            g_hsr <= g_hsq and not data_in.hsync_n;
            g_avq <= data_in.avid;
            g_avr <= data_in.avid and not g_avq;

            if g_hsr = '1' then
                g_hp  <= '0';
                g_arm <= '1';
            else
                g_hp <= not g_hp;
            end if;
            g_rsr <= g_rsr(1 downto 0) & '0';
            if g_avr = '1' and g_arm = '1' then
                g_arm    <= '0';
                g_rsr(0) <= '1';
                g_sel    <= g_hp xor g_par;
                if g_hp = '1' then
                    if g_pc /= 15 then g_pc <= g_pc + 1; end if;
                else
                    if g_pc /= 0 then g_pc <= g_pc - 1; end if;
                end if;
            end if;
            if g_pc = 15 then g_par <= '1';
            elsif g_pc = 0 then g_par <= '0'; end if;

            if g_start = '1' then
                g_avid <= '1';
                g_cnt  <= to_unsigned(1, 12);
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_w or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
            g_xl1 <= g_xld;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';
    -- two clocks before g_start (sel = 0: the avid-rise clock itself, with the sel about to be latched)
    g_xld <= '1' when (g_avr = '1' and g_arm = '1' and (g_hp xor g_par) = '0') or (g_rsr(0) = '1' and g_sel = '1') else '0';

    ---------------------------------------------------------------------------
    -- Source side (steeple): oscillator lattice or camera luma ((Y >> 2) - 16),
    -- 8-pixel cell sums times the camera gain (K6 + K6^2) / 2 / 64, one vertical
    -- one-pole state per cell (1/16 per line; the state rises at most ys / 4 per
    -- line, so the push never folds the crown above the axis), loaded on
    -- a field's first line.  The pixel side reads the line above's states five
    -- cells ahead (held at the last cell; the update's read slot holds the sample
    -- before), two horizontal one-poles 1/16; dm = lm - 2 mean (half-luma units,
    -- AC-coupled to the last field's mean) gives the warp target (+-3 k6 h), the
    -- crown push (+-1.5 k6 lines) and the S9 contour bit.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l  : unsigned(7 downto 0);
        variable v_s  : unsigned(7 downto 0);
        variable v_d  : signed(17 downto 0);
        variable v_e  : signed(17 downto 0);
        variable v_ah : unsigned(8 downto 0);
        variable v_c  : signed(13 downto 0);
        variable v_o  : unsigned(10 downto 0);
        variable v_mh : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' then
                s_ox <= s_ox + resize(s_xs, 12);
            elsif s_avq = '1' then
                s_ox <= resize(s_ot & '0', 12);
                s_oy <= s_oy + resize(s_ys, 18);
            end if;
            if s_zone = '1' then s_oy <= resize(s_ot & x"00", 18); end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(9 downto 2)), 8) + resize(f_tri7(s_oy(16 downto 9)), 8);
            s_osum <= v_s - shift_right(v_s, 3);

            -- 1: sample
            if s_src = '1' then
                s_lin <= s_osum;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if f_ugt(v_l, 16) then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav   <= data_in.avid;
            s_lc    <= s_wcol(2 downto 0);
            s_lcell <= s_wcol(10 downto 3);
            if data_in.avid = '1' then
                s_wcol  <= s_wcol + 1;
                if s_wcol(2 downto 0) = 6 then                      -- the update's read: the next cell
                    s_lb_ra <= s_wcol(10 downto 3) + 1; s_pv(0) <= '0';
                else                                                -- the pixel side's: five cells ahead
                    v_ah := resize(s_wcol(10 downto 3), 9) + 5;
                    if v_ah > resize(s_ncell, 9) then s_lb_ra <= s_ncell; else s_lb_ra <= v_ah(7 downto 0); end if;
                    s_pv(0) <= '1';
                end if;
            else
                s_wcol  <= (others => '0');
                s_lb_ra <= (others => '0'); s_pv(0) <= '1';
            end if;
            s_pv(1) <= s_pv(0);
            if s_zone = '1' then s_first <= '1';
            elsif s_avq = '1' and data_in.avid = '0' then s_first <= '0'; end if;
            -- 2: sum eight; at the eighth, take the cell's state (read at the 7th) for the update
            s_f1 <= '0';
            if s_lav = '0' then
                s_curm <= unsigned(s_lb_q);
            else
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8  <= s_acc + s_lin;
                    s_oldm  <= s_curm;
                    s_curm  <= unsigned(s_lb_q);
                    s_fcell <= s_lcell;
                    s_ffirst <= s_first;
                    s_f1    <= '1';
                end if;
            end if;
            -- 2b: the cell sum times the camera gain k6 / 64 (six serial steps)
            s_fs <= s_fs(5 downto 0) & s_f1;
            if s_f1 = '1' then
                s_mq <= s_sum8; s_mk <= c_k6; s_mac <= (others => '0');
            elsif s_fs(5 downto 0) /= "000000" then
                if s_mk(0) = '1' then v_mh := resize(s_mac(16 downto 6), 12) + resize(s_mq, 12);
                else v_mh := resize(s_mac(16 downto 6), 12); end if;
                s_mac <= v_mh & s_mac(5 downto 1);
                s_mk  <= '0' & s_mk(5 downto 1);
            end if;
            -- 3a: dv = (sum x 32 - state) / 16 (the state loads on a field's first line)
            if s_fs(6) = '1' then
                s_wcell <= s_fcell;
                if s_ffirst = '1' then
                    s_newm <= s_mac(16 downto 6) & "00000"; s_dv <= (others => '0');
                else
                    s_newm <= s_oldm;
                    v_d := signed(resize(s_mac(16 downto 6) & "00000", 18)) - signed(resize(s_oldm, 18));
                    s_dv <= v_d(17 downto 4);
                end if;
            end if;
            s_f2 <= s_fs(6);
            -- 3b: state += dv, the rise held to ys / 4 per line
            if s_f2 = '1' then
                v_c := s_dv;
                if v_c > signed(resize(s_ys(11 downto 2), 14)) then v_c := signed(resize(s_ys(11 downto 2), 14)); end if;
                s_newm <= s_newm + unsigned(resize(v_c, 16));
            end if;
            s_f3 <= s_f2;
            -- 4: write; field sum of the states
            s_lb_we <= s_f3;
            s_lb_wa <= s_wcell;
            s_lb_wd <= std_logic_vector(s_newm);
            if s_zone = '1' and s_zc = 1860 then
                s_sum <= (others => '0');
            elsif s_f3 = '1' then
                s_sum <= s_sum + s_newm(15 downto 8);
            end if;

            -- pixel side: the line above's states (read ahead), two poles across
            if s_pv(1) = '1' then s_lvm <= unsigned(s_lb_q); end if;
            v_e   := signed(resize(s_lvm, 18)) - signed(resize(s_hm1, 18));
            v_e   := signed(resize(s_hm1, 18)) + shift_right(v_e, 4);
            s_hm1 <= unsigned(v_e(15 downto 0));
            v_e   := signed(resize(s_hm1, 18)) - signed(resize(s_hm2, 18));
            v_e   := signed(resize(s_hm2, 18)) + shift_right(v_e, 4);
            s_hm2 <= unsigned(v_e(15 downto 0));
            s_dm  <= signed(resize(s_hm2(15 downto 7), 11)) - signed(resize(c_mean & '0', 11));
            -- the terms, ones'-complement clamps (|dm|' = dm xor sign; the clamp is m xor sign)
            v_o := f_oabs(s_dm);
            if v_o > resize(c_twm, 11) then
                if s_dm(10) = '1' then s_tw <= signed(not resize(c_twm, 10)); else s_tw <= signed(resize(c_twm, 10)); end if;
            else
                s_tw <= s_dm(9 downto 0);
            end if;
            if v_o > resize(c_twm(7 downto 1), 11) then      -- push clamp 3 k6 / 2 = k6 + k6 / 2
                if s_dm(10) = '1' then s_cp <= signed(not resize(c_twm(7 downto 1), 9)); else s_cp <= signed(resize(c_twm(7 downto 1), 9)); end if;
            else
                s_cp <= s_dm(8 downto 0);
            end if;
            s_cb <= v_o(3) and v_o(4);
            c_twm <= resize(c_k6, 8) + shift_left(resize(c_k6, 8), 1);
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Warp tracker: q follows the target by at most one pixel step (xs h) a
    -- pixel, from 0 at the line's first pixel; the fold coordinate is
    -- a' = (|x - xc| + q) / 2, so the drawing pinches but never folds
    ---------------------------------------------------------------------------
    p_trk : process(clk)
        variable v_e : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            t_rst <= g_xl1;
            v_e := resize(s_tw, 11) - resize(tq, 11);
            if t_rst = '1' then
                tq <= (others => '0');
            elsif (s_xs(2) = '1' and f_sgt(v_e, 4)) or (s_xs = 3 and f_sgt(v_e, 3)) or (s_xs = 2 and f_sgt(v_e, 2)) then
                tq <= tq + signed(resize(s_xs, 10));
            elsif (s_xs(2) = '1' and f_slt(v_e, -4)) or (s_xs = 3 and f_slt(v_e, -3)) or (s_xs = 2 and f_slt(v_e, -2)) then
                tq <= tq - signed(resize(s_xs, 10));
            else
                tq <= s_tw;
            end if;
        end if;
    end process p_trk;

    ---------------------------------------------------------------------------
    -- Pixel path (pN = stage N; the beams are loaded one clock before the
    -- line's first pixel reaches stage 1 and run free)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_u   : unsigned(31 downto 0);
        variable v_a   : unsigned(11 downto 0);
        variable v_c   : signed(9 downto 0);
        variable v_m   : signed(11 downto 0);
        variable v_n   : unsigned(9 downto 0);
        variable v_t   : signed(11 downto 0);
        variable v_cls : unsigned(2 downto 0);
        variable v_al  : signed(12 downto 0);
        variable v_bw  : std_logic_vector(23 downto 0);
        variable v_y   : signed(9 downto 0);
        variable v_d   : signed(9 downto 0);
        variable v_cw  : unsigned(8 downto 0);
        variable v_o   : signed(14 downto 0);
        variable v_y10 : unsigned(9 downto 0);
        variable v_hue : unsigned(5 downto 0);
        variable v_sa  : unsigned(7 downto 0);
        variable v_bi  : unsigned(3 downto 0);
        variable v_w   : signed(11 downto 0);
        variable v_cp  : unsigned(5 downto 0);
        variable v_wq  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- beams
            if g_xl1 = '1' then
                b_x <= c_xb0;
            else
                b_x <= b_x + s_xs;
            end if;
            -- 1
            p1_dx <= signed(resize(b_x, 13)) - to_signed(1890, 13);
            p1_hg <= b_x + unsigned(resize(c_gdx, 12));
            v_cp := b_x(5 downto 0) + shift_left(b_x(5 downto 0), 1);       -- comb phase: 3 x mod 64
            p1_cp <= v_cp & "00";
            if f_uge(b_x, 2550) and f_ult(b_x, 2730) then p1_glc <= '1'; else p1_glc <= '0'; end if;
            -- 2: a' = (|x| (ones'-complement) + q) / 2, held to 0..1023; table addresses, |u|, |d|, grain lattice
            v_wq := signed(resize(f_oabs(p1_dx), 14)) + resize(tq, 14);
            if v_wq(13) = '1' then v_a := (others => '0');
            else v_a := unsigned(v_wq(12 downto 1)); end if;
            if f_ugt(v_a, 1023) then p2_a <= (others => '1'); r_xt_a <= (others => '1');
            else p2_a <= v_a(9 downto 0); r_xt_a <= v_a(9 downto 0); end if;
            -- the table port in the blank after a line: the next line's star (jb) and diamond (jd) y terms
            if s_lrd(2) = '1' then r_gt_a <= nx_ub;
            elsif s_lrd(3) = '1' then r_gt_a <= nx_jd;
            elsif f_ugt(v_a, 1023) then r_gt_a <= (others => '1');
            else r_gt_a <= v_a(9 downto 0); end if;
            p2_gix <= p1_hg(11 downto 5);
            p2_gtx <= p1_hg(4 downto 2);
            v_c := signed(resize(p1_cp, 10)) - to_signed(128, 10);
            v_c := abs(v_c);
            if f_slt(v_c, 32) then p2_cl <= '1'; else p2_cl <= '0'; end if;
            if f_sge(v_c, 48) then p2_cd <= '1'; else p2_cd <= '0'; end if;
            p2_glc <= p1_glc;
            -- 3: (tables read) fishbone x term parts; fine hash 2 (grain columns: see the engine below)
            p3_a <= p2_a;
            p3_fx1 <= shift_left(resize(p2_a, 15), 5) + shift_left(resize(p2_a, 15), 4);
            p3_fx2 <= shift_left(resize(p2_a, 13), 2) + resize(p2_a, 13);
            p3_gtx <= p2_gtx;
            p3_cl <= p2_cl; p3_cd <= p2_cd; p3_glc <= p2_glc;
            -- 4: table data; fishbone x term (53 a / 16); fine hash out; grain column difference
            p4_h <= signed(r_xt_q(11 downto 0)); p4_win <= r_xt_q(13); p4_sl <= r_xt_q(12);
            p4_gx <= unsigned(r_gt_q(7 downto 0));
            p4_fxc <= resize(shift_right(resize(p3_fx1, 16) + resize(p3_fx2, 16), 4), 12);
            p4_a <= p3_a; p4_dx <= unsigned(r_gt_q(15 downto 8)); p4_gtx <= p3_gtx;
            p4_ca <= p3_ca;
            p4_cd <= signed(resize(p3_cb, 9)) - signed(resize(p3_ca, 9));
            p4_cl <= p3_cl; p4_cd2 <= p3_cd; p4_glc <= p3_glc;
            -- 5: h + push, star sum, diamond sum, fishbone phase and V term, grain x lerp
            p5_hb <= resize(p4_h, 13) - resize(s_cp, 13);
            p5_s  <= resize(p4_gx, 9) + resize(l_gy, 9);
            p5_dd <= resize(p4_dx, 9) + resize(l_dy, 9);
            p5_ph <= signed(resize(p4_fxc, 15)) + resize(l_fy, 15);
            p5_v  <= resize(p4_a, 11) + resize(l_v3, 11);
            p5_a  <= p4_a; p5_win <= p4_win; p5_sl <= p4_sl;
            p5_ca <= p4_ca;
            v_m := (others => '0');
            if p4_gtx(0) = '1' then v_m := v_m + resize(p4_cd, 12); end if;
            if p4_gtx(1) = '1' then v_m := v_m + shift_left(resize(p4_cd, 12), 1); end if;
            if p4_gtx(2) = '1' then v_m := v_m + shift_left(resize(p4_cd, 12), 2); end if;
            p5_m <= v_m;
            p5_cl <= p4_cl; p5_cd <= p4_cd2; p5_glc <= p4_glc;
            -- 6: crown compare, 5 s, diamond ROM address, fishbone bar / hue parts / extents, Nc
            if p5_win = '1' and p5_hb > resize(l_T, 13) then p6_pink <= '1'; else p6_pink <= '0'; end if;
            p6_df <= resize(p5_hb, 14) - resize(l_T, 14);
            p6_sl <= p5_sl;
            p6_s5 <= resize(p5_s, 12) + shift_left(resize(p5_s, 12), 2);
            p6_dd <= p5_dd;
            if f_uge(unsigned(p5_ph(7 downto 0)), 56) and f_ult(unsigned(p5_ph(7 downto 0)), 200) then p6_bar <= '1'; else p6_bar <= '0'; end if;
            p6_h1 <= shift_left(unsigned(p5_ph(13 downto 8)), 5) + shift_left(unsigned(p5_ph(13 downto 8)), 2);
            p6_h2 <= shift_left(resize(p5_a(9 downto 5), 6), 4) + shift_left(resize(p5_a(9 downto 5), 6), 2)
                     + to_unsigned(32, 6) + c_fho;
            if p5_v < resize(c_Wfv, 11) then p6_fv <= '1'; else p6_fv <= '0'; end if;
            if p5_v < resize(c_Wf, 11) then p6_fw <= '1'; else p6_fw <= '0'; end if;
            if p5_a < c_Wfu then p6_fu <= '1'; else p6_fu <= '0'; end if;
            v_m := signed(resize(p5_ca, 12)) + shift_right(p5_m, 3);
            p6_nc <= unsigned(v_m(7 downto 0));
            p6_cl <= p5_cl; p6_cd <= p5_cd; p6_glc <= p5_glc;
            -- 7: rims, star alpha, star-colour ROM address, fish flag, N, grain threshold
            if p6_pink = '1' and p6_sl = '1' and f_slt(p6_df, 40) then p7_rl <= '1'; else p7_rl <= '0'; end if;
            if p6_pink = '1' and p6_sl = '0' and p6_df < signed(resize(c_rimw, 14)) and l_bl = '0' then p7_rd <= '1'; else p7_rd <= '0'; end if;
            p7_pink <= p6_pink;
            v_al := shift_right(to_signed(704, 13) - signed(resize(p6_s5, 13)), 3);
            if v_al(12) = '1' then p7_als <= (others => '0');
            elsif f_sgt(v_al, 16) then p7_als <= to_unsigned(16, 5);
            else p7_als <= unsigned(v_al(4 downto 0)); end if;
            v_hue := p6_h1 + p6_h2;
            if l_bl = '1' then
                if p6_bar = '1' and p6_fw = '1' then v_sa := s_night & "01" & v_hue(5 downto 1);
                else v_sa := s_night & "0000000"; end if;
                p7_fish <= p6_bar and p6_fv;
            else
                if p6_bar = '1' and p6_fu = '1' then v_sa := s_night & "10" & v_hue(5 downto 1);
                else v_sa := s_night & "0000000"; end if;
                p7_fish <= '0';
            end if;
            r_stc_a <= v_sa;
            v_n := resize(p6_nc, 10) + shift_left(resize(p6_nc, 10), 1) + to_unsigned(128, 10);
            p7_n <= v_n(9 downto 2);
            p7_cl <= p6_cl; p7_cd <= p6_cd; p7_glc <= p6_glc;
            -- 8: crown class, fleck, glitch; diamond data copy
            v_cw := resize(p7_n, 9) + resize(l_cw, 9);
            if p7_n > l_thr then v_cls := "010";
            elsif v_cw(8) = '1' then
                if f_uge(p7_n, 115) and p7_cl = '1' then v_cls := "011";
                elsif f_ult(p7_n, 115) and p7_cd = '1' then v_cls := "100";
                else v_cls := "001"; end if;
            else v_cls := "001"; end if;
            if p7_rd = '1' then v_cls := "110"; end if;
            if p7_rl = '1' then v_cls := "101"; end if;
            p8_cls <= v_cls;
            if p7_n > c_flk then p8_fl <= '1'; else p8_fl <= '0'; end if;
            if f_ugt(p7_n, 150) and p7_glc = '1' and l_glr = '1' then p8_gl <= '1'; else p8_gl <= '0'; end if;
            p8_pink <= p7_pink; p8_fish <= p7_fish; p8_als <= p7_als; p8_cl <= p7_cl;
            if p6_dd(8) = '1' then r_dia_a <= l_wdn & "1111111";   -- (stage 7)
            else r_dia_a <= l_wdn & p6_dd(7 downto 1); end if;
            -- 9: base colour; star colour copy; diamond copy
            v_bi := s_night & p8_cls;
            v_bw := C_CR_BASE(to_integer(v_bi));
            p9_b <= v_bw;
            p9_stc <= r_stc_q(23 downto 0);
            p9_dw <= r_dia_q;
            p9_pink <= p8_pink; p9_fish <= p8_fish; p9_als <= p8_als; p9_fl <= p8_fl; p9_gl <= p8_gl; p9_cl <= p8_cl;
            -- 10: stipple, ground / fleck; window; diamond hue and Night
            if p9_pink = '1' then
                p10_bY <= unsigned(p9_b(7 downto 0));
                p10_bU <= unsigned(p9_b(15 downto 8)); p10_bV <= unsigned(p9_b(23 downto 16));
            elsif p9_fl = '1' or (s_comb = '1' and p9_cl = '1') then       -- fleck; Comb: light lines on the ground
                v_bi := s_night & "000";
                v_bw := C_CR_BASE(to_integer(v_bi));
                p10_bY <= unsigned(v_bw(7 downto 0)); p10_bU <= unsigned(v_bw(15 downto 8)); p10_bV <= unsigned(v_bw(23 downto 16));
            else
                p10_bY <= c_gY; p10_bU <= c_gU; p10_bV <= c_gV;
            end if;
            if s_win = '1' then
                -- Window: a contour map of the camera signal in the diamond core's grey
                if p9_fish = '1' then p10_sY <= unsigned(p9_stc(7 downto 0));
                elsif s_cb = '1' then p10_sY <= to_unsigned(162, 8);
                else p10_sY <= to_unsigned(16, 8); end if;
                p10_sU <= to_unsigned(128, 8); p10_sV <= to_unsigned(128, 8);
            else
                p10_sY <= unsigned(p9_stc(7 downto 0)); p10_sU <= unsigned(p9_stc(15 downto 8)); p10_sV <= unsigned(p9_stc(23 downto 16));
            end if;
            v_d := signed(resize(unsigned(p9_dw(15 downto 8)), 10)) + resize(c_dhu, 10);
            if v_d(9) = '1' then v_d := (others => '0'); elsif f_sgt(v_d, 255) then v_d := to_signed(255, 10); end if;
            if s_night = '1' then
                p10_dY <= unsigned(p9_dw(7 downto 0)) - shift_right(unsigned(p9_dw(7 downto 0)), 2);
                p10_dU <= (not unsigned(v_d(7 downto 0))) + 1;
                p10_dV <= (not unsigned(p9_dw(23 downto 16))) + 1;
            else
                p10_dY <= unsigned(p9_dw(7 downto 0)); p10_dU <= unsigned(v_d(7 downto 0)); p10_dV <= unsigned(p9_dw(23 downto 16));
            end if;
            if s_win = '1' then p10_dU <= to_unsigned(128, 8); p10_dV <= to_unsigned(128, 8); end if;
            p10_dal <= unsigned(p9_dw(28 downto 24));
            p10_pink <= p9_pink; p10_fish <= p9_fish; p10_als <= p9_als; p10_gl <= p9_gl;
            -- 11: X, Y, alpha
            if p10_fish = '1' or (p10_dal /= 0 and p10_als = 16) then
                p11_xY <= p10_sY; p11_xU <= p10_sU; p11_xV <= p10_sV;
            else
                p11_xY <= p10_bY; p11_xU <= p10_bU; p11_xV <= p10_bV;
            end if;
            if p10_dal /= 0 then
                p11_yY <= p10_dY; p11_yU <= p10_dU; p11_yV <= p10_dV; p11_al <= p10_dal;
            else
                p11_yY <= p10_sY; p11_yU <= p10_sU; p11_yV <= p10_sV;
                if p10_fish = '1' then p11_al <= (others => '0'); else p11_al <= p10_als; end if;
            end if;
            p11_gl <= p10_gl;
            -- 12: differences
            p12_dY <= signed(resize(p11_yY, 9)) - signed(resize(p11_xY, 9));
            p12_dU <= signed(resize(p11_yU, 9)) - signed(resize(p11_xU, 9));
            p12_dV <= signed(resize(p11_yV, 9)) - signed(resize(p11_xV, 9));
            p12_xY <= p11_xY; p12_xU <= p11_xU; p12_xV <= p11_xV; p12_al <= p11_al; p12_gl <= p11_gl;
            -- 13: partial products (alpha bits 0..2 | 3..4)
            v_o := (others => '0');
            if p12_al(0) = '1' then v_o := v_o + resize(p12_dY, 15); end if;
            if p12_al(1) = '1' then v_o := v_o + shift_left(resize(p12_dY, 15), 1); end if;
            if p12_al(2) = '1' then v_o := v_o + shift_left(resize(p12_dY, 15), 2); end if;
            p13_aY <= v_o(13 downto 0);
            v_o := (others => '0');
            if p12_al(0) = '1' then v_o := v_o + resize(p12_dU, 15); end if;
            if p12_al(1) = '1' then v_o := v_o + shift_left(resize(p12_dU, 15), 1); end if;
            if p12_al(2) = '1' then v_o := v_o + shift_left(resize(p12_dU, 15), 2); end if;
            p13_aU <= v_o(13 downto 0);
            v_o := (others => '0');
            if p12_al(0) = '1' then v_o := v_o + resize(p12_dV, 15); end if;
            if p12_al(1) = '1' then v_o := v_o + shift_left(resize(p12_dV, 15), 1); end if;
            if p12_al(2) = '1' then v_o := v_o + shift_left(resize(p12_dV, 15), 2); end if;
            p13_aV <= v_o(13 downto 0);
            v_o := (others => '0');
            if p12_al(3) = '1' then v_o := v_o + shift_left(resize(p12_dY, 15), 3); end if;
            if p12_al(4) = '1' then v_o := v_o + shift_left(resize(p12_dY, 15), 4); end if;
            p13_bY <= v_o(13 downto 0);
            v_o := (others => '0');
            if p12_al(3) = '1' then v_o := v_o + shift_left(resize(p12_dU, 15), 3); end if;
            if p12_al(4) = '1' then v_o := v_o + shift_left(resize(p12_dU, 15), 4); end if;
            p13_bU <= v_o(13 downto 0);
            v_o := (others => '0');
            if p12_al(3) = '1' then v_o := v_o + shift_left(resize(p12_dV, 15), 3); end if;
            if p12_al(4) = '1' then v_o := v_o + shift_left(resize(p12_dV, 15), 4); end if;
            p13_bV <= v_o(13 downto 0);
            p13_xY <= p12_xY; p13_xU <= p12_xU; p13_xV <= p12_xV; p13_gl <= p12_gl;
            -- 14: X + (d alpha) >> 4
            v_o := resize(signed(resize(p13_xY, 14)) + shift_right(p13_aY + p13_bY, 4), 15);
            p14_Y <= unsigned(v_o(7 downto 0));
            v_o := resize(signed(resize(p13_xU, 14)) + shift_right(p13_aU + p13_bU, 4), 15);
            p14_U <= unsigned(v_o(7 downto 0));
            v_o := resize(signed(resize(p13_xV, 14)) + shift_right(p13_aV + p13_bV, 4), 15);
            p14_V <= unsigned(v_o(7 downto 0));
            p14_gl <= p13_gl;
            -- 15: roll bar, 10-bit levels, luma cap 776; neutral black outside the generated avid
            if s_gav_sr(12) = '0' then
                s_yc <= to_unsigned(64, 10); s_uc <= to_unsigned(512, 10); s_vc <= to_unsigned(512, 10);
            elsif p_roll(14) = '1' then
                if p14_gl = '1' then
                    if s_night = '1' then v_bw := C_CR_GLT_N; else v_bw := C_CR_GLT_P; end if;
                else
                    v_bi := s_night & "111";
                    v_bw := C_CR_BASE(to_integer(v_bi));
                end if;
                v_y10 := unsigned(v_bw(7 downto 0)) & "00";
                if f_ugt(v_y10, 776) then s_yc <= to_unsigned(776, 10); else s_yc <= v_y10; end if;
                s_uc <= unsigned(v_bw(15 downto 8)) & "00"; s_vc <= unsigned(v_bw(23 downto 16)) & "00";
            else
                v_y10 := p14_Y & "00";
                if f_ugt(v_y10, 776) then s_yc <= to_unsigned(776, 10); else s_yc <= v_y10; end if;
                s_uc <= p14_U & "00"; s_vc <= p14_V & "00";
            end if;

            -- roll-bar line flag down the pipe (p_roll(k) = the stage-k pixel's line)
            p_roll(6) <= l_roll;
            for i in 7 to 14 loop p_roll(i) <= p_roll(i - 1); end loop;

            -- grain column engine: c0 / c1 / c2 = columns ix, ix + 1, ix + 2 of the value noise (each
            -- column = the lattice values of rows iy, iy + 1 blended by ty).  A stage-2 pixel entering a
            -- new cell shifts them and refills c2 (5 clocks; cells are >= 8 pixels); the line's first three
            -- are made in the blank before it.
            if s_gav_sr(0) = '1' and p2_gix /= k_prev then
                p3_ca <= k_c1; p3_cb <= k_c2;
                k_c0 <= k_c1; k_c1 <= k_c2;
                k_prev <= p2_gix;
                k_ix <= p2_gix + 2; k_slot <= "10"; k_init <= '0';
                k_hca <= l_hc0; k_hcb <= l_hc1; k_ty <= l_ty;
                k_hin <= l_hc0 xor resize(p2_gix + 2, 16);
                k_ph <= to_unsigned(1, 3); k_run <= '1';
            else
                p3_ca <= k_c0; p3_cb <= k_c1;
                if s_lrd(5) = '1' then                     -- the next line's first three columns
                    v_t := signed(resize(c_xb0, 12)) + resize(c_gdx, 12);
                    k_prev <= unsigned(v_t(11 downto 5));
                    k_ix <= unsigned(v_t(11 downto 5)); k_slot <= "00"; k_init <= '1';
                    k_hca <= nx_hc0; k_hcb <= nx_hc1; k_ty <= nx_ty;
                    k_hin <= nx_hc0 xor resize(unsigned(v_t(11 downto 5)), 16);
                    k_ph <= to_unsigned(1, 3); k_run <= '1';
                elsif k_run = '1' then
                    k_ph <= k_ph + 1;
                    case to_integer(k_ph) is
                        when 1 => k_hin <= k_hcb xor resize(k_ix, 16);
                        when 4 => k_h0 <= k_hout;
                        when 5 =>
                            v_c := signed(resize(k_hout, 10)) - signed(resize(k_h0, 10));
                            v_t := (others => '0');
                            if k_ty(0) = '1' then v_t := v_t + resize(v_c, 12); end if;
                            if k_ty(1) = '1' then v_t := v_t + shift_left(resize(v_c, 12), 1); end if;
                            v_t := signed(resize(k_h0, 12)) + shift_right(v_t, 2);
                            case k_slot is
                                when "00"   => k_c0 <= unsigned(v_t(7 downto 0));
                                when "01"   => k_c1 <= unsigned(v_t(7 downto 0));
                                when others => k_c2 <= unsigned(v_t(7 downto 0));
                            end case;
                            if k_init = '1' and k_slot /= "10" then
                                k_slot <= k_slot + 1; k_ix <= k_ix + 1;
                                k_hin <= k_hca xor resize(k_ix + 1, 16);
                                k_ph <= to_unsigned(1, 3);
                            else
                                k_run <= '0';
                            end if;
                        when others => null;
                    end case;
                end if;
            end if;
            k_hs1 <= f_h1(k_hin); k_hs2 <= f_h2(k_hs1); k_hout <= f_h3(k_hs2);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- K5 Palette (v0.3.0, uniform Heirloom controls): steps 2..9 recolour the
    -- finished picture from C_KPAL (step & warm & tone band); Photo and Night
    -- pass it through.  Four clocks in every mode; black off the generated
    -- avid, so the output box still snaps back in every blanking interval.
    ---------------------------------------------------------------------------
    p_kprom : process(clk)
    begin
        if rising_edge(clk) then
            kp_q <= C_KPAL(to_integer(kp_a));
        end if;
    end process p_kprom;

    p_kpal : process(clk)
        variable v_d : unsigned(9 downto 0);
        variable v_e : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- 16: address; band = 1.25 (Y - 64) / 32 (0 .. 31), warm = U >= 512
            if s_yc > 64 then v_d := s_yc - 64; else v_d := (others => '0'); end if;
            v_e := resize(v_d, 11) + resize(v_d(9 downto 2), 11);
            if v_e(10) = '1' then kp_a <= s_pali(2 downto 0) & s_uc(9) & "11111";
            else kp_a <= s_pali(2 downto 0) & s_uc(9) & v_e(9 downto 5); end if;
            kp_y1 <= s_yc; kp_u1 <= s_uc; kp_v1 <= s_vc;
            -- 17: table read (p_kprom); 18: fabric copy
            kp_y2 <= kp_y1; kp_u2 <= kp_u1; kp_v2 <= kp_v1;
            kp_f <= kp_q;
            kp_y3 <= kp_y2; kp_u3 <= kp_u2; kp_v3 <= kp_v2;
            -- 19: the step's colour or the picture; black off the generated avid
            if s_gav_sr(16) = '0' then
                kp_yo <= to_unsigned(64, 10); kp_uo <= to_unsigned(512, 10); kp_vo <= to_unsigned(512, 10);
            elsif s_kpon = '1' then
                kp_yo <= unsigned(kp_f(15 downto 10)) & "0000";
                kp_uo <= unsigned(kp_f(9 downto 5)) & "00000";
                kp_vo <= unsigned(kp_f(4 downto 0)) & "00000";
            else
                kp_yo <= kp_y3; kp_uo <= kp_u3; kp_vo <= kp_v3;
            end if;
            s_bah <= s_bah(6 downto 0) & s_gav_sr(16);
        end if;
    end process p_kpal;

    ---------------------------------------------------------------------------
    -- Output conditioning: U and V through a [1 2 2 2 2 2 2 2 1]/16 box (two
    -- adjacent 8-sums, the 8-back sample from block RAM), Y through [1 2 1]/4 on
    -- the same centre, then the blanking gate.  The running sums snap back to
    -- neutral once 8 blank samples are in, so a glitched sample can't offset the
    -- colours for good.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(13 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_bwa <= s_bwa + 1;
            s_bra <= s_bra + 1;
            s_tap <= s_bx_q(29 downto 0);
            -- 20: running 8-sums; luma delay
            if s_bah = "00000000" then
                s_bu <= to_unsigned(4096, 13); s_bv <= to_unsigned(4096, 13);
            else
                s_bu <= s_bu + kp_uo - unsigned(s_tap(19 downto 10));
                s_bv <= s_bv + kp_vo - unsigned(s_tap(9 downto 0));
            end if;
            s_bud <= s_bu; s_bvd <= s_bv;
            s_yd(1) <= kp_yo;
            for i in 2 to 6 loop s_yd(i) <= s_yd(i - 1); end loop;
            -- 21: box / [1 2 1] output and the blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                v_y := resize(s_yd(4), 12) + shift_left(resize(s_yd(5), 12), 1) + resize(s_yd(6), 12);
                s_yo <= v_y(11 downto 2);
                v_sc := resize(s_bu, 14) + s_bud; s_uo <= v_sc(13 downto 4);
                v_sc := resize(s_bv, 14) + s_bvd; s_vo <= v_sc(13 downto 4);
            else
                s_yo <= to_unsigned(64, 10); s_uo <= to_unsigned(512, 10); s_vo <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_yo);
    data_out.u       <= std_logic_vector(s_uo);
    data_out.v       <= std_logic_vector(s_vo);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture coronet;
