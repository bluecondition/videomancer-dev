-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Cusp v0.7.0 -- Heirloom #17, rebuilt from the photo WIN_20230315_00_30_57;
-- phase 2: the two row types are separate modules (own cusp rate, height,
-- drift and pointing), the fine stripes scroll and curl, the rainbow cycles.
-- 2026-11-15: K6 camera top +25 % (Ron): bend factor f_m6 x 1.25 (slot 5 constants 45 / 208 / 13 -> 56 / 260 / 16.25, max 199); the stripe curl unchanged.
-- v0.7.0 (2026-12-15, uniform Heirloom controls): S10 Palette -> K5 Palette (10 steps; steps 2..9 = a 4-clock
-- C_KPAL stage before the output box, latency 32 -> 36), K5 Stripes -> S10 Stripes (Fine / Broad), K6 Bend ->
-- Camera (the bend only: the stripe curl it also set above 30 % is frozen at its old-default value, kb 254),
-- S11 default Osc (TOML).
--
-- The photo: rows of fine horizontal stripes (green / navy / blue above and
-- below black cores; cyan / blue / navy in the orange rows) cut by repeating
-- arrowheads that point right: black cores with a pointed ">" tip and a blue X,
-- cyan "fish" with needle and bullet tips that grow from left to right, broad
-- rainbow bands (cyan, purple, white-pink, magenta, yellow, orange) between
-- them, a red X after every reset in the orange rows, a sync strip at the left.
-- Row period 520 lines (2.08 rows), mirror axes at y = 259.5 and 519.5; the
-- orange rows (B zone, 166 lines) cut the black-core rows (A zone, 353 lines)
-- at hard seams.
--
-- The patch: a horizontal key oscillator (phase and frequency modulated by a
-- vertical cosine, frequency set per zone) is compared against a threshold
-- (H ramp minus V cosine, clipped between a floor and a ceiling): the key picks
-- the L layer (the broad rainbow) or the S layer (fine stripes / black core),
-- both functions of the vertical position only.  The key is low-passed per
-- colour channel before the channels' clip / fold, so the contours bend, rims
-- and arcs form at the key edges; after each reset the L layer's vertical gain
-- rings (the X's).  All fitted to the photo (.heirloom_work/rb_cusp; tables in
-- cusp.py).
--
--   K1  Cusps    cusps across the black-core rows x0.3 .. x2.9 (the orange
--                rows keep the photo's, so the two row types detune)
--   K2  Split    orange-row height: 0 = none, centre = the photo (167 of 520
--                lines), max = 430 lines (the black-core rows a sliver)
--   K3  Fish     how fast the fish grow across the frame, 0 .. 4x
--   K4  Speed    bipolar: the black-core rows stream one way, the orange rows
--                the other way; the fine stripes scroll into (out of) the
--                cores; the rainbow swings round its colours (all from the
--                one drift accumulator)
--   K5  Palette  10 steps: Photo / Swap (red and blue exchanged) / the eight
--                shared Heirloom palettes (Vega .. Gold, C_KPAL: the finished
--                picture recoloured by tone band and warmth)
--   K6  Camera   how far the source (camera luma / Osc) bends the cusps, up
--                to ~1 cycle.  The key always curls the fine stripes into
--                chevrons around the cores (the old K6 default's curl, fixed)
--   S7  Flip     the key ramp runs backwards: arrowheads point left
--   S8  Rows     Alternate (the photo) / Opposed: the orange rows point left
--   S9  Core     Black (the photo) / Rainbow: the cores glow orange-to-pink
--   S10 Stripes  Fine (the photo's stripe density) / Broad (x0.4: the old K5
--                Stripes knob at 0)
--   S11 Source   Video / Osc (default Osc)
--   P12 POINT    the vertical modulation: 0 = flat bars, 47 % = the photo,
--                100 % = deep needle spikes
--
-- Virtual 1080-line coordinates; the layout spans the width (4:3 SD shows the
-- same layout ~19 % narrower).  Generated avid; output conditioning (luma
-- [1 2 1], chroma [1 2 2 2 2 2 2 2 1]/16, luma to ~777) before the blanking
-- gate.  Latency 36 clocks in every mode (32 before v0.7.0's palette stage).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.cusp_pkg.all;
use work.all;

architecture cusp of program_top is
    constant C_LAT : integer := 36;   -- matches processing_delay_clks

    -- fitted constants (see cusp.py / tables.json)
    constant C_PM0A : unsigned(31 downto 0) := x"C78226A0";
    constant C_PM0B : unsigned(31 downto 0) := to_unsigned(1298171636, 32);
    constant C_FQ0A : unsigned(15 downto 0) := to_unsigned(32925, 16);     -- FQ0 >> 8 (Q.24 cycles / virtual px)
    constant C_FQ0B : unsigned(15 downto 0) := to_unsigned(44154, 16);
    constant C_FL0A : integer := 1235;
    constant C_FL0B : integer := 852;
    constant C_RA0A : integer := -581;
    constant C_RA0B : integer := -5536;
    constant C_HI0A : integer := 3193;
    constant C_HI0B : integer := 3039;
    constant C_CH0A : integer := 609;      -- 2 g 2^32 (per virtual px^2), sign below
    constant C_CH0B : integer := 498;      -- negative (the orange rows keep the photo rate: f_chb is a class constant)
    constant C_F1A  : integer := 1772;     -- Q.24 per virtual px, negative
    constant C_F1B  : integer := 359;
    constant C_R1A  : integer := 11161;
    constant C_R1B  : integer := 34027;
    constant C_XS0  : integer := 253;
    constant C_UH   : integer := 901;      -- hold-strip tint phase (0.22)
    constant C_UC   : integer := 1434;     -- tint centre (0.35)
    constant C_PT0  : integer := 8372463;  -- 259.5/520 * 2^24
    constant C_BC   : integer := 8614457;  -- B-zone centre, 267 lines from the A centre (the photo: B = [183.5, 350.5))

    -- timing classes: kx (Q.12 virtual px per px), rkx = 4096^2/kx, ys (2^24 per row period, per line)
    function f_kx(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(10923, 14);
            when 5 | 6 | 14     => return to_unsigned(6144, 14);
            when others         => return to_unsigned(4096, 14);
        end case;
    end function;
    function f_rkx(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(1536, 13);
            when 5 | 6 | 14     => return to_unsigned(2731, 13);
            when others         => return to_unsigned(4096, 13);
        end case;
    end function;
    function f_ys(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(145188, 18);   -- 480i  (4.5 virtual lines)
            when 4          => return to_unsigned(72594, 18);    -- 480p  (2.25)
            when 8          => return to_unsigned(120990, 18);   -- 576i  (3.75)
            when 12         => return to_unsigned(60495, 18);    -- 576p  (1.875)
            when 5 | 6 | 14 => return to_unsigned(48396, 18);    -- 720p  (1.5)
            when 1 | 2 | 10 => return to_unsigned(64528, 18);    -- 1080i (2)
            when others     => return to_unsigned(32264, 18);    -- 1080p (1)
        end case;
    end function;
    function f_fast(t : std_logic_vector(3 downto 0)) return std_logic is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 | 5 | 6 | 14 => return '1';
            when others                      => return '0';
        end case;
    end function;
    -- K * d partial pair: (k(i) ? d << i : 0) + (k(i+1) ? d << (i+1) : 0)
    function f_pp(d : signed(13 downto 0); k : unsigned(6 downto 0); i : integer) return signed is
        variable a, b : signed(19 downto 0);
    begin
        if k(i) = '1' then a := shift_left(resize(d, 20), i); else a := (others => '0'); end if;
        if k(i + 1) = '1' then b := shift_left(resize(d, 20), i + 1); else b := (others => '0'); end if;
        return a + b;
    end function;
    -- core-table block for ops 6 / 7 / 8 (red / green / blue)
    function v_k6(op : unsigned(3 downto 0)) return unsigned is
    begin
        case to_integer(op) is
            when 6      => return "00";
            when 7      => return "01";
            when others => return "10";
        end case;
    end function;
    -- soft-key step: d * (2^-a + 2^-b), one shift less when fast.
    -- v0.7.0: the same sum written so the sign net never lands on both adder inputs (the router1 self-add
    -- shape dupin found in all six soft keys): x = d (fast) or d >>> 1 with the sign kept apart, s = its sign,
    -- m = x(12..0); (x >>> a') + (x >>> b') = (m >> a') + [(m >> b') with every bit from 13 - b' up = s, except
    -- bit 13 - a' = 0].  Bit-exact against the old form for all 16384 d, both rates, all three (a, b).
    function f_st(d : signed(13 downto 0); a, b : integer; fast : std_logic) return signed is
        variable m      : unsigned(12 downto 0);
        variable oa, ob : unsigned(13 downto 0);
    begin
        if fast = '1' then m := unsigned(d(12 downto 0)); else m := unsigned(d(13 downto 1)); end if;
        oa := (others => '0');
        oa(13 - a downto 0) := m(12 downto a - 1);
        ob := (others => d(13));
        ob(13 - b downto 0) := m(12 downto b - 1);
        ob(14 - a) := '0';
        return signed(oa + ob);
    end function;

    -- timing
    signal t_kx  : unsigned(13 downto 0) := to_unsigned(4096, 14);
    signal t_rkx : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal t_ys  : unsigned(17 downto 0) := to_unsigned(32264, 18);
    signal t_fast : std_logic := '0';   -- SD and 720p: soft keys one shift faster

    -- zone / width
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc : unsigned(9 downto 0) := (others => '0');
    signal s_avq : std_logic := '0';
    signal s_hcnt, s_wmax, s_w : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- controls: glides K1 K2 K3 K6 P12 (Q.3); s_g(3) is unused since v0.7.0 (it was K5 Stripes)
    type t_g is array(0 to 5) of unsigned(12 downto 0);
    signal s_g : t_g := (to_unsigned(512 * 8, 13), to_unsigned(512 * 8, 13), to_unsigned(512 * 8, 13),
                         to_unsigned(512 * 8, 13), to_unsigned(300 * 8, 13), to_unsigned(481 * 8, 13));
    signal gl_k, gl_o, gl_n : unsigned(12 downto 0) := (others => '0');
    signal gl_d : signed(13 downto 0) := (others => '0');
    signal gl_w : std_logic := '0';
    signal q_gon : std_logic := '0';
    signal q_gi : unsigned(2 downto 0) := (others => '0');
    signal q_gph : unsigned(1 downto 0) := (others => '0');
    signal q_p : unsigned(4 downto 0) := (others => '0');
    signal q_ld, q_st : std_logic := '0';
    signal q_wr : std_logic_vector(1 to 20) := (others => '0');
    signal s_a4 : unsigned(8 downto 0) := (others => '0');
    signal s_s4 : std_logic := '0';

    -- serial multiplier (per field)
    signal m_a  : unsigned(23 downto 0) := (others => '0');
    signal m_b  : unsigned(17 downto 0) := (others => '0');
    signal m_h  : unsigned(23 downto 0) := (others => '0');
    signal m_l  : unsigned(17 downto 0) := (others => '0');

    -- per-field values
    signal f_m1, f_m5, f_m12 : unsigned(9 downto 0) := to_unsigned(256, 10);   -- Q.8
    signal f_m3   : unsigned(9 downto 0) := to_unsigned(256, 10);
    signal f_m6   : unsigned(7 downto 0) := to_unsigned(13, 8);    -- bend factor (13 = the default)
    signal f_hh, f_hh2, f_zoff : unsigned(23 downto 0) := (others => '0');   -- B-zone half height, 2x, offset
    signal f_incsb : unsigned(11 downto 0) := to_unsigned(256, 12);  -- B rows: photo rate x kx, Q.8
    signal f_hue  : unsigned(7 downto 0) := (others => '0');
    signal f_sq   : unsigned(17 downto 0) := (others => '0');
    signal f_sp   : unsigned(26 downto 0) := (others => '0');
    signal f_incs : unsigned(11 downto 0) := to_unsigned(256, 12);    -- m1 * kx, Q.8
    signal f_inc2 : unsigned(17 downto 0) := to_unsigned(4096, 18);   -- INCS^2 Q.12
    signal f_cha, f_chb : signed(17 downto 0) := (others => '0');
    signal f_f1a, f_f1b : signed(17 downto 0) := (others => '0');
    signal f_r1ak, f_r1bk : unsigned(17 downto 0) := (others => '0');
    signal f_r1a, f_r1b : unsigned(19 downto 0) := (others => '0');
    -- drift: black-core rows bits 31..0, orange rows not (31..0); stripe scroll tri(31..22); rainbow LFO tri(32..24)
    signal f_dr   : unsigned(32 downto 0) := (others => '0');
    signal f_neg  : std_logic := '0';
    signal f_flip, f_opp, f_core, f_swap, f_osc : std_logic := '0';
    -- K5 Palette (10 steps, v0.7.0): 0 Photo, 1 Swap (f_swap), 2..9 the shared steps (s_kpon) through C_KPAL
    signal s_pali : unsigned(3 downto 0) := (others => '0');
    signal s_k5p  : unsigned(13 downto 0) := (others => '0');   -- K5 x 10: step = bits 13..10
    signal s_kpon : std_logic := '0';
    signal kp_a : unsigned(8 downto 0) := (others => '0');
    signal kp_q, kp_f : std_logic_vector(15 downto 0) := (others => '0');
    signal kp_y1, kp_y2, kp_y3, kp_yo : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal kp_u1, kp_u2, kp_u3, kp_uo : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal kp_v1, kp_v2, kp_v3, kp_vo : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal f_ot   : unsigned(15 downto 0) := (others => '0');
    signal f_ot2  : unsigned(15 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- knot ROM / L ROM / env ROM
    signal r_ka  : unsigned(9 downto 0) := (others => '0');
    signal r_kq, r_kq2 : std_logic_vector(15 downto 0) := (others => '0');
    signal r_la  : unsigned(7 downto 0) := (others => '0');
    signal r_lq, r_lq2 : std_logic_vector(47 downto 0) := (others => '0');
    signal r_ea  : unsigned(7 downto 0) := (others => '0');
    signal r_eq, r_eq2 : std_logic_vector(8 downto 0) := (others => '0');

    -- per-line engine (computes the NEXT line) and committed line values
    signal le_st  : unsigned(4 downto 0) := (others => '0');
    signal le_op  : unsigned(3 downto 0) := (others => '0');
    signal le_P   : unsigned(23 downto 0) := (others => '0');
    signal le_dA, le_dz, le_zv : unsigned(23 downto 0) := (others => '0');
    signal le_zA  : std_logic := '1';
    signal le_k   : unsigned(5 downto 0) := (others => '0');
    signal le_f   : unsigned(7 downto 0) := (others => '0');
    signal le_v0, le_v : signed(16 downto 0) := (others => '0');
    signal lm_a, lm_acc : signed(27 downto 0) := (others => '0');
    signal le_kick : std_logic := '0';
    signal lm_b   : unsigned(15 downto 0) := (others => '0');
    signal lm_n   : unsigned(4 downto 0) := (others => '0');
    signal n_phi, n_inc : unsigned(31 downto 0) := (others => '0');
    signal n_f0, n_r0 : signed(27 downto 0) := (others => '0');
    signal n_hi   : signed(15 downto 0) := (others => '0');
    signal n_xs   : unsigned(10 downto 0) := (others => '0');
    signal n_sr, n_sb : signed(12 downto 0) := (others => '0');
    signal n_sg   : signed(13 downto 0) := (others => '0');
    signal n_dz   : unsigned(9 downto 0) := (others => '0');
    signal n_zA   : std_logic := '1';
    signal n_oy   : unsigned(15 downto 0) := (others => '0');
    signal l_hi   : signed(15 downto 0) := (others => '0');
    signal l_xs   : unsigned(10 downto 0) := (others => '0');
    signal l_sr, l_sb : signed(12 downto 0) := (others => '0');
    signal l_sg   : signed(13 downto 0) := (others => '0');
    signal l_dz   : unsigned(9 downto 0) := (others => '0');
    signal l_zA   : std_logic := '1';
    signal l_oy   : unsigned(15 downto 0) := (others => '0');

    -- beam (DDAs)
    signal b_phi, b_inc : unsigned(31 downto 0) := (others => '0');
    signal b_ch   : signed(17 downto 0) := (others => '0');
    signal b_f    : signed(27 downto 0) := (others => '0');
    signal b_r    : signed(29 downto 0) := (others => '0');   -- Fish to 4x: the B ramp passes 8 units
    signal b_f1   : signed(17 downto 0) := (others => '0');
    signal b_r1   : unsigned(19 downto 0) := (others => '0');
    signal b_x    : unsigned(11 downto 0) := (others => '0');
    signal b_ox   : unsigned(15 downto 0) := (others => '0');

    -- pixel path
    signal p1_u   : unsigned(11 downto 0) := (others => '0');
    signal p1_f, p1_r : signed(15 downto 0) := (others => '0');
    signal p1_xs  : std_logic := '0';
    signal p1_yc  : signed(10 downto 0) := (others => '0');
    signal p1_tx, p1_ty : unsigned(9 downto 0) := (others => '0');
    signal p2_u   : unsigned(11 downto 0) := (others => '0');
    signal p2_bd  : signed(18 downto 0) := (others => '0');
    signal p2_f, p2_t1 : signed(15 downto 0) := (others => '0');
    signal p2_xs  : std_logic := '0';
    signal p3_u   : unsigned(11 downto 0) := (others => '0');
    signal p3_th  : signed(15 downto 0) := (others => '0');
    signal p3_xs  : std_logic := '0';
    signal p4_u, p4_th : unsigned(11 downto 0) := (others => '0');
    signal p4_xs  : std_logic := '0';
    signal p5_key, p6_key : std_logic := '1';
    signal p5_u   : unsigned(11 downto 0) := (others => '0');
    signal p5_xs  : std_logic := '0';
    signal p6_dx  : unsigned(10 downto 0) := (others => '1');
    signal p9_de  : unsigned(17 downto 0) := (others => '0');
    type t_u12a is array (natural range <>) of unsigned(11 downto 0);
    type t_sla  is array (natural range <>) of std_logic;
    type t_u6a is array (natural range <>) of unsigned(5 downto 0);
    signal pu : t_u6a(6 to 13) := (others => (others => '0'));
    signal pxs : t_sla(6 to 13) := (others => '0');
    signal pk  : t_sla(6 to 12) := (others => '1');
    signal p13_pr : signed(14 downto 0) := (others => '0');
    signal p13_lr : signed(10 downto 0) := (others => '0');
    signal p13_lg : unsigned(9 downto 0) := (others => '0');
    signal p13_lb : unsigned(8 downto 0) := (others => '0');
    signal p13_sb : unsigned(13 downto 0) := (others => '0');
    signal p14_lr, p14_lb : signed(12 downto 0) := (others => '0');
    signal p14_lg : signed(12 downto 0) := (others => '0');
    signal p14_sg, p15_sg, p16_sg : signed(13 downto 0) := (others => '0');
    signal p15_dr, p15_dg, p15_db : signed(13 downto 0) := (others => '0');
    signal k1r, k2r, k1g, k2g, k1b, k2b : signed(13 downto 0) := to_signed(4095, 14);
    signal p15_kr, p15_kg, p15_kb : unsigned(6 downto 0) := to_unsigned(64, 7);
    signal p16_ar, p16_br, p16_cr, p16_ag, p16_bg, p16_cg, p16_ab, p16_bb, p16_cb : signed(19 downto 0) := (others => '0');
    signal p17_r, p17_g, p17_b : signed(13 downto 0) := (others => '0');
    signal p18_r, p18_b : unsigned(7 downto 0) := (others => '0');
    signal p18_t : unsigned(7 downto 0) := (others => '0');
    signal p18_n : std_logic := '0';
    signal p19_r, p19_g, p19_b : unsigned(7 downto 0) := (others => '0');
    signal p20_y, p20_u, p20_v : signed(13 downto 0) := (others => '0');
    signal p21_y, p21_u, p21_v : signed(13 downto 0) := (others => '0');
    signal p22_y, p22_u, p22_v : signed(12 downto 0) := (others => '0');
    signal p23_y, p23_u, p23_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p24_y, p24_u, p24_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p_zA : t_sla(1 to 15) := (others => '1');
    signal p_ky : std_logic := '0';

    -- output conditioning
    -- delay rings in block RAM: syncs by C_LAT, chroma by 8 (box filter); read = write pointer - (delay - 2)
    type t_r4 is array (0 to 255) of std_logic_vector(3 downto 0);
    type t_r10 is array (0 to 255) of std_logic_vector(9 downto 0);
    signal rs_ram : t_r4 := (others => "1110");
    signal ru_ram, rv_ram : t_r10 := (others => "1000000000");
    attribute no_rw_check : boolean;
    attribute no_rw_check of rs_ram : signal is true;
    attribute no_rw_check of ru_ram : signal is true;
    attribute no_rw_check of rv_ram : signal is true;
    signal rg_wp  : unsigned(7 downto 0) := (others => '0');
    signal rs_ra, ru_ra : unsigned(7 downto 0) := (others => '0');
    signal rs_q, rs_q2 : std_logic_vector(3 downto 0) := "1110";
    signal ru_q, rv_q, ru_q2, rv_q2 : std_logic_vector(9 downto 0) := "1000000000";
    signal s_boxu, s_boxv, s_boxud, s_boxvd : unsigned(13 downto 0) := to_unsigned(4096, 14);
    signal s_bxh : std_logic_vector(7 downto 0) := (others => '0');   -- generated avid of the last 8 p24 (stage 28) samples
    signal s_y25, s_y26, s_y27, s_y28, s_y29, s_y30x, s_yf30 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u30, s_v30 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y31, s_y32 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u31, s_v31, s_u32, s_v32 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+1) pixel

begin

    ---------------------------------------------------------------------------
    -- ROMs (registered address and output, then a fabric copy)
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_kq <= C_KN(to_integer(r_ka));
            r_lq <= C_LR(to_integer(r_la));
            r_eq <= C_ENV(to_integer(r_ea));
            r_kq2 <= r_kq;
            r_lq2 <= r_lq;
            r_eq2 <= r_eq;
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Delay rings (one write statement each, collision-free: read 30 / 6 behind)
    ---------------------------------------------------------------------------
    p_ringw : process(clk)
    begin
        if rising_edge(clk) then
            rs_ram(to_integer(rg_wp)) <= data_in.hsync_n & data_in.vsync_n & data_in.field_n & '0';
            ru_ram(to_integer(rg_wp)) <= std_logic_vector(p24_u);
            rv_ram(to_integer(rg_wp)) <= std_logic_vector(p24_v);
        end if;
    end process p_ringw;
    p_ringr : process(clk)
    begin
        if rising_edge(clk) then
            rs_q <= rs_ram(to_integer(rs_ra));
            ru_q <= ru_ram(to_integer(ru_ra));
            rv_q <= rv_ram(to_integer(ru_ra));
        end if;
    end process p_ringr;
    p_ringa : process(clk)
        variable v_wp : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            v_wp := rg_wp + 1;
            rg_wp <= v_wp;
            rs_ra <= v_wp - (C_LAT - 2);   -- address used in the next clock
            ru_ra <= v_wp - 6;
            rs_q2 <= rs_q; ru_q2 <= ru_q; rv_q2 <= rv_q;
        end if;
    end process p_ringa;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one serial multiplier)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_x  : signed(10 downto 0);
        variable v_u  : unsigned(10 downto 0);
        variable v_ng : signed(13 downto 0);
        variable v_p  : integer range 0 to 31;
        variable v_ph : integer range 0 to 31;
        variable v_s  : unsigned(24 downto 0);
        variable v_pr : unsigned(41 downto 0);
        variable v_g  : unsigned(9 downto 0);
        variable v_t8 : unsigned(7 downto 0);
        variable v_st : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            t_kx  <= f_kx(registers_in(8)(3 downto 0));
            t_rkx <= f_rkx(registers_in(8)(3 downto 0));
            t_ys  <= f_ys(registers_in(8)(3 downto 0));
            t_fast <= f_fast(registers_in(8)(3 downto 0));
            -- threshold slopes per virtual px scaled by kx (class constants): F1 = -1772, 359; R1 = 11161, 34027
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 0 | 4 | 8 | 12 => f_f1a <= to_signed(-4725, 18); f_f1b <= to_signed(957, 18);
                                       f_r1ak <= to_unsigned(29763, 18); f_r1bk <= to_unsigned(90741, 18);
                                       f_chb <= to_signed(-3534, 18);
                when 5 | 6 | 14     => f_f1a <= to_signed(-2658, 18); f_f1b <= to_signed(538, 18);
                                       f_r1ak <= to_unsigned(16741, 18); f_r1bk <= to_unsigned(51040, 18);
                                       f_chb <= to_signed(-1120, 18);
                when others         => f_f1a <= to_signed(-1772, 18); f_f1b <= to_signed(359, 18);
                                       f_r1ak <= to_unsigned(11161, 18); f_r1bk <= to_unsigned(34027, 18);
                                       f_chb <= to_signed(-498, 18);
            end case;
            f_incsb <= resize(t_kx(13 downto 4), 12);   -- the orange rows keep the photo's cusp rate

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
            elsif s_zc /= 1023 then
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
            g_wm1 <= s_w - 1;

            -- K5 x 10 (step = the top 4 bits), registered every clock, read in the per-field block
            s_k5p <= shift_left(resize(unsigned(registers_in(4)), 14), 3) + shift_left(resize(unsigned(registers_in(4)), 14), 1);

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                -- K4 Speed: bipolar, deadband 16
                v_x := signed(resize(unsigned(registers_in(3)), 11)) - 512;
                if v_x > 16 then s_s4 <= '0'; v_u := unsigned(v_x) - 16; s_a4 <= v_u(8 downto 0);
                elsif v_x < -16 then s_s4 <= '1'; v_u := unsigned(-v_x) - 16; s_a4 <= v_u(8 downto 0);
                else s_s4 <= '0'; s_a4 <= (others => '0'); end if;
                f_flip <= registers_in(6)(0);
                f_opp  <= registers_in(6)(1);
                f_core <= registers_in(6)(2);
                f_osc  <= registers_in(6)(4);
                -- S10 Stripes (v0.7.0; was the K5 knob, f_m5 = 0.4 .. 1 (centre) .. 2.5 in Q.8): Fine = the knob's
                -- default 512 (x1, the photo), Broad = the knob at 0 (102 / 256 = x0.4).  Instant, like the switches
                if registers_in(6)(3) = '1' then f_m5 <= to_unsigned(102, 10); else f_m5 <= to_unsigned(256, 10); end if;
                -- K5 Palette: ten steps (step = knob x 10 / 1024); a new step is taken only an eighth of a step
                -- (13 counts) inside it, the two ends excepted.  The label index the firmware loads at start
                -- (0 = Photo) reads as step 0.  Swap and the shared-step flag follow the NEW step in the field it
                -- latches (no one-field flash of the previous step's colours).
                if s_k5p(13 downto 10) /= s_pali
                   and (s_k5p(9 downto 7) /= "000" or s_k5p(13 downto 10) = 0)
                   and (s_k5p(9 downto 7) /= "111" or s_k5p(13 downto 10) = 9) then
                    v_st := s_k5p(13 downto 10);
                else
                    v_st := s_pali;
                end if;
                s_pali <= v_st;
                if v_st = 1 then f_swap <= '1'; else f_swap <= '0'; end if;
                if v_st >= 2 then s_kpon <= '1'; else s_kpon <= '0'; end if;
                -- drift (last field's speed)
                if f_neg = '1' then f_dr <= f_dr + resize(f_sp, 33);
                else f_dr <= f_dr - resize(f_sp, 33); end if;
                f_neg <= s_s4;
                f_ot  <= f_ot + 197;
                f_ot2 <= f_ot2 + 131;
            end if;

            -- glides: K1, K2, K3, K6, P12 ease 1/8 of the gap per field (deadband 4); one channel per
            -- four zone clocks (4..23): select, difference, ease, write (v0.7.0: the K5 channel is gone)
            if s_zone = '1' and s_zc >= 4 and s_zc < 24 then q_gon <= '1'; else q_gon <= '0'; end if;
            q_gi <= s_zc(4 downto 2) - 1; q_gph <= s_zc(1 downto 0);
            if q_gon = '1' then
                case to_integer(q_gph) is
                    when 0 =>
                        case to_integer(q_gi) is
                            when 0 => gl_k <= unsigned(registers_in(0)) & "000"; gl_o <= s_g(0);
                            when 1 => gl_k <= unsigned(registers_in(1)) & "000"; gl_o <= s_g(1);
                            when 2 => gl_k <= unsigned(registers_in(2)) & "000"; gl_o <= s_g(2);
                            when 3 => gl_k <= unsigned(registers_in(5)) & "000"; gl_o <= s_g(4);
                            when others => gl_k <= unsigned(registers_in(7)) & "000"; gl_o <= s_g(5);
                        end case;
                    when 1 =>
                        gl_d <= signed(resize(gl_k, 14)) - signed(resize(gl_o, 14));
                    when 2 =>
                        v_ng := signed(resize(gl_o, 14)) + shift_right(gl_d, 3);
                        gl_n <= unsigned(v_ng(12 downto 0));
                        if gl_d > 31 or gl_d < -31 then gl_w <= '1'; else gl_w <= '0'; end if;
                    when others =>
                        if gl_w = '1' then
                            case to_integer(q_gi) is
                                when 0 => s_g(0) <= gl_n;
                                when 1 => s_g(1) <= gl_n;
                                when 2 => s_g(2) <= gl_n;
                                when 3 => s_g(4) <= gl_n;
                                when others => s_g(5) <= gl_n;
                            end case;
                        end if;
                end case;
            end if;

            -- serial products: slot p = zc/32 (1..20), phase 0 load, 1..18 step, 20 store
            v_p  := to_integer(s_zc(9 downto 5));
            v_ph := to_integer(s_zc(4 downto 0));
            q_p <= s_zc(9 downto 5);
            if s_zone = '1' and v_p >= 1 and v_p <= 20 and v_ph = 0 then q_ld <= '1'; else q_ld <= '0'; end if;
            if s_zone = '1' and v_p >= 1 and v_p <= 20 and v_ph >= 1 and v_ph <= 18 then q_st <= '1'; else q_st <= '0'; end if;
            for k in 1 to 20 loop
                if s_zone = '1' and v_p = k and v_ph = 20 then q_wr(k) <= '1'; else q_wr(k) <= '0'; end if;
            end loop;
            if q_ld = '1' then
                m_h <= (others => '0'); m_l <= (others => '0');
                -- per-field bases ride in the multiplier: m_h = X adds X at v_pr bit 0
                case to_integer(q_p) is
                    -- knob curves (two segments about the centre, Q.8)
                    when 1  => v_g := s_g(0)(12 downto 3);
                               if v_g < 512 then m_a <= resize(v_g, 24); m_b <= to_unsigned(179, 18); m_h <= to_unsigned(77 * 512, 24);
                               else m_a <= resize(v_g - 512, 24); m_b <= to_unsigned(480, 18); m_h <= to_unsigned(256 * 512, 24); end if;
                    -- K2 Split: B-zone half height, 0 .. 83.5 .. 215 lines (2^24 per 520 lines)
                    when 2  => v_g := s_g(1)(12 downto 3);
                               if v_g < 512 then m_a <= resize(v_g, 24); m_b <= to_unsigned(5262, 18);
                               else m_a <= resize(v_g - 512, 24); m_b <= to_unsigned(8303, 18); m_h <= to_unsigned(2694144, 24); end if;
                    -- (slot 3 was K5 Stripes: now S10, set at the field start)
                    when 4  => v_g := s_g(5)(12 downto 3);
                               if v_g < 481 then m_a <= resize(v_g, 24); m_b <= to_unsigned(545, 18);
                               else m_a <= resize(v_g - 481, 24); m_b <= to_unsigned(1252, 18); m_h <= to_unsigned(256 * 1024, 24); end if;
                    -- K6 Camera (was Bend) factor: 0 .. 16 (30 %) .. 199 (x 1.25 of 0 .. 13 .. 159: K6 top +25 %)
                    when 5  => v_g := s_g(4)(12 downto 3);
                               if v_g < 300 then m_a <= resize(v_g, 24); m_b <= to_unsigned(56, 18);
                               else m_a <= resize(v_g - 300, 24); m_b <= to_unsigned(260, 18); m_h <= to_unsigned(16640, 24); end if;
                    when 6  => m_a <= resize(s_a4, 24);  m_b <= resize(s_a4, 18);
                    when 7  => m_a <= resize(f_sq, 24);  m_b <= to_unsigned(349, 18);
                    when 8  => m_a <= resize(f_m1, 24);  m_b <= resize(t_kx, 18);
                    when 9  => m_a <= resize(f_incs, 24); m_b <= resize(f_incs, 18);
                    when 10 => m_a <= to_unsigned(C_CH0A, 24); m_b <= f_inc2;
                    -- (slot 11 was the stripe curl, K6 above 30 %: frozen at 254 since v0.7.0, see stage 13)
                    -- K3 Fish: 0 .. 1 (centre) .. 4 (Q.8)
                    when 12 => v_g := s_g(2)(12 downto 3);
                               if v_g < 512 then m_a <= resize(v_g, 24); m_b <= to_unsigned(256, 18);
                               else m_a <= resize(v_g - 512, 24); m_b <= to_unsigned(767, 18); m_h <= to_unsigned(256 * 512, 24); end if;
                    -- rainbow swing: (Speed^2 / 1024) x triangle LFO
                    when 13 => if f_dr(32) = '1' then v_t8 := not f_dr(31 downto 24); else v_t8 := f_dr(31 downto 24); end if;
                               m_a <= resize(f_sq(17 downto 10), 24); m_b <= resize(v_t8, 18);
                    when 15 => m_a <= resize(f_r1ak, 24);      m_b <= resize(f_m3, 18);
                    when 17 => m_a <= resize(f_r1bk, 24);      m_b <= resize(f_m3, 18);
                    when others => m_a <= (others => '0');     m_b <= (others => '0');
                end case;
            end if;
            if q_st = '1' then
                if m_b(0) = '1' then v_s := resize(m_h, 25) + resize(m_a, 25); else v_s := resize(m_h, 25); end if;
                m_h <= v_s(24 downto 1);
                m_l <= v_s(0) & m_l(17 downto 1);
                m_b <= '0' & m_b(17 downto 1);
            end if;
            v_pr := m_h & m_l;
            if q_wr(1) = '1' then
                f_m1 <= v_pr(18 downto 9);
            end if;
            if q_wr(2) = '1' then
                f_hh <= v_pr(23 downto 0);
            end if;
            if q_wr(3) = '1' then
                -- B zone: (P - C_BC) in [-hh, hh)  <=>  (P + hh - C_BC) mod 2^24 < 2 hh
                f_zoff <= f_hh - to_unsigned(C_BC, 24);
                f_hh2  <= shift_left(f_hh, 1);
            end if;
            if q_wr(4) = '1' then
                f_m12 <= v_pr(19 downto 10);
            end if;
            if q_wr(5) = '1' then
                f_m6 <= v_pr(17 downto 10);
            end if;
            if q_wr(6) = '1' then f_sq <= v_pr(17 downto 0); end if;
            if q_wr(7) = '1' then f_sp <= v_pr(26 downto 0); end if;
            if q_wr(8) = '1' then f_incs <= v_pr(23 downto 12); end if;
            if q_wr(9) = '1' then f_inc2 <= v_pr(21 downto 4); end if;
            if q_wr(10) = '1' then f_cha <= signed(v_pr(29 downto 12)); end if;
            if q_wr(12) = '1' then
                f_m3 <= v_pr(18 downto 9);
            end if;
            if q_wr(13) = '1' then f_hue <= v_pr(15 downto 8); end if;
            if q_wr(15) = '1' then f_r1a <= v_pr(27 downto 8); end if;
            if q_wr(17) = '1' then f_r1b <= v_pr(27 downto 8); end if;

            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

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
                g_ph  <= '0';
                g_arm <= '1';
            else
                g_ph <= not g_ph;
            end if;
            g_rsr <= g_rsr(1 downto 0) & '0';
            if g_avr = '1' and g_arm = '1' then
                g_arm    <= '0';
                g_rsr(0) <= '1';
                g_sel    <= g_ph xor g_par;
                if g_ph = '1' then
                    if g_pc /= 15 then g_pc <= g_pc + 1; end if;
                else
                    if g_pc /= 0 then g_pc <= g_pc - 1; end if;
                end if;
            end if;
            if g_pc = 15 then g_par <= '1';
            elsif g_pc = 0 then g_par <= '0'; end if;

            if g_start = '1' then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = g_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- Per-line engine.  Kicked at g_start (and for line 0 late in the vblank
    -- zone); computes the NEXT line: line phase, zone (K2 Split), distance,
    -- then nine piecewise-linear table reads (two knots, the interpolation
    -- and a control scaling on one serial multiplier each).
    --   op 0 PMD -> phase start   1 FQD -> phase increment   2 FLD -> floor
    --   op 3 RAD -> ramp start    4 HID -> ceiling           5 XS -> sync strip
    --   op 6 aSR  7 aSG (x Stripes, + B offset, + scroll)  8 aSB  (S layer
    --   over d_A; S9 Core Rainbow reads table 14 on the core lines)
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_qs  : signed(23 downto 0);
        variable v_t   : unsigned(3 downto 0);
        variable v_k   : unsigned(5 downto 0);
        variable v_f   : unsigned(7 downto 0);
        variable v_x   : signed(16 downto 0);
        variable v_ph  : signed(27 downto 0);
        variable v_w   : signed(17 downto 0);
        variable v_c   : integer range -8192 to 8191;
        variable v_c32, v_d32 : unsigned(31 downto 0);
        variable v_c18 : signed(17 downto 0);
        variable v_sc  : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc = 680 then
                le_P <= to_unsigned(16777216 - C_PT0, 24); n_oy <= to_unsigned(0, 16) - f_ot2;
            end if;

            if s_zone = '1' and s_zc = 699 then le_kick <= '1'; else le_kick <= '0'; end if;
            if le_kick = '1' then
                le_st <= to_unsigned(2, 5);
            elsif g_start = '1' then
                -- this line's values were taken (p_beam loads the DDAs from n_*): commit, compute the next line
                l_hi <= n_hi;
                l_xs <= n_xs; l_sr <= n_sr; l_sg <= n_sg; l_sb <= n_sb; l_dz <= n_dz; l_zA <= n_zA;
                l_oy <= n_oy;
                n_oy <= n_oy + resize(t_ys(17 downto 8), 16);
                le_st <= to_unsigned(1, 5);
            else
                case to_integer(le_st) is
                    when 1 =>
                        le_P <= le_P + resize(t_ys, 24);
                        le_st <= le_st + 1;
                    when 2 =>
                        v_qs := signed(le_P);
                        if v_qs(23) = '1' then le_dA <= unsigned(-v_qs); else le_dA <= le_P; end if;
                        le_zv <= le_P + f_zoff;
                        le_st <= le_st + 1;
                    when 3 =>
                        if le_zv < f_hh2 then le_zA <= '0'; else le_zA <= '1'; end if;
                        le_st <= le_st + 1;
                    when 4 =>
                        if le_zA = '1' then le_dz <= le_dA; else le_dz <= to_unsigned(8388608, 24) - le_dA; end if;
                        le_op <= (others => '0');
                        le_st <= le_st + 1;
                    -- table op: knots, interpolation, scaling
                    when 5 =>
                        case to_integer(le_op) is
                            when 0 => v_t := "000" & not le_zA;
                            when 1 => v_t := "001" & not le_zA;
                            when 2 => v_t := "010" & not le_zA;
                            when 3 => v_t := "011" & not le_zA;
                            when 4 => v_t := "100" & not le_zA;
                            when 5 => v_t := "1010";
                            when 6 => v_t := "1011";
                            when 7 => v_t := "1100";
                            when others => v_t := "1101";
                        end case;
                        if le_op >= 6 then
                            v_k := le_dA(23 downto 18); v_f := le_dA(17 downto 10);
                            -- Core Rainbow: knots 0..9 of the core lines from table 14 (red 0.., green 16.., blue 32..)
                            if f_core = '1' and le_dA(23 downto 18) < 10 then
                                v_t := "1110"; v_k := v_k6(le_op) & le_dA(21 downto 18);
                            end if;
                        else
                            v_k := le_dz(23 downto 18); v_f := le_dz(17 downto 10);
                        end if;
                        le_k <= v_k; le_f <= v_f;
                        r_ka <= v_t & v_k;
                        le_st <= le_st + 1;
                    when 6 =>
                        r_ka <= r_ka + 1;
                        le_st <= le_st + 1;
                    when 7 =>
                        le_st <= le_st + 1;
                    when 8 =>
                        le_v0 <= resize(signed(r_kq2), 17);
                        le_st <= le_st + 1;
                    when 9 =>
                        lm_a <= resize(resize(signed(r_kq2), 17) - le_v0, 28);
                        lm_b <= resize(le_f, 16); lm_n <= to_unsigned(8, 5); lm_acc <= (others => '0');
                        le_st <= le_st + 1;
                    when 10 | 12 | 14 =>
                        if lm_b(0) = '1' then lm_acc <= lm_acc + lm_a; end if;
                        lm_a <= shift_left(lm_a, 1); lm_b <= '0' & lm_b(15 downto 1);
                        if lm_n = 1 then le_st <= le_st + 1; end if;
                        lm_n <= lm_n - 1;
                    when 11 =>
                        -- interpolated value; second multiply
                        v_x := le_v0 + resize(shift_right(lm_acc, 8), 17);
                        le_v <= v_x;
                        lm_acc <= (others => '0');
                        case to_integer(le_op) is
                            when 1 =>
                                -- (FQ0 >> 8) + FQD/4  times INCS
                                if le_zA = '1' then v_w := signed(resize(C_FQ0A, 18)); else v_w := signed(resize(C_FQ0B, 18)); end if;
                                v_w := v_w + resize(shift_right(v_x, 2), 18);
                                lm_a <= resize(v_w, 28); lm_n <= to_unsigned(12, 5);
                                if le_zA = '1' then lm_b <= resize(f_incs, 16); else lm_b <= resize(f_incsb, 16); end if;
                            when 5 =>
                                lm_a <= resize(v_x - C_XS0, 28); lm_b <= resize(f_m12, 16); lm_n <= to_unsigned(10, 5);
                            when 6 | 8 =>
                                lm_a <= resize(v_x, 28); lm_b <= to_unsigned(1, 16); lm_n <= to_unsigned(1, 5);
                            when 7 =>
                                lm_a <= resize(v_x, 28); lm_b <= resize(f_m5, 16); lm_n <= to_unsigned(10, 5);
                            when others =>
                                lm_a <= resize(v_x, 28); lm_b <= resize(f_m12, 16); lm_n <= to_unsigned(10, 5);
                        end case;
                        le_st <= le_st + 1;
                    when 13 =>
                        -- store (or third multiply for XS)
                        lm_acc <= (others => '0');
                        case to_integer(le_op) is
                            when 0 =>
                                v_ph := shift_right(lm_acc, 8);
                                if le_zA = '1' then v_c32 := C_PM0A; v_d32 := f_dr(31 downto 0);
                                else v_c32 := C_PM0B; v_d32 := not f_dr(31 downto 0); end if;
                                n_phi <= (v_c32 + v_d32) + unsigned(v_ph(15 downto 0) & x"0000");
                                le_st <= to_unsigned(16, 5);
                            when 1 =>
                                if le_zA = '1' then v_c18 := f_cha; else v_c18 := f_chb; end if;
                                n_inc <= unsigned(resize(lm_acc, 32) + resize(shift_right(v_c18, 1), 32));
                                le_st <= to_unsigned(16, 5);
                            when 2 =>
                                if le_zA = '1' then v_c := C_FL0A; else v_c := C_FL0B; end if;
                                n_f0 <= shift_left(resize(shift_right(lm_acc, 8), 28) + v_c, 12);
                                le_st <= to_unsigned(16, 5);
                            when 3 =>
                                if le_zA = '1' then v_c := C_RA0A; else v_c := C_RA0B; end if;
                                n_r0 <= shift_left(resize(shift_right(lm_acc, 8), 28) + v_c, 12);
                                le_st <= to_unsigned(16, 5);
                            when 4 =>
                                if le_zA = '1' then v_c := C_HI0A; else v_c := C_HI0B; end if;
                                n_hi <= resize(shift_right(lm_acc, 8), 16) + v_c;
                                le_st <= to_unsigned(16, 5);
                            when 5 =>
                                lm_a <= resize(shift_right(lm_acc, 8), 28) + C_XS0;
                                lm_b <= resize(t_rkx, 16); lm_n <= to_unsigned(13, 5);
                                le_st <= le_st + 1;
                            when 6 =>
                                n_sr <= resize(shift_right(lm_acc, 4), 13);
                                le_st <= to_unsigned(16, 5);
                            when 7 =>
                                if le_zA = '1' then n_sg <= resize(shift_right(lm_acc, 8), 14);
                                else n_sg <= resize(shift_right(lm_acc, 8), 14) - 512; end if;
                                le_st <= to_unsigned(16, 5);
                            when others =>
                                n_sb <= resize(shift_right(lm_acc, 4), 13);
                                le_st <= to_unsigned(16, 5);
                        end case;
                    when 15 =>
                        if le_zA = '1' then n_xs <= unsigned(lm_acc(22 downto 12)); else n_xs <= (others => '0'); end if;
                        le_st <= le_st + 1;
                    when 16 =>
                        -- stripe scroll: outside the cores the fold argument slides 0 .. 511 and back (a
                        -- triangle of drift bits 31..22, so the soft-key arcs never jump); the core edge stays put
                        if f_dr(31) = '1' then v_sc := not f_dr(30 downto 22); else v_sc := f_dr(30 downto 22); end if;
                        if le_op = 7 and n_sg(13) = '0' then n_sg <= n_sg + signed(resize(v_sc, 14)); end if;
                        -- next op
                        if le_op = 8 then
                            n_dz <= le_dz(23 downto 14); n_zA <= le_zA;
                            le_st <= (others => '0');
                        else
                            le_op <= le_op + 1;
                            le_st <= to_unsigned(5, 5);
                        end if;
                    when others =>
                        null;
                end case;
            end if;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- Beam: key-oscillator DDA (2nd order), threshold DDAs, Osc triangle
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                b_phi <= n_phi; b_inc <= n_inc; b_f <= n_f0; b_r <= resize(n_r0, 30);
                if n_zA = '1' then b_ch <= f_cha; b_f1 <= f_f1a; b_r1 <= f_r1a;
                else b_ch <= f_chb; b_f1 <= f_f1b; b_r1 <= f_r1b; end if;
                b_x <= (others => '0');
                b_ox <= f_ot;
            elsif g_avid = '1' then
                b_phi <= b_phi + b_inc;
                b_inc <= unsigned(signed(b_inc) + resize(b_ch, 32));
                b_f <= b_f + resize(b_f1, 28);
                b_r <= b_r + signed(resize(b_r1, 30));
                b_x <= b_x + 1;
                b_ox <= b_ox + resize(t_kx(13 downto 6), 16);
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Pixel path
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_bd  : signed(21 downto 0);
        variable v_u   : unsigned(11 downto 0);
        variable v_th  : signed(15 downto 0);
        variable v_k   : std_logic;
        variable v_dx  : unsigned(11 downto 0);
        variable v_de  : unsigned(9 downto 0);
        variable v_la  : unsigned(9 downto 0);
        variable v_uu  : signed(6 downto 0);
        variable v_t   : signed(13 downto 0);
        variable v_d   : signed(13 downto 0);
        variable v_s   : signed(13 downto 0);
        variable v_tr  : unsigned(8 downto 0);
        variable v_gg  : unsigned(15 downto 0);
        variable v_r, v_b : unsigned(7 downto 0);
        variable v_sy  : unsigned(11 downto 0);
        variable v_sc  : unsigned(14 downto 0);
        variable v_dl  : unsigned(9 downto 0);
        variable v_oc  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: phase, thresholds, sync strip, source
            p1_u <= b_phi(31 downto 20);
            p1_f <= b_f(27 downto 12);
            if b_r(29 downto 27) = "000" or b_r(29 downto 27) = "111" then p1_r <= b_r(27 downto 12);
            elsif b_r(29) = '0' then p1_r <= to_signed(32767, 16);
            else p1_r <= to_signed(-32768, 16); end if;
            if resize(b_x, 11) < l_xs and b_x(11) = '0' then p1_xs <= '1'; else p1_xs <= '0'; end if;
            p1_yc <= signed(resize(unsigned(data_in.y), 11)) - 512;
            if b_ox(15) = '1' then p1_tx <= b_ox(15 downto 6) - 512; else p1_tx <= 512 - b_ox(15 downto 6); end if;
            if l_oy(15) = '1' then p1_ty <= l_oy(15 downto 6) - 512; else p1_ty <= 512 - l_oy(15 downto 6); end if;
            p_zA(1) <= l_zA;

            -- 2: bend = source * Bend; ceiling clip of the ramp
            if f_osc = '1' then
                v_oc := signed(resize(p1_tx, 12) + resize(p1_ty, 12)) - 512;
            else
                v_oc := resize(p1_yc, 12);
            end if;
            p2_bd <= resize(resize(shift_right(v_oc, 4), 8) * signed('0' & f_m6), 19);
            p2_u <= p1_u;
            if p1_r < l_hi then p2_t1 <= p1_r; else p2_t1 <= l_hi; end if;
            p2_f <= p1_f; p2_xs <= p1_xs;

            -- 3: bent phase; floor
            v_bd := resize(p2_bd, 22);
            p3_u <= p2_u + unsigned(v_bd(11 downto 0));
            if p2_f > p2_t1 then p3_th <= p2_f; else p3_th <= p2_t1; end if;
            p3_xs <= p2_xs;

            -- 4: flip (S8 Opposed flips the orange rows only); threshold to 12 bits
            if (f_flip xor (f_opp and not p_zA(3))) = '1' then p4_u <= not p3_u; else p4_u <= p3_u; end if;
            v_th := p3_th;
            if v_th < 0 then p4_th <= (others => '0');
            elsif v_th > 4095 then p4_th <= (others => '1');
            else p4_th <= unsigned(v_th(11 downto 0)); end if;
            p4_xs <= p3_xs;

            -- 5: key (1 = L layer)
            if p_zA(4) = '1' then
                if p4_u < p4_th or p4_xs = '1' then v_k := '1'; else v_k := '0'; end if;
            else
                if (not p4_u) < p4_th then v_k := '0'; else v_k := '1'; end if;
            end if;
            p5_key <= v_k; p5_u <= p4_u; p5_xs <= p4_xs;

            -- 6: virtual distance since the last S -> L edge (Q.4), env address
            if s_gav_sr(4) = '0' then
                v_dx := to_unsigned(2047, 12);
            elsif p5_key = '1' and p6_key = '0' then
                v_dx := (others => '0');
            else
                v_dx := resize(p6_dx, 12) + resize(t_kx(13 downto 8), 12);
                if v_dx > 2047 then v_dx := to_unsigned(2047, 12); end if;
            end if;
            p6_dx <= v_dx(10 downto 0);
            if s_gav_sr(4) = '0' then p6_key <= '1'; else p6_key <= p5_key; end if;
            r_ea <= (not p_zA(5)) & v_dx(10 downto 4);
            pu(6) <= p5_u(11 downto 6); pxs(6) <= p5_xs; pk(6) <= p5_key;

            -- 7: env ROM; 8: fabric copy (p_rom)
            -- 9: d_eff = d_z * gain
            p9_de <= l_dz * unsigned(r_eq2(8 downto 1));

            -- 10: L ROM address (A: d_eff, B: 1/2 period - d_eff)
            if p9_de(17 downto 7) > 511 then v_de := to_unsigned(511, 10); else v_de := p9_de(16 downto 7); end if;
            if p_zA(9) = '1' then v_la := v_de; else v_la := to_unsigned(512, 10) - v_de; end if;
            if v_la(9) = '1' then r_la <= (others => '1'); else r_la <= v_la(8 downto 1); end if;

            -- 11: L ROM; 12: fabric copy (p_rom)
            -- 13: tints: TR * (u - 0.35), TB * (u - 0.35)
            if pxs(12) = '1' then v_uu := to_signed(-8, 7);
            else v_uu := signed(resize(pu(12), 7)) - 22; end if;
            p13_pr <= resize(signed(r_lq2(17 downto 10)) * v_uu, 15);
            -- stripe curl: the key phase slides the S green fold.  v0.7.0: fixed at kb = 254, what the old K6
            -- Bend default (1023) gave on the hardware (its glide settles at 1019 from the load value: (1019 - 300)
            -- x 362 / 1024 = 254); u x 254 = (u << 8) - (u << 1), bit-exact
            p13_sb <= shift_left(resize(pu(12), 14), 8) - shift_left(resize(pu(12), 14), 1);

            p13_lr <= signed(r_lq2(47 downto 37));
            p13_lg <= unsigned(r_lq2(36 downto 27));
            p13_lb <= unsigned(r_lq2(26 downto 18));

            -- 14: L layer pre-signals (+ rainbow swing on the green fold); S green + curl outside the cores
            p14_lr <= resize(p13_lr, 13) + resize(shift_right(p13_pr, 6), 13);
            p14_lb <= signed(resize(p13_lb, 13));
            p14_lg <= signed(resize(p13_lg, 13)) + signed(resize(f_hue, 13));
            if l_sg(13) = '0' then p14_sg <= l_sg + signed(resize(p13_sb(13 downto 5), 14));
            else p14_sg <= l_sg; end if;

            -- 15: differences L - S; soft keys (2-pole per channel)
            p15_dr <= resize(p14_lr, 14) - resize(l_sr, 14);
            p15_dg <= resize(p14_lg, 14) - p14_sg;
            p15_db <= resize(p14_lb, 14) - resize(l_sb, 14);
            p15_sg <= p14_sg;
            -- (k1 takes the stage-12 key, k2 one clock later: K at stage 15 = the model's K of this pixel)
            -- one rate per channel: R tau 5.9, G 12.3, B 2.2 px (HD); SD / 720p one shift faster
            if pk(12) = '1' then v_t := to_signed(4095, 14); else v_t := to_signed(0, 14); end if;
            if s_gav_sr(11) = '0' then
                k1r <= to_signed(4095, 14); k1g <= to_signed(4095, 14); k1b <= to_signed(4095, 14);
            else
                k1r <= k1r + f_st(v_t - k1r, 3, 5, t_fast);
                k1g <= k1g + f_st(v_t - k1g, 4, 6, t_fast);
                k1b <= k1b + f_st(v_t - k1b, 2, 3, t_fast);
            end if;
            if s_gav_sr(12) = '0' then
                k2r <= to_signed(4095, 14); k2g <= to_signed(4095, 14); k2b <= to_signed(4095, 14);
            else
                k2r <= k2r + f_st(k1r - k2r, 3, 5, t_fast);
                k2g <= k2g + f_st(k1g - k2g, 4, 6, t_fast);
                k2b <= k2b + f_st(k1b - k2b, 2, 3, t_fast);
            end if;
            -- K (0..64)
            p15_kr <= resize(unsigned(shift_right(k2r + 32, 6)), 7);
            p15_kg <= resize(unsigned(shift_right(k2g + 32, 6)), 7);
            p15_kb <= resize(unsigned(shift_right(k2b + 32, 6)), 7);

            -- 16: K * (L - S)
            p16_sg <= p15_sg;
            -- (K = 64 is bit 6 alone: the third pair carries it)
            p16_ar <= f_pp(p15_dr, p15_kr, 0); p16_br <= f_pp(p15_dr, p15_kr, 2);
            p16_ag <= f_pp(p15_dg, p15_kg, 0); p16_bg <= f_pp(p15_dg, p15_kg, 2);
            p16_ab <= f_pp(p15_db, p15_kb, 0); p16_bb <= f_pp(p15_db, p15_kb, 2);
            if p15_kr(6) = '1' then p16_cr <= shift_left(resize(p15_dr, 20), 6); else p16_cr <= f_pp(p15_dr, p15_kr, 4); end if;
            if p15_kg(6) = '1' then p16_cg <= shift_left(resize(p15_dg, 20), 6); else p16_cg <= f_pp(p15_dg, p15_kg, 4); end if;
            if p15_kb(6) = '1' then p16_cb <= shift_left(resize(p15_db, 20), 6); else p16_cb <= f_pp(p15_db, p15_kb, 4); end if;

            -- 17: S + K (L - S)
            p17_r <= resize(l_sr, 14) + resize(shift_right(p16_ar + p16_br + p16_cr, 6), 14);
            p17_g <= p16_sg + resize(shift_right(p16_ag + p16_bg + p16_cg, 6), 14);
            p17_b <= resize(l_sb, 14) + resize(shift_right(p16_ab + p16_bb + p16_cb, 6), 14);

            -- 18: clip red / blue; green fold (triangle of the fraction, black below zero)
            if p17_r < 0 then p18_r <= (others => '0'); elsif p17_r > 255 then p18_r <= (others => '1'); else p18_r <= unsigned(p17_r(7 downto 0)); end if;
            if p17_b < 0 then p18_b <= (others => '0'); elsif p17_b > 255 then p18_b <= (others => '1'); else p18_b <= unsigned(p17_b(7 downto 0)); end if;
            if p17_g(7) = '0' then v_tr := '0' & unsigned(p17_g(6 downto 0)) & '0';
            else v_tr := to_unsigned(510, 9) - (unsigned(p17_g(7 downto 0)) & '0'); end if;
            p18_t <= v_tr(7 downto 0);
            p18_n <= p17_g(13);

            -- 19: green = 15 + tri * 230 / 256; palette swap
            v_gg := shift_left(resize(p18_t, 16), 8) - shift_left(resize(p18_t, 16), 4) - shift_left(resize(p18_t, 16), 3) - shift_left(resize(p18_t, 16), 1);
            if p18_n = '1' then p19_g <= to_unsigned(8, 8);
            else p19_g <= to_unsigned(15, 8) + v_gg(15 downto 8); end if;
            if f_swap = '1' then p19_r <= p18_b; p19_b <= p18_r; else p19_r <= p18_r; p19_b <= p18_b; end if;

            -- 20: RGB -> YUV, 2-term constants (Y pre-boosted 16/13: 320 640 128; U = Cr: 448 -384 -64;
            --     V = Cb: -160 -288 448; all /256) summed directly: Y/64 = 5R + 10G + 2B,
            --     U/64 = 7R - 6G - B, V/32 = 14B - 5R - 9G
            p20_y <= signed(resize(p19_r & "00", 14)) + signed(resize(p19_r, 14)) + signed(resize(p19_g & "000", 14))
                     + signed(resize(p19_g & '0', 14)) + signed(resize(p19_b & '0', 14));
            p20_u <= signed(resize(p19_r & "000", 14)) - signed(resize(p19_r, 14)) - signed(resize(p19_g & "00", 14))
                     - signed(resize(p19_g & '0', 14)) - signed(resize(p19_b, 14));
            p20_v <= signed(resize(p19_b & "0000", 14)) - signed(resize(p19_b & '0', 14)) - signed(resize(p19_r & "00", 14))
                     - signed(resize(p19_r, 14)) - signed(resize(p19_g & "000", 14)) - signed(resize(p19_g, 14));

            -- 21: pad; 22: scale and offset
            p21_y <= p20_y; p21_u <= p20_u; p21_v <= p20_v;
            p22_y <= resize(shift_right(p21_y, 2), 13) + 64;
            p22_u <= resize(shift_right(p21_u, 2), 13) + 512;
            p22_v <= resize(shift_right(p21_v, 3), 13) + 512;

            -- 23: clamp (luma to 940: the conditioning brings it to ~777)
            -- (24..27: the K5 Palette stage, p_kpal; it reads p23 and writes kp_yo / kp_uo / kp_vo)
            -- 28: pad (kp_* is already black off the generated avid: p_kpal gates it)
            if p22_y > 940 then p23_y <= to_unsigned(940, 10); else p23_y <= unsigned(p22_y(9 downto 0)); end if;
            if p22_u < 0 then p23_u <= (others => '0'); elsif p22_u > 1023 then p23_u <= (others => '1'); else p23_u <= unsigned(p22_u(9 downto 0)); end if;
            if p22_v < 0 then p23_v <= (others => '0'); elsif p22_v > 1023 then p23_v <= (others => '1'); else p23_v <= unsigned(p22_v(9 downto 0)); end if;
            --     (chroma neutral off the generated avid, so the 8-sums below resync in every blanking interval)
            p24_y <= kp_yo; p24_u <= kp_uo; p24_v <= kp_vo;
            s_bxh <= s_bxh(6 downto 0) & s_gav_sr(26);

            -- 29..34: output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16 as two
            -- adjacent 8-sums, luma [1 2 1]; centre at stage 33 -> 34).  The running 8-sums snap back to
            -- neutral once 8 blank samples are in, so a sample the RAM ring returns wrong can't offset
            -- the chroma for good.
            if s_bxh = "00000000" then
                s_boxu <= to_unsigned(4096, 14); s_boxv <= to_unsigned(4096, 14);
            else
                s_boxu <= s_boxu + p24_u - unsigned(ru_q2);
                s_boxv <= s_boxv + p24_v - unsigned(rv_q2);
            end if;
            s_boxud <= s_boxu; s_boxvd <= s_boxv;
            v_sc := resize(s_boxu, 15) + s_boxud; s_u30 <= v_sc(13 downto 4);
            v_sc := resize(s_boxv, 15) + s_boxvd; s_v30 <= v_sc(13 downto 4);
            s_y25 <= p24_y; s_y26 <= s_y25; s_y27 <= s_y26; s_y28 <= s_y27;
            s_y29 <= s_y28; s_y30x <= s_y29;
            v_sy := resize(s_y28, 12) + shift_left(resize(s_y29, 12), 1) + resize(s_y30x, 12);
            s_yf30 <= v_sy(11 downto 2);
            -- 35: luma toward black (white 940 -> 777); blanking gate
            if s_yf30 > 64 then v_dl := s_yf30 - 64; else v_dl := (others => '0'); end if;
            if s_gav_sr(C_LAT - 3) = '1' then
                s_y31 <= s_yf30 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_u31 <= s_u30; s_v31 <= s_v30;
            else
                s_y31 <= to_unsigned(64, 10); s_u31 <= to_unsigned(512, 10); s_v31 <= to_unsigned(512, 10);
            end if;
            -- 36: pad to the 36-clock latency
            s_y32 <= s_y31; s_u32 <= s_u31; s_v32 <= s_v31;

            -- delays
            for i in 2 to 15 loop p_zA(i) <= p_zA(i - 1); end loop;
            for i in 7 to 13 loop pu(i) <= pu(i - 1); pxs(i) <= pxs(i - 1); end loop;
            for i in 7 to 12 loop pk(i) <= pk(i - 1); end loop;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- K5 Palette (v0.7.0, uniform Heirloom controls): steps 2..9 recolour the
    -- finished picture from C_KPAL (step & warm & tone band); Photo and Swap
    -- pass it through.  Four clocks in every mode (stages 24..27, between the
    -- clamp and the output box); black off the generated avid, so the output
    -- box still snaps back in every blanking interval.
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
            -- 24: address; band = 1.25 (Y - 64) / 32 (0 .. 31), warm = U (= Cr) >= 512
            if p23_y > 64 then v_d := p23_y - 64; else v_d := (others => '0'); end if;
            v_e := resize(v_d, 11) + resize(v_d(9 downto 2), 11);
            if v_e(10) = '1' then kp_a <= s_pali(2 downto 0) & p23_u(9) & "11111";
            else kp_a <= s_pali(2 downto 0) & p23_u(9) & v_e(9 downto 5); end if;
            kp_y1 <= p23_y; kp_u1 <= p23_u; kp_v1 <= p23_v;
            -- 25: table read (p_kprom); 26: fabric copy
            kp_y2 <= kp_y1; kp_u2 <= kp_u1; kp_v2 <= kp_v1;
            kp_f <= kp_q;
            kp_y3 <= kp_y2; kp_u3 <= kp_u2; kp_v3 <= kp_v2;
            -- 27: the step's colour or the picture; black off the generated avid (s_gav_sr(25) = the
            --     stage-26 pixel's)
            if s_gav_sr(25) = '0' then
                kp_yo <= to_unsigned(64, 10); kp_uo <= to_unsigned(512, 10); kp_vo <= to_unsigned(512, 10);
            elsif s_kpon = '1' then
                kp_yo <= unsigned(kp_f(15 downto 10)) & "0000";
                kp_uo <= unsigned(kp_f(9 downto 5)) & "00000";
                kp_vo <= unsigned(kp_f(4 downto 0)) & "00000";
            else
                kp_yo <= kp_y3; kp_uo <= kp_u3; kp_vo <= kp_v3;
            end if;
        end if;
    end process p_kpal;

    data_out.y       <= std_logic_vector(s_y32);
    data_out.u       <= std_logic_vector(s_u32);
    data_out.v       <= std_logic_vector(s_v32);
    data_out.hsync_n <= rs_q2(3);
    data_out.vsync_n <= rs_q2(2);
    data_out.field_n <= rs_q2(1);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture cusp;
