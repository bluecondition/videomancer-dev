-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Argyle v0.7.0 -- Heirloom #8, rebuilt from the photo WIN_20230207_23_50_54.
--
-- The photo: a lattice of nested diamonds, 7.32 across and 4.14 down (2-cell
-- period 524.8 px, row period 261.0 lines), every other diamond a row lower.
-- Magenta cores (lens-shaped: pointed at the sides, round on top), about eight
-- fine rings out to a dark diagonal boundary: pink / white near the core,
-- lavender, blue, cyan and green outside.  Where four diamonds meet, the
-- junctions alternate: a dark-centred green X between vertical neighbours and
-- a cyan X between horizontal ones.  Every other core in a row is big, the
-- next one small.
--
-- The patch: a horizontal oscillator G (a rounded triangle with a weak half-
-- frequency component -> the big / small cores) plus a vertical triangle H,
-- summed (s = G + H) into a colourizer: green carries the rings (a fold of s),
-- red and blue are smooth functions of the oscillators -- taken 15 px further
-- right, the capture's chroma offset.  All of it fitted to the photo
-- (.heirloom_work/rb_argyle; tables in argyle.py).
--
--   K1  Bloom    every diamond swells or shrinks in its own cell by its distance from the screen
--                centre: + = the centre diamonds swell flat, the outer ones shrink to ringed pips;
--                - = a tunnel (small centre, swollen edges); 0 = the photo
--   K2  Scatter  every diamond its own random size (riding with the lattice, breathing with
--                Drift's speed); 0 = the photo
--   K3  Pairs    the big / small core alternation, 0 (all equal) .. 4x (photo 1x)
--   K4  Speed    the lattice slides along its diagonal, bipolar, still in the centre
--   K5  Palette  10 steps: Photo (the neon photo) / Warm (red and blue swapped, an amber / orange
--                lattice) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold (C_KPAL: the
--                finished picture recoloured by tone and warm / cool side)
--   K6  Camera   how far the source (camera luma / Osc) bends the field
--   S7  Saw      vertical oscillator as a sawtooth: diamonds -> stacked chevrons
--   S8  Hard     hard-clipped rings
--   S9  Shape    Lens (the photo) / Diamond: triangle horizontal oscillator, straight-sided cores
--   S10 Fringe   the colour offset against the rings: Photo (15 px, the capture's chroma offset) /
--                Torn (64 px, a quarter diamond: the colours slide off the rings)
--   S11 Source   Video / Osc (default Osc)
--   P12 CORES    oscillator gain: 0 = no cores, soft rings; 50 % = the photo;
--                100 % = cores and junctions clip flat, a solid argyle
--
-- The lattice is fixed at the photo's 7.32 x 4.14 diamonds (v0.5's K1 / K2
-- zoom is gone).  Per-diamond size (v0.6): a per-field builder fills a table of
-- k - 1 for every diamond (A and B type per cell); the pixel path picks k by the
-- sign of s and adds sgn(s) * e * (k - 1) to the ring index and the colour column,
-- e = max(|s| - 0.125 - W, 0).  W is a window that rises near a diamond's own
-- cell edges, where it touches a same-type neighbour through a saddle, so the
-- size never steps across a cell boundary.
--
-- Virtual 1080-line coordinates (diamonds keep their shape at SD / 720p /
-- 1080; 4:3 SD shows 5.5 across).  Generated avid; output conditioning (luma
-- [1 2 1], chroma [1 2 2 2 2 2 2 2 1]/16, luma to ~777) before the blanking
-- gate.  Latency 32 clocks in every mode.

-- K6 camera pass 2026-11-15: K6 = Bend (camera strength, was K5), K5 = Fringe (was K6); default K6 50 %.
-- 2026-11-15: K6 camera top +25 % (Ron): bend = g*25/64 x 1.25 (k_bend 0 .. 498, was 0 .. 399; the pixel
-- path's 5-bit bend 0 .. 31, was 0 .. 24), one extra register stage on the quasi-static knob curve.
-- v0.7.0 (2026-12-15), uniform Heirloom controls: K4 Speed, K5 Palette (10 steps; was S10 Neon / Warm),
-- K6 Camera, S10 Fringe Photo / Torn (was the K5 knob), S11 default Osc.  Block RAM stays at 25: GE, GO and H
-- share one 1024 x 12 ROM (C_GOH, 3 EBR, was 4; line 0 is computed after the G' builder) and the two
-- per-diamond size tables are one 128 x 8 RAM read at the address the sign of s selects (one more stage);
-- C_KPAL takes the 2 EBR freed.  Latency 28 -> 32 (+1 size-table stage, +4 palette; the IO-align pad goes).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.argyle_pkg.all;
use work.all;

architecture argyle of program_top is
    -- data_in -> data_out latency: 32 clocks in every mode (a multiple of 4, as the SDK requires; v0.7.0's
    -- size-table stage and palette stage replace the old 1-clock IO-align pad); must match
    -- processing_delay_clks in the TOML.
    constant C_LAT : integer := 32;   -- matches processing_delay_clks

    -- phases carry extra top bits for the diamond index: 2 bits over the 2-cell period (8 columns),
    -- 3 bits over the row period (8 rows)
    constant C_P0 : unsigned(25 downto 0) := to_unsigned(6665510, 26);   -- phase at the screen centre (0.3973)
    constant C_Q0 : unsigned(26 downto 0) := to_unsigned(8504327, 27);   -- row phase at the centre line (0.5069)
    constant C_COLS : unsigned(11 downto 0) := to_unsigned(1873, 12);    -- Q.8 diamonds across 1920 virtual (photo)
    constant C_ROWS : unsigned(11 downto 0) := to_unsigned(1059, 12);    -- Q.8 rows per 1080 (photo)
    constant C_QTOP : unsigned(26 downto 0) := to_unsigned(108020743, 27);   -- C_Q0 - C_ROWS * 2^15, mod 2^27

    -- virtual px per pixel (Q.8 phase scale): 4369 = 1080 lines, 6554 = 720p, 8738 = SD (4:3)
    function f_kx(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(8738, 14);
            when 5 | 6 | 14     => return to_unsigned(6554, 14);
            when others         => return to_unsigned(4369, 14);
        end case;
    end function;
    -- row-phase step per line per Q.8 row: virtual lines per line (Q.8) * 243/256 (Q.2)
    function f_ys(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1080, 11);   -- 480i  (4.45 virtual lines)
            when 4          => return to_unsigned(547, 11);    -- 480p  (2.25)
            when 8          => return to_unsigned(911, 11);    -- 576i  (3.75)
            when 12         => return to_unsigned(456, 11);    -- 576p  (1.875)
            when 5 | 6 | 14 => return to_unsigned(365, 11);    -- 720p  (1.5)
            when 1 | 2 | 10 => return to_unsigned(486, 11);    -- 1080i (2)
            when others     => return to_unsigned(243, 11);    -- 1080p (1)
        end case;
    end function;
    function f_tri8(p : unsigned(15 downto 0)) return signed is
        variable v : unsigned(15 downto 0);
    begin
        if p(15) = '1' then v := p - 32768; else v := 32768 - p; end if;
        return to_signed(127, 9) - signed(resize(v(15 downto 7), 9));
    end function;

    -- timing
    signal t_kx : unsigned(13 downto 0) := to_unsigned(4369, 14);
    signal t_ys : unsigned(10 downto 0) := to_unsigned(243, 11);

    -- zone / width
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc : unsigned(9 downto 0) := (others => '0');
    signal s_avq : std_logic := '0';
    signal s_hcnt, s_wmax, s_w : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- controls: glides K1 K2 K3 K5 P12 (Q.3)
    type t_g is array(0 to 4) of unsigned(12 downto 0);
    signal s_g : t_g := (to_unsigned(512 * 8, 13), to_unsigned(0, 13), to_unsigned(256 * 8, 13),
                         to_unsigned(394 * 8, 13), to_unsigned(512 * 8, 13));
    signal gl_k, gl_o, gl_n : unsigned(12 downto 0) := (others => '0');
    signal gl_d : signed(13 downto 0) := (others => '0');
    signal gl_w : std_logic := '0';
    signal q_gon : std_logic := '0';
    signal q_gi : unsigned(2 downto 0) := (others => '0');
    signal q_gph : unsigned(1 downto 0) := (others => '0');
    signal q_p : unsigned(4 downto 0) := (others => '0');
    signal q_ld, q_st : std_logic := '0';
    signal q_wr : std_logic_vector(1 to 10) := (others => '0');
    signal s_m4 : unsigned(8 downto 0) := (others => '0');
    signal s_s4 : std_logic := '0';
    signal s_frg : unsigned(9 downto 0) := to_unsigned(240, 10);   -- S10 Fringe: Photo 240 (15 px) / Torn 1023 (64 px)
    -- K5 Palette (10 steps): 0 Photo, 1 Warm (f_warm), 2..9 the shared steps (s_kpon) through C_KPAL
    signal s_pali : unsigned(3 downto 0) := (others => '0');
    signal s_k5p  : unsigned(13 downto 0) := (others => '0');   -- K5 x 10: step = bits 13..10
    signal s_kpon : std_logic := '0';

    -- knob curves
    signal k_d1   : signed(9 downto 0) := (others => '0');            -- Q.8 Bloom depth, -252 .. 252
    signal k_d2   : unsigned(7 downto 0) := (others => '0');          -- Q.8 Scatter depth, 0 .. 255
    signal k_eps  : unsigned(9 downto 0) := to_unsigned(256, 10);     -- Q.8 pairs
    signal k_bend : unsigned(8 downto 0) := to_unsigned(192, 9);
    signal k_bend0 : unsigned(8 downto 0) := to_unsigned(154, 9);
    signal k_a    : unsigned(9 downto 0) := to_unsigned(256, 10);     -- Q.8 gain
    signal k_ag   : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal k_c1, k_c2, k_c, k_hi, k_hi2, k_pr : unsigned(19 downto 0) := (others => '0');
    signal k_al, k_al2, k_al3, k_al4 : std_logic := '1';

    -- serial multiplier (per field)
    signal m_a  : unsigned(19 downto 0) := (others => '0');
    signal m_b  : unsigned(17 downto 0) := (others => '0');
    signal m_h  : unsigned(19 downto 0) := (others => '0');
    signal m_l  : unsigned(17 downto 0) := (others => '0');

    -- per-field values
    signal f_inc  : unsigned(19 downto 0) := to_unsigned(31947, 20);
    signal f_ck   : unsigned(12 downto 0) := to_unsigned(1996, 13);
    signal f_p0   : unsigned(25 downto 0) := (others => '0');
    signal f_dp   : unsigned(23 downto 0) := to_unsigned(479040, 24);
    signal f_yinc : unsigned(19 downto 0) := to_unsigned(64336, 20);
    signal f_msq  : unsigned(17 downto 0) := (others => '0');
    signal f_dpx  : unsigned(19 downto 0) := (others => '0');
    signal f_rq   : unsigned(12 downto 0) := (others => '0');
    signal f_dqy  : unsigned(19 downto 0) := (others => '0');
    signal f_ae   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal f_px, f_ps : unsigned(25 downto 0) := (others => '0');
    signal f_qy, f_qtop : unsigned(26 downto 0) := (others => '0');
    signal f_pc8, f_qc8 : unsigned(7 downto 0) := (others => '0');       -- screen centre, Q.4 half-cells
    signal f_neg  : std_logic := '0';
    signal f_pds  : unsigned(23 downto 0) := (others => '0');
    signal f_tau  : unsigned(11 downto 0) := (others => '0');             -- Scatter breathing phase
    signal f_saw, f_hard, f_dia, f_warm, f_osc : std_logic := '0';
    signal f_ot : unsigned(15 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- per-line engine (computes the NEXT line) and committed line values
    signal le_st  : unsigned(4 downto 0) := (others => '0');
    signal le_k   : unsigned(4 downto 0) := (others => '0');
    signal le_j   : unsigned(1 downto 0) := (others => '0');
    signal le_i   : unsigned(3 downto 0) := (others => '0');
    signal n_q    : unsigned(26 downto 0) := (others => '0');
    -- the line's diamond rows (A row (r+1)/2 and B row r/2 of half-row r, mod 8) and the swell
    -- thresholds: A 0.125 + its row window, B -(0.125 + its row window)
    signal n_my   : unsigned(6 downto 0) := (others => '0');
    signal n_twa, n_twb : unsigned(5 downto 0) := (others => '0');
    signal n_ra, n_rb, l_ra, l_rb : unsigned(2 downto 0) := (others => '0');
    signal l_twa, l_twb : unsigned(5 downto 0) := to_unsigned(8, 6);
    signal n_oy   : unsigned(15 downto 0) := (others => '0');
    signal n_fr   : unsigned(7 downto 0) := (others => '0');
    signal n_saw  : signed(12 downto 0) := (others => '0');
    signal n_ha, n_hb, n_h : signed(12 downto 0) := (others => '0');
    signal n_hp   : signed(13 downto 0) := (others => '0');
    signal n_r    : unsigned(4 downto 0) := (others => '0');
    signal n_fh   : unsigned(3 downto 0) := (others => '0');
    signal n_bank : std_logic := '0';
    signal lm_a   : signed(23 downto 0) := (others => '0');
    signal lm_b   : unsigned(9 downto 0) := (others => '0');
    signal lm_acc : signed(23 downto 0) := (others => '0');
    type t_s9a is array(0 to 3) of signed(9 downto 0);
    type t_s15a is array(0 to 3) of signed(14 downto 0);
    signal n_wa, n_wb : std_logic_vector(31 downto 0) := (others => '0');
    signal n_d, n_v, n_vp : t_s9a := (others => (others => '0'));
    signal n_p : t_s15a := (others => (others => '0'));
    signal r_ha : unsigned(7 downto 0) := (others => '0');
    signal r_hq2 : std_logic_vector(11 downto 0) := (others => '0');
    signal r_ca : unsigned(9 downto 0) := (others => '0');
    signal r_cq, r_cq2 : std_logic_vector(31 downto 0) := (others => '0');
    signal l_hp : signed(13 downto 0) := (others => '0');
    signal l_bank : std_logic := '0';
    signal l_oy : unsigned(15 downto 0) := (others => '0');

    -- line RAM: bank(1) & entry(6) (bit 6 unused) -> R & B & BASE & AMP
    type t_lr is array(0 to 255) of std_logic_vector(31 downto 0);
    signal lr : t_lr := (others => (others => '0'));
    signal lr_wa : unsigned(7 downto 0) := (others => '0');
    signal lr_wd : std_logic_vector(31 downto 0) := (others => '0');
    signal lr_we : std_logic := '0';
    signal lr_ra : unsigned(7 downto 0) := (others => '0');
    signal lr_q  : std_logic_vector(31 downto 0) := (others => '0');
    attribute no_rw_check : boolean;
    attribute no_rw_check of lr : signal is true;

    -- per-diamond size table, (B(1) & row(3) & column(3)) -> k - 1 in Q.6: A diamonds, and B diamonds stored
    -- negated (so the product carries the sign of s); rebuilt every field, read by the pixel path at the
    -- A or the B address, whichever the sign of s selects (v0.7.0: one block RAM, was two)
    type t_kt is array(0 to 127) of std_logic_vector(7 downto 0);
    signal kt : t_kt := (others => (others => '0'));
    attribute no_rw_check of kt : signal is true;
    signal kt_wa, kt_ra : unsigned(6 downto 0) := (others => '0');
    signal kt_aa, kt_ab : unsigned(5 downto 0) := (others => '0');
    signal kt_wd : std_logic_vector(7 downto 0) := (others => '0');
    signal kt_we : std_logic := '0';
    signal kt_q : std_logic_vector(7 downto 0) := (others => '0');
    -- size-table builder: one diamond per 16 clocks
    signal kb_on : std_logic := '0';
    signal kb_id : unsigned(6 downto 0) := (others => '0');   -- B & row & column
    signal kb_st : unsigned(3 downto 0) := (others => '0');
    signal kb_lf : std_logic_vector(15 downto 0) := x"ACE1";
    signal kb_p  : unsigned(7 downto 0) := (others => '0');
    signal kb_x, kb_y : signed(11 downto 0) := (others => '0');
    signal kb_z, kb_t : signed(9 downto 0) := (others => '0');
    signal kb_hi : signed(11 downto 0) := (others => '0');
    signal kb_n  : unsigned(8 downto 0) := (others => '0');
    signal kb_sg : std_logic := '0';
    signal kb_m  : unsigned(7 downto 0) := (others => '0');

    -- beam
    signal b_p  : unsigned(25 downto 0) := (others => '0');
    signal b_pd : unsigned(23 downto 0) := (others => '0');
    signal b_ox, b_oy : unsigned(15 downto 0) := (others => '0');

    -- oscillator RAMs: G'(phase) = (gain*GE + gain*pairs*GO) >> 8, 1024 phases, rebuilt every field
    type t_gr is array(0 to 1023) of std_logic_vector(12 downto 0);
    signal gr0, grd : t_gr := (others => (others => '0'));
    attribute no_rw_check of gr0 : signal is true;
    attribute no_rw_check of grd : signal is true;
    signal gr_wa : unsigned(9 downto 0) := (others => '0');
    signal gr_wd : std_logic_vector(12 downto 0) := (others => '0');
    signal gr_we : std_logic := '0';
    signal gr0_ra, grd_ra : unsigned(9 downto 0) := (others => '0');
    signal gr0_q, grd_q : std_logic_vector(12 downto 0) := (others => '0');
    -- G' builder
    signal e_run : std_logic := '0';
    signal e_cnt : unsigned(10 downto 0) := (others => '0');
    signal e_ma : unsigned(9 downto 0) := (others => '0');            -- C_GOH address: GE "0" & i, GO "10" & i/2
    signal r_gq : std_logic_vector(11 downto 0) := (others => '0');   -- C_GOH out (G' builder or the line's H nodes)
    type t_u11a is array (natural range <>) of unsigned(10 downto 0);
    signal e_c : t_u11a(1 to 6) := (others => (others => '0'));
    signal e_v : std_logic_vector(1 to 6) := (others => '0');
    signal e_n : std_logic_vector(3 to 5) := (others => '0');
    signal e_u : unsigned(8 downto 0) := (others => '0');
    signal e_x : signed(12 downto 0) := (others => '0');
    signal e_y : unsigned(11 downto 0) := (others => '0');
    signal e_pl, e_ph : signed(19 downto 0) := (others => '0');
    signal e_p, e_p0 : signed(24 downto 0) := (others => '0');

    -- pixel path
    signal p1_tx, p1_ty : signed(8 downto 0) := (others => '0');
    signal v_y1 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p2_yc : signed(10 downto 0) := (others => '0');
    signal p3_g0, p3_gd : signed(12 downto 0) := (others => '0');
    signal p3_yc : signed(10 downto 0) := (others => '0');
    signal p4_g0, p4_gd : signed(12 downto 0) := (others => '0');
    signal p4_vb : signed(15 downto 0) := (others => '0');
    signal p5_g0, p5_gd : signed(13 downto 0) := (others => '0');
    signal p6_s0 : signed(15 downto 0) := (others => '0');
    -- per-diamond swell: half-column and column window alongside stages 1..6, then 6a..6c
    type t_u4a is array (natural range <>) of unsigned(3 downto 0);
    type t_u6a is array (natural range <>) of unsigned(5 downto 0);
    signal p_h  : t_u4a(1 to 4) := (others => (others => '0'));
    signal p1_m : unsigned(6 downto 0) := (others => '0');
    signal p_wc : t_u6a(2 to 5) := (others => (others => '0'));
    signal p_ca : std_logic_vector(2 to 5) := (others => '0');
    signal p6_gd : signed(13 downto 0) := (others => '0');
    signal p6_ta, p6_tb : unsigned(6 downto 0) := (others => '0');   -- swell thresholds / 16
    signal qa_e  : unsigned(7 downto 0) := (others => '0');
    signal qd_k  : signed(7 downto 0) := (others => '0');
    signal qd_e  : unsigned(7 downto 0) := (others => '0');
    signal qd_s, qd_gd : signed(13 downto 0) := (others => '0');
    signal qa_s, qb_s, qc_s : signed(13 downto 0) := (others => '0');      -- s + 2048
    signal qa_gd, qb_gd, qc_gd : signed(13 downto 0) := (others => '0');   -- colour column + 1024
    signal qb_pl, qb_ph : signed(12 downto 0) := (others => '0');
    signal qc_d  : signed(13 downto 0) := (others => '0');
    signal r_ra : unsigned(8 downto 0) := (others => '0');
    signal r_rv, r_rv2 : std_logic_vector(7 downto 0) := (others => '0');
    signal p9_c : std_logic_vector(31 downto 0) := (others => '0');
    signal p10_pm : signed(15 downto 0) := (others => '0');
    signal p10_r, p10_b, p10_ba : unsigned(7 downto 0) := (others => '0');
    signal p11_r, p11_g, p11_b : unsigned(7 downto 0) := (others => '0');
    signal p12_yr, p12_yg, p12_yb, p12_ur, p12_ug, p12_ub, p12_vr, p12_vg, p12_vb : signed(18 downto 0) := (others => '0');
    signal p13_y, p13_u, p13_v : signed(19 downto 0) := (others => '0');
    signal p14_y, p14_u, p14_v : signed(12 downto 0) := (others => '0');
    signal p15_y, p15_u, p15_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p16_y, p16_u, p16_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    -- K5 palette stage (4 clocks between 15 and 16)
    signal kp_a : unsigned(8 downto 0) := (others => '0');
    signal kp_q, kp_f : std_logic_vector(15 downto 0) := (others => '0');
    signal kp_y1, kp_y2, kp_y3, kp_yo : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal kp_u1, kp_u2, kp_u3, kp_uo : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal kp_v1, kp_v2, kp_v3, kp_vo : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_sl is array (natural range <>) of std_logic;
    signal p_hard : t_sl(8 to 9) := (others => '0');
    signal p_warm : t_sl(8 to 10) := (others => '0');
    signal p_core : t_sl(8 to 11) := (others => '0');   -- with r_ra, then to p10's pixel

    -- output conditioning
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    signal s_csu, s_csv : t_u10(0 to 8) := (others => to_unsigned(512, 10));
    signal s_boxu, s_boxv, s_boxud, s_boxvd : unsigned(13 downto 0) := to_unsigned(4096, 14);
    signal s_bxh : std_logic_vector(7 downto 0) := (others => '0');   -- generated avid of the last 8 box inputs
    signal s_y17, s_y18, s_y19, s_y20, s_y21, s_y22x, s_yf22 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u22, s_v22 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y23, s_y24 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u23, s_v23, s_u24, s_v24 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+1) pixel

begin

    ---------------------------------------------------------------------------
    -- ROMs (registered address and output) and the line RAM
    ---------------------------------------------------------------------------
    p_rom : process(clk)
        variable v_ga : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- C_GOH (GE, GO and H in one ROM): the G' builder's reads while it runs (vblank zone), else
            -- the line engine's H nodes; line 0 is computed after the builder, so they never collide
            if e_v(1) = '1' then v_ga := e_ma; else v_ga := "11" & r_ha; end if;
            r_gq  <= C_GOH(to_integer(v_ga));
            r_rv  <= C_RING(to_integer(r_ra));
            r_cq  <= C_CT(to_integer(r_ca));
        end if;
    end process p_rom;

    p_kprom : process(clk)
    begin
        if rising_edge(clk) then
            kp_q <= C_KPAL(to_integer(kp_a));
        end if;
    end process p_kprom;

    p_grw : process(clk)
    begin
        if rising_edge(clk) then
            if gr_we = '1' then
                gr0(to_integer(gr_wa)) <= gr_wd;
                grd(to_integer(gr_wa)) <= gr_wd;
            end if;
        end if;
    end process p_grw;
    p_grr : process(clk)
    begin
        if rising_edge(clk) then
            gr0_q <= gr0(to_integer(gr0_ra));
            grd_q <= grd(to_integer(grd_ra));
        end if;
    end process p_grr;

    ---------------------------------------------------------------------------
    -- G' builder (vblank zone, after the per-field products): for each of 1024
    -- phases, G' = (gain*GE + gain*pairs*GO) >> 8 (Diamond: a triangle for GE).
    -- Two clocks per phase on one split multiplier.
    ---------------------------------------------------------------------------
    p_gbuild : process(clk)
        variable v_t : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            gr_we <= '0';
            if s_zone = '1' and s_zc = 400 then
                e_run <= '1'; e_cnt <= (others => '0');
            elsif e_run = '1' then
                if e_cnt = 2047 then e_run <= '0'; end if;
                e_cnt <= e_cnt + 1;
            end if;
            -- E1: ROM address (entry i = cnt(10:1); phase 0 GE index i(8:0), phase 1 GO index i(8:1))
            if e_cnt(0) = '0' then e_ma <= '0' & e_cnt(9 downto 1); else e_ma <= "10" & e_cnt(9 downto 2); end if;
            e_c(1) <= e_cnt; e_v(1) <= e_run;
            -- E2: ROM out; distance to the cell centre for the Diamond triangle
            e_c(2) <= e_c(1); e_v(2) <= e_v(1);
            if e_c(1)(9 downto 1) >= 256 then e_u <= 511 - e_c(1)(9 downto 1); else e_u <= e_c(1)(9 downto 1); end if;
            -- E3: operands: phase 0 = GE (or the triangle) x gain, phase 1 = +-GO x gain*pairs
            e_c(3) <= e_c(2); e_v(3) <= e_v(2);
            e_n(3) <= '0';
            if e_c(2)(0) = '0' then
                if f_dia = '1' then
                    v_t := signed(resize(e_u, 13)); v_t := shift_left(v_t, 2) + shift_left(v_t, 1) + shift_right(v_t, 1);
                    e_x <= to_signed(836, 13) - v_t;
                else
                    e_x <= resize(signed(r_gq), 13);
                end if;
                e_y <= resize(k_a, 12);
            else
                e_x <= resize(signed(r_gq), 13); e_n(3) <= e_c(2)(10);
                e_y <= f_ae;
            end if;
            -- E4: partial products (operand split 6/6)
            e_c(4) <= e_c(3); e_v(4) <= e_v(3); e_n(4) <= e_n(3);
            e_pl <= resize(e_x * signed(resize(e_y(5 downto 0), 7)), 20);
            e_ph <= resize(e_x * signed(resize(e_y(11 downto 6), 7)), 20);
            -- E5: sum
            e_c(5) <= e_c(4); e_v(5) <= e_v(4);
            e_p <= resize(e_pl, 25) + shift_left(resize(e_ph, 25), 6); e_n(5) <= e_n(4);
            -- E6: hold the GE product, write on the GO product
            e_c(6) <= e_c(5); e_v(6) <= e_v(5);
            if e_c(5)(0) = '0' then
                e_p0 <= e_p;
            elsif e_v(5) = '1' then
                gr_wa <= e_c(5)(10 downto 1);
                if e_n(5) = '1' then gr_wd <= std_logic_vector(resize(shift_right(e_p0 - e_p, 8), 13));
                else gr_wd <= std_logic_vector(resize(shift_right(e_p0 + e_p, 8), 13)); end if;
                gr_we <= '1';
            end if;
        end if;
    end process p_gbuild;

    p_lrw : process(clk)
    begin
        if rising_edge(clk) then
            if lr_we = '1' then
                lr(to_integer(lr_wa)) <= lr_wd;
            end if;
        end if;
    end process p_lrw;
    p_lrr : process(clk)
    begin
        if rising_edge(clk) then
            lr_q <= lr(to_integer(lr_ra));
        end if;
    end process p_lrr;

    p_ktw : process(clk)
    begin
        if rising_edge(clk) then
            if kt_we = '1' then
                kt(to_integer(kt_wa)) <= kt_wd;
            end if;
        end if;
    end process p_ktw;
    p_ktr : process(clk)
    begin
        if rising_edge(clk) then
            kt_q <= kt(to_integer(kt_ra));
        end if;
    end process p_ktr;

    ---------------------------------------------------------------------------
    -- Size-table builder (vblank zone, from zone clock 64): 128 diamonds (A and
    -- B, 8 rows x 8 columns), 16 clocks each:
    --   Bloom   z = clamp(1 - (|dx| + 2 |dy|) / 64, -1, 1), dx / dy in Q.4 half-cells
    --           from the screen centre (z = 0 two columns / one row out)
    --   Scatter tri(rnd + tau): rnd from an LFSR restarted every field, so every
    --           diamond keeps its own value; tau advances with Drift's speed
    --   e = clamp((|d1| * (+-z) + d2 * tri) / 256, -1, 1), one shift-add MAC
    --   k - 1 = 3/8 e (e > 0, k up to 2.5) or 5/32 e (e < 0, k down to 0.38), Q.6
    ---------------------------------------------------------------------------
    p_kbuild : process(clk)
        variable v_i  : integer range 0 to 7;
        variable v_d  : unsigned(7 downto 0);
        variable v_a  : signed(11 downto 0);
        variable v_t  : unsigned(6 downto 0);
        variable v_m  : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            kt_we <= '0';
            if s_zone = '1' and s_zc = 64 then
                kb_on <= '1'; kb_id <= (others => '0'); kb_st <= (others => '0'); kb_lf <= x"ACE1";
            elsif kb_on = '1' then
                kb_lf <= kb_lf(14 downto 0) & (kb_lf(15) xor kb_lf(13) xor kb_lf(12) xor kb_lf(10));
                kb_st <= kb_st + 1;
                if kb_st = 15 then
                    kb_id <= kb_id + 1;
                    if kb_id = 127 then kb_on <= '0'; end if;
                end if;
                case to_integer(kb_st) is
                    when 0 =>
                        -- |offset| from the centre (ones' complement), Q.4 half-cells (A even, B odd), wrapped
                        v_d := (kb_id(2 downto 0) & kb_id(6) & "0000") - f_pc8;
                        if v_d(7) = '1' then v_d := not v_d; end if;
                        kb_x <= signed(resize(v_d, 12));
                        v_d := (kb_id(5 downto 3) & kb_id(6) & "0000") - f_qc8;
                        if v_d(7) = '1' then v_d := not v_d; end if;
                        kb_y <= signed(resize(v_d, 12));
                        kb_p <= unsigned(kb_lf(7 downto 0)) + f_tau(11 downto 4);
                        if k_d1 < 0 then v_a := not resize(k_d1, 12); else v_a := resize(k_d1, 12); end if;
                        kb_m <= unsigned(v_a(7 downto 0));                           -- |d1| <= 252
                    when 1 =>
                        kb_x <= kb_x + shift_left(kb_y, 1);
                        if kb_p(7) = '0' then v_t := kb_p(6 downto 0); else v_t := not kb_p(6 downto 0); end if;
                        kb_t <= signed(shift_left(resize(v_t, 10), 2)) - 256;
                    when 2 =>
                        v_a := to_signed(256, 12) - shift_left(kb_x, 2);
                        if v_a < -256 then kb_z <= to_signed(-256, 10); else kb_z <= resize(v_a, 10); end if;
                    when 3 =>
                        if k_d1 < 0 then kb_z <= -kb_z; end if;
                        kb_hi <= (others => '0');
                    when 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 =>
                        -- hi = (hi + |d1|(i) z + d2(i) tri) / 2, i = 0 .. 7
                        v_i := to_integer(kb_st(2 downto 0) + 4);
                        v_a := kb_hi;
                        if kb_m(v_i) = '1' then v_a := v_a + kb_z; end if;
                        if k_d2(v_i) = '1' then v_a := v_a + kb_t; end if;
                        kb_hi <= shift_right(v_a, 1);
                    when 12 =>
                        -- |e| and the stored sign: negative for a shrinking A or a swelling B
                        if kb_hi < 0 then v_a := -kb_hi; kb_sg <= not kb_id(6); else v_a := kb_hi; kb_sg <= kb_id(6); end if;
                        if v_a > 256 then kb_n <= to_unsigned(256, 9); else kb_n <= unsigned(v_a(8 downto 0)); end if;
                    when 13 =>
                        -- |k - 1|: swell (1/4 + 1/8) |e|, shrink (1/8 + 1/32) |e|
                        if kb_sg = kb_id(6) then v_m := shift_right(kb_n, 2) + shift_right(kb_n, 3);
                        else v_m := shift_right(kb_n, 3) + shift_right(kb_n, 5); end if;
                        kb_x <= signed(resize(v_m, 12));
                    when 14 =>
                        if kb_sg = '1' then kt_wd <= std_logic_vector(-kb_x(7 downto 0));
                        else kt_wd <= std_logic_vector(kb_x(7 downto 0)); end if;
                        kt_wa <= kb_id; kt_we <= '1';
                    when others =>
                        null;
                end case;
            end if;
        end if;
    end process p_kbuild;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one serial multiplier)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_x  : signed(10 downto 0);
        variable v_u  : unsigned(10 downto 0);
        variable v_ng : signed(13 downto 0);
        variable v_p  : integer range 0 to 31;
        variable v_ph : integer range 0 to 31;
        variable v_s  : unsigned(20 downto 0);
        variable v_pr : unsigned(37 downto 0);
        variable v_g  : unsigned(9 downto 0);
        variable v_t  : unsigned(14 downto 0);
        variable v_t2 : unsigned(19 downto 0);
    begin
        if rising_edge(clk) then
            t_kx <= f_kx(registers_in(8)(3 downto 0));
            t_ys <= f_ys(registers_in(8)(3 downto 0));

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

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                -- K4 Drift: bipolar, deadband 8
                v_x := signed(resize(unsigned(registers_in(3)), 11)) - 512;
                if v_x > 8 then s_s4 <= '0'; v_u := unsigned(v_x) - 8; s_m4 <= v_u(8 downto 0);
                elsif v_x < -8 then s_s4 <= '1'; v_u := unsigned(-v_x) - 8; s_m4 <= v_u(8 downto 0);
                else s_s4 <= '0'; s_m4 <= (others => '0'); end if;
                -- S10 Fringe: Photo = the old K5 default 240 (15 px), Torn = the old knob's top (64 px)
                if registers_in(6)(3) = '0' then s_frg <= to_unsigned(240, 10); else s_frg <= to_unsigned(1023, 10); end if;
                f_saw  <= registers_in(6)(0);
                f_hard <= registers_in(6)(1);
                f_dia  <= registers_in(6)(2);
                f_osc  <= registers_in(6)(4);
                -- K5 Palette: ten steps (step = knob x 10 / 1024); a new step is taken only an eighth of a step
                -- (13 counts) inside it, the two ends excepted.  The label index the firmware loads at start
                -- (0 = Photo) reads as step 0.
                if s_k5p(13 downto 10) /= s_pali
                   and (s_k5p(9 downto 7) /= "000" or s_k5p(13 downto 10) = 0)
                   and (s_k5p(9 downto 7) /= "111" or s_k5p(13 downto 10) = 9) then
                    s_pali <= s_k5p(13 downto 10);
                end if;
                -- drift accumulators (last field's products)
                if f_neg = '1' then
                    f_px <= f_px - resize(f_dpx, 26); f_qy <= f_qy - resize(f_dqy, 27);
                else
                    f_px <= f_px + resize(f_dpx, 26); f_qy <= f_qy + resize(f_dqy, 27);
                end if;
                f_neg <= s_s4;
                f_ot <= f_ot + 197;
                -- Scatter breathes with Drift's speed (default ~4 s a cycle, still when Drift is still)
                f_tau <= f_tau + resize(s_m4(8 downto 3), 12);
            end if;

            -- K5 x 10 (step = the top 4 bits), registered every clock, read in the per-field block; the
            -- palette flags follow the latched step one clock later, in the same field
            s_k5p <= shift_left(resize(unsigned(registers_in(4)), 14), 3) + shift_left(resize(unsigned(registers_in(4)), 14), 1);
            if s_pali = 1 then f_warm <= '1'; else f_warm <= '0'; end if;
            if s_pali >= 2 then s_kpon <= '1'; else s_kpon <= '0'; end if;

            -- glides: K1, K2, K3, K6, P12 ease 1/8 of the gap per field (deadband 4); one channel per
            -- four zone clocks (4..23): select, difference, ease, write
            if s_zone = '1' and s_zc >= 4 and s_zc < 24 then q_gon <= '1'; else q_gon <= '0'; end if;
            q_gi <= s_zc(4 downto 2) - 1; q_gph <= s_zc(1 downto 0);
            if q_gon = '1' then
                case to_integer(q_gph) is
                    when 0 =>
                        case to_integer(q_gi) is
                            when 0 => gl_k <= unsigned(registers_in(0)) & "000"; gl_o <= s_g(0);
                            when 1 => gl_k <= unsigned(registers_in(1)) & "000"; gl_o <= s_g(1);
                            when 2 => gl_k <= unsigned(registers_in(2)) & "000"; gl_o <= s_g(2);
                            when 3 => gl_k <= unsigned(registers_in(5)) & "000"; gl_o <= s_g(3);
                            when others => gl_k <= unsigned(registers_in(7)) & "000"; gl_o <= s_g(4);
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
                                when 3 => s_g(3) <= gl_n;
                                when others => s_g(4) <= gl_n;
                            end case;
                        end if;
                end case;
            end if;

            -- knob curves (settle long before the sequencer reads them)
            v_x := signed(resize(s_g(0)(12 downto 3), 11)) - 512;   -- Bloom: bipolar, deadband 8 -> +-252
            if v_x > 8 then v_x := v_x - 8; k_d1 <= resize(shift_right(v_x, 1), 10);
            elsif v_x < -8 then v_x := v_x + 8; k_d1 <= resize(shift_right(v_x, 1), 10);
            else k_d1 <= (others => '0'); end if;
            k_d2 <= s_g(1)(12 downto 5);                            -- Scatter 0 .. 255
            k_eps <= s_g(2)(12 downto 3);
            v_g := s_g(3)(12 downto 3);                          -- bend = g*25/64
            v_t := resize(v_g & "0000", 15) + resize(v_g & "000", 15) + resize(v_g, 15);
            k_bend0 <= resize(v_t(14 downto 6), 9);
            k_bend <= k_bend0 + shift_right(k_bend0, 2);                -- x1.25 (2026-11-15)
            -- gain a: 0.55 .. 1.0 .. 2.2 = 141 + g*115/512 (g <= 512), 256 + (g-512)*307/512; one add per clock
            v_g := s_g(4)(12 downto 3);
            if v_g <= 512 then k_al <= '1'; k_ag <= v_g; else k_al <= '0'; k_ag <= v_g - 512; end if;
            k_c1 <= resize(k_ag & "00000", 20) + resize(k_ag & "0000", 20);      -- 48 g
            k_c2 <= resize(k_ag & '0', 20) + resize(k_ag, 20);                   -- 3 g
            if k_al = '1' then k_hi <= resize(k_ag & "000000", 20); else k_hi <= resize(k_ag & "00000000", 20); end if;
            k_al2 <= k_al;
            k_c <= k_c1 + k_c2; k_hi2 <= k_hi; k_al3 <= k_al2;                   -- 51 g
            k_pr <= k_c + k_hi2; k_al4 <= k_al3;                                 -- 115 g / 307 g
            if k_al4 = '1' then k_a <= to_unsigned(141, 10) + resize(k_pr(19 downto 9), 10);
            else k_a <= to_unsigned(256, 10) + resize(k_pr(19 downto 9), 10); end if;

            -- serial products: slot p = zc/32 (1..10), phase 0 load, 1..18 step, 20 store
            v_p  := to_integer(s_zc(9 downto 5));
            v_ph := to_integer(s_zc(4 downto 0));
            q_p <= s_zc(9 downto 5);
            if s_zone = '1' and v_p >= 1 and v_p <= 10 and v_ph = 0 then q_ld <= '1'; else q_ld <= '0'; end if;
            if s_zone = '1' and v_p >= 1 and v_p <= 10 and v_ph >= 1 and v_ph <= 18 then q_st <= '1'; else q_st <= '0'; end if;
            for k in 1 to 10 loop
                if s_zone = '1' and v_p = k and v_ph = 20 then q_wr(k) <= '1'; else q_wr(k) <= '0'; end if;
            end loop;
            if q_ld = '1' then
                m_h <= (others => '0'); m_l <= (others => '0');
                case to_integer(q_p) is
                    when 1  => m_a <= resize(C_COLS, 20);  m_b <= resize(t_kx, 18);
                    when 2  => m_a <= resize(C_COLS, 20);  m_b <= to_unsigned(273, 18);
                    when 3  => m_a <= f_inc;               m_b <= resize(s_w(11 downto 1), 18);
                    when 4  => m_a <= resize(f_ck, 20);    m_b <= resize(s_frg, 18);
                    when 5  => m_a <= resize(C_ROWS, 20);  m_b <= resize(t_ys, 18);
                    when 6  => m_a <= resize(s_m4, 20);    m_b <= resize(s_m4, 18);
                    when 7  => m_a <= resize(f_ck, 20);    m_b <= resize(f_msq(17 downto 11), 18);
                    when 8  => m_a <= resize(C_ROWS, 20);  m_b <= to_unsigned(485, 18);
                    when 9  => m_a <= resize(f_rq, 20);    m_b <= resize(f_msq(17 downto 11), 18);
                    when others => m_a <= resize(k_a, 20); m_b <= resize(k_eps, 18);
                end case;
            end if;
            if q_st = '1' then
                if m_b(0) = '1' then v_s := resize(m_h, 21) + resize(m_a, 21); else v_s := resize(m_h, 21); end if;
                m_h <= v_s(20 downto 1);
                m_l <= v_s(0) & m_l(17 downto 1);
                m_b <= '0' & m_b(17 downto 1);
            end if;
            v_pr := m_h & m_l;
            if q_wr(1)  = '1' then f_inc  <= v_pr(27 downto 8); end if;
            if q_wr(2)  = '1' then f_ck   <= v_pr(20 downto 8); end if;
            if q_wr(3)  = '1' then f_p0   <= C_P0 - v_pr(25 downto 0); end if;
            if q_wr(4)  = '1' then f_dp   <= v_pr(23 downto 0); end if;
            if q_wr(5)  = '1' then f_yinc <= v_pr(21 downto 2); end if;
            if q_wr(6)  = '1' then f_msq  <= v_pr(17 downto 0); end if;
            if q_wr(7)  = '1' then f_dpx  <= v_pr(19 downto 0); end if;
            if q_wr(8)  = '1' then f_rq   <= v_pr(20 downto 8); end if;
            if q_wr(9)  = '1' then f_dqy  <= v_pr(19 downto 0); end if;
            if q_wr(10) = '1' then f_ae   <= v_pr(19 downto 8); end if;

            -- line-start and frame-top phases
            f_ps   <= f_p0 + f_px;
            f_pds  <= f_ps(23 downto 0) + f_dp;
            f_qtop <= C_QTOP + f_qy;
            f_pc8  <= C_P0(25 downto 18) + f_px(25 downto 18);   -- (the low bits' carry ignored)
            f_qc8  <= C_Q0(26 downto 19) + f_qy(26 downto 19);

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n; s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1); s_gav_sr(i) <= s_gav_sr(i - 1);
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
    -- Per-line engine.  Kicked at the source avid rise (and for line 0 late in
    -- the vblank zone); computes the NEXT line: H (interpolated), H' = gain*H,
    -- the colour-table row and fraction, then the 128-entry line table (rows
    -- interpolated in H, quarter steps in G) into the other RAM bank.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_hp : signed(14 downto 0);
        variable v_c  : signed(9 downto 0);
        variable v_w  : std_logic_vector(31 downto 0);
        variable v_q  : unsigned(23 downto 0);
        variable v_e  : signed(10 downto 0);
        variable v_r4 : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            r_hq2 <= r_gq;
            r_cq2 <= r_cq;
            lr_we <= '0';

            if s_zone = '1' and s_zc = 690 then
                n_q <= f_qtop; n_oy <= f_ot;
            end if;

            if s_zone = '1' and e_v(2) = '1' and e_v(1) = '0' then
                -- line 0, once the G' builder has finished reading the shared ROM
                le_st <= to_unsigned(2, 5);
            elsif data_in.avid = '1' and s_avq = '0' then
                -- commit this line's values, then compute the next line
                l_hp <= n_hp; l_bank <= n_bank; l_oy <= n_oy;
                l_ra <= n_ra; l_rb <= n_rb; l_twa <= n_twa; l_twb <= n_twb;
                n_bank <= not n_bank;
                le_st <= to_unsigned(1, 5);
            else
                case to_integer(le_st) is
                    when 1 =>
                        n_q <= n_q + resize(f_yinc, 27);
                        n_oy <= n_oy + resize(f_yinc(19 downto 10), 16);
                        le_st <= le_st + 1;
                    when 2 =>
                        r_ha <= n_q(23 downto 16); n_fr <= n_q(15 downto 8);
                        v_q := n_q(23 downto 0) + to_unsigned(4194304, 24);
                        n_saw <= signed(resize(v_q(23 downto 13), 13)) - 1024;
                        -- diamond rows, and the distance from the middle of the half-row (~|frac - .5|)
                        v_r4 := n_q(26 downto 23) + 1;
                        n_ra <= v_r4(3 downto 1); n_rb <= n_q(26 downto 24);
                        if n_q(23) = '1' then n_my <= n_q(22 downto 16); else n_my <= not n_q(22 downto 16); end if;
                        le_st <= le_st + 1;
                    when 3 =>
                        r_ha <= n_q(23 downto 16) + 1;
                        -- row windows (A cell edge at frac .5, B at 0), reach 48/256 of a row
                        --    (plus 8: the 0.125 threshold, in units of 16)
                        if n_my < 48 then n_twa <= resize(56 - n_my, 6); else n_twa <= to_unsigned(8, 6); end if;
                        if n_my > 79 then n_twb <= resize(n_my - 71, 6); else n_twb <= to_unsigned(8, 6); end if;
                        le_st <= le_st + 1;
                    when 4 =>
                        le_st <= le_st + 1;
                    when 5 =>
                        n_ha <= resize(signed(r_hq2), 13);
                        le_st <= le_st + 1;
                    when 6 =>
                        n_hb <= resize(signed(r_hq2), 13);
                        le_st <= le_st + 1;
                    when 7 =>
                        -- (B - A) * fr
                        lm_a <= resize(n_hb - n_ha, 24); lm_b <= resize(n_fr, 10);
                        lm_acc <= (others => '0'); le_i <= (others => '0');
                        le_st <= le_st + 1;
                    when 8 | 11 =>
                        if lm_b(0) = '1' then lm_acc <= lm_acc + lm_a; end if;
                        lm_a <= shift_left(lm_a, 1); lm_b <= '0' & lm_b(9 downto 1);
                        if le_i = 9 then le_st <= le_st + 1; else le_i <= le_i + 1; end if;
                    when 9 =>
                        if f_saw = '1' then n_h <= n_saw;
                        else n_h <= n_ha + resize(shift_right(lm_acc, 8), 13); end if;
                        le_st <= le_st + 1;
                    when 10 =>
                        -- gain * H
                        lm_a <= resize(n_h, 24); lm_b <= k_a;
                        lm_acc <= (others => '0'); le_i <= (others => '0');
                        le_st <= le_st + 1;
                    when 12 =>
                        n_hp <= resize(shift_right(lm_acc, 8), 14);
                        le_st <= le_st + 1;
                    when 13 =>
                        v_hp := resize(n_hp, 15) + 992;
                        if v_hp < 0 then v_hp := (others => '0');
                        elsif v_hp > 1983 then v_hp := to_signed(1983, 15); end if;
                        n_r <= unsigned(v_hp(10 downto 6)); n_fh <= unsigned(v_hp(5 downto 2));
                        le_k <= (others => '0');
                        le_st <= le_st + 1;
                    -- table build, per G node k
                    when 14 =>
                        r_ca <= n_r & le_k;
                        le_st <= le_st + 1;
                    when 15 =>
                        r_ca <= (n_r + 1) & le_k;
                        le_st <= le_st + 1;
                    when 16 =>
                        le_st <= le_st + 1;
                    when 17 =>
                        n_wa <= r_cq2;
                        le_st <= le_st + 1;
                    when 18 =>
                        n_wb <= r_cq2;
                        le_st <= le_st + 1;
                    when 19 =>
                        for j in 0 to 2 loop
                            n_d(j) <= signed(resize(unsigned(n_wb(31 - 8 * j downto 24 - 8 * j)), 10))
                                      - signed(resize(unsigned(n_wa(31 - 8 * j downto 24 - 8 * j)), 10));
                        end loop;
                        n_d(3) <= resize(signed(n_wb(7 downto 0)), 10) - resize(signed(n_wa(7 downto 0)), 10);
                        le_st <= le_st + 1;
                    when 20 =>
                        for j in 0 to 3 loop
                            n_p(j) <= n_d(j) * signed(resize(n_fh, 5));
                        end loop;
                        le_st <= le_st + 1;
                    when 21 =>
                        for j in 0 to 2 loop
                            n_v(j) <= signed(resize(unsigned(n_wa(31 - 8 * j downto 24 - 8 * j)), 10))
                                      + resize(shift_right(n_p(j), 4), 10);
                        end loop;
                        n_v(3) <= resize(signed(n_wa(7 downto 0)), 10) + resize(shift_right(n_p(3), 4), 10);
                        le_j <= (others => '0');
                        if le_k = 0 then le_st <= to_unsigned(23, 5); else le_st <= le_st + 1; end if;
                    when 22 =>
                        -- segment k-1: entry 2(k-1) = node k-1, entry 2(k-1)+1 = the midpoint
                        for j in 0 to 3 loop
                            if le_j(0) = '0' then v_e := resize(n_vp(j), 11);
                            else v_e := shift_right(resize(n_vp(j), 11) + resize(n_v(j), 11), 1); end if;
                            v_w(31 - 8 * j downto 24 - 8 * j) := std_logic_vector(v_e(7 downto 0));
                        end loop;
                        lr_wa <= n_bank & '0' & (le_k - 1) & le_j(0);
                        lr_wd <= v_w; lr_we <= '1';
                        if le_j(0) = '1' then le_st <= le_st + 1; else le_j <= le_j + 1; end if;
                    when 23 =>
                        n_vp <= n_v;
                        le_j <= (others => '0');
                        if le_k = 31 then
                            le_st <= to_unsigned(24, 5);
                        else
                            le_k <= le_k + 1;
                            le_st <= to_unsigned(14, 5);
                        end if;
                    when 24 =>
                        -- last segment: entries 62, 63 hold node 31
                        for j in 0 to 3 loop v_w(31 - 8 * j downto 24 - 8 * j) := std_logic_vector(n_vp(j)(7 downto 0)); end loop;
                        lr_wa <= n_bank & '0' & to_unsigned(31, 5) & le_j(0);
                        lr_wd <= v_w; lr_we <= '1';
                        if le_j(0) = '1' then le_st <= (others => '0'); else le_j <= le_j + 1; end if;
                    when others =>
                        null;
                end case;
            end if;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- Beam: oscillator phases (field-shifted chroma phase), Osc triangles
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                b_p <= f_ps; b_pd <= f_pds;
                b_ox <= f_ot; b_oy <= l_oy;
            elsif g_avid = '1' then
                b_p <= b_p + resize(f_inc, 26);
                b_pd <= b_pd + resize(f_inc, 24);
                b_ox <= b_ox + resize(f_inc(19 downto 10), 16);
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Pixel path
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_a   : signed(10 downto 0);
        variable v_s6  : signed(15 downto 0);
        variable v_kd  : unsigned(9 downto 0);
        variable v_ke  : unsigned(10 downto 0);
        variable v_t   : signed(12 downto 0);
        variable v_g   : signed(14 downto 0);
        variable v_s   : signed(16 downto 0);
        variable v_li  : signed(16 downto 0);
        variable v_ev  : signed(16 downto 0);
        variable v_dd  : signed(16 downto 0);
        variable v_c3  : unsigned(2 downto 0);
        variable v_c6  : unsigned(5 downto 0);
        variable v_ri  : signed(16 downto 0);
        variable v_rv  : signed(7 downto 0);
        variable v_gg  : signed(11 downto 0);
        variable v_r, v_b : unsigned(7 downto 0);
        variable v_y   : signed(12 downto 0);
        variable v_sy  : unsigned(11 downto 0);
        variable v_sc  : unsigned(14 downto 0);
        variable v_dl  : unsigned(9 downto 0);
        variable v_ge  : signed(11 downto 0);
        variable v_ox  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: oscillator RAM addresses (ring phase, colour phase); Osc triangles; video tap
            gr0_ra <= b_p(23 downto 14); grd_ra <= b_pd(23 downto 14);
            p1_tx <= f_tri8(b_ox); p1_ty <= f_tri8(b_oy);
            v_y1 <= unsigned(data_in.y);
            --    the diamond half-column, and the distance from the middle of the column (~|frac - .5|)
            p_h(1) <= b_p(25 downto 22);
            if b_p(22) = '1' then p1_m <= b_p(21 downto 15); else p1_m <= not b_p(21 downto 15); end if;
            -- 2..5 alongside: the column window (reach 48/256 of a column) at an A diamond's cell edge
            --    (the middle of a B column, m ~ 0) or a B diamond's (m ~ 127); at 5 the size table's two
            --    candidate addresses, with the line's diamond rows (A column (h+1)/2, B column h/2)
            for i in 2 to 4 loop p_h(i) <= p_h(i - 1); end loop;
            p_ca(2) <= not p1_m(6);
            if p1_m < 48 then p_wc(2) <= resize(48 - p1_m, 6);
            elsif p1_m > 79 then p_wc(2) <= resize(p1_m - 79, 6);
            else p_wc(2) <= (others => '0'); end if;
            for i in 3 to 5 loop p_wc(i) <= p_wc(i - 1); p_ca(i) <= p_ca(i - 1); end loop;
            if p_h(4)(0) = '1' then v_c3 := p_h(4)(3 downto 1) + 1; else v_c3 := p_h(4)(3 downto 1); end if;
            kt_aa <= l_ra & v_c3; kt_ab <= l_rb & p_h(4)(3 downto 1);

            -- 2: RAM out; source value centred (Osc: 1.25 tx + 0.75 ty)
            if f_osc = '1' then
                v_ox := resize(p1_tx, 12) + resize(shift_right(p1_tx, 2), 12) + resize(shift_right(p1_ty, 1), 12) + resize(shift_right(p1_ty, 2), 12);
                p2_yc <= resize(v_ox, 11);
            else
                p2_yc <= signed(resize(v_y1, 11)) - 512;
            end if;

            -- 3: fabric copies
            p3_g0 <= signed(gr0_q); p3_gd <= signed(grd_q); p3_yc <= p2_yc;

            -- 4: bend = source * Bend (5-bit)
            p4_g0 <= p3_g0; p4_gd <= p3_gd;
            p4_vb <= resize(p3_yc * signed(resize(k_bend(8 downto 4), 6)), 16);

            -- 5: G (ring phase) and Gd (colour phase), bent by the source
            p5_g0 <= resize(p4_g0, 14) + resize(shift_right(p4_vb, 4), 14);
            p5_gd <= resize(p4_gd, 14) + resize(shift_right(p4_vb, 4), 14);

            -- 6: field s = G + H'; the swell thresholds (the line's row window plus this column's); the size
            --    table read at the A address (s >= 0) or the B one
            v_s6 := resize(p5_g0, 16) + resize(l_hp, 16);
            p6_s0 <= v_s6;
            if v_s6(15) = '0' then kt_ra <= '0' & kt_aa; else kt_ra <= '1' & kt_ab; end if;
            p6_gd <= p5_gd;
            --    T / 16 = 8 + row window + column window, the column window going to A or B
            if p_ca(5) = '1' then p6_ta <= resize(l_twa, 7) + p_wc(5); p6_tb <= resize(l_twb, 7);
            else p6_ta <= resize(l_twa, 7); p6_tb <= resize(l_twb, 7) + p_wc(5); end if;

            -- 6a: the diamond's type is the sign of s: e = max(|s| - T, 0) / 16 (8 bits), s - T_A for
            --     an A diamond, -T_B - s for a B one (the size table read, p_ktr)
            if p6_s0 >= 0 then
                v_ev := resize(p6_s0, 17) - signed(resize(shift_left(resize(p6_ta, 11), 4), 17));
            else   -- -s - T = (not s) - (T - 1)
                v_ev := resize(not p6_s0, 17) - signed(resize(shift_left(resize(p6_tb, 11), 4) - 1, 17));
            end if;
            if v_ev < 0 then qa_e <= (others => '0');
            elsif v_ev(16 downto 12) /= 0 then qa_e <= (others => '1');
            else qa_e <= unsigned(v_ev(11 downto 4)); end if;
            qa_s <= resize(p6_s0, 14) + 2048; qa_gd <= resize(p6_gd, 14) + 1024;

            -- 6a2 (v0.7.0): the diamond's k - 1 (fabric copy of the size table; B stored negated, so the
            --     product carries the sign of s)
            qd_k <= signed(kt_q); qd_e <= qa_e; qd_s <= qa_s; qd_gd <= qa_gd;

            -- 6b: e * (k - 1), operand split 4 / 4
            qb_pl <= signed(resize(qd_e(3 downto 0), 5)) * qd_k;
            qb_ph <= signed(resize(qd_e(7 downto 4), 5)) * qd_k;
            qb_s <= qd_s; qb_gd <= qd_gd;

            -- 6c: delta = 16 e * (k - 1) / 64
            v_dd := resize(qb_pl, 17) + shift_left(resize(qb_ph, 17), 4);
            qc_d <= resize(shift_right(v_dd, 2), 14);
            qc_s <= qb_s; qc_gd <= qb_gd;

            -- 7 (6d): ring and line-table addresses of the swollen field and colour column (stages
            --    7 .. 24 below keep their v0.5 numbers and names; each runs 4 clocks later, and 16 .. 24
            --    another 4 after the palette stage: 24 -> 32)
            --    (a swollen diamond whose ring index runs off the table is a flat core: no green, so the
            --    colour table's noisy edge column can't stripe it; never when delta = 0)
            v_ri := resize(qc_s, 17) + resize(qc_d, 17);
            p_core(8) <= '0';
            if v_ri < 0 then r_ra <= (others => '0'); if qc_d /= 0 then p_core(8) <= '1'; end if;
            elsif v_ri(16 downto 12) /= 0 then r_ra <= (others => '1'); if qc_d /= 0 then p_core(8) <= '1'; end if;
            else r_ra <= unsigned(v_ri(11 downto 3)); end if;
            v_li := resize(qc_gd, 17) + resize(qc_d, 17);
            if v_li < 0 then v_c6 := (others => '0');
            elsif v_li(16 downto 11) /= 0 then v_c6 := (others => '1');
            else v_c6 := unsigned(v_li(10 downto 5)); end if;
            lr_ra <= l_bank & '0' & v_c6;
            p_hard(8) <= f_hard; p_warm(8) <= f_warm;

            -- 8: ROM / RAM out (p_rom, p_lrr); 9: fabric copies
            r_rv2 <= r_rv;
            p9_c <= lr_q;

            -- 10: amp * ring
            v_rv := signed(r_rv2);
            if p_hard(9) = '1' then
                if v_rv >= 0 then v_rv := to_signed(127, 8); else v_rv := to_signed(-127, 8); end if;
            end if;
            p10_pm <= signed(p9_c(7 downto 0)) * v_rv;
            p10_r <= unsigned(p9_c(31 downto 24)); p10_b <= unsigned(p9_c(23 downto 16)); p10_ba <= unsigned(p9_c(15 downto 8));

            -- 11: green = base + amp*ring/64, clipped; Warm swaps red and blue
            v_gg := signed(resize(p10_ba, 12)) + resize(shift_right(p10_pm, 6), 12);
            if v_gg < 0 or p_core(11) = '1' then p11_g <= (others => '0');
            elsif v_gg > 255 then p11_g <= (others => '1');
            else p11_g <= unsigned(v_gg(7 downto 0)); end if;
            if p_warm(10) = '1' then p11_r <= p10_b; p11_b <= p10_r; else p11_r <= p10_r; p11_b <= p10_b; end if;

            -- 12: RGB -> YUV products, 2-term constants (Y pre-boosted 16/13: 320 640 128;
            --     U = Cr: 448 -384 -64; V = Cb: -160 -288 448; all /256)
            p12_yr <= signed(resize(p11_r & x"00", 19)) + signed(resize(p11_r & "000000", 19));
            p12_yg <= signed(resize(p11_g & "000000000", 19)) + signed(resize(p11_g & "0000000", 19));
            p12_yb <= signed(resize(p11_b & "0000000", 19));
            p12_ur <= signed(resize(p11_r & "000000000", 19)) - signed(resize(p11_r & "000000", 19));
            p12_ug <= signed(resize(p11_g & x"00", 19)) + signed(resize(p11_g & "0000000", 19));
            p12_ub <= signed(resize(p11_b & "000000", 19));
            p12_vr <= signed(resize(p11_r & "0000000", 19)) + signed(resize(p11_r & "00000", 19));
            p12_vg <= signed(resize(p11_g & x"00", 19)) + signed(resize(p11_g & "00000", 19));
            p12_vb <= signed(resize(p11_b & "000000000", 19)) - signed(resize(p11_b & "000000", 19));

            -- 13: sums
            p13_y <= resize(p12_yr, 20) + resize(p12_yg, 20) + resize(p12_yb, 20);
            p13_u <= resize(p12_ur, 20) - resize(p12_ug, 20) - resize(p12_ub, 20);
            p13_v <= resize(p12_vb, 20) - resize(p12_vr, 20) - resize(p12_vg, 20);

            -- 14: scale and offset
            p14_y <= resize(shift_right(p13_y, 8), 13) + 64;
            p14_u <= resize(shift_right(p13_u, 8), 13) + 512;
            p14_v <= resize(shift_right(p13_v, 8), 13) + 512;

            -- 15: clamp (luma to 940: the conditioning brings it to ~777)
            if p14_y > 940 then p15_y <= to_unsigned(940, 10); else p15_y <= unsigned(p14_y(9 downto 0)); end if;
            if p14_u < 0 then p15_u <= (others => '0'); elsif p14_u > 1023 then p15_u <= (others => '1'); else p15_u <= unsigned(p14_u(9 downto 0)); end if;
            if p14_v < 0 then p15_v <= (others => '0'); elsif p14_v > 1023 then p15_v <= (others => '1'); else p15_v <= unsigned(p14_v(9 downto 0)); end if;

            -- K5 Palette (v0.7.0, uniform Heirloom controls), four clocks: steps 2..9 recolour the finished
            -- picture from C_KPAL (step & warm & tone band); Photo and Warm pass it through; black off the
            -- generated avid.  P1: address; band = 1.25 (Y - 64) / 32 (0 .. 31), warm = U >= 512
            if p15_y > 64 then v_kd := p15_y - 64; else v_kd := (others => '0'); end if;
            v_ke := resize(v_kd, 11) + resize(v_kd(9 downto 2), 11);
            if v_ke(10) = '1' then kp_a <= s_pali(2 downto 0) & p15_u(9) & "11111";
            else kp_a <= s_pali(2 downto 0) & p15_u(9) & v_ke(9 downto 5); end if;
            kp_y1 <= p15_y; kp_u1 <= p15_u; kp_v1 <= p15_v;
            -- P2: table read (p_kprom); P3: fabric copy
            kp_y2 <= kp_y1; kp_u2 <= kp_u1; kp_v2 <= kp_v1;
            kp_f <= kp_q;
            kp_y3 <= kp_y2; kp_u3 <= kp_u2; kp_v3 <= kp_v2;
            -- P4: the step's colour or the picture; black off the generated avid
            if s_gav_sr(21) = '0' then
                kp_yo <= to_unsigned(64, 10); kp_uo <= to_unsigned(512, 10); kp_vo <= to_unsigned(512, 10);
            elsif s_kpon = '1' then
                kp_yo <= unsigned(kp_f(15 downto 10)) & "0000";
                kp_uo <= unsigned(kp_f(9 downto 5)) & "00000";
                kp_vo <= unsigned(kp_f(4 downto 0)) & "00000";
            else
                kp_yo <= kp_y3; kp_uo <= kp_u3; kp_vo <= kp_v3;
            end if;

            -- 16: pad (chroma neutral off the generated avid, so the 8-sums below resync in every
            --     blanking interval)
            p16_y <= kp_yo;
            if s_gav_sr(22) = '1' then
                p16_u <= kp_uo; p16_v <= kp_vo;
            else
                p16_u <= to_unsigned(512, 10); p16_v <= to_unsigned(512, 10);
            end if;
            s_bxh <= s_bxh(6 downto 0) & s_gav_sr(22);

            -- 17..22 (25..30): output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16 as two
            -- adjacent 8-sums, luma [1 2 1])
            s_csu(0) <= p16_u; s_csv(0) <= p16_v;
            for i in 1 to 8 loop s_csu(i) <= s_csu(i - 1); s_csv(i) <= s_csv(i - 1); end loop;
            -- (the running 8-sums snap back to neutral once 8 blank samples are in)
            if s_bxh = "00000000" then
                s_boxu <= to_unsigned(4096, 14); s_boxv <= to_unsigned(4096, 14);
            else
                s_boxu <= s_boxu + p16_u - s_csu(7);
                s_boxv <= s_boxv + p16_v - s_csv(7);
            end if;
            s_boxud <= s_boxu; s_boxvd <= s_boxv;
            v_sc := resize(s_boxu, 15) + s_boxud; s_u22 <= v_sc(13 downto 4);
            v_sc := resize(s_boxv, 15) + s_boxvd; s_v22 <= v_sc(13 downto 4);
            s_y17 <= p16_y; s_y18 <= s_y17; s_y19 <= s_y18; s_y20 <= s_y19;
            s_y21 <= s_y20; s_y22x <= s_y21;
            v_sy := resize(s_y20, 12) + shift_left(resize(s_y21, 12), 1) + resize(s_y22x, 12);
            s_yf22 <= v_sy(11 downto 2);
            -- 23 (31): luma toward black (white 940 -> 777); blanking gate
            if s_yf22 > 64 then v_dl := s_yf22 - 64; else v_dl := (others => '0'); end if;
            if s_gav_sr(29) = '1' then
                s_y23 <= s_yf22 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_u23 <= s_u22; s_v23 <= s_v22;
            else
                s_y23 <= to_unsigned(64, 10); s_u23 <= to_unsigned(512, 10); s_v23 <= to_unsigned(512, 10);
            end if;
            -- 24 (32): pad to the 32-clock latency
            s_y24 <= s_y23; s_u24 <= s_u23; s_v24 <= s_v23;

            -- delays
            p_hard(9) <= p_hard(8);
            p_warm(9) <= p_warm(8); p_warm(10) <= p_warm(9);
            p_core(9) <= p_core(8); p_core(10) <= p_core(9); p_core(11) <= p_core(10);
        end if;
    end process p_pix;

    data_out.y       <= std_logic_vector(s_y24);
    data_out.u       <= std_logic_vector(s_u24);
    data_out.v       <= std_logic_vector(s_v24);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture argyle;
