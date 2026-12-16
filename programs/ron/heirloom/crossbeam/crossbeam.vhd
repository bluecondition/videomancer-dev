-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Crossbeam v0.7.0 -- Heirloom #37, rebuilt 2026-10-27 from WIN_20230527_01_43_26; phase 2 2026-11-01.
-- 2026-11-15: K6 camera top +25 % (Ron)
-- v0.7.0 (2026-12-15, uniform Heirloom controls): K2 Rows drives the columns too (S10 Columns Same / Flip),
-- K5 Swing moved to K3, K5 Palette (10 steps: Photo, Swap, then eight shared palettes from C_KPAL
-- recolouring the finished picture), K4 Flow renamed Speed, S11 defaults to Osc.  Latency 24 -> 28.
--
-- The photo: a glowing cyan cross beam (two arms crossing at the centre, slope ~0.23, a bright core
-- fading to dark teal at the frame edges) luma-keyed over a grid of colour bars (rows of 39 lines,
-- a 612 px period of three columns 305 / 230 / 77, the magenta / yellow / white / blue / olive /
-- maroon / navy / black table measured cell by cell, rows 6-9 and 22-25 torn 376 px sideways).
-- Brighter bars push into the beam (the bullet-shaped wedges left and right, the yellow sliver in
-- the core); a dark keyer outline runs along every cut.  Cells that show "through" carry a
-- mirrored contour field: red / black zebra stripes (a wavefolder on a smooth field) in the corners
-- and along the bottom, torn row by row, and green -> ochre -> red ramps near the centre.  The
-- zebra and the beam meet in a non-additive mix (salmon lines on teal).
--
--   K1  Angle     the beam's arm slope 0.02 .. 0.77 (0.23 = the photo)
--   K2  Rows      bipolar, each bar row its own height AND block size: left Scatter (per-row heights and
--                 block sizes x0.26 .. x3.5), right Lens (rows swell where the beam crosses, thin away
--                 from it; blocks swell around the beam line, the grid bulges); centre = the photo
--   K3  Swing     bipolar beam motion: right = the arms scissor (to +-86 % of the slope), left = the
--                 cross travels up through its period; centre = still (the photo)  (was K5)
--   K4  Speed     bipolar: the zebra contours stream, the bars roll (a quarter as fast) and the warp
--                 waves travel (centre still)
--   K5  Palette   10 steps: Photo, Swap (Cr and Cb exchanged: amber beam, blue zebra, cyan bars), then
--                 Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold recolouring the finished picture
--   K6  Camera    the camera's strength: one gain on the source luma (camera or Osc) before the slew,
--                 0 = none (the photo) .. 25 % = v0.6.0's fixed gain (one stripe of bend) .. 50 % x2
--                 .. 100 % x4; it bends the zebra contours and blooms the beam
--   S7  Bars      the colour bars (Off: the beam over the zebra field alone)
--   S8  Slip      Tear (the photo's torn rows) / Slip (every bar row slides at its own speed, the zebra
--                 row tears swing)
--   S9  Stack     the cross repeats at half the vertical period
--   S10 Columns   Same (the columns follow K2's side) / Flip (the columns take the other side: K2 left =
--                 rows Scatter + blocks Lens, right = rows Lens + blocks Scatter)
--   S11 Source    Video / Osc (default; Video: the camera's slewed luma bends the zebra contours and blooms the beam;
--                 Osc: a drifting diagonal triangle oscillator, mirrored about the cross, does the same)
--   P12 BEAM      the cross beam's brightness 0 .. 2 x, and its push on the zebra contours (the beam's
--                 level offsets the stripe phase, +-8 stripes, signed about the middle): 0 = no glow,
--                 the X drawn in the contours; 50 % = the photo; 100 % = the beam swallows the bars and
--                 shoves the contours.
--
-- Engine: per-field sequencer on one serial shift-add multiplier; per-line engine with its own serial
-- multiplier and a small ROM (row step, warp offsets, block step / start, slip, dy^2) and a table
-- engine that lerps the next line's zebra phase
-- (64 entries, value + slope) and amplitude / ramp (32 entries, even / odd banks) into ping-pong
-- line RAMs.  Pixel path: beam DDAs, the cross field t = d1 d2 / c^2 (d = dy -+ s dx); the beam
-- level in the log domain (log profile + log falloff + log gain + ridge + camera bloom, then an exp
-- ROM), the cell ROM, zebra lerp / mantissa-exponent gain / fold, key compare, colour per source in
-- YUV (beam colour ROM, shift-add red / green parts, YUV palette), outline, the K5 palette stage,
-- luma curve, output conditioning.  Latency 28 clocks in every mode (v0.7.0: + 4 for the K5 palette
-- stage).  Colours in the hardware convention (u = Cr, v = Cb).

-- K6 camera pass 2026-11-15: K6 = Camera (camera strength, new); K3 = Columns (was K6); K3 Warp fixed at 0 (C_KFIX_3).
-- The K3 glide channel now glides K6; the warp amplitudes are constant 0.  Osc gained a source (it had
-- no camera term, so K6 would have been dead in Osc mode).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.crossbeam_pkg.all;
use work.all;

architecture crossbeam of program_top is
    constant C_KFIX_3 : std_logic_vector(9 downto 0) := std_logic_vector(to_unsigned(0, 10));   -- K6 camera pass: fixed knob
    constant C_LAT   : integer := 28;   -- matches processing_delay_clks (v0.7.0: + 4 for the K5 palette stage)
    constant C_XC    : integer := 252032;   -- mirror / beam centre 984.5 px, Q.8
    -- colour-bar block coordinate: 2^17 units = 3 periods (1836 virtual px), so it wraps for free
    constant C_ANCH  : integer := 61931;    -- block coordinate at the centre (984.5 px)
    constant C_C0U   : integer := 70283;    -- 984.5 px in block units
    constant C_SHU   : integer := 26843;    -- the photo's 376 px row shift
    constant C_PB1   : integer := 43691;    -- period boundaries
    constant C_PB2   : integer := 87381;
    constant C_CA    : integer := 21774;    -- column cuts A | B | C within a period (305 / 535 px)
    constant C_CB    : integer := 38194;

    attribute no_rw_check : boolean;
    -- ROMs
    signal r_lra : unsigned(8 downto 0) := (others => '0');
    signal r_lrq : std_logic_vector(7 downto 0) := (others => '0');
    signal lr_d  : std_logic_vector(7 downto 0) := (others => '0');
    signal r_pta : unsigned(10 downto 0) := (others => '0');
    signal r_ptq : std_logic_vector(7 downto 0) := (others => '0');
    signal r_aga : unsigned(9 downto 0) := (others => '0');
    signal r_agq : std_logic_vector(15 downto 0) := (others => '0');
    signal r_cla : unsigned(8 downto 0) := (others => '0');
    signal r_clq : std_logic_vector(7 downto 0) := (others => '0');
    signal r_fa  : unsigned(8 downto 0) := (others => '0');
    signal r_fq  : std_logic_vector(10 downto 0) := (others => '0');
    signal r_axa : unsigned(7 downto 0) := (others => '0');
    signal r_axq : std_logic_vector(10 downto 0) := (others => '0');
    signal r_exa : unsigned(9 downto 0) := (others => '0');
    signal r_exq : std_logic_vector(7 downto 0) := (others => '0');
    signal r_gya : unsigned(7 downto 0) := (others => '0');
    signal r_gyq : std_logic_vector(29 downto 0) := (others => '0');

    -- line RAMs (ping-pong by line parity): zebra phase {value, slope}; amplitude / ramp even and odd
    type t_pl is array (0 to 127) of std_logic_vector(15 downto 0);
    signal pl : t_pl := (others => (others => '0'));
    attribute no_rw_check of pl : signal is true;
    signal pl_wa, pl_ra : unsigned(6 downto 0) := (others => '0');
    signal pl_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal pl_we : std_logic := '0';
    signal pl_q  : std_logic_vector(15 downto 0) := (others => '0');
    type t_ab is array (0 to 31) of std_logic_vector(15 downto 0);
    signal ae, ao : t_ab := (others => (others => '0'));
    attribute no_rw_check of ae : signal is true;
    attribute no_rw_check of ao : signal is true;
    signal ab_wa : unsigned(4 downto 0) := (others => '0');
    signal ae_ra, ao_ra : unsigned(4 downto 0) := (others => '0');
    signal ab_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal ae_we, ao_we : std_logic := '0';
    signal ae_q, ao_q : std_logic_vector(15 downto 0) := (others => '0');
    -- key line buffer (the previous line's beam-over-bar flag, for the outline)
    type t_wb is array (0 to 2047) of std_logic_vector(0 downto 0);
    signal wb : t_wb := (others => (others => '0'));
    attribute no_rw_check of wb : signal is true;
    signal wb_wa, wb_ra : unsigned(10 downto 0) := (others => '0');
    signal wb_wd : std_logic_vector(0 downto 0) := (others => '0');
    signal wb_q  : std_logic_vector(0 downto 0) := (others => '0');
    -- chroma delay-8 ring for the output conditioning (neutral at power-up, re-neutralised in vblank)
    type t_crg is array (0 to 15) of std_logic_vector(15 downto 0);
    signal crg : t_crg := (others => x"8080");
    attribute no_rw_check of crg : signal is true;
    signal cr_p, cr_wa, cr_ra : unsigned(3 downto 0) := (others => '0');
    signal cr_wd : std_logic_vector(15 downto 0) := x"8080";
    signal cr_q  : std_logic_vector(15 downto 0) := x"8080";

    -- timing
    signal t_xs  : unsigned(9 downto 0) := to_unsigned(256, 10);
    signal t_ys  : unsigned(10 downto 0) := to_unsigned(256, 11);
    signal t_dys : unsigned(10 downto 0) := to_unsigned(342, 11);
    signal t_dyt : unsigned(13 downto 0) := to_unsigned(1928, 14);
    signal t_xk  : unsigned(17 downto 0) := to_unsigned(87552, 18);
    signal t_dq  : unsigned(13 downto 0) := to_unsigned(1676, 14);
    signal t_incb : unsigned(15 downto 0) := to_unsigned(18276, 16);
    signal t_wfy : unsigned(9 downto 0) := (others => '0');

    -- zone / width
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc : unsigned(9 downto 0) := (others => '0');
    signal s_avq : std_logic := '0';
    signal s_hcnt, s_wmax, s_w : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- controls (glided Q.3: K1, K2 rows + columns, K6 camera, P12)
    type t_g is array(0 to 3) of unsigned(12 downto 0);
    signal s_g : t_g := (to_unsigned(289 * 8, 13), to_unsigned(512 * 8, 13), to_unsigned(512 * 8, 13),
                         to_unsigned(512 * 8, 13));
    signal gl_k, gl_o, gl_n : unsigned(12 downto 0) := (others => '0');
    signal gl_d : signed(13 downto 0) := (others => '0');
    signal gl_w : std_logic := '0';
    signal q_gon : std_logic := '0';
    signal q_gi : unsigned(2 downto 0) := (others => '0');
    signal q_gph : unsigned(1 downto 0) := (others => '0');
    signal s_s4, s_r5, s_l5 : std_logic := '0';
    signal s_m4, s_m5 : unsigned(8 downto 0) := (others => '0');
    signal f_bars, f_slip, f_stack, f_cfl, f_osc : std_logic := '0';
    -- K2 bipolar decode (left = Scatter) for the rows (f_k2s) and the columns (f_k6s: the same side, or the
    -- other under S10 Flip; one magnitude f_k2m), K3 warp amplitudes, P12 push gain
    signal f_k2s, f_k6s : std_logic := '0';
    signal f_k2m : unsigned(4 downto 0) := (others => '0');
    -- K5 Palette (v0.7.0, 10 steps): 0 Photo, 1 Swap (s_pal), 2..9 the shared steps (s_kpon) via C_KPAL
    signal s_pali : unsigned(3 downto 0) := (others => '0');
    signal s_k5p  : unsigned(13 downto 0) := (others => '0');   -- K5 x 10: step = bits 13..10
    signal s_pal, s_kpon : std_logic := '0';
    signal kp_a : unsigned(8 downto 0) := (others => '0');
    signal kp_q, kp_f : std_logic_vector(15 downto 0) := (others => '0');
    signal kp_y1, kp_y2, kp_y3, kp_yo : unsigned(10 downto 0) := to_unsigned(64, 11);
    signal kp_u1, kp_u2, kp_u3, kp_uo : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal kp_v1, kp_v2, kp_v3, kp_vo : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal f_ax  : unsigned(7 downto 0) := (others => '0');
    signal f_ay  : unsigned(12 downto 0) := (others => '0');
    signal f_kp  : signed(6 downto 0) := (others => '0');
    signal s_lf : unsigned(15 downto 0) := x"ACE1";

    -- serial multiplier
    signal q_p : unsigned(4 downto 0) := (others => '0');
    signal q_ld, q_st : std_logic := '0';
    signal q_wr : std_logic_vector(1 to 12) := (others => '0');
    -- K5 swing: scissor phase / triangle / products, travel
    signal f_sph : unsigned(15 downto 0) := (others => '0');
    signal f_tsg : std_logic := '0';
    signal f_at  : unsigned(8 downto 0) := (others => '0');
    signal f_k1e : unsigned(9 downto 0) := to_unsigned(289, 10);
    signal f_dyi : signed(18 downto 0) := to_signed(90491, 19);
    signal f_stk_d : std_logic := '0';
    signal f_tva : signed(19 downto 0) := (others => '0');
    -- warp wave phase at line 0 (Q.16 cycles), slip phase (block units)
    signal f_ph0 : unsigned(15 downto 0) := (others => '0');
    signal f_slp : unsigned(16 downto 0) := (others => '0');
    signal m_a : unsigned(19 downto 0) := (others => '0');
    signal m_b : unsigned(19 downto 0) := (others => '0');
    signal m_h : unsigned(19 downto 0) := (others => '0');
    signal m_l : unsigned(19 downto 0) := (others => '0');

    -- per-field values (power up at the 1080p defaults)
    signal f_s    : unsigned(11 downto 0) := to_unsigned(949, 12);
    signal f_ks   : unsigned(11 downto 0) := to_unsigned(79, 12);
    signal f_sdxm : unsigned(19 downto 0) := to_unsigned(78093, 20);
    signal f_sdx0 : signed(21 downto 0) := to_signed(-78093, 22);
    signal f_fst : unsigned(12 downto 0) := (others => '0');
    signal f_e0   : unsigned(23 downto 0) := to_unsigned(1488890, 24);   -- SDX0^2 / 2^12
    signal f_kk   : unsigned(23 downto 0) := to_unsigned(6241, 24);          -- kS^2
    signal f_f0   : signed(31 downto 0) := to_signed(-12332453, 32);         -- kS^2 - 2 SDXm kS
    signal f_lbm  : signed(12 downto 0) := to_signed(-1024, 13);
    signal f_pvq, f_pvh : signed(18 downto 0) := to_signed(250317, 19);
    signal f_dy0  : signed(18 downto 0) := to_signed(90491, 19);
    signal f_fl   : unsigned(15 downto 0) := (others => '0');     -- zebra flow phase, Q.16 of a stripe
    signal f_ro   : unsigned(20 downto 0) := (others => '0');     -- row roll, Q.16 rows mod 28

    -- per-line engine (next line) and committed line values.  ls counts the sequence: 1 advance,
    -- 2..9 row / ROM reads, then nine 32-clock serial-product windows, 309..310 combine
    signal ls    : unsigned(8 downto 0) := (others => '0');
    signal ls_init : std_logic := '0';
    signal n_q   : unsigned(20 downto 0) := (others => '0');
    signal n_dy  : signed(18 downto 0) := (others => '0');
    signal n_yq  : unsigned(21 downto 0) := (others => '0');
    signal n_yqw : unsigned(11 downto 0) := (others => '0');   -- warped table row, Q.6
    signal n_ph  : unsigned(15 downto 0) := (others => '0');
    signal n_bank : std_logic := '0';
    signal n_r   : unsigned(4 downto 0) := (others => '0');
    signal n_fyh : std_logic := '0';
    signal n_ady : unsigned(16 downto 0) := (others => '0');
    signal n_lens : signed(4 downto 0) := (others => '0');
    signal n_step : unsigned(15 downto 0) := to_unsigned(1676, 16);
    signal n_incb : unsigned(13 downto 0) := to_unsigned(1142, 14);
    signal n_sh  : std_logic := '0';
    signal n_tear : signed(10 downto 0) := (others => '0');
    signal n_bx0 : unsigned(16 downto 0) := (others => '0');
    -- the line engine's serial multiplier: signed 18-bit a x unsigned 17-bit b, 17 steps
    signal su_a  : signed(17 downto 0) := (others => '0');
    signal su_b  : unsigned(16 downto 0) := (others => '0');
    signal su_h  : signed(18 downto 0) := (others => '0');
    signal su_l  : unsigned(16 downto 0) := (others => '0');
    signal su_n  : unsigned(4 downto 0) := (others => '0');
    signal l_r   : unsigned(4 downto 0) := (others => '0');
    signal l_fyh, l_bank : std_logic := '0';
    signal l_dy2 : unsigned(21 downto 0) := (others => '0');
    signal l_ady : unsigned(16 downto 0) := (others => '0');
    signal l_tear : signed(10 downto 0) := (others => '0');
    signal l_bx0 : unsigned(20 downto 0) := (others => '0');
    signal l_incb : unsigned(13 downto 0) := to_unsigned(1142, 14);

    -- table engine (10 clocks per entry: two reads, serial radix-4 lerp, write)
    signal e_go, e_run : std_logic := '0';
    signal e_c   : unsigned(5 downto 0) := (others => '0');
    signal e_k   : unsigned(3 downto 0) := (others => '0');
    signal e_iy  : unsigned(4 downto 0) := (others => '0');
    signal e_iy1 : unsigned(4 downto 0) := (others => '0');
    signal e_f   : unsigned(5 downto 0) := (others => '0');
    signal e_bank, e_first : std_logic := '0';
    signal e_pd, e_pa, e_pprev : unsigned(7 downto 0) := (others => '0');
    signal e_ad, e_aa : std_logic_vector(15 downto 0) := (others => '0');
    signal e_dP, e_dP3 : signed(10 downto 0) := (others => '0');
    signal e_dA, e_dA3 : signed(8 downto 0) := (others => '0');
    signal e_dR, e_dR3, e_dG, e_dG3 : signed(7 downto 0) := (others => '0');
    signal e_xP : signed(16 downto 0) := (others => '0');
    signal e_xA : signed(14 downto 0) := (others => '0');
    signal e_xR, e_xG : signed(13 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- beam
    signal b_xv  : unsigned(19 downto 0) := (others => '0');
    signal b_sdx : signed(21 downto 0) := (others => '0');
    signal b_bx  : unsigned(20 downto 0) := (others => '0');   -- block coordinate, Q.4 units (wraps at 3 periods)
    signal b_pcf : unsigned(10 downto 0) := (others => '0');   -- free-running pixel clock: stage-k pixel x = pcf - k
    signal b_e   : signed(24 downto 0) := (others => '0');     -- SDX^2 / 2^12 (2nd-order DDA; dips below 0 near the centre)
    signal b_f   : signed(31 downto 0) := (others => '0');

    -- video luma above black (0..255), Osc = none
    signal v_y1 : unsigned(7 downto 0) := (others => '0');
    signal v_ys : unsigned(13 downto 0) := (others => '0');           -- 8 x the slewed, gained luma
    -- K6 camera gain (1/16, 0 .. 63, per field), the gained source luma, the Osc phase
    signal f_cg : unsigned(6 downto 0) := to_unsigned(40, 7);   -- K6 x1.25 / 16, 0 .. 78
    signal v_yg : unsigned(14 downto 0) := (others => '0');
    signal v_oph : unsigned(15 downto 0) := (others => '0');

    -- pixel path
    type t_u4 is array (natural range <>) of unsigned(3 downto 0);
    type t_u5 is array (natural range <>) of unsigned(4 downto 0);
    type t_u6 is array (natural range <>) of unsigned(5 downto 0);
    type t_u8a is array (natural range <>) of unsigned(7 downto 0);
    type t_u9 is array (natural range <>) of unsigned(8 downto 0);
    type t_sl is array (natural range <>) of std_logic;
    signal p1_adx : unsigned(9 downto 0) := (others => '0');
    signal p1_dif : signed(25 downto 0) := (others => '0');
    signal p1_asdx : unsigned(12 downto 0) := (others => '0');
    signal p1_bp : unsigned(1 downto 0) := (others => '0');
    signal p1_xi : unsigned(16 downto 0) := (others => '0');
    signal p2_u  : unsigned(9 downto 0) := (others => '0');
    signal p2_j  : unsigned(3 downto 0) := (others => '0');
    signal p2_ad : unsigned(24 downto 0) := (others => '0');
    signal p2_in : std_logic := '0';
    signal p2_darm : unsigned(11 downto 0) := (others => '0');
    signal p3_t  : unsigned(7 downto 0) := (others => '0');
    signal p3_in : std_logic := '0';
    signal p3_rr : unsigned(5 downto 0) := (others => '0');
    signal p3_fu : unsigned(3 downto 0) := (others => '0');
    signal p3_f2 : unsigned(4 downto 0) := (others => '0');
    signal p3_odd : std_logic := '0';
    signal p_fu  : t_u4(4 to 5) := (others => (others => '0'));
    signal p_f2  : t_u5(4 to 5) := (others => (others => '0'));
    signal p_odd : t_sl(4 to 5) := (others => '0');
    signal p_rr  : t_u6(4 to 7) := (others => (others => '0'));
    signal p4_lax, p5_lax, p6_lax : std_logic_vector(10 downto 0) := (others => '0');
    signal p5_pl, p5_ae, p5_ao : std_logic_vector(15 downto 0) := (others => '0');
    signal p5_cell : std_logic_vector(7 downto 0) := (others => '0');
    signal p6_lf : std_logic_vector(10 downto 0) := (others => '0');
    signal p6_pp : signed(13 downto 0) := (others => '0');
    signal p6_ai : unsigned(5 downto 0) := (others => '0');
    signal p6_rr, p6_gr : unsigned(4 downto 0) := (others => '0');
    signal p_cell : t_u8a(6 to 13) := (others => (others => '0'));
    signal p7_s1 : unsigned(10 downto 0) := (others => '0');
    signal p7_val : std_logic := '0';
    signal p7_pl : signed(14 downto 0) := (others => '0');
    signal p7_ag : unsigned(5 downto 0) := (others => '0');
    signal p7_lv : unsigned(6 downto 0) := (others => '0');
    signal p7_rl : unsigned(3 downto 0) := (others => '0');
    signal p_rrc, p_grc : t_u5(7 to 13) := (others => (others => '0'));
    signal p8_s2 : signed(12 downto 0) := (others => '0');
    signal p8_val : std_logic := '0';
    signal p8_b  : unsigned(7 downto 0) := (others => '0');     -- push field: the beam's log level
    signal p8_pl : unsigned(7 downto 0) := (others => '0');
    signal p_ag : t_u6(8 to 11) := (others => (others => '0'));
    signal p9_pl : unsigned(7 downto 0) := (others => '0');
    signal p9_pu : signed(16 downto 0) := (others => '0');
    signal p9_sat, p9_zero, p10_sat, p10_zero : std_logic := '0';
    signal p10_fr : unsigned(7 downto 0) := (others => '0');
    signal p11_g3 : unsigned(7 downto 0) := (others => '0');
    signal p11_st : unsigned(7 downto 0) := (others => '0');
    signal p12_sr, p13_zr : unsigned(7 downto 0) := (others => '0');
    signal p_isz, p_isr, p_win : t_sl(12 to 17) := (others => '0');
    signal p_isw : t_sl(12 to 13) := (others => '0');
    signal p14_gy, p14_gu, p14_gv : unsigned(9 downto 0) := (others => '0');
    signal p14_ry, p14_ru : unsigned(8 downto 0) := (others => '0');
    signal p14_rv : unsigned(7 downto 0) := (others => '0');
    signal p14_qy, p14_qu, p14_qv : unsigned(9 downto 0) := (others => '0');
    signal p14_py, p14_pu, p14_pv : unsigned(9 downto 0) := (others => '0');
    signal p15_y, p15_u, p15_v : signed(11 downto 0) := (others => '0');
    signal p11_rkey : unsigned(9 downto 0) := (others => '0');
    signal p16_y : unsigned(10 downto 0) := (others => '0');
    signal p16_u, p16_v : signed(11 downto 0) := (others => '0');
    signal p16_ed : std_logic := '0';
    signal p17_y : unsigned(10 downto 0) := to_unsigned(64, 11);
    signal s_h18 : signed(11 downto 0) := (others => '0');
    signal p17_u8, p17_v8 : unsigned(7 downto 0) := to_unsigned(128, 8);
    -- output conditioning
    signal s_boxu, s_boxv, s_boxud, s_boxvd : unsigned(10 downto 0) := to_unsigned(1024, 11);
    signal s_y18 : unsigned(10 downto 0) := to_unsigned(64, 11);
    signal s_y19, s_y20, s_y21, s_y22, s_y22x : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_yf23, s_y24 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u23, s_v23, s_u24, s_v24 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+1) pixel
    -- sync delay ring (C_LAT clocks): {0, field, vsync, hsync}
    type t_sr is array (0 to 31) of std_logic_vector(3 downto 0);
    signal sr : t_sr := (others => (others => '1'));
    attribute no_rw_check of sr : signal is true;
    signal sr_p, sr_wa, sr_ra : unsigned(4 downto 0) := (others => '0');
    signal sr_wd : std_logic_vector(3 downto 0) := (others => '1');
    signal sr_q, sr_q2 : std_logic_vector(3 downto 0) := (others => '1');

begin

    ---------------------------------------------------------------------------
    -- ROMs (registered address and output; a fabric copy follows each)
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_lrq <= C_LROM(to_integer(r_lra));
            r_ptq <= C_PT(to_integer(r_pta));
            r_agq <= C_AGR(to_integer(r_aga));
            r_clq <= C_CELL(to_integer(r_cla));
            r_fq  <= C_LF(to_integer(r_fa));
            r_axq <= C_LAX(to_integer(r_axa));
            r_exq <= C_EXP(to_integer(r_exa));
            r_gyq <= C_GYUV(to_integer(r_gya));
        end if;
    end process p_rom;

    p_pl : process(clk)
    begin
        if rising_edge(clk) then
            pl_q <= pl(to_integer(pl_ra));
            if pl_we = '1' then pl(to_integer(pl_wa)) <= pl_wd; end if;
        end if;
    end process p_pl;
    p_ae : process(clk)
    begin
        if rising_edge(clk) then
            ae_q <= ae(to_integer(ae_ra));
            if ae_we = '1' then ae(to_integer(ab_wa)) <= ab_wd; end if;
        end if;
    end process p_ae;
    p_ao : process(clk)
    begin
        if rising_edge(clk) then
            ao_q <= ao(to_integer(ao_ra));
            if ao_we = '1' then ao(to_integer(ab_wa)) <= ab_wd; end if;
        end if;
    end process p_ao;
    p_wb : process(clk)
    begin
        if rising_edge(clk) then
            wb_q <= wb(to_integer(wb_ra));
            wb(to_integer(wb_wa)) <= wb_wd;
        end if;
    end process p_wb;
    p_sr : process(clk)
    begin
        if rising_edge(clk) then
            sr_q <= sr(to_integer(sr_ra));
            sr(to_integer(sr_wa)) <= sr_wd;
        end if;
    end process p_sr;
    -- sync delay ring: written every clock, read C_LAT - 3 entries back, then two registers
    p_srctl : process(clk)
    begin
        if rising_edge(clk) then
            sr_p <= sr_p + 1;
            sr_wa <= sr_p;
            sr_wd <= '0' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            sr_ra <= sr_p - (C_LAT - 3);
            sr_q2 <= sr_q;
        end if;
    end process p_srctl;
    p_crg : process(clk)
    begin
        if rising_edge(clk) then
            cr_q <= crg(to_integer(cr_ra));
            crg(to_integer(cr_wa)) <= cr_wd;
        end if;
    end process p_crg;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one serial multiplier)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_id : integer range 0 to 15;
        variable v_x  : signed(10 downto 0);
        variable v_u  : unsigned(10 downto 0);
        variable v_ng : signed(13 downto 0);
        variable v_p  : integer range 0 to 31;
        variable v_ph : integer range 0 to 31;
        variable v_s  : unsigned(20 downto 0);
        variable v_pr : unsigned(39 downto 0);
        variable v_k  : unsigned(9 downto 0);
        variable v_d  : signed(10 downto 0);
        variable v_ro : unsigned(21 downto 0);
        variable v_t  : unsigned(14 downto 0);
        variable v_ke : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            v_id := to_integer(unsigned(registers_in(8)(3 downto 0)));
            t_xs <= unsigned(C_T_XS(v_id)); t_ys <= unsigned(C_T_YS(v_id));
            t_dys <= unsigned(C_T_DYS(v_id)); t_dyt <= unsigned(C_T_DYT(v_id));
            t_xk <= unsigned(C_T_XK(v_id)); t_dq <= unsigned(C_T_DQ(v_id));
            t_incb <= unsigned(C_T_INCB(v_id));
            t_wfy <= unsigned(C_T_WFY(v_id));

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
                -- K4 Speed bipolar, deadband 8; K3 Swing (was K5): right = scissor, left = travel
                v_x := signed(resize(unsigned(registers_in(3)), 11)) - 512;
                if v_x > 7 then s_s4 <= '0'; v_u := unsigned(v_x) - 8; s_m4 <= v_u(8 downto 0);
                elsif v_x < -7 then s_s4 <= '1'; v_u := unsigned(-v_x) - 8; s_m4 <= v_u(8 downto 0);
                else s_s4 <= '0'; s_m4 <= (others => '0'); end if;
                v_x := signed(resize(unsigned(registers_in(2)), 11)) - 512;
                if v_x > 7 then s_r5 <= '1'; s_l5 <= '0'; v_u := unsigned(v_x) - 8; s_m5 <= v_u(8 downto 0);
                elsif v_x < -7 then s_r5 <= '0'; s_l5 <= '1'; v_u := unsigned(-v_x) - 8; s_m5 <= v_u(8 downto 0);
                else s_r5 <= '0'; s_l5 <= '0'; s_m5 <= (others => '0'); end if;
                f_bars  <= registers_in(6)(0);
                f_slip  <= registers_in(6)(1);
                f_stack <= registers_in(6)(2);
                f_cfl   <= registers_in(6)(3);
                f_osc   <= registers_in(6)(4);
                -- K5 Palette: ten steps (step = knob x 10 / 1024); a new step is taken only an eighth of a step
                -- (13 counts) inside it, the two ends excepted.  The label index the firmware loads at start
                -- (0 = Photo) reads as step 0.
                if s_k5p(13 downto 10) /= s_pali
                   and (s_k5p(9 downto 7) /= "000" or s_k5p(13 downto 10) = 0)
                   and (s_k5p(9 downto 7) /= "111" or s_k5p(13 downto 10) = 9) then
                    s_pali <= s_k5p(13 downto 10);
                end if;
                -- zebra flow (Q.16 stripes) and row roll (a quarter of it, Q.16 rows mod 28) follow K4's
                -- sign; the warp wave travels a quarter as fast, one way
                if s_s4 = '1' then
                    f_fl <= f_fl - resize(f_fst, 16);
                    v_ro := ('0' & f_ro) - resize(f_fst(12 downto 2), 22);
                    if v_ro(21) = '1' then f_ro <= v_ro(20 downto 0) + to_unsigned(1835008, 21); else f_ro <= v_ro(20 downto 0); end if;
                else
                    f_fl <= f_fl + resize(f_fst, 16);
                    v_ro := ('0' & f_ro) + resize(f_fst(12 downto 2), 22);
                    if v_ro >= 1835008 then f_ro <= v_ro(20 downto 0) - to_unsigned(1835008, 21); else f_ro <= v_ro(20 downto 0); end if;
                end if;
                f_ph0 <= f_ph0 + resize(f_fst(12 downto 2), 16);
                -- scissor phase (rate 1.5 m5 per field); slip phase: 107 block units (1.5 px) per field
                if s_r5 = '1' then f_sph <= f_sph + resize(s_m5, 16) + resize(s_m5(8 downto 1), 16); end if;
                f_slp <= f_slp + 107;
                -- tear jitter LFSR (x^16 + x^14 + x^13 + x^11 + 1)
                if s_lf(0) = '1' then s_lf <= ('0' & s_lf(15 downto 1)) xor x"B400"; else s_lf <= '0' & s_lf(15 downto 1); end if;
            end if;

            -- K5 x 10 (step = the top 4 bits), registered every clock, read in the per-field block; the step's
            -- flags follow the latched step one clock later (in the same field)
            s_k5p <= shift_left(resize(unsigned(registers_in(4)), 14), 3) + shift_left(resize(unsigned(registers_in(4)), 14), 1);
            if s_pali = 1 then s_pal <= '1'; else s_pal <= '0'; end if;
            if s_pali >= 2 then s_kpon <= '1'; else s_kpon <= '0'; end if;

            -- glides: K1, K2, K6, P12 ease 1/8 of the gap per field (deadband 4); one channel per
            -- four zone clocks (4..19): select, difference, ease, write
            if s_zone = '1' and s_zc >= 4 and s_zc < 20 then q_gon <= '1'; else q_gon <= '0'; end if;
            q_gi <= s_zc(4 downto 2) - 1; q_gph <= s_zc(1 downto 0);
            if q_gon = '1' then
                case to_integer(q_gph) is
                    when 0 =>
                        case to_integer(q_gi) is
                            when 0 => gl_k <= unsigned(registers_in(0)) & "000"; gl_o <= s_g(0);
                            when 1 => gl_k <= unsigned(registers_in(1)) & "000"; gl_o <= s_g(1);
                            when 2 => gl_k <= unsigned(registers_in(5)) & "000"; gl_o <= s_g(2);
                            when others => gl_k <= unsigned(registers_in(7)) & "000"; gl_o <= s_g(3);
                        end case;
                    when 1 =>
                        gl_d <= signed(resize(gl_k, 14)) - signed(resize(gl_o, 14));
                    when 2 =>
                        v_ng := signed(resize(gl_o, 14)) + shift_right(gl_d, 3);
                        if gl_d > 31 or gl_d < -31 then gl_n <= unsigned(v_ng(12 downto 0)); else gl_n <= gl_k; end if;
                        if gl_d > 31 or gl_d < -31 or (gl_d /= 0 and (gl_k(12 downto 3) = 0 or gl_k(12 downto 3) = 1023)) then
                            gl_w <= '1';
                        else
                            gl_w <= '0';
                        end if;
                    when others =>
                        if gl_w = '1' then
                            case to_integer(q_gi) is
                                when 0 => s_g(0) <= gl_n;
                                when 1 => s_g(1) <= gl_n;
                                when 2 => s_g(2) <= gl_n;
                                when others => s_g(3) <= gl_n;
                            end case;
                        end if;
                end case;
            end if;

            -- P12 beam gain in the log domain (128 = x 2), less 8 octaves: 2 (p - 512) below the middle
            -- (0 = off), (p - 512) / 4 above; push gain (p - 512) / 8 (signed, +-8 stripes over the beam)
            v_k := s_g(3)(12 downto 3);
            v_d := signed(resize(v_k, 11)) - 512;
            if v_k(9) = '0' then f_lbm <= resize(shift_left(v_d, 1), 13) - 1024;
            else f_lbm <= resize(shift_right(v_d, 2), 13) - 1024; end if;
            f_kp <= v_d(9 downto 3);
            -- K1 arm slope 0.02 + 0.75 k (Q.12); K5 right swings k by +-at (clamped to the knob's range)
            v_k := s_g(0)(12 downto 3);
            if f_tsg = '1' then v_ke := signed(resize(v_k, 12)) + signed(resize(f_at, 12));
            else v_ke := signed(resize(v_k, 12)) - signed(resize(f_at, 12)); end if;
            if v_ke < 0 then f_k1e <= (others => '0');
            elsif v_ke > 1023 then f_k1e <= (others => '1');
            else f_k1e <= unsigned(v_ke(9 downto 0)); end if;
            f_s <= to_unsigned(82, 12) + resize(f_k1e & '0', 12) + resize(f_k1e, 12);
            -- K2 bipolar: magnitude (|k - 512| - 8) / 16 (0..31), left = Scatter.  The columns (v0.7.0: no
            -- knob of their own) take the same magnitude, on the same side (S10 Same) or the other (Flip)
            v_d := signed(resize(s_g(1)(12 downto 3), 11)) - 512;
            if v_d > 8 then f_k2s <= '0'; f_k6s <= f_cfl; v_u := unsigned(v_d) - 8; f_k2m <= v_u(8 downto 4);
            elsif v_d < -8 then f_k2s <= '1'; f_k6s <= not f_cfl; v_u := unsigned(-v_d) - 8; f_k2m <= v_u(8 downto 4);
            else f_k2s <= '0'; f_k6s <= '0'; f_k2m <= (others => '0'); end if;
            -- K3 warp fixed at 0 (the photo): no warp across or down
            f_ax <= (others => '0');
            f_ay <= (others => '0');
            -- K6 camera gain (1/16): K6 / 16, 0 .. 63 (16 = v0.6.0's fixed gain at 25 %)
            f_cg <= resize(s_g(2)(12 downto 7), 7) + resize(s_g(2)(12 downto 9), 7);   -- x1.25 (K6 top +25 %)
            if f_stack = '1' then
                f_pvq <= to_signed(125158, 19); f_pvh <= to_signed(62579, 19); f_dy0 <= to_signed(-34668, 19);
            else
                f_pvq <= to_signed(250317, 19); f_pvh <= to_signed(125158, 19); f_dy0 <= to_signed(90491, 19);
            end if;
            f_sdx0 <= -signed(resize(f_sdxm, 22));
            -- scissor triangle from the phase: sign (the magnitude goes straight to slot 1)
            if f_sph(15) = '1' then v_t := not f_sph(14 downto 0); else v_t := f_sph(14 downto 0); end if;
            f_tsg <= v_t(14);

            -- serial products: slot p = zc/32, phase 0 load, 1..20 step, 24 store
            --   1 scissor swing m5 |tri|   3 kS = xk s   4 SDXm = 337060 s   5 m4^2 (flow)   7 m5^2 (travel)
            --   9 SDXm^2   10 kS^2   11 SDXm kS
            v_p  := to_integer(s_zc(9 downto 5));
            v_ph := to_integer(s_zc(4 downto 0));
            q_p <= s_zc(9 downto 5);
            if s_zone = '1' and v_p >= 1 and v_p <= 11 and v_ph = 0 then q_ld <= '1'; else q_ld <= '0'; end if;
            if s_zone = '1' and v_p >= 1 and v_p <= 11 and v_ph >= 1 and v_ph <= 20 then q_st <= '1'; else q_st <= '0'; end if;
            for k in 1 to 12 loop
                if s_zone = '1' and v_p = k and v_ph = 24 then q_wr(k) <= '1'; else q_wr(k) <= '0'; end if;
            end loop;
            if q_ld = '1' then
                m_h <= (others => '0'); m_l <= (others => '0');
                case to_integer(q_p) is
                    when 1  => if v_t(14) = '1' then m_a <= resize(v_t(13 downto 0), 20); else m_a <= resize(not v_t(13 downto 0), 20); end if;
                               if s_r5 = '1' then m_b <= resize(s_m5, 20); else m_b <= (others => '0'); end if;
                    when 3  => m_a <= resize(t_xk, 20);     m_b <= resize(f_s, 20);
                    when 4  => m_a <= to_unsigned(337060, 20); m_b <= resize(f_s, 20);
                    when 5  => m_a <= resize(s_m4, 20);     m_b <= resize(s_m4, 20);
                    when 7  => m_a <= resize(s_m5, 20);     m_b <= resize(s_m5, 20);
                    when 9  => m_a <= resize(f_sdxm, 20);   m_b <= f_sdxm;
                    when 10 => m_a <= resize(f_ks, 20);     m_b <= resize(f_ks, 20);
                    when others => m_a <= resize(f_sdxm, 20); m_b <= resize(f_ks, 20);
                end case;
            end if;
            if q_st = '1' then
                if m_b(0) = '1' then v_s := resize(m_h, 21) + resize(m_a, 21); else v_s := resize(m_h, 21); end if;
                m_h <= v_s(20 downto 1);
                m_l <= v_s(0) & m_l(19 downto 1);
                m_b <= '0' & m_b(19 downto 1);
            end if;
            v_pr := m_h & m_l;
            if q_wr(1)  = '1' then f_at   <= v_pr(22 downto 14); end if;
            if q_wr(3)  = '1' then f_ks   <= v_pr(31 downto 20); end if;
            if q_wr(4)  = '1' then f_sdxm <= v_pr(31 downto 12); end if;
            -- flow 0.0173 m4^2 (Q.16 stripes per field: 0.4 stripes/s at the default 680)
            if q_wr(5)  = '1' then f_fst  <= resize(v_pr(17 downto 6), 13) + resize(v_pr(17 downto 9), 13); end if;
            -- travel 0.0098 m5^2 per field: line 0's beam dy climbs through the period; home when not left
            -- or on a Stack change
            if q_wr(7) = '1' then
                f_tva <= resize(f_dyi, 20) + signed(resize(v_pr(17 downto 7), 20)) + signed(resize(v_pr(17 downto 9), 20));
            end if;
            if q_wr(8) = '1' then
                f_stk_d <= f_stack;
                if s_l5 = '0' or f_stack /= f_stk_d then f_dyi <= f_dy0;
                elsif f_tva >= resize(f_pvh, 20) then f_dyi <= resize(f_tva - resize(f_pvq, 20), 19);
                else f_dyi <= resize(f_tva, 19); end if;
            end if;
            if q_wr(9)  = '1' then f_e0   <= v_pr(35 downto 12); end if;
            if q_wr(10) = '1' then f_kk   <= v_pr(23 downto 0); end if;
            -- square DDA start: F0 = kS^2 - 2 SDXm kS (its step 2 kS^2 is f_kk shifted)
            if q_wr(11) = '1' then f_f0 <= signed(resize(f_kk, 32)) - signed(v_pr(30 downto 0) & '0'); end if;

            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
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
    -- Per-line engine: the next line's row (K2 scaled step), beam dy, warped table
    -- row, tear (+ warp, slip swing), block step and start (K6 scale about the
    -- centre, slip), dy^2; line 0 in the vblank zone, then after each source avid
    -- rise (which commits the prepared line).  One serial multiplier in nine
    -- 32-clock windows and a line ROM; done by clock 311 (SD lines are 858)
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_q  : unsigned(21 downto 0);
        variable v_dy : signed(19 downto 0);
        variable v_j2 : unsigned(1 downto 0);
        variable v_ab : unsigned(18 downto 0);
        variable v_lz : unsigned(5 downto 0);
        variable v_sv : signed(18 downto 0);
        variable v_P  : signed(35 downto 0);
        variable v_yw : signed(12 downto 0);
        variable v_e  : unsigned(6 downto 0);
        variable v_z  : unsigned(6 downto 0);
        variable v_k  : integer range 0 to 15;
        variable v_ph : integer range 0 to 31;
    begin
        if rising_edge(clk) then
            e_go <= '0';
            -- sequence clock: started for line 0 in the vblank zone, then after each source avid rise
            if s_zone = '1' and s_zc = 900 then
                ls <= to_unsigned(1, 9); ls_init <= '1';
            elsif data_in.avid = '1' and s_avq = '0' then
                ls <= to_unsigned(1, 9); ls_init <= '0';
            elsif ls /= 0 then
                if ls = 311 then ls <= (others => '0'); else ls <= ls + 1; end if;
            end if;
            v_k := to_integer(ls(8 downto 5)); v_ph := to_integer(ls(4 downto 0));

            -- the serial multiplier: P = a x b in {su_h, su_l} after 17 steps
            if su_n /= 0 then
                if su_b(0) = '1' then v_sv := su_h + resize(su_a, 19); else v_sv := su_h; end if;
                su_h <= shift_right(v_sv, 1);
                su_l <= v_sv(0) & su_l(16 downto 1);
                su_b <= '0' & su_b(16 downto 1);
                su_n <= su_n - 1;
            end if;
            v_P := su_h & signed(su_l);

            -- window k (1..9): load the operands at phase 0 (ROM operands were read at the previous
            -- window's phase 28, or 20 for the scale factors), store at phase 20
            if v_ph = 0 and v_k >= 1 and v_k <= 9 then
                su_h <= (others => '0'); su_l <= (others => '0'); su_n <= to_unsigned(17, 5);
                case v_k is
                    when 1 => su_a <= resize(signed(lr_d), 18);       su_b <= resize(f_ay, 17);      -- warp down: sin
                    when 2 => su_a <= resize(signed(lr_d), 18);       su_b <= resize(f_ax, 17);      -- warp across: cos
                    when 3 =>                                                                         -- row scale exponent
                        if f_k2s = '1' then su_a <= resize(signed(lr_d(4 downto 0)), 18); else su_a <= resize(n_lens, 18); end if;
                        su_b <= resize(f_k2m, 17);
                    when 4 => su_a <= signed(resize(t_dq, 18));       su_b <= resize(unsigned(lr_d), 17);  -- row step
                    when 5 =>                                                                         -- block scale exponent
                        if f_k6s = '1' then su_a <= resize(signed(lr_d(4 downto 0)), 18); else su_a <= resize(n_lens, 18); end if;
                        su_b <= resize(f_k2m, 17);
                    when 6 => su_a <= signed(resize(t_incb, 18));     su_b <= resize(unsigned(lr_d), 17);  -- block step
                    when 7 => su_a <= to_signed(C_C0U, 18);           su_b <= resize(unsigned(lr_d), 17);  -- centre offset
                    when 8 => su_a <= resize(signed(lr_d(2 downto 0)), 18);                           -- slip: speed x phase
                              if f_slip = '1' then su_b <= f_slp; else su_b <= (others => '0'); end if;
                    when others => su_a <= signed(resize(n_ady, 18)); su_b <= n_ady;                 -- dy^2
                end case;
            end if;

            -- window 0: advance to the next line (or set up line 0), the row, |dy|, lens, tear
            if v_k = 0 and v_ph = 1 then
                if ls_init = '1' then
                    v_q := ('0' & f_ro) + to_unsigned(1835008 - 4869, 22);
                    if v_q >= 1835008 then n_q <= v_q(20 downto 0) - to_unsigned(1835008, 21); else n_q <= v_q(20 downto 0); end if;
                    n_dy <= f_dyi; n_yq <= (others => '0'); n_bank <= '0';
                    n_ph <= f_ph0;
                else
                    v_q := ('0' & n_q) + resize(n_step, 22);
                    if v_q >= 1835008 then n_q <= v_q(20 downto 0) - to_unsigned(1835008, 21); else n_q <= v_q(20 downto 0); end if;
                    v_dy := resize(n_dy, 20) + signed(resize(t_dys, 20));
                    if v_dy >= resize(f_pvh, 20) then n_dy <= resize(v_dy - resize(f_pvq, 20), 19); else n_dy <= resize(v_dy, 19); end if;
                    n_yq <= n_yq + resize(t_dyt, 22);
                    n_bank <= not n_bank;
                    n_ph <= n_ph + resize(t_wfy, 16);
                end if;
            end if;
            if v_k = 0 and v_ph = 2 then
                n_r <= n_q(20 downto 16);
                n_fyh <= n_q(15);
                v_ab := unsigned(abs(resize(n_dy, 19)));
                n_ady <= v_ab(16 downto 0);
            end if;
            if v_k = 0 and v_ph = 3 then
                -- lens weight: the distance from the beam line, 0..30 over half a period, minus 16
                if f_stack = '1' then v_lz := '0' & n_ady(15 downto 11); else v_lz := '0' & n_ady(16 downto 12); end if;
                n_lens <= signed(v_lz(4 downto 0) xor "10000");
                n_sh <= C_SHIFT(to_integer(n_r))(0);
                -- the zebra u offset starts as the photo's per-row tear + jitter (-1..2); warp and slip add on
                case to_integer(n_r(2 downto 0)) is
                    when 0 => v_j2 := s_lf(1 downto 0);   when 1 => v_j2 := s_lf(3 downto 2);
                    when 2 => v_j2 := s_lf(5 downto 4);   when 3 => v_j2 := s_lf(7 downto 6);
                    when 4 => v_j2 := s_lf(9 downto 8);   when 5 => v_j2 := s_lf(11 downto 10);
                    when 6 => v_j2 := s_lf(13 downto 12); when others => v_j2 := s_lf(15 downto 14);
                end case;
                n_tear <= resize(signed(C_TEAR(to_integer(n_r))), 11) + signed(resize(v_j2, 11)) - 1;
            end if;

            -- line ROM reads: operands for the next window
            if v_ph = 28 then
                case v_k is
                    when 0 => r_lra <= '1' & n_ph(15 downto 8);                                   -- sin
                    when 1 => r_lra <= '1' & (n_ph(15 downto 14) + 1) & n_ph(13 downto 8);        -- cos
                    when 2 => r_lra <= "0100" & n_r;                                             -- K2 weight
                    when 4 => r_lra <= "0101" & n_r;                                             -- K6 weight
                    when 7 => r_lra <= "0110" & n_r;                                             -- slip speed
                    when others => null;
                end case;
            end if;

            -- stores at phase 20
            if v_ph = 20 then
                v_e := unsigned(v_P(9 downto 3));                 -- scale exponent e = k g / 8 (-62..58)
                case v_k is
                    when 1 =>
                        -- warp down: the table row (Q.6) + Ay sin / 2^11, clamped at the top
                        v_yw := signed('0' & n_yq(21 downto 10)) + resize(v_P(21 downto 11), 13);
                        if v_yw < 0 then n_yqw <= (others => '0'); else n_yqw <= unsigned(v_yw(11 downto 0)); end if;
                    when 2 => n_tear <= n_tear + resize(v_P(16 downto 7), 11);       -- warp across
                    when 3 | 5 => r_lra <= "00" & (not v_e(6)) & v_e(5 downto 0);  -- factor 64 * 2^(e / 32)
                    when 4 => n_step <= unsigned(v_P(21 downto 6));
                    when 6 => n_incb <= unsigned(v_P(23 downto 10));
                    when 7 => n_bx0 <= to_unsigned(C_ANCH, 17) - unsigned(v_P(22 downto 6));  -- centre anchor
                    when 8 =>
                        -- slip: the row slides by speed x phase (mod 3 periods); the zebra row swings 0..127 px
                        n_bx0 <= n_bx0 + unsigned(v_P(16 downto 0));
                        v_z := unsigned(v_P(15 downto 9));
                        if v_P(16) = '1' then v_z := not v_z; end if;
                        n_tear <= n_tear + signed(resize(v_z, 11));
                    when others => null;
                end case;
            end if;
            if v_k = 1 and v_ph = 21 then e_go <= '1'; end if;
            if v_k = 7 and v_ph = 21 and n_sh = '1' then n_bx0 <= n_bx0 - C_SHU; end if;   -- the photo's row shift
            -- line ROM output, then a fabric copy
            lr_d <= r_lrq;

            if data_in.avid = '1' and s_avq = '0' then
                l_r <= n_r; l_fyh <= n_fyh; l_tear <= n_tear;
                l_bx0 <= n_bx0 & "0000"; l_incb <= n_incb;
                l_dy2 <= unsigned(v_P(33 downto 12)); l_ady <= n_ady;     -- dy^2 stays in the multiplier
                l_bank <= n_bank;
            end if;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- Table engine: the next line's zebra phase (64 x {value, slope}) and the
    -- amplitude / ramp line (32 entries, even / odd banks), each lerped between two
    -- table rows.  10 clocks per entry (k): 0/1 row addresses, 3 hold row iy,
    -- 4 differences (and 3x), 5..7 radix-4 serial product with the fraction,
    -- 8 values and writes, 9 last zebra word; 640 clocks per line (SD: 858)
    ---------------------------------------------------------------------------
    p_tab : process(clk)
        variable v_v  : signed(17 downto 0);
        variable v_sl : signed(9 downto 0);
        variable v_a  : signed(15 downto 0);
        variable v_fb : unsigned(1 downto 0);
        variable v_tP : signed(10 downto 0);
        variable v_tA : signed(8 downto 0);
        variable v_tR, v_tG : signed(7 downto 0);
    begin
        if rising_edge(clk) then
            pl_we <= '0'; ae_we <= '0'; ao_we <= '0';
            if e_go = '1' then
                e_run <= '1'; e_c <= (others => '0'); e_k <= (others => '0'); e_first <= '1';
                e_iy <= n_yqw(10 downto 6); e_f <= n_yqw(5 downto 0); e_bank <= n_bank;
                if n_yqw(11 downto 6) >= 31 then e_iy <= to_unsigned(31, 5); e_iy1 <= to_unsigned(31, 5);
                else e_iy1 <= n_yqw(10 downto 6) + 1; end if;
            elsif e_run = '1' then
                if e_k = 9 then
                    e_k <= (others => '0'); e_c <= e_c + 1;
                    if e_c = 63 then e_run <= '0'; end if;
                else
                    e_k <= e_k + 1;
                end if;
                case to_integer(e_k) is
                    when 0 => r_pta <= e_iy & e_c;  r_aga <= e_iy & e_c(4 downto 0);
                    when 1 => r_pta <= e_iy1 & e_c; r_aga <= e_iy1 & e_c(4 downto 0);
                    when 3 => e_pa <= e_pd; e_aa <= e_ad;
                    when 4 =>
                        v_tP := signed(resize(e_pd, 11)) - signed(resize(e_pa, 11));
                        e_dP <= v_tP; e_dP3 <= shift_left(v_tP, 2) - v_tP;
                        v_tA := signed(resize(unsigned(e_ad(15 downto 10)), 9)) - signed(resize(unsigned(e_aa(15 downto 10)), 9));
                        e_dA <= v_tA; e_dA3 <= shift_left(v_tA, 2) - v_tA;
                        v_tR := signed(resize(unsigned(e_ad(9 downto 5)), 8)) - signed(resize(unsigned(e_aa(9 downto 5)), 8));
                        e_dR <= v_tR; e_dR3 <= shift_left(v_tR, 2) - v_tR;
                        v_tG := signed(resize(unsigned(e_ad(4 downto 0)), 8)) - signed(resize(unsigned(e_aa(4 downto 0)), 8));
                        e_dG <= v_tG; e_dG3 <= shift_left(v_tG, 2) - v_tG;
                        e_xP <= (others => '0'); e_xA <= (others => '0'); e_xR <= (others => '0'); e_xG <= (others => '0');
                    when 5 | 6 | 7 =>
                        if e_k = 5 then v_fb := e_f(5 downto 4); elsif e_k = 6 then v_fb := e_f(3 downto 2); else v_fb := e_f(1 downto 0); end if;
                        case to_integer(v_fb) is
                            when 0 => e_xP <= shift_left(e_xP, 2); e_xA <= shift_left(e_xA, 2); e_xR <= shift_left(e_xR, 2); e_xG <= shift_left(e_xG, 2);
                            when 1 => e_xP <= shift_left(e_xP, 2) + e_dP; e_xA <= shift_left(e_xA, 2) + e_dA;
                                      e_xR <= shift_left(e_xR, 2) + e_dR; e_xG <= shift_left(e_xG, 2) + e_dG;
                            when 2 => e_xP <= shift_left(e_xP, 2) + shift_left(resize(e_dP, 17), 1); e_xA <= shift_left(e_xA, 2) + shift_left(resize(e_dA, 15), 1);
                                      e_xR <= shift_left(e_xR, 2) + shift_left(resize(e_dR, 14), 1); e_xG <= shift_left(e_xG, 2) + shift_left(resize(e_dG, 14), 1);
                            when others => e_xP <= shift_left(e_xP, 2) + e_dP3; e_xA <= shift_left(e_xA, 2) + e_dA3;
                                      e_xR <= shift_left(e_xR, 2) + e_dR3; e_xG <= shift_left(e_xG, 2) + e_dG3;
                        end case;
                    when 8 =>
                        v_v := signed(resize(e_pa, 18)) + resize(shift_right(e_xP, 6), 18);
                        if e_first = '0' then
                            v_sl := signed('0' & std_logic_vector(v_v(7 downto 0))) - signed(resize(e_pprev, 10));
                            if v_sl > 127 then v_sl := to_signed(127, 10); elsif v_sl < -128 then v_sl := to_signed(-128, 10); end if;
                            pl_wa <= e_bank & (e_c - 1);
                            pl_wd <= std_logic_vector(e_pprev) & std_logic_vector(v_sl(7 downto 0));
                            pl_we <= '1';
                        end if;
                        e_first <= '0';
                        e_pprev <= unsigned(v_v(7 downto 0));
                        if e_c < 32 then
                            v_a := signed(resize(unsigned(e_aa(15 downto 10)), 16)) + resize(shift_right(e_xA, 6), 16);
                            ab_wd(15 downto 10) <= std_logic_vector(v_a(5 downto 0));
                            v_a := signed(resize(unsigned(e_aa(9 downto 5)), 16)) + resize(shift_right(e_xR, 6), 16);
                            ab_wd(9 downto 5) <= std_logic_vector(v_a(4 downto 0));
                            v_a := signed(resize(unsigned(e_aa(4 downto 0)), 16)) + resize(shift_right(e_xG, 6), 16);
                            ab_wd(4 downto 0) <= std_logic_vector(v_a(4 downto 0));
                            ab_wa <= e_bank & e_c(4 downto 1);
                            if e_c(0) = '0' then ae_we <= '1'; else ao_we <= '1'; end if;
                        end if;
                    when 9 =>
                        if e_c = 63 then
                            pl_wa <= e_bank & "111111"; pl_wd <= std_logic_vector(e_pprev) & x"00"; pl_we <= '1';
                        end if;
                    when others => null;
                end case;
            end if;
            -- ROM output, then fabric copies
            e_pd <= unsigned(r_ptq); e_ad <= r_agq;
        end if;
    end process p_tab;

    ---------------------------------------------------------------------------
    -- Beam DDAs: virtual x (Q.8), s dx (Q.8 of c / 256 units), block x (Q.4 units, per-line step);
    -- a free-running pixel clock (stage-k pixel x = pcf - k) for the key line buffer
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                b_xv <= (others => '0'); b_sdx <= f_sdx0; b_bx <= l_bx0; b_pcf <= (others => '0');
                b_e <= signed(resize(f_e0, 25)); b_f <= f_f0;
            else
                b_pcf <= b_pcf + 1;
                if g_avid = '1' then
                    b_xv <= b_xv + resize(t_xs, 20);
                    b_sdx <= b_sdx + signed(resize(f_ks, 22));
                    b_e <= b_e + resize(shift_right(b_f, 12), 25);
                    b_f <= b_f + signed(resize(f_kk & '0', 32));
                    b_bx <= b_bx + resize(l_incb, 21);
                end if;
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Pixel path
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_dx  : signed(20 downto 0);
        variable v_ad  : unsigned(20 downto 0);
        variable v_d   : signed(19 downto 0);
        variable v_u   : signed(11 downto 0);
        variable v_c   : unsigned(1 downto 0);
        variable v_dd  : signed(13 downto 0);
        variable v_i2  : unsigned(5 downto 0);
        variable v_lo, v_hi : std_logic_vector(15 downto 0);
        variable v_l   : signed(13 downto 0);
        variable v_a   : unsigned(7 downto 0);
        variable v_5a  : signed(10 downto 0);
        variable v_sr  : unsigned(13 downto 0);
        variable v_o   : unsigned(7 downto 0);
        variable v_code : unsigned(3 downto 0);
        variable v_kc  : unsigned(3 downto 0);
        variable v_key : unsigned(9 downto 0);
        variable v_rs  : unsigned(8 downto 0);
        variable v_isz, v_isr, v_isw, v_win : std_logic;
        variable v_ri  : unsigned(7 downto 0);
        variable v_r18 : unsigned(17 downto 0);
        variable v_pw  : std_logic_vector(29 downto 0);
        variable v_gq  : std_logic_vector(29 downto 0);
        variable v_ed  : std_logic;
        variable v_y, v_cu, v_cv : signed(11 downto 0);
        variable v_t15 : signed(14 downto 0);
        variable v_yc  : unsigned(10 downto 0);
        variable v_yh  : unsigned(10 downto 0);
        variable v_yp  : unsigned(19 downto 0);
        variable v_sc  : unsigned(11 downto 0);
        variable v_sy  : unsigned(11 downto 0);
        variable v_dl  : unsigned(9 downto 0);
        variable v_vy  : unsigned(9 downto 0);
        variable v_vy2 : unsigned(8 downto 0);
        variable v_li  : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            -- camera luma above black, 0..255 (x 0.293); Osc = none.  Untapped delay: the camera
            -- reaches the zebra and the bloom a few pixels late (invisible in a contour bend).
            -- Osc: a diagonal triangle oscillator (512 virtual px, mirrored about the cross line by |dy|),
            -- drifting with the K4 flow (the old warp phase)
            v_oph <= b_xv(16 downto 1) + l_ady(16 downto 1) + f_ph0;
            if f_osc = '1' then
                if v_oph(15) = '1' then v_y1 <= not v_oph(14 downto 7); else v_y1 <= v_oph(14 downto 7); end if;
            elsif unsigned(data_in.y) <= 64 then
                v_y1 <= (others => '0');
            else
                v_vy := resize(unsigned(data_in.y) - 64, 10);
                v_vy2 := resize(v_vy(9 downto 2), 9) + resize(v_vy(9 downto 5), 9) + resize(v_vy(9 downto 6), 9);
                if v_vy2(8) = '1' then v_y1 <= to_unsigned(255, 8); else v_y1 <= v_vy2(7 downto 0); end if;
            end if;
            -- the K6 camera gain in its own stage (camera or Osc), then the horizontal slew (an analog
            -- low-pass, ~8 px): s += y g/16 - s/8
            v_yg <= v_y1 * f_cg;
            v_ys <= v_ys + resize(v_yg(14 downto 4), 14) - resize(v_ys(13 downto 3), 14);

            -- 1: |dx|; dy^2 - (s dx)^2 (Q.16 of c / 256 units); |s dx|; block period and offset
            -- (magnitudes by one's complement: off by one fine unit, invisible)
            v_dx := signed('0' & b_xv) - C_XC;
            if v_dx < 0 then v_ad := unsigned(not v_dx); else v_ad := unsigned(v_dx); end if;
            p1_adx <= v_ad(17 downto 8);
            p1_dif <= signed(resize(l_dy2, 26)) - resize(b_e, 26);
            if b_sdx(21) = '1' then p1_asdx <= unsigned(not b_sdx(20 downto 8)); else p1_asdx <= unsigned(b_sdx(20 downto 8)); end if;
            if b_bx(20 downto 4) >= C_PB2 then p1_bp <= "10"; p1_xi <= b_bx(20 downto 4) - C_PB2;
            elsif b_bx(20 downto 4) >= C_PB1 then p1_bp <= "01"; p1_xi <= b_bx(20 downto 4) - C_PB1;
            else p1_bp <= "00"; p1_xi <= b_bx(20 downto 4); end if;

            -- 2: folded, torn u; block column; |dy^2 - (s dx)^2|; arm distance ||dy| - |s dx||; falloff ROM address
            v_u := signed(resize(p1_adx, 12)) + resize(l_tear, 12);
            if v_u < 0 then p2_u <= (others => '0');
            elsif v_u > 1023 then p2_u <= (others => '1');
            else p2_u <= unsigned(v_u(9 downto 0)); end if;
            if p1_xi >= C_CB then v_c := "10"; elsif p1_xi >= C_CA then v_c := "01"; else v_c := "00"; end if;
            p2_j <= resize(p1_bp & '0', 4) + resize(p1_bp, 4) + resize(v_c, 4);
            if p1_dif < 0 then p2_ad <= unsigned(not p1_dif(24 downto 0)); p2_in <= '1';
            else p2_ad <= unsigned(p1_dif(24 downto 0)); p2_in <= '0'; end if;
            v_dd := signed('0' & l_ady(16 downto 8)) - signed('0' & p1_asdx);
            if v_dd < 0 then p2_darm <= resize(unsigned(not v_dd), 12); else p2_darm <= resize(unsigned(v_dd), 12); end if;
            if p1_adx(9 downto 2) = 255 then r_axa <= to_unsigned(255, 8); else r_axa <= p1_adx(9 downto 2); end if;

            -- 3: t = |dy^2 - (s dx)^2| / 2^24 (clamped), inside flag; ridge; line RAM and cell ROM addresses
            if p2_ad(24 downto 20) /= 0 then p3_t <= (others => '1'); else p3_t <= p2_ad(19 downto 12); end if;
            p3_in <= p2_in;
            if p2_darm < 60 then p3_rr <= resize(to_unsigned(60, 12) - p2_darm, 6); else p3_rr <= (others => '0'); end if;
            pl_ra <= l_bank & p2_u(9 downto 4);
            v_i2 := ('0' & p2_u(9 downto 5)) + 1;
            if v_i2(5) = '1' then ae_ra <= l_bank & "1111"; else ae_ra <= l_bank & v_i2(4 downto 1); end if;
            ao_ra <= l_bank & p2_u(9 downto 6);
            r_cla <= l_r & p2_j;
            p3_fu <= p2_u(3 downto 0); p3_f2 <= p2_u(4 downto 0); p3_odd <= p2_u(5);

            -- 4: log-profile ROM address; (line RAM / cell / log-falloff ROM output registers)
            r_fa <= p3_in & p3_t;
            p4_lax <= r_axq;
            p_fu(4) <= p3_fu; p_f2(4) <= p3_f2; p_odd(4) <= p3_odd; p_rr(4) <= p3_rr;

            -- 5: fabric copies of the line RAMs and the cell ROM
            p5_pl <= pl_q; p5_ae <= ae_q; p5_ao <= ao_q; p5_cell <= r_clq; p5_lax <= p4_lax;
            p_fu(5) <= p_fu(4); p_f2(5) <= p_f2(4); p_odd(5) <= p_odd(4); p_rr(5) <= p_rr(4);

            -- 6: log-profile copy; zebra phase lerp (value + slope x fu); amplitude / ramp lerps
            p6_lf <= r_fq; p6_lax <= p5_lax;
            p6_pp <= shift_left(resize(signed('0' & p5_pl(15 downto 8)), 14), 4) + resize(signed(p5_pl(7 downto 0)) * signed('0' & p_fu(5)), 14);
            if p_odd(5) = '1' then v_lo := p5_ao; v_hi := p5_ae; else v_lo := p5_ae; v_hi := p5_ao; end if;
            v_l := signed(resize(unsigned(v_lo(15 downto 10)), 14)) + shift_right(resize((signed('0' & v_hi(15 downto 10)) - signed('0' & v_lo(15 downto 10))) * signed('0' & p_f2(5)(4 downto 2)), 14), 3);
            p6_ai <= unsigned(v_l(5 downto 0));
            v_l := signed(resize(unsigned(v_lo(9 downto 5)), 14)) + shift_right(resize((signed('0' & v_hi(9 downto 5)) - signed('0' & v_lo(9 downto 5))) * signed('0' & p_f2(5)(4 downto 2)), 14), 3);
            p6_rr <= unsigned(v_l(4 downto 0));
            v_l := signed(resize(unsigned(v_lo(4 downto 0)), 14)) + shift_right(resize((signed('0' & v_hi(4 downto 0)) - signed('0' & v_lo(4 downto 0))) * signed('0' & p_f2(5)(4 downto 2)), 14), 3);
            p6_gr <= unsigned(v_l(4 downto 0));
            p_cell(6) <= unsigned(p5_cell); p_rr(6) <= p_rr(5);

            -- 7: log beam = log falloff + log profile; zebra + slewed camera (1 stripe full scale); amplitude
            -- gamma; ramp key sum; camera bloom log
            p7_s1 <= resize(unsigned(p6_lax(9 downto 0)), 11) + resize(unsigned(p6_lf(9 downto 0)), 11);
            p7_val <= p6_lax(10) and p6_lf(10);
            p7_pl <= resize(p6_pp, 15) + signed(resize(v_ys(13 downto 3), 15));
            p7_ag <= unsigned(C_AG6(to_integer(p6_ai)));
            if v_ys(13 downto 11) /= "000" then v_li := (others => '1'); else v_li := v_ys(10 downto 6); end if;
            p7_lv <= unsigned(C_LV(to_integer(v_li)));
            p7_rl <= resize(p_rr(6)(5 downto 3), 4) + resize(p_rr(6)(5 downto 4), 4);
            p_rrc(7) <= p6_rr; p_grc(7) <= p6_gr;
            p_cell(7) <= p_cell(6); p_rr(7) <= p_rr(6);

            -- 8: log beam - 8 octaves + P12 gain + ridge + bloom; push field B = the log beam from 3 octaves
            -- below the visible level (0..255, P12-independent), stripe phase
            p8_s2 <= (signed(resize(p7_s1, 13)) + f_lbm) + (signed(resize(p7_rl, 13)) + signed(resize(p7_lv, 13)));
            p8_val <= p7_val;
            if p7_val = '0' or p7_s1(10 downto 3) < 80 then p8_b <= (others => '0');
            elsif p7_s1(10 downto 3) >= 207 then p8_b <= to_unsigned(127, 8);
            else p8_b <= p7_s1(10 downto 3) - 80; end if;
            p8_pl <= unsigned(p7_pl(7 downto 0));
            p_ag(8) <= p7_ag;

            -- 9: exp ROM address (clamped); push = B x P12 gain; stripe phase + flow
            p9_zero <= '0'; p9_sat <= '0';
            if p8_val = '0' or p8_s2 < 0 then r_exa <= (others => '0'); p9_zero <= '1';
            elsif p8_s2 > 1023 then r_exa <= (others => '1'); p9_sat <= '1';
            else r_exa <= unsigned(p8_s2(9 downto 0)); end if;
            p9_pu <= resize(signed(p8_b) * f_kp, 17);
            p9_pl <= p8_pl + f_fl(15 downto 8);

            -- 10: (exp ROM output register) stripe phase + push (B kp / 4, 1/256 stripe)
            p10_fr <= p9_pl + unsigned(p9_pu(9 downto 2));
            p10_zero <= p9_zero; p10_sat <= p9_sat;

            -- 11: beam level G3; stripe profile clip(5 |f - 128| - 192)
            if p10_zero = '1' then p11_g3 <= (others => '0');
            elsif p10_sat = '1' then p11_g3 <= (others => '1');
            else p11_g3 <= unsigned(r_exq); end if;
            if p10_fr(7) = '1' then v_a := p10_fr - 128; else v_a := 128 - p10_fr; end if;
            v_5a := signed(resize(v_a & "00", 11)) + signed(resize(v_a, 11)) - 192;
            if v_5a < 0 then p11_st <= (others => '0');
            elsif v_5a > 255 then p11_st <= (others => '1');
            else p11_st <= unsigned(v_5a(7 downto 0)); end if;
            v_rs := resize(p_rrc(10) & "000", 9) + resize(p_grc(10) & "000", 9);
            p11_rkey <= resize(v_rs, 10) + resize(v_rs(8 downto 3), 10);

            -- 12: zebra stripe x amplitude; layer decode; key compare; beam colour ROM address
            v_sr := p11_st * p_ag(11);
            p12_sr <= v_sr(13 downto 6);
            v_code := p_cell(11)(7 downto 4); v_kc := p_cell(11)(3 downto 0);
            v_isz := '0'; v_isr := '0'; v_isw := '0';
            if f_bars = '0' or v_code = 10 then v_isz := '1';
            elsif v_code = 9 or (v_code = 11 and l_fyh = '0') then v_isr := '1';
            elsif v_code = 11 then v_isw := '1'; end if;
            if v_isr = '1' then v_key := p11_rkey;
            elsif v_isw = '1' or v_kc = 15 then v_key := (others => '1');
            else v_key := resize(v_kc & "1000", 10); end if;
            if v_isz = '0' and resize(p11_g3, 10) > v_key then v_win := '1'; else v_win := '0'; end if;
            p_isz(12) <= v_isz; p_isr(12) <= v_isr; p_isw(12) <= v_isw; p_win(12) <= v_win;
            if v_isz = '1' and p11_g3 < 9 then r_gya <= to_unsigned(9, 8); else r_gya <= p11_g3; end if;

            -- 13: (beam colour ROM output register) zebra red
            v_o := p12_sr;
            p13_zr <= to_unsigned(12, 8) + v_o - resize(v_o(7 downto 3), 8);

            -- 14: beam colour copy; red part (zebra red or ramp red) and ramp green part; palette
            p14_gy <= unsigned(r_gyq(29 downto 20)); p14_gu <= unsigned(r_gyq(19 downto 10)); p14_gv <= unsigned(r_gyq(9 downto 0));
            if p_isz(13) = '1' then v_ri := p13_zr; else v_ri := p_rrc(13) & "000"; end if;
            v_r18 := shift_left(resize(v_ri, 18), 8) + shift_left(resize(v_ri, 18), 6) + shift_left(resize(v_ri, 18), 2);   -- 324 v (263 x 16/13)
            p14_ry <= v_r18(16 downto 8);
            v_r18 := shift_left(resize(v_ri, 18), 9) - shift_left(resize(v_ri, 18), 6) + shift_left(resize(v_ri, 18), 1);   -- 450 v
            p14_ru <= v_r18(16 downto 8);
            v_r18 := shift_left(resize(v_ri, 18), 7) + shift_left(resize(v_ri, 18), 4) + shift_left(resize(v_ri, 18), 3);   -- 152 v
            p14_rv <= v_r18(15 downto 8);
            v_gq := C_GRQ(to_integer(p_grc(13)));                                                    -- 516 x 8 x 16/13 g etc.
            p14_qy <= unsigned(v_gq(29 downto 20)); p14_qu <= unsigned(v_gq(19 downto 10)); p14_qv <= unsigned(v_gq(9 downto 0));
            if p_isw(13) = '1' then v_pw := C_PYUV(4); else v_pw := C_PYUV(to_integer(p_cell(13)(7 downto 4))); end if;
            p14_py <= unsigned(v_pw(29 downto 20)); p14_pu <= unsigned(v_pw(19 downto 10)); p14_pv <= unsigned(v_pw(9 downto 0));

            -- 15: composite (zebra: beam colour + red part, i.e. max per channel; beam over bars / ramps
            -- where it wins the key; ramps; bars)
            if p_isz(14) = '1' then
                p15_y <= signed(resize(p14_gy, 12)) + signed(resize(p14_ry, 12));
                p15_u <= signed(resize(p14_gu, 12)) + signed(resize(p14_ru, 12));
                p15_v <= signed(resize(p14_gv, 12)) - signed(resize(p14_rv, 12));
            elsif p_win(14) = '1' then
                p15_y <= signed(resize(p14_gy, 12)); p15_u <= signed(resize(p14_gu, 12)); p15_v <= signed(resize(p14_gv, 12));
            elsif p_isr(14) = '1' then
                p15_y <= signed(resize(p14_ry, 12)) + signed(resize(p14_qy, 12));
                p15_u <= signed(resize(p14_ru, 12)) + signed(resize(p14_qu, 12));
                p15_v <= signed(resize(p14_qv, 12)) - signed(resize(p14_rv, 12));
            else
                p15_y <= signed(resize(p14_py, 12)); p15_u <= signed(resize(p14_pu, 12)); p15_v <= signed(resize(p14_pv, 12));
            end if;
            -- key line buffer: read the stage-13 pixel's x (its flag arrives as it reaches stage 15);
            -- write the stage-17 pixel's flag four clocks after its read
            wb_ra <= b_pcf - 13;
            wb_wa <= b_pcf - 17; wb_wd(0) <= p_win(17);

            -- 16: outline flag (the key flag differs within +-2 px or from the line above); offsets
            v_ed := '0';
            if p_win(15) /= p_win(13) or p_win(15) /= p_win(14) or p_win(15) /= p_win(16) or p_win(15) /= p_win(17)
               or p_win(15) /= wb_q(0) then v_ed := '1'; end if;
            p16_ed <= v_ed and not p_isz(15);
            p16_y <= unsigned(resize(p15_y, 11)); p16_u <= p15_u; p16_v <= p15_v;

            -- 17: outline halfway toward black / neutral; K5 step 1 (Swap) exchanges Cr and Cb; 8-bit chroma
            if p16_ed = '1' then
                p17_y <= shift_right(p16_y + 64, 1);
                v_cu := shift_right(p16_u + 512, 1);
                v_cv := shift_right(p16_v + 512, 1);
            else
                p17_y <= p16_y; v_cu := p16_u; v_cv := p16_v;
            end if;
            if s_pal = '1' then v_y := v_cv; v_cv := v_cu; v_cu := v_y; end if;
            if v_cu < 0 then p17_u8 <= (others => '0'); elsif v_cu > 1023 then p17_u8 <= (others => '1'); else p17_u8 <= unsigned(v_cu(9 downto 2)); end if;
            if v_cv < 0 then p17_v8 <= (others => '0'); elsif v_cv > 1023 then p17_v8 <= (others => '1'); else p17_v8 <= unsigned(v_cv(9 downto 2)); end if;
            for i in 13 to 17 loop p_win(i) <= p_win(i - 1); p_isz(i) <= p_isz(i - 1); p_isr(i) <= p_isr(i - 1); end loop;
            p_isw(13) <= p_isw(12);
            for i in 9 to 11 loop p_ag(i) <= p_ag(i - 1); end loop;
            for i in 8 to 13 loop p_cell(i) <= p_cell(i - 1); p_rrc(i) <= p_rrc(i - 1); p_grc(i) <= p_grc(i - 1); end loop;

            -- 18..21: the K5 palette stage (p_kpal below; kp_yo / kp_uo / kp_vo at 21).
            -- 22..27 (v0.7.0: the signal names keep their old stage numbers, 4 less): output conditioning
            -- (chroma [1 2 2 2 2 2 2 2 1]/16 from 8-bit chroma and a delay-8 ring; luma [1 2 1]); centres 5
            -- clocks after stage 21.  In the vblank zone the ring is refilled with neutral and the box sums
            -- reset, so a stray value can never persist.
            cr_p <= cr_p + 1;
            cr_wa <= cr_p; cr_ra <= cr_p - 6;
            if s_zone = '1' then
                cr_wd <= x"8080";
                s_boxu <= to_unsigned(1024, 11); s_boxv <= to_unsigned(1024, 11);
                s_boxud <= to_unsigned(1024, 11); s_boxvd <= to_unsigned(1024, 11);
            else
                cr_wd <= std_logic_vector(kp_uo) & std_logic_vector(kp_vo);
                s_boxu <= s_boxu + resize(kp_uo, 11) - resize(unsigned(cr_q(15 downto 8)), 11);
                s_boxv <= s_boxv + resize(kp_vo, 11) - resize(unsigned(cr_q(7 downto 0)), 11);
                s_boxud <= s_boxu; s_boxvd <= s_boxv;
            end if;
            v_sc := resize(s_boxu, 12) + s_boxud; s_u23 <= v_sc(11 downto 2);
            v_sc := resize(s_boxv, 12) + s_boxvd; s_v23 <= v_sc(11 downto 2);
            -- luma knee over two of the delay stages (sources carry the 16/13 pre-boost for the output's
            -- 13/16; compressed above 724 so drawn white lands near 777)
            s_y18 <= kp_yo; s_h18 <= signed(resize(kp_yo, 12)) - 724;
            if s_h18 > 0 then
                v_yc := to_unsigned(724, 11) + resize(unsigned(s_h18(10 downto 1)), 11) + resize(unsigned(s_h18(10 downto 6)), 11);
            else
                v_yc := s_y18;
            end if;
            s_y19 <= v_yc(9 downto 0);
            s_y20 <= s_y19; s_y21 <= s_y20; s_y22 <= s_y21; s_y22x <= s_y22;
            v_sy := resize(s_y21, 12) + shift_left(resize(s_y22, 12), 1) + resize(s_y22x, 12);
            s_yf23 <= v_sy(11 downto 2);
            -- 28: luma toward black (white 940 -> 777); blanking gate on the latency-aligned generated avid
            if s_yf23 > 64 then v_dl := s_yf23 - 64; else v_dl := (others => '0'); end if;
            if s_gav_sr(26) = '1' then
                s_y24 <= s_yf23 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_u24 <= s_u23; s_v24 <= s_v23;
            else
                s_y24 <= to_unsigned(64, 10); s_u24 <= to_unsigned(512, 10); s_v24 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- K5 Palette (v0.7.0, uniform Heirloom controls): steps 2..9 recolour the
    -- finished picture (after the outline and the Swap) from C_KPAL (step & warm &
    -- tone band); Photo and Swap pass it through.  Four clocks in every mode;
    -- black off the generated avid.  The output conditioning (knee, box, 13/16)
    -- follows.
    ---------------------------------------------------------------------------
    p_kprom : process(clk)
    begin
        if rising_edge(clk) then
            kp_q <= C_KPAL(to_integer(kp_a));
        end if;
    end process p_kprom;

    p_kpal : process(clk)
        variable v_d : unsigned(10 downto 0);
        variable v_e : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 18: address; band = 1.25 (Y - 64) / 32 (0 .. 31), warm = U >= 512 (8-bit chroma >= 128)
            if p17_y > 64 then v_d := p17_y - 64; else v_d := (others => '0'); end if;
            v_e := resize(v_d, 12) + resize(v_d(10 downto 2), 12);
            if v_e(11 downto 10) /= "00" then kp_a <= s_pali(2 downto 0) & p17_u8(7) & "11111";
            else kp_a <= s_pali(2 downto 0) & p17_u8(7) & v_e(9 downto 5); end if;
            kp_y1 <= p17_y; kp_u1 <= p17_u8; kp_v1 <= p17_v8;
            -- 19: table read (p_kprom); 20: fabric copy
            kp_y2 <= kp_y1; kp_u2 <= kp_u1; kp_v2 <= kp_v1;
            kp_f <= kp_q;
            kp_y3 <= kp_y2; kp_u3 <= kp_u2; kp_v3 <= kp_v2;
            -- 21: the step's colour or the picture; black off the generated avid (stage-20 pixel)
            if s_gav_sr(19) = '0' then
                kp_yo <= to_unsigned(64, 11); kp_uo <= to_unsigned(128, 8); kp_vo <= to_unsigned(128, 8);
            elsif s_kpon = '1' then
                kp_yo <= '0' & unsigned(kp_f(15 downto 10)) & "0000";
                kp_uo <= unsigned(kp_f(9 downto 5)) & "000";
                kp_vo <= unsigned(kp_f(4 downto 0)) & "000";
            else
                kp_yo <= kp_y3; kp_uo <= kp_u3; kp_vo <= kp_v3;
            end if;
        end if;
    end process p_kpal;

    data_out.y       <= std_logic_vector(s_y24);
    data_out.u       <= std_logic_vector(s_u24);
    data_out.v       <= std_logic_vector(s_v24);
    data_out.hsync_n <= sr_q2(0);
    data_out.vsync_n <= sr_q2(1);
    data_out.field_n <= sr_q2(2);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture crossbeam;
