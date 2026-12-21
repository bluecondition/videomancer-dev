-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Wisp v0.1.0 -- Acetate: smoke in coloured light.  Up to seven plumes (a centre plume that crosses the centre line
-- and three pairs) rise from the bottom of the screen.  Each is a sheet seen edge-on, drawn as N strands; the film
-- between two neighbouring strands is dense where the sheet is squeezed and faint where it is stretched, capped, so
-- a plume leaves its source as a smooth column and, part-way up, folds into veils, twice as bright where the sheet
-- doubles over and brightest along each fold.  In Gel, turned over, it is ink falling through water.
--
--   K1  Plumes     1 .. 7, stepped (1 = the centre plume; 2 = one pair; 3 = centre + a pair ..); a plume that goes
--                  off fades out in about a second
--   K2  Width      every plume's width x 0.35 .. 1.6 (thin threads .. wide sheets)
--   K3  Sway       how far each plume leans and wanders with height, 0 .. 340 px
--   K4  Colour     Incense / Dusk / Garden / Ember / Ice / Prism
--   K5  Rise       how fast the pattern climbs, 0.2 .. 4 x (exponential)
--   K6  Camera     how far the light in the picture leans the plumes (Osc: a slow 20-s sway)
--   S7  Glide      eases Width, Sway and the slider (1/16 a field)
--   S8  Way        Rising / Falling (the source at the bottom, or at the top)
--   S9  Blend      Gel / Light      S10 Edge  Clean / Leaded (the sheets' rims)      S11 Source  Video / Osc
--   P12 TURBULENCE  where the columns break: smooth to the top (0) .. folded veils from the source (100 %)
--
-- Engine (Soliton's back end; its vector engine and line evaluator replaced by a strand front end):
--   [C] the field engine (FE): a small multi-cycle 16-bit machine (wisp.py assembles its 248-word program; wisp.py's
--     FE class is its bit-exact emulator).  Per field (at the vblank zone) it runs FIELD: knobs, glides, the camera,
--     the clocks, the per-field constants; then ROW for row 0, then for row 1; at every source avid rise, ROW for the
--     row two below.  ROW writes the row's 24 words (wave amplitudes, wave phases at the row, phase and width steps a
--     strand, centres, film logs) into one bank of the row RAM (two banks by row parity), FIELD the field area.
--   [E] the strand line engine (LE): per row (the NEXT row, into the idle cell bank, as Soliton's): a prologue reads
--     the wave amplitudes and phases; per plume a 12-clock load reads the plume's words and sets the four waves'
--     phases at strand 0 (theta0 = phase - step x (N - 1) / 2, shift-adds); then N strands of 4 clocks, one wave a
--     clock: quarter-sine table, interpolated, x the wave's amplitude (a pipelined 12 x 12 multiplier), summed with
--     the strand's place on the sheet.  The film of the strip to the last strand: the gap's log2 (a leading-one
--     detector and a 64-entry table), minus the strip's profile and the gap, capped, + the plume's fade, through an
--     exp table per channel (the plume's colour as a log offset): no multiplier.  One deposit a strand: the signed
--     difference of the two strips' films at the strand's x; the strip of the strand before a plume's first is 0,
--     which closes the last plume; a dummy strand closes the last.
--   [D] [P] [F] Soliton's: the deposit unit (now 10-bit channel words and a lead bit: the deposits at the sheets' rims
--     flag their cells), the folded two-bank cell buffer, the per-pixel sums (no wrap clamp: the film is never
--     negative), Gel / Light exp tables, the matrix, the keyer (flags only), output conditioning, the blanking gate,
--     the generated parity-locked avid, one latency 20, the camera measure.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.wisp_pkg.all;
use work.all;

architecture wisp of program_top is
    constant C_LAT : integer := 20;   -- = processing_delay_clks (the syncs; the picture's own avid is av(C_AV))
    constant C_AV  : integer := 14;   -- generated avid (6 after the source's) + 14 = the source avid + 20

    attribute no_rw_check : boolean;
    attribute fsm_encoding : string;

    -- 3 x 10-bit channels: a + d + c per channel (d already inverted for a subtraction, c its carry-in)
    function f_adds30(a, b : std_logic_vector(29 downto 0); c : std_logic) return std_logic_vector is
        variable v_r : std_logic_vector(29 downto 0);
        variable v_x, v_y, v_t : unsigned(10 downto 0);
    begin
        for ch in 0 to 2 loop
            v_x := unsigned(a(10 * ch + 9 downto 10 * ch)) & '1';
            v_y := unsigned(b(10 * ch + 9 downto 10 * ch)) & c;
            v_t := v_x + v_y;
            v_r(10 * ch + 9 downto 10 * ch) := std_logic_vector(v_t(10 downto 1));
        end loop;
        return v_r;
    end function;

    -- the leading one's place of a 15-bit gap (0 for 0 and 1)
    function f_lod(g : unsigned(14 downto 0)) return unsigned is
        variable v_e : unsigned(3 downto 0);
    begin
        v_e := (others => '0');
        for b in 1 to 14 loop
            if g(b) = '1' then v_e := to_unsigned(b, 4); end if;
        end loop;
        return v_e;
    end function;

    ---------------------------------------------------------------------------
    -- [A] timing / zone / width / rows
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : integer range 0 to 7 := 0;
    signal s_slow : std_logic := '0';
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_avr  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_nc   : unsigned(9 downto 0) := to_unsigned(480, 10);      -- cells a half (W / 4)
    signal s_row  : unsigned(10 downto 0) := (others => '0');          -- active lines begun this field
    signal s_rows : unsigned(10 downto 0) := (others => '0');          -- the last field's

    -- [A] generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(4 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal av : std_logic_vector(0 to C_LAT) := (others => '0');   -- av(k) = the generated avid k clocks back

    -- [B] switches (field latched), the colour set, the plume mask
    signal s_s8, s_light, s_lead, s_src : std_logic := '0';
    signal s_set  : unsigned(2 downto 0) := (others => '0');
    signal s_k1z  : unsigned(2 downto 0) := to_unsigned(6, 3);
    signal s_mask : std_logic_vector(3 downto 0) := "1111";
    signal s_lcb  : unsigned(7 downto 0) := (others => '0');           -- the colour table's set + blend base
    signal s_nm1  : unsigned(6 downto 0) := to_unsigned(95, 7);        -- strands a plume - 1
    signal s_na5, s_nb4 : std_logic := '1';                            -- (N - 1) / 2 = 2^a + 2^b - 1/2: a 5 / 4, b 4 / 2
    signal s_lpb  : unsigned(8 downto 0) := (others => '0');           -- the profile table's base

    ---------------------------------------------------------------------------
    -- [C] the field engine
    type t_fst is (F_IDLE, F_FET, F_DEC, F_RD, F_OPR, F_EX, F_WB, F_MI, F_MR, F_T1, F_T2,
                   F_I1, F_I2, F_I3, F_I4, F_D0, F_DI, F_DR);
    signal fe_st  : t_fst := F_IDLE;
    attribute fsm_encoding of fe_st : signal is "none";
    signal fe_pc  : unsigned(7 downto 0) := (others => '0');
    signal pr_q   : std_logic_vector(31 downto 0) := (others => '0');
    signal ir_op, ir_s : unsigned(3 downto 0) := (others => '0');
    signal ir_d, ir_a, ir_b : unsigned(7 downto 0) := (others => '0');
    signal rfa, rfb : t_c_ws_rfi := C_WS_RFI;
    attribute no_rw_check of rfa : signal is true;
    attribute no_rw_check of rfb : signal is true;
    signal rfa_q, rfb_q : std_logic_vector(15 downto 0) := (others => '0');
    signal rf_we  : std_logic := '0';
    signal rf_wa  : unsigned(7 downto 0) := (others => '0');
    signal rf_wd  : std_logic_vector(15 downto 0) := (others => '0');
    signal op_a, op_b, fe_res, fe_port : std_logic_vector(15 downto 0) := (others => '0');
    signal fe_wr, fe_bank, fe_zrow, fe_r0, fe_any : std_logic := '0';
    signal m_a    : signed(16 downto 0) := (others => '0');
    signal m_hi   : signed(19 downto 0) := (others => '0');
    signal m_lo   : unsigned(15 downto 0) := (others => '0');
    signal m_b    : unsigned(18 downto 0) := (others => '0');          -- B extended to 18 bits & b(-1)
    signal m_n    : unsigned(3 downto 0) := (others => '0');
    signal m_sh   : unsigned(3 downto 0) := (others => '0');
    signal m_ti   : std_logic := '0';
    signal ft_a   : unsigned(8 downto 0) := (others => '0');
    signal ft_q, ft_r, ft_t0 : std_logic_vector(15 downto 0) := (others => '0');
    signal fe_frac : unsigned(15 downto 0) := (others => '0');
    signal dv_r   : unsigned(16 downto 0) := (others => '0');
    signal dv_n, dv_b, dv_q : unsigned(15 downto 0) := (others => '0');
    signal dv_c   : unsigned(3 downto 0) := (others => '0');

    -- the row RAM: two row banks of 32 words (0 / 32), the field area (64)
    type t_rr is array (0 to 127) of std_logic_vector(15 downto 0);
    signal rr     : t_rr := (others => (others => '0'));
    attribute no_rw_check of rr : signal is true;
    signal rr_we  : std_logic := '0';
    signal rr_wa, rr_ra : unsigned(6 downto 0) := (others => '0');
    signal rr_wd  : std_logic_vector(15 downto 0) := (others => '0');
    signal rr_q, rr_qr : std_logic_vector(15 downto 0) := (others => '0');

    -- [S] camera
    signal c_ccnt, c_cs0, c_cso : unsigned(11 downto 0) := (others => '0');
    signal s_cs0, s_cso : unsigned(11 downto 0) := (others => '0');
    signal c_smp, c_out : std_logic := '0';
    signal c_y8 : unsigned(7 downto 0) := (others => '0');
    signal c_line : unsigned(10 downto 0) := (others => '0');
    signal s_mean : unsigned(7 downto 0) := to_unsigned(128, 8);

    ---------------------------------------------------------------------------
    -- [E] the strand line engine: sequencer
    signal le_run : std_logic := '0';
    signal le_seg : unsigned(1 downto 0) := (others => '0');           -- 0 prologue, 1 load, 2 strands, 3 flush
    signal le_k   : unsigned(1 downto 0) := (others => '0');           -- the plume
    signal le_t   : unsigned(9 downto 0) := (others => '0');
    signal le_rb  : std_logic := '0';                                  -- the row's bank in the row RAM
    signal le_r0  : std_logic := '0';                                  -- row 0 prepared this field
    signal e_lpar : std_logic := '0';                                  -- the cell bank the line engine writes
    type t_u12x4 is array (0 to 3) of unsigned(11 downto 0);
    type t_u16x4 is array (0 to 3) of unsigned(15 downto 0);
    type t_u21x4 is array (0 to 3) of unsigned(20 downto 0);
    type t_u8x3  is array (0 to 2) of unsigned(7 downto 0);
    type t_s12x3 is array (0 to 2) of signed(11 downto 0);
    type t_s10x3 is array (0 to 2) of signed(9 downto 0);
    signal a_r    : t_u12x4 := (others => (others => '0'));            -- the waves' amplitudes (Q4 px)
    signal kyh_r  : t_u16x4 := (others => (others => '0'));            -- the waves' phases at the row (Q16 turns)
    signal th_r, dk_r : t_u21x4 := (others => (others => '0'));        -- rotating: phase and step a strand (Q21)
    signal ld_dk0, ld_dw : unsigned(15 downto 0) := (others => '0');
    signal ld_xc  : signed(15 downto 0) := (others => '0');
    signal ld_la, ld_lm : signed(11 downto 0) := (others => '0');
    signal ld_wt, ld_w0 : signed(23 downto 0) := (others => '0');
    signal ld_lc  : t_u8x3 := (others => (others => '0'));
    signal lc_a   : unsigned(7 downto 0) := (others => '0');
    signal lc_q, lc_r : std_logic_vector(7 downto 0) := (others => '0');
    -- the phase setup (T1 .. T4, one wave a clock)
    signal ts1_v, ts2_v, ts3_v : std_logic := '0';
    signal ts1_c, ts2_c : unsigned(1 downto 0) := (others => '0');
    signal ts1_p, ts2_p : unsigned(15 downto 0) := (others => '0');
    signal ts1_s, ts2_dk, ts3_dk, ts3_m1, ts3_m2 : unsigned(20 downto 0) := (others => '0');

    -- [E] the wave pipeline (W0 issue .. W8 accumulate)
    signal w0_v, w0_f, w0_n : std_logic := '0';
    signal w0_c, w0_fr : unsigned(1 downto 0) := (others => '0');
    signal w0_a   : unsigned(8 downto 0) := (others => '0');
    signal sq_q, sq_r : std_logic_vector(15 downto 0) := (others => '0');
    type t_tag is record
        v, f, n : std_logic;
        c, fr : unsigned(1 downto 0);
    end record;
    constant C_TAG0 : t_tag := ('0', '0', '0', "00", "00");
    signal w1, w2, w3, w4, w5, w6, w7 : t_tag := C_TAG0;
    signal w3_s   : unsigned(11 downto 0) := (others => '0');
    type t_u14x4 is array (0 to 3) of unsigned(13 downto 0);
    type t_u15x4 is array (0 to 3) of unsigned(14 downto 0);
    signal w4_x, w4_y : t_u14x4 := (others => (others => '0'));
    signal w5_pp  : t_u15x4 := (others => (others => '0'));
    signal w6_q1, w6_q2 : unsigned(17 downto 0) := (others => '0');
    signal w7_p   : unsigned(23 downto 0) := (others => '0');
    signal acc    : signed(26 downto 0) := (others => '0');
    signal xs_base : signed(17 downto 0) := (others => '0');
    signal xs_w   : signed(23 downto 0) := (others => '0');
    signal xs_dw  : unsigned(15 downto 0) := (others => '0');
    signal xs_xc  : signed(15 downto 0) := (others => '0');

    -- [E] the film path (sv(n): the strand whose wave 0 issued n clocks ago is at this stage)
    signal sv     : std_logic_vector(12 to 30) := (others => '0');
    signal x1_f, f0_f, f1_f, f2_z, f2_sg, f2_f, f3_z, f3_sg, f3_f, f4_z, f4_sg, f4_f : std_logic := '0';
    signal f7_z, f7_sg, f7_f, f8_z, f8_sg, f8_f, f9_z, f9_sg, f9_f, fa_z, fa_sg, fa_f : std_logic := '0';
    signal x1_x   : signed(17 downto 0) := (others => '0');
    signal f0_xq, f1_dx, xqp : signed(15 downto 0) := (others => '0');
    signal xq_b, xq_c, xq_d, xq_e, xq_f, dep_xp : signed(15 downto 0) := (others => '0');
    signal f2_g, f3_g : unsigned(14 downto 0) := (others => '0');
    signal f3_e, f4_e : unsigned(3 downto 0) := (others => '0');
    signal fj     : unsigned(6 downto 0) := (others => '0');
    signal sr_a   : unsigned(8 downto 0) := (others => '0');
    signal sr_q, sr_r : std_logic_vector(7 downto 0) := (others => '0');
    signal f_la, f_lmi : signed(11 downto 0) := (others => '0');
    signal f_lc   : t_u8x3 := (others => (others => '0'));
    signal f4_t1, f7_l, f8_l, f9_l : signed(11 downto 0) := (others => '0');
    signal fa_i   : t_s12x3 := (others => (others => '0'));
    signal ex_a   : unsigned(8 downto 0) := (others => '0');
    signal ex_q, ex_r : std_logic_vector(7 downto 0) := (others => '0');
    signal q_z    : std_logic_vector(0 to 2) := (others => '0');
    signal q_sg, q_f, q_pf, fl_prev, le_kick : std_logic := '0';
    signal f4_m   : unsigned(5 downto 0) := (others => '0');
    signal q_q, q_p : t_s10x3 := (others => (others => '0'));

    -- [D] deposits: dq (a deposit request), P1 .. P3, the cell writes
    signal dq_v, dq_ld, dq_lead : std_logic := '0';
    signal dq_x   : signed(17 downto 0) := (others => '0');
    signal dq_w   : std_logic_vector(29 downto 0) := (others => '0');
    signal dp     : std_logic_vector(2 to 5) := (others => '0');
    signal p1_v, p1_ng, p1_ld : std_logic := '0';
    signal p1_c   : unsigned(9 downto 0) := (others => '0');
    signal p1_f   : unsigned(1 downto 0) := (others => '0');
    signal p1_e   : std_logic_vector(29 downto 0) := (others => '0');
    signal p2_v, p2_ng, p2_ld : std_logic := '0';
    signal p2_c   : unsigned(9 downto 0) := (others => '0');
    signal p2_e, p2_w1 : std_logic_vector(29 downto 0) := (others => '0');
    signal p3_v, p3_ng, p3_ok0, p3_ok1, p3_ld : std_logic := '0';
    signal p3_c   : unsigned(8 downto 0) := (others => '0');
    signal p3_d0, p3_d1 : std_logic_vector(29 downto 0) := (others => '0');
    signal s_nc1  : unsigned(9 downto 0) := to_unsigned(479, 10);      -- NC - 1

    -- [D] read-modify-write (one cell a clock): 1 address, 2 EBR data, 3 fabric + sum, 4 write
    signal u1_v, u2_v, u3_v, u4_v, u5_v : std_logic := '0';
    signal u1_a, u2_a, u3_a, u4_a, u5_a : unsigned(8 downto 0) := (others => '0');
    signal u1_d, u2_d, u3_d : std_logic_vector(29 downto 0) := (others => '0');
    signal u1_s, u2_s, u3_s, u1_l, u2_l, u3_l : std_logic := '0';
    signal u_m1, u_m2, u_m3 : std_logic := '0';
    signal u_qf   : std_logic_vector(30 downto 0) := (others => '0');
    signal u_we   : std_logic := '0';
    signal u_wa   : unsigned(8 downto 0) := (others => '0');
    signal u_wd, u_wd2, u_wd3 : std_logic_vector(30 downto 0) := (others => '0');

    -- the cell buffer: two banks of 512 cells (31 bits: B G R x 10, the lead flag)
    type t_cb is array (0 to 511) of std_logic_vector(30 downto 0);
    signal cb0, cb1 : t_cb := (others => (others => '0'));
    attribute no_rw_check of cb0 : signal is true;
    attribute no_rw_check of cb1 : signal is true;
    signal cb0_ra, cb1_ra, cb0_wa, cb1_wa : unsigned(8 downto 0);
    signal cb0_wd, cb1_wd : std_logic_vector(30 downto 0);
    signal cb0_we, cb1_we : std_logic;
    signal cb0_q, cb1_q : std_logic_vector(30 downto 0) := (others => '0');
    signal z_swe : std_logic := '0';
    signal z_swa : unsigned(8 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [P] pixel path
    signal p_x    : unsigned(11 downto 0) := (others => '0');
    signal p_cd   : unsigned(9 downto 0) := (others => '0');            -- NC - 1 .. 0, then -1 .. -NC (right half)
    signal p_ra, p_ra2 : unsigned(8 downto 0) := (others => '0');
    signal p_rgt  : std_logic_vector(1 to 5) := (others => '0');
    signal p_par  : std_logic_vector(1 to 14) := (others => '0');
    signal p_cwe  : std_logic := '0';
    signal p_cwa  : unsigned(8 downto 0) := (others => '0');
    signal p3_q   : std_logic_vector(30 downto 0) := (others => '0');
    signal p_acc, p_vals : std_logic_vector(29 downto 0) := (others => '0');
    signal p4_f, p5_f : std_logic := '0';
    type t_u10x3 is array (0 to 2) of unsigned(9 downto 0);
    signal p5_ta  : t_u8x3 := (others => (others => '0'));
    signal p5_z, p6_z, p7_z : std_logic_vector(2 downto 0) := (others => '0');
    signal t0_a, t1_a : unsigned(7 downto 0) := (others => '0');
    signal t0_q, t1_q : std_logic_vector(9 downto 0) := (others => '0');
    signal tf_r, tf_g : unsigned(9 downto 0) := (others => '0');
    signal p8_t   : t_u10x3 := (others => (others => '0'));
    signal p9_y1, p9_y2, p9_y3 : signed(19 downto 0) := (others => '0');
    signal p9_u1, p9_u2, p9_u3 : signed(19 downto 0) := (others => '0');
    signal p9_v1, p9_v2, p9_v3 : signed(19 downto 0) := (others => '0');
    signal p10_y, p10_u, p10_v : unsigned(9 downto 0) := (others => '0');
    signal p_ink  : std_logic_vector(6 to 10) := (others => '0');

    -- [F] output conditioning
    signal s_y11, s_u11, s_v11 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    signal s_d1, s_d2 : t_u10(0 to 2) := (to_unsigned(64, 10), to_unsigned(512, 10), to_unsigned(512, 10));
    signal s_y13, s_y14 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u13, s_u14 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_v13, s_v14 : unsigned(9 downto 0) := to_unsigned(512, 10);

    constant C_INK_Y : unsigned(9 downto 0) := to_unsigned(112, 10);   -- INK RGB (61, 51, 72) through the matrix
    constant C_INK_U : unsigned(9 downto 0) := to_unsigned(515, 10);
    constant C_INK_V : unsigned(9 downto 0) := to_unsigned(520, 10);
begin

    ---------------------------------------------------------------------------
    -- memories (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_prog : process(clk)
    begin
        if rising_edge(clk) then
            pr_q <= C_WS_PROG(to_integer(fe_pc));
        end if;
    end process p_prog;

    p_rfa : process(clk)
    begin
        if rising_edge(clk) then
            rfa_q <= rfa(to_integer(ir_a));
            if rf_we = '1' then rfa(to_integer(rf_wa)) <= rf_wd; end if;
        end if;
    end process p_rfa;

    p_rfb : process(clk)
    begin
        if rising_edge(clk) then
            rfb_q <= rfb(to_integer(ir_b));
            if rf_we = '1' then rfb(to_integer(rf_wa)) <= rf_wd; end if;
        end if;
    end process p_rfb;

    p_ftab : process(clk)
    begin
        if rising_edge(clk) then
            ft_q <= C_WS_FTAB(to_integer(ft_a));
        end if;
    end process p_ftab;

    p_rr : process(clk)
    begin
        if rising_edge(clk) then
            rr_q <= rr(to_integer(rr_ra));
            if rr_we = '1' then rr(to_integer(rr_wa)) <= rr_wd; end if;
        end if;
    end process p_rr;

    p_sinq : process(clk)
    begin
        if rising_edge(clk) then
            sq_q <= C_WS_SINQ(to_integer(w0_a));
        end if;
    end process p_sinq;

    p_srom : process(clk)
    begin
        if rising_edge(clk) then
            sr_q <= C_WS_SROM(to_integer(sr_a));
        end if;
    end process p_srom;

    p_lcol : process(clk)
    begin
        if rising_edge(clk) then
            lc_q <= C_WS_LCOL(to_integer(lc_a));
        end if;
    end process p_lcol;

    p_exp8 : process(clk)
    begin
        if rising_edge(clk) then
            ex_q <= C_WS_EXP8(to_integer(ex_a));
        end if;
    end process p_exp8;

    p_cb0 : process(clk)
    begin
        if rising_edge(clk) then
            cb0_q <= cb0(to_integer(cb0_ra));
            if cb0_we = '1' then cb0(to_integer(cb0_wa)) <= cb0_wd; end if;
        end if;
    end process p_cb0;

    p_cb1 : process(clk)
    begin
        if rising_edge(clk) then
            cb1_q <= cb1(to_integer(cb1_ra));
            if cb1_we = '1' then cb1(to_integer(cb1_wa)) <= cb1_wd; end if;
        end if;
    end process p_cb1;

    p_exp0 : process(clk)
    begin
        if rising_edge(clk) then
            t0_q <= C_WS_PEXP(to_integer(t0_a));
        end if;
    end process p_exp0;
    p_exp1 : process(clk)
    begin
        if rising_edge(clk) then
            t1_q <= C_WS_PEXP(to_integer(t1_a));
        end if;
    end process p_exp1;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] SWITCHES AND CONTROLS
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_t : integer range 0 to 15;
        variable v_k : unsigned(9 downto 0);
        variable v_p6 : unsigned(12 downto 0);
        variable v_p7 : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            v_t := to_integer(unsigned(s_tid));
            s_cls <= C_WS_TCLASS(v_t);
            if v_t = 3 or v_t = 7 or v_t = 9 or v_t = 11 or v_t = 13 then s_slow <= '1'; else s_slow <= '0'; end if;
            s_nm1 <= to_unsigned(C_WS_NM1(s_cls), 7);
            if C_WS_NA(s_cls) = 5 then s_na5 <= '1'; else s_na5 <= '0'; end if;     -- wisp.py: a in {4, 5}
            if C_WS_NB(s_cls) = 4 then s_nb4 <= '1'; else s_nb4 <= '0'; end if;     -- b in {2, 4}
            s_lpb <= to_unsigned(C_WS_LPB(s_cls), 9);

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

            -- width: source avid pixels per line, max over the field; rows: avid rises since the zone
            s_avq <= data_in.avid;
            s_avr <= data_in.avid and not s_avq;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;
            if s_zgo = '1' then
                s_rows <= s_row;
                s_row <= (others => '0');
            elsif s_avr = '1' and s_row /= 2047 then
                s_row <= s_row + 1;
            end if;

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_s8    <= registers_in(6)(1);
                s_light <= registers_in(6)(2);
                s_lead  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
            end if;
            s_nc  <= s_w(11 downto 2);

            -- K4 colour: the label index at load (0 .. 5), else six zones (6 K4 / 1024) latched 8 counts inside
            -- (the ends at once)
            v_k := unsigned(registers_in(3));
            v_p6 := shift_left(resize(v_k, 13), 2) + shift_left(resize(v_k, 13), 1);
            if v_k < 6 then
                s_set <= v_k(2 downto 0);
            elsif v_p6(9 downto 4) > 2 and v_p6(9 downto 4) < 61 then
                s_set <= v_p6(12 downto 10);
            elsif v_k(9 downto 3) = "0000000" then
                s_set <= "000";
            elsif v_k(9 downto 3) = "1111111" then
                s_set <= "101";
            end if;
            -- the colour table: 24 a set, 12 for Light
            if s_light = '1' then
                s_lcb <= shift_left(resize(s_set, 8), 4) + shift_left(resize(s_set, 8), 3) + 12;
            else
                s_lcb <= shift_left(resize(s_set, 8), 4) + shift_left(resize(s_set, 8), 3);
            end if;

            -- K1 plumes: the label index at load (0 .. 6), else seven zones (7 K1 / 1024) latched 9 counts inside
            -- (the ends at once); odd counts hold the centre plume, the pairs from the inside out
            v_k := unsigned(registers_in(0));
            v_p7 := shift_left(resize(v_k, 13), 3) - resize(v_k, 13);
            if v_k < 7 then
                s_k1z <= v_k(2 downto 0);
            elsif v_p7(9 downto 4) > 3 and v_p7(9 downto 4) < 60 then
                s_k1z <= v_p7(12 downto 10);
            elsif v_k(9 downto 3) = "0000000" then
                s_k1z <= "000";
            elsif v_k(9 downto 3) = "1111111" then
                s_k1z <= "110";
            end if;
            case to_integer(s_k1z) is
                when 0 => s_mask <= "0001";
                when 1 => s_mask <= "0010";
                when 2 => s_mask <= "0011";
                when 3 => s_mask <= "0110";
                when 4 => s_mask <= "0111";
                when 5 => s_mask <= "1110";
                when others => s_mask <= "1111";
            end case;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
            end loop;
            av(1 to C_LAT) <= av(0 to C_LAT - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;

    ---------------------------------------------------------------------------
    -- [C] THE FIELD ENGINE.  Five clocks an instruction (decode, register-file
    -- read, operands, execute, write back); MUL / MULU / TABI on one radix-4
    -- Booth multiplier (nine digits), DIV one bit a clock.  No barrels: each
    -- shifting op implements only the amounts wisp.py's assembler allows
    -- (SHIFTS there).  FIELD (pc 0) at every zone,
    -- falling into ROW for row 0; then ROW for row 1; ROW (C_WS_ROW) at every
    -- source avid rise for the row two below.  Destinations 0xC0 .. 0xFF also
    -- write the row RAM: the row area (the bank of the row being made) or the
    -- field area.
    ---------------------------------------------------------------------------
    p_fe : process(clk)
        variable v_ix  : unsigned(15 downto 0);
        variable v_n32 : unsigned(31 downto 0);
        variable v_dm  : signed(19 downto 0);
        variable v_ng  : std_logic;
        variable v_t   : signed(20 downto 0);
        variable v_p36 : signed(35 downto 0);
        variable v_pr  : signed(15 downto 0);
        variable v_dr  : unsigned(16 downto 0);
        variable v_ok  : boolean;
        variable v_pt  : std_logic_vector(15 downto 0);
    begin
        if rising_edge(clk) then
            rf_we <= '0';
            rr_we <= '0';
            case fe_st is
                when F_IDLE => null;
                when F_FET => fe_st <= F_DEC;
                when F_DEC =>
                    ir_op <= unsigned(pr_q(31 downto 28));
                    ir_d  <= unsigned(pr_q(27 downto 20));
                    ir_a  <= unsigned(pr_q(19 downto 12));
                    ir_b  <= unsigned(pr_q(11 downto 4));
                    ir_s  <= unsigned(pr_q(3 downto 0));
                    fe_st <= F_RD;
                when F_RD =>
                    fe_st <= F_OPR;
                when F_OPR =>
                    op_a <= rfa_q;
                    op_b <= rfb_q;
                    -- the IN port (wisp.py PORTS)
                    v_pt := (others => '0');
                    case to_integer(ir_a(3 downto 0)) is
                        when 0  => v_pt(9 downto 0) := registers_in(1);
                        when 1  => v_pt(9 downto 0) := registers_in(2);
                        when 2  => v_pt(9 downto 0) := registers_in(4);
                        when 3  => v_pt(9 downto 0) := registers_in(5);
                        when 4  => v_pt(9 downto 0) := registers_in(7);
                        when 5  => if registers_in(6)(0) = '0' then v_pt(12) := '1';      -- 4096: no glide
                                   elsif s_slow = '1' then v_pt(9) := '1';                -- 512
                                   else v_pt(8) := '1'; end if;                           -- 256
                        when 6  => v_pt(0) := s_s8;
                        when 7  => v_pt(8) := s_light;
                        when 8  => v_pt(0) := s_src;
                        when 9  => v_pt := std_logic_vector(to_unsigned(C_WS_TF(to_integer(unsigned(s_tid))), 16));
                        when 10 => v_pt(2 downto 0) := std_logic_vector(to_unsigned(s_cls, 3));
                        when 11 => v_pt(10 downto 0) := std_logic_vector(s_rows);
                        when 12 => v_pt(11 downto 0) := std_logic_vector(s_cs0);
                        when 13 => v_pt(11 downto 0) := std_logic_vector(s_cso);
                        when 14 => v_pt(3 downto 0) := s_mask;
                        when others => v_pt(0) := '1';
                    end case;
                    fe_port <= v_pt;
                    fe_st <= F_EX;
                when F_EX =>
                    fe_pc <= fe_pc + 1;
                    fe_wr <= '1';
                    fe_st <= F_WB;
                    case to_integer(ir_op) is
                        when 0 => fe_res <= std_logic_vector(unsigned(op_a) + unsigned(op_b));
                        when 1 => fe_res <= std_logic_vector(unsigned(op_a) - unsigned(op_b));
                        when 2 | 3 =>                                                  -- MUL / MULU (s 0, 2 .. 8)
                            if ir_op(0) = '0' then
                                m_a <= resize(signed(op_a), 17);
                                m_b <= op_b(15) & op_b(15) & unsigned(op_b) & '0';
                            else
                                m_a <= signed('0' & op_a);
                                m_b <= "00" & unsigned(op_b) & '0';
                            end if;
                            m_sh <= ir_s;
                            m_ti <= '0';
                            m_hi <= (others => '0');
                            m_n <= (others => '0');
                            fe_st <= F_MI;
                        when 4 =>
                            if signed(op_a) < signed(op_b) then fe_res <= op_a; else fe_res <= op_b; end if;
                        when 5 =>
                            if signed(op_a) > signed(op_b) then fe_res <= op_a; else fe_res <= op_b; end if;
                        when 6 | 7 =>                                                  -- TAB (s 0, 8, 10) / TABI (8, 10)
                            if ir_s(3) = '0' then
                                v_ix := unsigned(op_a);
                            elsif ir_s(1) = '0' then
                                v_ix := x"00" & unsigned(op_a(15 downto 8));
                            else
                                v_ix := "0000000000" & unsigned(op_a(15 downto 10));
                            end if;
                            v_ix := v_ix + unsigned(op_b);
                            ft_a <= v_ix(8 downto 0);
                            fe_frac <= "000000" & (unsigned(op_a(9 downto 8)) and (ir_s(1) & ir_s(1)))
                                       & unsigned(op_a(7 downto 0));
                            m_sh <= "00" & ir_s(1) & '0';                              -- s - 8
                            if ir_op(0) = '0' then fe_st <= F_T1; else fe_st <= F_I1; end if;
                        when 8 =>                                                      -- DIV (s 0, 8, 12)
                            if ir_s(3) = '0' then
                                v_n32 := x"0000" & unsigned(op_a);
                            elsif ir_s(2) = '0' then
                                v_n32 := x"00" & unsigned(op_a) & x"00";
                            else
                                v_n32 := x"0" & unsigned(op_a) & x"000";
                            end if;
                            dv_r <= '0' & v_n32(31 downto 16);
                            dv_n <= v_n32(15 downto 0);
                            dv_b <= unsigned(op_b);
                            fe_st <= F_D0;
                        when 9 => fe_res <= fe_port;
                        when 10 =>                                                     -- SHL (s 5, 15)
                            if ir_s(3) = '1' then fe_res <= op_a(0) & "000000000000000";
                            else fe_res <= op_a(10 downto 0) & "00000"; end if;
                        when 11 =>                                                     -- SHR (s 0 .. 3)
                            case ir_s(1 downto 0) is
                                when "00" => fe_res <= op_a;
                                when "01" => fe_res <= op_a(15) & op_a(15 downto 1);
                                when "10" => fe_res <= op_a(15) & op_a(15) & op_a(15 downto 2);
                                when others => fe_res <= op_a(15) & op_a(15) & op_a(15) & op_a(15 downto 3);
                            end case;
                        when 12 =>                                                     -- BR
                            fe_wr <= '0';
                            case to_integer(ir_s) is
                                when 0 => v_ok := op_a(15) = '1';
                                when 1 => v_ok := op_a = x"0000";
                                when 2 => v_ok := op_a(15) = '0';
                                when 3 => v_ok := op_a /= x"0000";
                                when others => v_ok := true;
                            end case;
                            if v_ok then fe_pc <= ir_b; end if;
                        when others =>                                                 -- WAIT
                            fe_wr <= '0';
                            fe_st <= F_IDLE;
                    end case;
                when F_MI =>
                    -- one Booth digit (b(2i+1), b(2i), b(2i-1)): 0, +-A, +-2A; hi = (hi +- dA) / 4, the two bits
                    -- out into lo.  Nine digits: hi & lo = A B / 4 (lo = bits 17 .. 2 of the product)
                    case m_b(2 downto 0) is
                        when "001" | "010" | "101" | "110" => v_dm := resize(m_a, 20);
                        when "011" | "100" => v_dm := m_a(16) & m_a(16) & m_a & '0';
                        when others => v_dm := (others => '0');
                    end case;
                    v_ng := m_b(2);
                    v_t := (m_hi & '1') + ((v_dm xor (19 downto 0 => v_ng)) & v_ng);
                    m_hi <= resize(v_t(20 downto 3), 20);
                    m_lo <= unsigned(v_t(2 downto 1)) & m_lo(15 downto 2);
                    m_b <= "00" & m_b(18 downto 2);
                    m_n <= m_n + 1;
                    if m_n = 8 then fe_st <= F_MR; end if;
                when F_MR =>
                    -- the product >> (8 + s): bits 6 + s .. of hi & lo
                    v_p36 := m_hi & signed(m_lo);
                    case m_sh is
                        when "0000" => v_pr := v_p36(21 downto 6);
                        when "0010" => v_pr := v_p36(23 downto 8);
                        when "0100" => v_pr := v_p36(25 downto 10);
                        when "0110" => v_pr := v_p36(27 downto 12);
                        when others => v_pr := v_p36(29 downto 14);
                    end case;
                    if m_ti = '1' then
                        fe_res <= std_logic_vector(unsigned(ft_t0) + unsigned(v_pr));
                    else
                        fe_res <= std_logic_vector(v_pr);
                    end if;
                    fe_st <= F_WB;
                when F_T1 =>
                    fe_st <= F_T2;
                when F_T2 =>
                    fe_res <= ft_q;
                    fe_st <= F_WB;
                when F_I1 =>
                    ft_a <= ft_a + 1;
                    fe_st <= F_I2;
                when F_I2 =>
                    ft_t0 <= ft_q;
                    fe_st <= F_I3;
                when F_I3 =>
                    ft_r <= ft_q;
                    fe_st <= F_I4;
                when F_I4 =>
                    m_a <= resize(signed(ft_r), 17) - resize(signed(ft_t0), 17);
                    m_b <= "00" & fe_frac & '0';
                    m_ti <= '1';
                    m_hi <= (others => '0');
                    m_n <= (others => '0');
                    fe_st <= F_MI;
                when F_D0 =>
                    if dv_r >= ('0' & dv_b) then
                        fe_res <= x"FFFF";
                        fe_st <= F_WB;
                    else
                        dv_c <= (others => '0');
                        fe_st <= F_DI;
                    end if;
                when F_DI =>
                    v_dr := dv_r(15 downto 0) & dv_n(15);
                    if v_dr >= ('0' & dv_b) then
                        dv_r <= v_dr - ('0' & dv_b);
                        dv_q <= dv_q(14 downto 0) & '1';
                    else
                        dv_r <= v_dr;
                        dv_q <= dv_q(14 downto 0) & '0';
                    end if;
                    dv_n <= dv_n(14 downto 0) & '0';
                    dv_c <= dv_c + 1;
                    if dv_c = 15 then fe_st <= F_DR; end if;
                when F_DR =>
                    fe_res <= std_logic_vector(dv_q);
                    fe_st <= F_WB;
                when F_WB =>
                    rf_we <= fe_wr;
                    rf_wa <= ir_d;
                    rf_wd <= fe_res;
                    if fe_wr = '1' and ir_d(7 downto 6) = "11" then
                        rr_we <= '1';
                        if ir_d(5) = '1' then
                            rr_wa <= "10" & ir_d(4 downto 0);
                        else
                            rr_wa <= '0' & fe_bank & ir_d(4 downto 0);
                        end if;
                    end if;
                    rr_wd <= fe_res;
                    fe_st <= F_DEC;
            end case;

            -- starts: FIELD at the zone; ROW at a line's avid rise (the row two below: the bank of s_row + 2);
            -- after FIELD's row 0, ROW for row 1 at once
            if s_zgo = '1' then
                fe_pc <= (others => '0');
                fe_st <= F_FET;
                fe_bank <= '0';
                fe_zrow <= '1';
                fe_r0 <= '0';
            elsif s_avr = '1' then
                fe_pc <= to_unsigned(C_WS_ROW, 8);
                fe_st <= F_FET;
                fe_bank <= s_row(0);
            elsif fe_st = F_EX and ir_op = 13 and fe_zrow = '1' then
                fe_zrow <= '0';
                fe_r0 <= '1';
                fe_any <= '1';
                fe_bank <= '1';
                fe_pc <= to_unsigned(C_WS_ROW, 8);
                fe_st <= F_FET;
            end if;
        end if;
    end process p_fe;

    ---------------------------------------------------------------------------
    -- [S] Camera: luma on a 32 px x 16 line grid of the source; the samples above the
    -- threshold and those of them in the outer half (|x - centre| > W / 4, from
    -- the pixel side's cell counter), latched at the zone; the threshold steps
    -- toward the median (2 a field)
    ---------------------------------------------------------------------------
    p_cam : process(clk)
    begin
        if rising_edge(clk) then
            c_y8 <= unsigned(data_in.y(9 downto 2));
            if s_zgo = '1' then c_line <= (others => '0');
            elsif s_avq = '1' and data_in.avid = '0' then c_line <= c_line + 1; end if;
            if data_in.avid = '1' and s_hcnt(4 downto 0) = "00000" and c_line(3 downto 0) = "0000" then
                c_smp <= '1';
            else
                c_smp <= '0';
            end if;
            if p_ra >= s_nc(9 downto 1) then c_out <= '1'; else c_out <= '0'; end if;
            if s_zgo = '1' then
                s_cs0 <= c_cs0; s_cso <= c_cso;
                if c_cs0 & '0' > '0' & c_ccnt then
                    if s_mean < 254 then s_mean <= s_mean + 2; end if;
                elsif s_mean > 1 then
                    s_mean <= s_mean - 2;
                end if;
                c_ccnt <= (others => '0'); c_cs0 <= (others => '0'); c_cso <= (others => '0');
            elsif c_smp = '1' then
                c_ccnt <= c_ccnt + 1;
                if c_y8 > s_mean then
                    c_cs0 <= c_cs0 + 1;
                    if c_out = '1' then c_cso <= c_cso + 1; end if;
                end if;
            end if;
        end if;
    end process p_cam;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (parity-locked: it starts 6 clocks after the source's
    -- first avid sample, 7 on a line whose hsync parity differs; field-latched
    -- width).  The output avid is this one + C_AV = the source avid + C_LAT.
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
            g_rsr <= g_rsr(3 downto 0) & '0';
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
                g_cnt  <= to_unsigned(1, 12);
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_w or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(3) = '1') or (g_sel = '1' and g_rsr(4) = '1') else '0';

    ---------------------------------------------------------------------------
    -- [E] LINE ENGINE: the kicks and the sequencer.  Kicked at every source avid
    -- rise (the next row; the cell banks swap) and, for row 0, in the vblank
    -- once the field engine has made it.  Prologue (12 clocks: the waves'
    -- amplitudes and phases), then per plume a load (12 clocks) and N strands
    -- (4 clocks each, one wave a clock), then one dummy strand (4 clocks).  The
    -- row RAM and the colour ROM are read with the address registered at clock
    -- t, the word usable at t + 3.
    ---------------------------------------------------------------------------
    p_le : process(clk)
        variable v_kick : std_logic;
        variable v_rb   : std_logic;
        variable v_row  : unsigned(10 downto 0);
        variable v_t    : integer range 0 to 1023;
        variable v_k    : unsigned(4 downto 0);
        variable v_c    : integer range 0 to 3;
        variable v_d    : unsigned(20 downto 0);
        variable v_t1, v_t2, v_t3 : unsigned(20 downto 0);
        variable v_th   : unsigned(20 downto 0);
        variable v_p    : unsigned(10 downto 0);
        variable v_dw   : signed(23 downto 0);
        variable v_wa, v_wb, v_wc : signed(23 downto 0);
        variable v_t4, v_t5 : unsigned(20 downto 0);
    begin
        if rising_edge(clk) then
            -- kicks (s_zone falls a clock after the first line's avid rise: that rise is the line's)
            v_kick := '0';
            v_rb := '0';
            if s_zone = '1' and s_avr = '0' then
                if s_zgo = '1' then le_r0 <= '0'; le_run <= '0'; end if;
                if fe_r0 = '1' and le_r0 = '0' and z_swe = '0' and s_zc > 600 then
                    v_kick := '1'; le_r0 <= '1';
                end if;
            elsif s_avr = '1' then
                e_lpar <= not e_lpar;
                v_row := s_row + 1;
                v_rb := v_row(0);
                if fe_any = '1' then v_kick := '1'; end if;
            end if;

            v_t := to_integer(le_t);
            v_k := "000" & le_k;
            le_kick <= v_kick;
            if v_kick = '1' then
                le_run <= '1';
                le_seg <= "00";
                le_t <= (others => '0');
                le_k <= "00";
                le_rb <= v_rb;
            elsif le_run = '1' then
                le_t <= le_t + 1;
                case to_integer(le_seg) is
                    when 0 | 1 =>
                        if v_t = 11 then le_seg <= le_seg + 1; le_t <= (others => '0'); end if;
                    when 2 =>
                        if le_t(9 downto 2) = resize(s_nm1, 8) and le_t(1 downto 0) = "11" then
                            le_t <= (others => '0');
                            if le_k = 3 then le_seg <= "11"; else le_seg <= "01"; le_k <= le_k + 1; end if;
                        end if;
                    when others =>
                        if v_t = 3 then le_run <= '0'; end if;
                end case;
            end if;

            -- row RAM reads: prologue t 0 .. 7 = A 0..3, KYH 0..3; load t 0 DK, 1 .. 4 PHT 0..3, 5 DW, 6 XC, 7 LA,
            -- 8 LM; the colour ROM at load t 2, 3, 6
            if le_seg = "00" then
                rr_ra <= '0' & le_rb & to_unsigned(v_t mod 8, 5);
            else
                case v_t is
                    when 0      => rr_ra <= '0' & le_rb & ("010" & le_k);                  -- 8 + k
                    when 1 to 4 => rr_ra <= "100" & le_k & to_unsigned(v_t - 1, 2);         -- 64 + 4k + c
                    when 5      => rr_ra <= '0' & le_rb & ("011" & le_k);                  -- 12 + k
                    when 6      => rr_ra <= '0' & le_rb & ("100" & le_k);                  -- 16 + k
                    when 7      => rr_ra <= '0' & le_rb & ("101" & le_k);                  -- 20 + k
                    when others => rr_ra <= "10100" & le_k;                                -- 64 + 16 + k
                end case;
            end if;
            case v_t is
                when 2      => lc_a <= s_lcb + shift_left(resize(le_k, 8), 1) + resize(le_k, 8);
                when 3      => lc_a <= s_lcb + shift_left(resize(le_k, 8), 1) + resize(le_k, 8) + 1;
                when others => lc_a <= s_lcb + shift_left(resize(le_k, 8), 1) + resize(le_k, 8) + 2;
            end case;
            rr_qr <= rr_q;
            lc_r <= lc_q;

            -- captures
            ts1_v <= '0';
            if le_run = '1' and le_seg = "00" then
                if v_t >= 3 and v_t <= 6 then a_r(v_t - 3) <= unsigned(rr_qr(11 downto 0)); end if;
                if v_t >= 7 and v_t <= 10 then kyh_r(v_t - 7) <= unsigned(rr_qr); end if;
            end if;
            if le_run = '1' and le_seg = "01" then
                case v_t is
                    when 3  => ld_dk0 <= unsigned(rr_qr);
                    when 5  => ld_lc(0) <= unsigned(lc_r);
                    when 6  => ld_lc(1) <= unsigned(lc_r);
                    when 8  => ld_dw <= unsigned(rr_qr);
                    when 9  => ld_xc <= signed(rr_qr); ld_lc(2) <= unsigned(lc_r);
                    when 10 => ld_la <= signed(rr_qr(11 downto 0));
                    when 11 => ld_lm <= signed(rr_qr(11 downto 0));
                    when others => null;
                end case;
                -- T1 (t 4 .. 7, wave c = t - 4): the row's phase; the step's first two shift-add terms
                if v_t >= 4 and v_t <= 7 then
                    v_c := v_t - 4;
                    ts1_v <= '1';
                    ts1_c <= to_unsigned(v_c, 2);
                    ts1_p <= unsigned(rr_qr) + kyh_r(v_c);
                    v_d := resize(ld_dk0, 21);
                    case v_c is
                        when 0 => v_t1 := v_d;                 v_t2 := (others => '0');
                        when 1 => v_t1 := shift_left(v_d, 1);  v_t2 := shift_right(v_d, 2);
                        when 2 => v_t1 := shift_left(v_d, 2);  v_t2 := v_d;
                        when others => v_t1 := shift_left(v_d, 3); v_t2 := shift_left(v_d, 1);
                    end case;
                    ts1_s <= v_t1 + v_t2;
                end if;
                -- w0 = -((dw << a) + (dw << b) - (dw >> 1))
                if v_t = 9 then
                    v_wa := signed(resize(ld_dw, 24));
                    if s_na5 = '1' then v_wb := shift_left(v_wa, 5); else v_wb := shift_left(v_wa, 4); end if;
                    if s_nb4 = '1' then v_wc := shift_left(v_wa, 4); else v_wc := shift_left(v_wa, 2); end if;
                    ld_wt <= v_wb + v_wc;
                end if;
                if v_t = 10 then
                    ld_w0 <= signed(resize(shift_right(ld_dw, 1), 24)) - ld_wt;
                end if;
            end if;
            -- T2: the step dk_c (x 1, 2.375, 5.125, 10.25)
            ts2_v <= ts1_v; ts2_c <= ts1_c; ts2_p <= ts1_p;
            v_d := resize(ld_dk0, 21);
            case to_integer(ts1_c) is
                when 0 => v_t3 := (others => '0');
                when 1 => v_t3 := shift_right(v_d, 3);
                when 2 => v_t3 := shift_right(v_d, 3);
                when others => v_t3 := shift_right(v_d, 2);
            end case;
            ts2_dk <= ts1_s + v_t3;
            -- T3: dk x (2^a + 2^b), (phase << 5) + dk / 2
            ts3_v <= ts2_v; ts3_dk <= ts2_dk;
            if s_na5 = '1' then v_t4 := shift_left(ts2_dk, 5); else v_t4 := shift_left(ts2_dk, 4); end if;
            if s_nb4 = '1' then v_t5 := shift_left(ts2_dk, 4); else v_t5 := shift_left(ts2_dk, 2); end if;
            ts3_m1 <= v_t4 + v_t5;
            ts3_m2 <= shift_left(resize(ts2_p, 21), 5) + shift_right(ts2_dk, 1);

            -- T4 (load) shifts each wave's theta0 and step into the rotating registers; the strands rotate them
            -- (theta += dk), one wave a clock
            w0_v <= '0';
            if ts3_v = '1' then
                th_r(0 to 2) <= th_r(1 to 3);
                th_r(3) <= ts3_m2 - ts3_m1;
                dk_r(0 to 2) <= dk_r(1 to 3);
                dk_r(3) <= ts3_dk;
            elsif le_run = '1' and le_seg = "10" then
                th_r(0 to 2) <= th_r(1 to 3);
                th_r(3) <= th_r(0) + dk_r(0);
                dk_r(0 to 2) <= dk_r(1 to 3);
                dk_r(3) <= dk_r(0);
            end if;
            -- W0: issue (the sine's address: quadrant, mirrored in the odd ones)
            v_th := th_r(0);
            v_p := v_th(18 downto 8);
            if v_th(19) = '1' then v_p := not v_p; end if;
            w0_a <= v_p(10 downto 2);
            w0_fr <= v_p(1 downto 0);
            w0_n <= v_th(20);
            w0_c <= le_t(1 downto 0);
            if le_run = '1' and le_seg = "10" then
                w0_v <= '1';
                if le_t(9 downto 2) = 0 then w0_f <= '1'; else w0_f <= '0'; end if;
            elsif le_run = '1' and le_seg = "11" then
                w0_v <= '1';
                w0_f <= '1';
            end if;
        end if;
    end process p_le;

    ---------------------------------------------------------------------------
    -- [E] the wave pipeline: W1 table, W2 fabric, W3 interpolation, W4 .. W7 the
    -- 12 x 12 product (radix-8 rows), W8 the strand's sum; the strand's place on
    -- the sheet (w) and its centre, per strand.  Then the film path (sv(n), n
    -- clocks after the strand's wave 0 issued): X1 x, F0 Q2, F1 the gap to the
    -- last strand and the profile's read, F2 |gap|, F3 its leading one, F4 the
    -- log table's read and LA - profile, F7 - log2 gap, F8 the cap, F9 + the
    -- fade, F10 - the colour per channel; the exp table at 24, 25, 26; the signed
    -- films at 27 .. 29; the deposit at 30.
    ---------------------------------------------------------------------------
    p_wave : process(clk)
        variable v_t    : unsigned(5 downto 0);
        variable v_s    : unsigned(11 downto 0);
        variable v_a    : unsigned(13 downto 0);
        variable v_x0, v_x1, v_y : unsigned(13 downto 0);
        variable v_p    : signed(26 downto 0);
        variable v_base : signed(26 downto 0);
        variable v_sum  : signed(27 downto 0);
        variable v_dx   : signed(15 downto 0);
        variable v_m    : unsigned(20 downto 0);
        variable v_lg   : unsigned(9 downto 0);
        variable v_q    : signed(9 downto 0);
        variable v_w    : std_logic_vector(29 downto 0);
        variable v_e    : unsigned(7 downto 0);
        variable v_qz, v_qs : std_logic;
    begin
        if rising_edge(clk) then
            w1 <= (w0_v, w0_f, w0_n, w0_c, w0_fr);
            w2 <= w1;
            sq_r <= sq_q;
            sr_r <= sr_q;                  -- (the strand ROM's and the exp table's words, re-registered in fabric)
            ex_r <= ex_q;
            -- W3: T + (delta x frac + 2) / 4
            w3 <= w2;
            v_t := resize(unsigned(sq_r(3 downto 0)) * w2.fr, 6) + 2;
            w3_s <= unsigned(sq_r(15 downto 4)) + resize(v_t(5 downto 2), 12);
            -- W4: the product's rows, three bits of s a row: A b0 + 2A b1 and 4A b2
            w4 <= w3;
            v_a := resize(a_r(to_integer(w3.c)), 14);
            for k in 0 to 3 loop
                v_s := w3_s;
                if v_s(3 * k) = '1' then v_x0 := v_a; else v_x0 := (others => '0'); end if;
                if v_s(3 * k + 1) = '1' then v_x1 := shift_left(v_a, 1); else v_x1 := (others => '0'); end if;
                if v_s(3 * k + 2) = '1' then v_y := shift_left(v_a, 2); else v_y := (others => '0'); end if;
                w4_x(k) <= v_x0 + v_x1;
                w4_y(k) <= v_y;
            end loop;
            -- W5
            w5 <= w4;
            for k in 0 to 3 loop
                w5_pp(k) <= resize(w4_x(k), 15) + resize(w4_y(k), 15);
            end loop;
            -- W6
            w6 <= w5;
            w6_q1 <= resize(w5_pp(0), 18) + shift_left(resize(w5_pp(1), 18), 3);
            w6_q2 <= resize(w5_pp(2), 18) + shift_left(resize(w5_pp(3), 18), 3);
            -- W7
            w7 <= w6;
            w7_p <= resize(w6_q1, 24) + shift_left(resize(w6_q2, 24), 6);
            -- W8: the strand's sum (+- the product: one's complement and the carry-in); at wave 0 the strand's
            -- centre + its place on the sheet (from the load at the plume's first strand)
            if w7.v = '1' then
                v_p := signed(resize(w7_p, 27)) xor (26 downto 0 => w7.n);
                if w7.c = 0 then v_base := (others => '0'); else v_base := acc; end if;
                v_sum := (v_base & '1') + (v_p & w7.n);
                acc <= v_sum(27 downto 1);
                if w7.c = 0 then
                    if w7.f = '1' then
                        xs_base <= resize(ld_xc, 18) + resize(shift_right(ld_w0, 8), 18);
                        xs_w <= ld_w0 + signed(resize(ld_dw, 24));
                        xs_dw <= ld_dw;
                        xs_xc <= ld_xc;
                    else
                        xs_base <= resize(xs_xc, 18) + resize(shift_right(xs_w, 8), 18);
                        xs_w <= xs_w + signed(resize(xs_dw, 24));
                    end if;
                end if;
            end if;
            if w7.v = '1' and w7.c = 3 then sv(12) <= '1'; else sv(12) <= '0'; end if;
            sv(13 to 30) <= sv(12 to 29);
            if w7.c = 3 then x1_f <= w7.f; end if;

            -- X1 (12): x = base + sum >> 12 (Q4 real px)
            if sv(12) = '1' then
                x1_x <= xs_base + resize(shift_right(acc, 12), 18);
                f0_f <= x1_f;
            end if;
            -- F0 (13): Q2
            if sv(13) = '1' then
                f0_xq <= x1_x(17 downto 2);                    -- (the centre carries the + 2 that rounds)
                f1_f <= f0_f;
            end if;
            -- F1 (14): the gap to the last strand
            if sv(14) = '1' then
                f1_dx <= f0_xq - xqp;
                xqp <= f0_xq;
                f2_f <= f1_f;
            end if;
            -- F2 (15): |gap|, its sign, zero (also the plume's first strand: no strip); the profile's read (the
            -- strip before this strand: fj = j here)
            if sv(15) = '1' then
                if f1_dx(15) = '1' then
                    v_dx := -f1_dx;
                    f2_sg <= '1';
                else
                    v_dx := f1_dx;
                    f2_sg <= '0';
                end if;
                f2_g <= unsigned(v_dx(14 downto 0));
                if f1_dx = 0 or f2_f = '1' then f2_z <= '1'; else f2_z <= '0'; end if;
                f3_f <= f2_f;
                if f2_f = '1' then
                    fj <= to_unsigned(1, 7);
                else
                    fj <= fj + 1;
                end if;
            end if;
            -- F3 (16): the leading one; xq copy
            if sv(16) = '1' then
                f3_e <= f_lod(f2_g);
                f3_g <= f2_g;
                f3_z <= f2_z; f3_sg <= f2_sg; f4_f <= f3_f;
                xq_b <= f0_xq;
            end if;
            -- F4 (17): the 6 bits after the leading one (the log table's read at 18); LA - profile (the plume's LA
            -- from its first strand on)
            if sv(17) = '1' then
                v_m := shift_right(shift_left(resize(f3_g, 21), 6), to_integer(f3_e));
                f4_m <= v_m(5 downto 0);
                f4_e <= f3_e;
                f4_t1 <= f_la - signed(resize(unsigned(sr_r), 12));
                f4_z <= f3_z; f4_sg <= f3_sg; f7_f <= f4_f;
                if f4_f = '1' then f_la <= ld_la; end if;
            end if;
            -- F7 (20): - log2 gap (64 e + LOGM)
            if sv(20) = '1' then
                v_lg := f4_e & unsigned(sr_r(5 downto 0));
                f7_l <= f4_t1 - signed(resize(v_lg, 12));
                f7_z <= f4_z; f7_sg <= f4_sg; f8_f <= f7_f;
                xq_c <= xq_b;
            end if;
            -- F8 (21): the cap
            if sv(21) = '1' then
                if f7_l > C_WS_LDMAX then f8_l <= to_signed(C_WS_LDMAX, 12); else f8_l <= f7_l; end if;
                f8_z <= f7_z; f8_sg <= f7_sg; f9_f <= f8_f;
            end if;
            -- F9 (22): + the plume's fade (+ the exp table's offset)
            if sv(22) = '1' then
                f9_l <= f8_l + f_lmi;
                f9_z <= f8_z; f9_sg <= f8_sg; fa_f <= f9_f;
                if f9_f = '1' then f_lmi <= ld_lm + to_signed(C_WS_I0, 12); end if;
                xq_d <= xq_c;
            end if;
            -- F10 (23): - the plume's colour, per channel (the exp table's reads at 25, 26, 27)
            if sv(23) = '1' then
                for ch in 0 to 2 loop
                    fa_i(ch) <= f9_l - signed(resize(f_lc(ch), 12));
                end loop;
                fa_z <= f9_z; fa_sg <= f9_sg; q_f <= fa_f;
                if fa_f = '1' then f_lc <= ld_lc; end if;
            end if;
            if sv(25) = '1' then xq_e <= xq_d; end if;
            if sv(28) = '1' then xq_f <= xq_e; end if;
            -- the signed films (27: R, with the flags; 28: G; 29: B)
            if sv(27) = '1' then
                for ch in 0 to 2 loop
                    q_z(ch) <= fa_z or fa_i(ch)(11);
                end loop;
                q_sg <= fa_sg;
                q_pf <= q_f;
            end if;
            -- one negator: R at 27 (its flags straight from F10), G at 28, B at 29
            v_e := unsigned(ex_r);
            if sv(27) = '1' then
                v_qz := fa_z or fa_i(0)(11); v_qs := fa_sg;
            elsif sv(28) = '1' then
                v_qz := q_z(1); v_qs := q_sg;
            else
                v_qz := q_z(2); v_qs := q_sg;
            end if;
            if v_qz = '1' then v_e := (others => '0'); end if;
            v_q := (signed(resize(v_e, 10)) xor (9 downto 0 => v_qs)) + ("000000000" & v_qs);
            if sv(27) = '1' then q_q(0) <= v_q; end if;
            if sv(28) = '1' then q_q(1) <= v_q; end if;
            if sv(29) = '1' then q_q(2) <= v_q; end if;
            -- the deposit (30): the film change at the last strand's x; the rims (a plume's first two deposits:
            -- its strands 0 and N - 1, and the dummy's) carry the lead bit
            dq_ld <= '0';
            if sv(30) = '1' then
                for ch in 0 to 2 loop
                    v_w(10 * ch + 9 downto 10 * ch) := std_logic_vector(q_q(ch) - q_p(ch));
                end loop;
                q_p <= q_q;
                dq_w <= v_w;
                dq_x <= resize(dep_xp, 18);
                dep_xp <= xq_f;
                dq_v <= '1';
                dq_ld <= '1';
                dq_lead <= q_pf or fl_prev;
                fl_prev <= q_pf;
            end if;
            if le_kick = '1' then
                q_p <= (others => (others => '0'));
            end if;
        end if;
    end process p_wave;
    -- the shared table addresses (the ROMs register them): the profile at 15, the log at 18; the exp table at
    -- 25, 26, 27
    sr_a <= s_lpb + resize(fj, 9) when sv(15) = '1' else "100" & f4_m;
    ex_a <= unsigned(fa_i(0)(8 downto 0)) when sv(25) = '1' else
            unsigned(fa_i(1)(8 downto 0)) when sv(26) = '1' else
            unsigned(fa_i(2)(8 downto 0));

    ---------------------------------------------------------------------------
    -- [D] deposits (Soliton's unit, 10-bit channel words): |x| (x is from the
    -- centre; a left-half deposit folds over as its one's complement, its sign
    -- flips), the cell and 1/4-cell position; part = (e f + 2) >> 2 into the next
    -- cell, the rest into the cell; a deposit at or past the half's last cell
    -- lands whole in that cell (the films that run off the right edge close
    -- there).  Then the read-modify-write; the lead bit ORs into the cell's flag.
    ---------------------------------------------------------------------------
    p_dep : process(clk)
        variable v_au  : unsigned(17 downto 0);
        variable v_e   : signed(9 downto 0);
        variable v_p   : signed(11 downto 0);
        variable v_w1  : signed(9 downto 0);
        variable v_w0  : signed(9 downto 0);
        variable v_cell : unsigned(9 downto 0);
        variable v_dd  : std_logic_vector(29 downto 0);
        variable v_ok  : std_logic;
        variable v_sel : std_logic_vector(30 downto 0);
    begin
        if rising_edge(clk) then
            dp(2) <= dq_ld; dp(3 to 5) <= dp(2 to 4);
            -- P1
            if dq_ld = '1' then
                if dq_x(17) = '1' then
                    v_au := unsigned(not dq_x); p1_ng <= '1';                         -- |u| - 1
                else
                    v_au := unsigned(dq_x); p1_ng <= '0';
                end if;
                if v_au(17 downto 13) /= "00000" then p1_c <= (others => '1');
                else p1_c <= v_au(12 downto 3); end if;
                p1_f <= v_au(2 downto 1);
                p1_e <= dq_w;
                p1_ld <= dq_lead;
                if dq_w = (29 downto 0 => '0') then p1_v <= '0'; else p1_v <= dq_v; end if;
            end if;
            -- P2: the part for the next cell; at or past the last cell: all of it in the last cell
            if dp(2) = '1' then
                for ch in 0 to 2 loop
                    v_e := signed(p1_e(10 * ch + 9 downto 10 * ch));
                    v_p := to_signed(2, 12);
                    if p1_f(0) = '1' then v_p := v_p + resize(v_e, 12); end if;
                    if p1_f(1) = '1' then v_p := v_p + shift_left(resize(v_e, 12), 1); end if;
                    p2_w1(10 * ch + 9 downto 10 * ch) <= std_logic_vector(v_p(11 downto 2));
                end loop;
                if p1_c >= s_nc1 then
                    p2_c <= s_nc1; p2_w1 <= (others => '0');
                else
                    p2_c <= p1_c;
                end if;
                p2_e <= p1_e; p2_ng <= p1_ng; p2_v <= p1_v; p2_ld <= p1_ld;
            end if;
            -- P3: the two cells' words (inverted for a subtraction; the carry-in is the sign)
            if dp(3) = '1' then
                for ch in 0 to 2 loop
                    v_w1 := signed(p2_w1(10 * ch + 9 downto 10 * ch));
                    v_w0 := signed(p2_e(10 * ch + 9 downto 10 * ch)) - v_w1;
                    p3_d0(10 * ch + 9 downto 10 * ch) <= std_logic_vector(v_w0) xor (9 downto 0 => p2_ng);
                    p3_d1(10 * ch + 9 downto 10 * ch) <= std_logic_vector(v_w1) xor (9 downto 0 => p2_ng);
                end loop;
                p3_c <= p2_c(8 downto 0);
                if p2_c < s_nc then p3_ok0 <= '1'; else p3_ok0 <= '0'; end if;
                if p2_c < s_nc1 then p3_ok1 <= '1'; else p3_ok1 <= '0'; end if;
                p3_ng <= p2_ng; p3_v <= p2_v; p3_ld <= p2_ld;
            end if;
            -- cell writes: the cell (dp 4), the next (dp 5; not past the half)
            s_nc1 <= s_nc - 1;
            u1_v <= '0';
            if dp(4) = '1' then
                v_dd := p3_d0; v_ok := p3_ok0; v_cell := resize(p3_c, 10);
            else
                v_dd := p3_d1; v_ok := p3_ok1; v_cell := resize(p3_c, 10) + 1;
            end if;
            if (dp(4) = '1' or dp(5) = '1') and p3_v = '1' and v_ok = '1' then
                u1_v <= '1';
            end if;
            u1_a <= v_cell(8 downto 0); u1_d <= v_dd; u1_s <= p3_ng; u1_l <= p3_ld;

            -- read-modify-write: 1 address, 2 EBR data, 3 fabric + sum (forwarded from the three before), 4 write
            u2_v <= u1_v; u2_a <= u1_a; u2_d <= u1_d; u2_s <= u1_s; u2_l <= u1_l;
            u3_v <= u2_v; u3_a <= u2_a; u3_d <= u2_d; u3_s <= u2_s; u3_l <= u2_l;
            if e_lpar = '0' then u_qf <= cb0_q; else u_qf <= cb1_q; end if;
            u4_v <= u3_v; u4_a <= u3_a; u5_v <= u4_v; u5_a <= u4_a;
            if u2_v = '1' and u3_v = '1' and u2_a = u3_a then u_m1 <= '1'; else u_m1 <= '0'; end if;
            if u2_v = '1' and u4_v = '1' and u2_a = u4_a then u_m2 <= '1'; else u_m2 <= '0'; end if;
            if u2_v = '1' and u5_v = '1' and u2_a = u5_a then u_m3 <= '1'; else u_m3 <= '0'; end if;
            if u_m1 = '1' then v_sel := u_wd;
            elsif u_m2 = '1' then v_sel := u_wd2;
            elsif u_m3 = '1' then v_sel := u_wd3;
            else v_sel := u_qf; end if;
            u_we <= u3_v;
            u_wd2 <= u_wd; u_wd3 <= u_wd2;
            if u3_v = '1' then
                u_wa <= u3_a;
                u_wd <= (v_sel(30) or u3_l) & f_adds30(v_sel(29 downto 0), u3_d, u3_s);
            end if;
        end if;
    end process p_dep;

    -- cell buffer ports: the line engine's bank (e_lpar) gets the read-modify-write, the other the pixel side's
    -- read and clear; the zone sweep clears both
    p_sweep : process(clk)
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc >= 8 and s_zc < 520 then z_swe <= '1'; else z_swe <= '0'; end if;
            z_swa <= resize(s_zc - 8, 9);
        end if;
    end process p_sweep;

    cb0_ra <= u1_a when e_lpar = '0' else p_ra;
    cb1_ra <= u1_a when e_lpar = '1' else p_ra;
    cb0_wa <= z_swa when z_swe = '1' else u_wa when e_lpar = '0' else p_cwa;
    cb1_wa <= z_swa when z_swe = '1' else u_wa when e_lpar = '1' else p_cwa;
    cb0_wd <= (others => '0') when z_swe = '1' or e_lpar = '1' else u_wd;
    cb1_wd <= (others => '0') when z_swe = '1' or e_lpar = '0' else u_wd;
    cb0_we <= '1' when z_swe = '1' else u_we when e_lpar = '0' else p_cwe;
    cb1_we <= '1' when z_swe = '1' else u_we when e_lpar = '1' else p_cwe;

    ---------------------------------------------------------------------------
    -- [P] PIXEL PATH (stage k = av(k)): 0 column; 1 cell address (left half
    -- backward, right half forward); 2 EBR; 3 fabric (right half: the cell is
    -- cleared); 4 the cell's sum; 5 + the paper (Gel), table index, the lead
    -- flag; 6 table (two copies: R G, then B); 7 / 8 the cell's T; 9 / 10 matrix
    -- (Light inverts on the way in); 11 ink, film or black
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_sum : std_logic_vector(29 downto 0);
        variable v_q   : std_logic_vector(29 downto 0);
        variable v_ch  : unsigned(9 downto 0);
        variable v_tn  : t_u10x3;
        variable v_c   : t_u10x3;
        variable v_r, v_g, v_bb : signed(19 downto 0);
        variable v_y, v_u, v_v : signed(19 downto 0);
    begin
        if rising_edge(clk) then
            -- 0 -> 1: the column and the cell (a down-counter: NC - 1 .. 0 on the left half, then -1 .. -NC whose
            -- one's complement is the right half's 0 .. NC - 1)
            if g_start = '1' then
                p_x <= (others => '0');
                p_cd <= s_nc1;
            elsif g_avid = '1' then
                p_x <= p_x + 1;
                if p_x(0) = '1' then p_cd <= p_cd - 1; end if;
            end if;
            if p_cd(9) = '1' then p_ra <= not p_cd(8 downto 0); else p_ra <= p_cd(8 downto 0); end if;
            p_ra2 <= p_ra;
            p_rgt(1) <= p_cd(9); p_rgt(2 to 5) <= p_rgt(1 to 4);
            p_par(1) <= p_x(0);
            for k in 2 to 14 loop p_par(k) <= p_par(k - 1); end loop;
            if e_lpar = '0' then p3_q <= cb1_q; else p3_q <= cb0_q; end if;
            -- the clear (right half, the cell's first pixel, stage 3)
            p_cwe <= av(2) and not p_par(2) and p_rgt(2);
            p_cwa <= p_ra2;

            -- 3 -> 4: the sum (left half: before this cell, then minus it; right half: plus it)
            v_q := p3_q(29 downto 0);
            if p_rgt(3) = '0' then v_q := not v_q; end if;
            v_sum := f_adds30(p_acc, v_q, not p_rgt(3));
            if g_start = '1' then
                p_acc <= (others => '0');
            elsif av(3) = '1' and p_par(3) = '0' then
                p_acc <= v_sum;
                if p_rgt(3) = '0' then p_vals <= p_acc; else p_vals <= v_sum; end if;
                p4_f <= p3_q(30);
            end if;

            -- 4 -> 5: + the paper (Gel), the table index (d / 2) and the black flag (d >= 512); the lead flag
            for ch in 0 to 2 loop
                v_ch := unsigned(p_vals(10 * ch + 9 downto 10 * ch));
                if s_light = '0' then v_ch := v_ch + to_unsigned(C_WS_GEL(ch), 10); end if;
                p5_ta(ch) <= v_ch(8 downto 1);
                p5_z(ch) <= v_ch(9);
            end loop;
            p6_z <= p5_z; p7_z <= p6_z;
            p5_f <= p4_f;
            -- 5 -> 6: the keyer (the rims' flags)
            p_ink(6) <= p5_f and av(5);
            for k in 7 to 10 loop p_ink(k) <= p_ink(k - 1); end loop;
            -- 6 -> 7: R and G of the cell (its first pixel); 7 -> 8: the cell's T (B straight from the table)
            if p_par(6) = '0' then tf_r <= unsigned(t0_q); tf_g <= unsigned(t1_q); end if;
            v_tn(0) := tf_r; v_tn(1) := tf_g; v_tn(2) := unsigned(t0_q);
            for ch in 0 to 2 loop
                if p7_z(ch) = '1' then v_tn(ch) := (others => '0'); end if;
            end loop;
            if p_par(7) = '0' then p8_t <= v_tn; end if;
            -- 8 -> 9: Light: 1023 - T; matrix partial products (Y x 256 from 10-bit RGB; U, V x 64 from the top
            -- 8 bits; U = Cr, V = Cb; two-term coefficients: Y 64 128 24, Cr 112 -96 -16, Cb -32 -80 112);
            -- 9 -> 10: sums
            for ch in 0 to 2 loop
                v_c(ch) := p8_t(ch) xor (9 downto 0 => s_light);
            end loop;
            v_r := signed(resize(v_c(0), 20)); v_g := signed(resize(v_c(1), 20)); v_bb := signed(resize(v_c(2), 20));
            p9_y1 <= shift_left(v_r, 6);                                          -- 64 R
            p9_y2 <= shift_left(v_g, 7) + 16384;                                  -- 128 G + 64 x 256
            p9_y3 <= shift_left(v_bb, 4) + shift_left(v_bb, 3);                   -- 24 B
            v_r := signed(resize(v_c(0)(9 downto 2), 20)); v_g := signed(resize(v_c(1)(9 downto 2), 20));
            v_bb := signed(resize(v_c(2)(9 downto 2), 20));
            p9_u1 <= shift_left(v_r, 7) - shift_left(v_r, 4) + 32768;            -- 112 R + 512 x 64
            p9_u2 <= shift_left(v_g, 6) + shift_left(v_g, 5);                     -- 96 G
            p9_u3 <= shift_left(v_bb, 4);                                         -- 16 B
            p9_v1 <= shift_left(v_r, 5);                                          -- 32 R
            p9_v2 <= shift_left(v_g, 6) + shift_left(v_g, 4);                     -- 80 G
            p9_v3 <= shift_left(v_bb, 7) - shift_left(v_bb, 4) + 32768;          -- 112 B + 512 x 64
            v_y := p9_y1 + p9_y2 + p9_y3;
            v_u := p9_u1 - p9_u2 - p9_u3;
            v_v := p9_v3 - p9_v1 - p9_v2;
            p10_y <= unsigned(v_y(17 downto 8));
            p10_u <= unsigned(v_u(15 downto 6));
            p10_v <= unsigned(v_v(15 downto 6));
            -- 10 -> 11: ink or film; black outside the generated avid
            if av(10) = '0' then
                s_y11 <= to_unsigned(64, 10); s_u11 <= to_unsigned(512, 10); s_v11 <= to_unsigned(512, 10);
            elsif s_lead = '1' and p_ink(10) = '1' then
                s_y11 <= C_INK_Y; s_u11 <= C_INK_U; s_v11 <= C_INK_V;
            else
                s_y11 <= p10_y; s_u11 <= p10_u; s_v11 <= p10_v;
            end if;
        end if;
    end process p_pix;
    -- table addresses: the cell's first pixel R and G, its second B (stage 5)
    t0_a <= p5_ta(0) when p_par(5) = '0' else p5_ta(2);
    t1_a <= p5_ta(1);

    ---------------------------------------------------------------------------
    -- [F] Output conditioning (damier's, HW-confirmed against the HD HDMI bars):
    -- [1 2 1]/4 on Y, U and V (neutral outside the row: s_*11 is), luma 13/16
    -- above black, the blanking gate.  13 filter, 14 luma scale and gate = out.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_d1(0) <= s_y11; s_d1(1) <= s_u11; s_d1(2) <= s_v11;
            s_d2 <= s_d1;
            v_s := resize(s_y11, 12) + shift_left(resize(s_d1(0), 12), 1) + resize(s_d2(0), 12);
            s_y13 <= v_s(11 downto 2);
            v_s := resize(s_u11, 12) + shift_left(resize(s_d1(1), 12), 1) + resize(s_d2(1), 12);
            s_u13 <= v_s(11 downto 2);
            v_s := resize(s_v11, 12) + shift_left(resize(s_d1(2), 12), 1) + resize(s_d2(2), 12);
            s_v13 <= v_s(11 downto 2);
            if s_y13 > 64 then v_dl := s_y13 - 64; else v_dl := (others => '0'); end if;
            if av(C_AV - 1) = '1' then
                s_y14 <= s_y13 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_u14 <= s_u13; s_v14 <= s_v13;
            else
                s_y14 <= to_unsigned(64, 10); s_u14 <= to_unsigned(512, 10); s_v14 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y14);
    data_out.u       <= std_logic_vector(s_u14);
    data_out.v       <= std_logic_vector(s_v14);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= data_in.field_n;          -- (tied high on every input; it only changes in the vblank)
    data_out.avid    <= av(C_AV);

end architecture wisp;
