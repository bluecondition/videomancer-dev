-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Oxbow (v0.2.0, 2026-12-21).  Fisk's map of the Mississippi's old courses, live: a meandering river (a chain of up
-- to 254 points that migrates by its own curvature, lagged down the stream) wanders across its valley, pinches off
-- its loops as oxbow lakes and every so often lays its present course down as the newest of six old ones, which fade
-- out oldest first; flat colour with thin dark bank lines over the whole frame.
--
--   [C] ENGINE    once a field: Bishop II's 24-bit microcoded machine (768 words of code here), with a point RAM and a
--                 work RAM of its own (XLD / XST) and the course store's write port (CSW); a 12 x 24 multiplier with
--                 rounding, ABS.  It steps the river, cuts its loops off, lays down old courses, reads the controls,
--                 the active table's peak (the edge guard) and the camera's light balance, re-steps every course at
--                 80 px into the back half of the course store and flips the halves.  A pass that misses a field
--                 start waits for the next; the finder then draws the courses it already has.
--   [E] FINDER    per band of 4 rows (8 where a class's C_K_BS is 3), one band ahead of the walker: walks every
--                 course's chain of 80-px steps, a step every two clocks (two multipliers give each point's screen
--                 position and each step's offset exactly), forms the corner-cut bank vertices a pair a clock, and for
--                 each bank or cap edge that starts in the band works out its slope (a serial divide) and appends a
--                 record to the active table.
--   [F] WALKER    per line, for the next row: a record a clock; each live record toggles its plane's bit in the cell
--                 it crosses (even-odd fill) in the idle bank of the line buffer, then steps.
--   [G] PIXEL     the line buffer read and cleared behind the beam, parity per plane along the row, the top plane
--                 wins, ink where the top plane changes from the cell to the left or above (S8 Banks gates it),
--                 colours (a table of four palettes), Bishop II's output conditioning ([1 2 1] on Y, U and V, luma
--                 toward black), blanking gate, generated avid.
--   [H] CAMERA    luma sums of the picture's top and bottom halves (every 16th pixel of every 4th row) for the engine.
--
-- The model, bit for bit, is in gen/ (oxprog.py the microprogram, oxmodel.py the drawing); oxbow_pkg.vhd comes from
-- gen_pkg.py there.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.oxbow_pkg.all;
use work.all;

architecture oxbow of program_top is
    constant C_LAT : integer := 16;   -- = processing_delay_clks
    constant C_AV  : integer := 10;   -- generated avid (6 after the source's) + 10

    attribute no_rw_check : boolean;
    attribute ram_style : string;

    -- ==== [A] timing ====
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : integer range 0 to 7 := 0;
    signal k_csh, k_bs3, k_ra : std_logic := '1';
    signal k_x0   : signed(13 downto 0) := (others => '0');
    signal k_sx, k_sy, k_csx, k_csy : unsigned(11 downto 0) := to_unsigned(2048, 12);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq, s_avr : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_w64  : signed(20 downto 0) := to_signed(1920 * 64, 21);
    signal s_row  : unsigned(10 downto 0) := (others => '0');
    signal s_rows : unsigned(10 downto 0) := to_unsigned(1080, 11);
    signal s_bmax : unsigned(9 downto 0) := to_unsigned(135, 10);    -- bands in a field
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(4 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr, s_vsync_sr : t_bit_shift := (others => '1');
    signal av : std_logic_vector(0 to C_LAT) := (others => '0');

    -- ==== field start ====
    signal s_zgo_d, f_go, sr_cur, wd_hold : std_logic := '0';
    signal wd_n   : unsigned(1 downto 0) := (others => '0');
    signal f_hs   : std_logic := '0';

    -- ==== [C] engine ====
    type t_rf16 is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_rf8  is array (0 to 255) of std_logic_vector(7 downto 0);
    function rf_lo(c : t_c_rfinit) return t_rf16 is
        variable r : t_rf16;
    begin
        for i in 0 to 255 loop r(i) := c(i)(15 downto 0); end loop;
        return r;
    end function;
    function rf_hi(c : t_c_rfinit) return t_rf8 is
        variable r : t_rf8;
    begin
        for i in 0 to 255 loop r(i) := c(i)(23 downto 16); end loop;
        return r;
    end function;
    signal rf_l : t_rf16 := rf_lo(C_RFINIT);
    signal rf_h : t_rf8  := rf_hi(C_RFINIT);
    attribute ram_style of rf_l : signal is "block";
    attribute ram_style of rf_h : signal is "block";
    attribute no_rw_check of rf_l : signal is true;
    attribute no_rw_check of rf_h : signal is true;
    signal rf_ra  : unsigned(7 downto 0);
    signal rf_ql  : std_logic_vector(15 downto 0) := (others => '0');
    signal rf_qh  : std_logic_vector(7 downto 0) := (others => '0');
    signal rf_q   : std_logic_vector(23 downto 0);
    signal u_pc   : unsigned(9 downto 0) := (others => '0');
    signal u_st   : unsigned(2 downto 0) := (others => '0');   -- 0 fetch 1 decode 2 operand A 3 operand B 4 execute
    signal u_gwt  : unsigned(2 downto 0) := (others => '0');
    signal u_ir   : std_logic_vector(31 downto 0) := (others => '0');
    signal u_roma, u_romb : std_logic_vector(31 downto 0) := (others => '0');
    signal u_romsel : std_logic := '0';
    signal u_rom  : std_logic_vector(31 downto 0);
    signal u_fa   : unsigned(9 downto 0);
    signal u_wlast, u_we, u_owe : std_logic := '0';
    signal u_wa   : unsigned(7 downto 0) := (others => '0');
    signal u_wd   : std_logic_vector(23 downto 0) := (others => '0');
    signal u_ctlv, u_ctlr : signed(23 downto 0) := (others => '0');
    signal u_sh, u_b : signed(23 downto 0) := (others => '0');
    signal u_shc  : unsigned(3 downto 0) := (others => '0');
    signal u_rsel : unsigned(2 downto 0) := (others => '0');
    signal u_rwr, u_cin, u_ismin, u_isabs, u_bltr : std_logic := '0';
    signal u_romr : signed(23 downto 0) := (others => '0');
    signal u_go   : std_logic := '0';
    signal u_park : std_logic := '1';
    signal u_hold : std_logic := '1';      -- held at word 0 until the first field begins
    signal qs_ang : unsigned(9 downto 0) := (others => '0');
    signal qs_q   : std_logic_vector(11 downto 0) := (others => '0');
    signal qs_d   : unsigned(11 downto 0) := (others => '0');
    signal qs_n1, qs_n2 : std_logic := '0';
    -- the engine's own memories: river points (512 x 24) and work (256 x 24)
    type t_pr16 is array (0 to 511) of std_logic_vector(15 downto 0);
    type t_pr8  is array (0 to 511) of std_logic_vector(7 downto 0);
    function pr_lo(c : t_c_pr) return t_pr16 is
        variable r : t_pr16;
    begin
        for i in 0 to 511 loop r(i) := c(i)(15 downto 0); end loop;
        return r;
    end function;
    function pr_hi(c : t_c_pr) return t_pr8 is
        variable r : t_pr8;
    begin
        for i in 0 to 511 loop r(i) := c(i)(23 downto 16); end loop;
        return r;
    end function;
    function wr_lo(c : t_c_wr) return t_rf16 is
        variable r : t_rf16;
    begin
        for i in 0 to 255 loop r(i) := c(i)(15 downto 0); end loop;
        return r;
    end function;
    function wr_hi(c : t_c_wr) return t_rf8 is
        variable r : t_rf8;
    begin
        for i in 0 to 255 loop r(i) := c(i)(23 downto 16); end loop;
        return r;
    end function;
    signal pr_l : t_pr16 := pr_lo(C_PRINIT);
    signal pr_h : t_pr8  := pr_hi(C_PRINIT);
    signal wr_l : t_rf16 := wr_lo(C_WRINIT);
    signal wr_h : t_rf8  := wr_hi(C_WRINIT);
    attribute ram_style of pr_l : signal is "block";
    attribute ram_style of pr_h : signal is "block";
    attribute ram_style of wr_l : signal is "block";
    attribute ram_style of wr_h : signal is "block";
    attribute no_rw_check of pr_l : signal is true;
    attribute no_rw_check of pr_h : signal is true;
    attribute no_rw_check of wr_l : signal is true;
    attribute no_rw_check of wr_h : signal is true;
    signal x_ra, x_wa : unsigned(9 downto 0) := (others => '0');
    signal x_we   : std_logic := '0';
    signal x_wd   : std_logic_vector(23 downto 0) := (others => '0');
    signal pr_ql, wr_ql : std_logic_vector(15 downto 0) := (others => '0');
    signal pr_qh, wr_qh : std_logic_vector(7 downto 0) := (others => '0');
    signal x_sel  : std_logic := '0';
    signal x_d    : std_logic_vector(23 downto 0) := (others => '0');
    -- output ports: the palette (port 0), each rank's colour code (ports 1 .. 8), the header set (port 10).  The
    -- palette and the codes take effect with the header set, at the next field start.
    type t_code is array (0 to 7) of unsigned(3 downto 0);
    constant C_CODE0 : t_code := (x"1", x"2", x"3", x"4", x"5", x"6", x"8", x"8");
    signal c_coden, c_code : t_code := C_CODE0;
    signal s_paln, s_pal : unsigned(1 downto 0) := (others => '0');
    signal o_hs   : std_logic := '0';

    -- ==== the engine's multiplier: signed 12 x 12, a nibble of the second operand a clock ====
    signal m_eng  : std_logic := '0';
    signal m_a    : signed(11 downto 0) := (others => '0');
    signal m_bs   : std_logic_vector(23 downto 0) := (others => '0');
    signal m_k, m_ppk : unsigned(2 downto 0) := "110";
    signal m_pp   : signed(16 downto 0) := (others => '0');
    signal m_acc  : signed(36 downto 0) := (others => '0');
    signal m_rdy, m_rnd : std_logic := '0';

    -- ==== course store: 10 regions of 96 steps (dx [15:8], dy [7:0]) and two header sets at 960 ====
    type t_cs is array (0 to 1023) of std_logic_vector(15 downto 0);
    function cs_init(c : t_c_cs) return t_cs is
        variable r : t_cs;
    begin
        for i in 0 to 1023 loop r(i) := c(i); end loop;
        return r;
    end function;
    signal cs_ram : t_cs := cs_init(C_CSINIT);
    attribute ram_style of cs_ram : signal is "block";
    attribute no_rw_check of cs_ram : signal is true;
    signal c_we   : std_logic := '0';
    signal c_wa   : unsigned(9 downto 0) := (others => '0');
    signal c_wd   : std_logic_vector(15 downto 0) := (others => '0');
    signal cs_ra  : unsigned(9 downto 0) := (others => '0');
    signal cs_q   : std_logic_vector(15 downto 0) := (others => '0');

    -- ==== [E] finder ====
    signal fen, stall_r : std_logic := '0';
    signal sc_st  : integer range 0 to 13 := 0;
    signal sc_ph  : std_logic := '0';
    signal sc_nb, sc_band : unsigned(9 downto 0) := (others => '0');
    signal sc_p   : unsigned(2 downto 0) := (others => '0');
    signal sc_base : unsigned(9 downto 0) := (others => '0');
    signal sc_n, sc_j : unsigned(6 downto 0) := (others => '0');
    signal sc_hw  : unsigned(4 downto 0) := (others => '0');
    signal sc_rank : unsigned(2 downto 0) := (others => '0');
    signal sc_vx, sc_vy : signed(13 downto 0) := (others => '0');
    signal sc_hix, sc_hiy : signed(20 downto 0) := (others => '0');
    signal sc_kx, sc_ky : unsigned(11 downto 0) := (others => '0');
    signal sc_b0  : std_logic := '1';          -- the band is band 0
    -- pipeline tags: valid, slot (0 then 1: a step is two clocks), first step, last step, rank
    signal pa_v, pb_v, pc_v, pd_v, pm_v, pe_v, ph_v, pi_v : std_logic := '0';
    signal pa_s, pb_s, pc_s, pd_s, pm_s, pe_s, ph_s, pi_s : std_logic := '0';
    signal pa_f, pb_f, pc_f, pd_f, pm_f, pe_f, ph_f, pi_f : std_logic := '0';
    signal pa_l, pb_l, pc_l, pd_l, pm_l, pe_l, ph_l, pi_l : std_logic := '0';
    type t_rk is array (0 to 7) of unsigned(2 downto 0);
    signal p_rk   : t_rk := (others => (others => '0'));    -- rank by stage A B C D M E H I
    signal q_c    : std_logic_vector(15 downto 0) := (others => '0');
    -- the two multipliers: d (signed 8) x c (unsigned 12), two stages
    type t_s8x2  is array (0 to 1) of signed(7 downto 0);
    type t_u12x2 is array (0 to 1) of unsigned(11 downto 0);
    type t_u16x2 is array (0 to 1) of unsigned(15 downto 0);
    type t_s17x2 is array (0 to 1) of signed(16 downto 0);
    type t_s21x2 is array (0 to 1) of signed(20 downto 0);
    signal fm_d   : t_s8x2;
    signal fm_c   : t_u12x2;
    signal fm_dr  : t_s8x2  := (others => (others => '0'));     -- the operands, registered (stage D)
    signal fm_cr  : t_u12x2 := (others => (others => '0'));
    signal fm_lo  : t_u16x2 := (others => (others => '0'));
    signal fm_hi  : t_s17x2 := (others => (others => '0'));
    signal fm_p   : t_s21x2 := (others => (others => '0'));
    -- F: the point (running sums, 1/2048 px: (x - X0) * SX, y * SY + 1024), the step's product and offset;
    -- H: the corner cut Q, then R; I: the bank pair V + o, V - o
    signal fa_x, fa_y, v_hx, v_hy : signed(25 downto 0) := (others => '0');
    signal d_hx, d_hy : signed(20 downto 0) := (others => '0');
    signal o_fx, o_fy, o_hx, o_hy : signed(13 downto 0) := (others => '0');
    signal i_ax, i_bx : signed(19 downto 0) := (others => '0');
    signal i_ar, i_br : signed(12 downto 0) := (others => '0');
    signal i_ai, i_bi : std_logic := '0';      -- the row is in the band (above the top: band 0)
    -- J: the pair and the one before it on the same banks; the edges of the pair entering J
    signal j_pax, j_pbx, j_cax, j_cbx : signed(19 downto 0) := (others => '0');
    signal j_par, j_pbr, j_car, j_cbr : signed(12 downto 0) := (others => '0');
    signal j_pai, j_pbi, j_cai, j_cbi : std_logic := '0';
    signal j_paw, j_pbw, j_caw, j_cbw : std_logic := '0';   -- x left of the picture's right edge
    signal j_pap, j_pbp, j_cap, j_cbp : std_logic := '0';   -- row below the top (> 0)
    signal sc_lead : unsigned(10 downto 0) := to_unsigned(1, 11);   -- the walker's band + 1 (a clock late: safe)
    signal j_pend, j_lt : std_logic_vector(2 downto 0) := (others => '0');   -- bank A, bank B, cap
    signal j_rk   : unsigned(2 downto 0) := (others => '0');
    signal jm_nxt, jl_nxt : std_logic_vector(2 downto 0);
    -- edge unit
    signal e2_v, e2_ok, e2_sg, e2_big : std_logic := '0';
    signal e2_tx  : signed(19 downto 0) := (others => '0');
    signal e2_adx : unsigned(13 downto 0) := (others => '0');
    signal e2_rt, e2_rb : signed(12 downto 0) := (others => '0');
    signal e2_n   : unsigned(6 downto 0) := (others => '0');
    signal e2_rk  : unsigned(2 downto 0) := (others => '0');
    signal e_adv  : std_logic;
    -- divider
    signal dv_st  : integer range 0 to 4 := 0;
    signal dv_tx  : signed(19 downto 0) := (others => '0');
    signal dv_rt, dv_rb : signed(12 downto 0) := (others => '0');
    signal dv_n   : unsigned(6 downto 0) := (others => '0');
    signal dv_num : unsigned(14 downto 0) := (others => '0');
    signal dv_r   : unsigned(7 downto 0) := (others => '0');
    signal dv_q   : unsigned(11 downto 0) := (others => '0');
    signal dv_cnt : unsigned(2 downto 0) := (others => '0');
    signal dv_sg  : std_logic := '0';
    signal dv_rk  : unsigned(2 downto 0) := (others => '0');
    signal dv_j   : unsigned(6 downto 0) := (others => '0');
    signal dv_acc : unsigned(18 downto 0) := (others => '0');
    signal app_go, sc_app : std_logic := '0';
    signal ap_rec : std_logic_vector(47 downto 0);
    signal f_busy : std_logic;

    -- ==== active table: [46:42] rows to wait, [41:39] rank, [38:32] rows left, [31] slope sign, [30:19] slope 6.6,
    --      [18:0] x 13.6 (signed) ====
    type t_ac is array (0 to 255) of std_logic_vector(15 downto 0);
    signal ac0, ac1, ac2 : t_ac := (others => (others => '0'));
    attribute ram_style of ac0 : signal is "block";
    attribute ram_style of ac1 : signal is "block";
    attribute ram_style of ac2 : signal is "block";
    attribute no_rw_check of ac0 : signal is true;
    attribute no_rw_check of ac1 : signal is true;
    attribute no_rw_check of ac2 : signal is true;
    signal ac_q   : std_logic_vector(47 downto 0) := (others => '0');
    signal ac_we  : std_logic := '0';
    signal ac_wa  : unsigned(7 downto 0) := (others => '0');
    signal ac_wd  : std_logic_vector(47 downto 0) := (others => '0');
    signal aw_we  : std_logic;
    signal aw_a   : unsigned(7 downto 0);
    signal aw_d   : std_logic_vector(47 downto 0);
    signal act_n  : unsigned(7 downto 0) := (others => '0');
    signal s_pk, s_peak : unsigned(7 downto 0) := (others => '0');      -- the active table's peak, this / last field

    -- ==== [F] walker ====
    signal wk_st  : integer range 0 to 1 := 0;
    signal wk_en  : std_logic;
    signal wk_nxt, wk_row : unsigned(10 downto 0) := (others => '0');
    signal wk_i, wk_j, wk_end : unsigned(7 downto 0) := (others => '0');
    signal wk_can, wk_tgok : std_logic := '0';
    signal r1_v, r1_cp, r2_v, r2_cp : std_logic := '0';
    signal r2_rec : std_logic_vector(46 downto 0) := (others => '0');
    signal t1_v, t1_b, t2_v, t2_b, t2_fwd : std_logic := '0';
    signal t1_a, t2_a : unsigned(9 downto 0) := (others => '0');
    signal t1_m, t2_m, t_wd, t_wdr : std_logic_vector(7 downto 0) := (others => '0');
    -- line buffer: 1024 cells of 8 toggle bits a bank.  Bank A holds the even rows; s_row(0) = '0': the walker builds
    -- in A while the beam shows B.
    type t_lb is array (0 to 1023) of std_logic_vector(7 downto 0);
    signal lba, lbb : t_lb := (others => (others => '0'));
    attribute ram_style of lba : signal is "block";
    attribute ram_style of lbb : signal is "block";
    attribute no_rw_check of lba : signal is true;
    attribute no_rw_check of lbb : signal is true;
    signal lba_q, lbb_q : std_logic_vector(7 downto 0) := (others => '0');
    signal lba_ra, lbb_ra, lba_wa, lbb_wa : unsigned(9 downto 0);
    signal lba_we, lbb_we : std_logic;
    signal lba_wd, lbb_wd : std_logic_vector(7 downto 0);
    signal cl_run : std_logic := '0';
    signal cl_a   : unsigned(9 downto 0) := (others => '0');

    -- ==== [G] pixel path ====
    signal dx0    : unsigned(10 downto 0) := (others => '0');
    signal x_cx   : unsigned(9 downto 0);
    signal p1_cx, p2_cx, p3_cx, p4_cx : unsigned(9 downto 0) := (others => '0');
    signal p1_f, p2_f, p1_l, p2_l, p3_l, p4_l, p1_c0, p2_c0, p3_c0, p4_c0 : std_logic := '0';
    signal p2_lb  : std_logic_vector(7 downto 0) := (others => '0');
    signal p2_rs, p3_rs, p4_rs : unsigned(3 downto 0) := (others => '0');
    signal s_par  : std_logic_vector(7 downto 0) := (others => '0');
    signal p4_t, t_prev : unsigned(3 downto 0) := (others => '0');
    signal p5_idx : unsigned(3 downto 0) := (others => '0');
    signal s_banks : std_logic := '1';
    -- ==== [H] camera ====
    signal cm_s, cm_hb, cm_hbq : std_logic := '0';
    signal cm_d   : unsigned(5 downto 0) := (others => '0');
    signal cm_acc, cm_lt, cm_lb : unsigned(20 downto 0) := (others => '0');
    signal p6_col : std_logic_vector(23 downto 0) := x"108080";
    signal s_first : std_logic := '0';
    -- the row store: the top plane of each cell of the row above (15: a vertical change was inked there)
    type t_rs is array (0 to 1023) of std_logic_vector(3 downto 0);
    signal rs_ram : t_rs := (others => (others => '0'));
    attribute ram_style of rs_ram : signal is "block";
    attribute no_rw_check of rs_ram : signal is true;
    signal rs_q   : std_logic_vector(3 downto 0) := (others => '0');
    signal rs_we  : std_logic := '0';
    signal rs_wa  : unsigned(9 downto 0) := (others => '0');
    signal rs_wd  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_y7 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u7, s_v7 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_u10x3 is array (0 to 2) of unsigned(9 downto 0);
    signal s_d1, s_d2 : t_u10x3 := (to_unsigned(64, 10), to_unsigned(512, 10), to_unsigned(512, 10));
    signal s_y9, s_y10 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u9, s_v9, s_u10, s_v10 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- an edge is ready to append in this band: the rows differ and the higher end's row is in the band
    function f_edge(ru, rv : signed(12 downto 0); iu, iv : std_logic) return std_logic is
    begin
        if ru < rv then return iu;
        elsif rv < ru then return iv;
        else return '0';
        end if;
    end function;
begin

    ---------------------------------------------------------------------------
    -- [A] timing: the vblank zone (no active video for 1024 clocks), measured width and rows, the class constants
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_t : integer range 0 to 15;
        variable v_c : integer range 0 to 7;
        variable v_b : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            v_t := to_integer(unsigned(s_tid));
            v_c := C_TCLASS(v_t);
            s_cls <= v_c;
            if C_K_CSH(v_c) = 1 then k_csh <= '1'; else k_csh <= '0'; end if;
            if C_K_BS(v_c) = 3 then k_bs3 <= '1'; else k_bs3 <= '0'; end if;
            if C_K_RA(v_c) = 1 then k_ra <= '1'; else k_ra <= '0'; end if;
            k_x0  <= to_signed(C_K_X0(v_c), 14);
            k_sx  <= to_unsigned(C_K_SX(v_c), 12);
            k_sy  <= to_unsigned(C_K_SY(v_c), 12);
            k_csx <= to_unsigned(C_K_CSX(v_c), 12);
            k_csy <= to_unsigned(C_K_CSY(v_c), 12);

            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;

            s_avq <= data_in.avid;
            s_avr <= data_in.avid and not s_avq;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;
            if s_zgo = '1' then
                if s_row /= 0 then s_rows <= s_row; end if;       -- (no lines yet at power-up: keep the default)
                s_row <= (others => '0');
            elsif s_avr = '1' and s_row /= 2047 then
                s_row <= s_row + 1;
            end if;
            if s_zgo = '1' then
                if s_wmax /= 0 then s_w <= s_wmax; end if;
                s_wmax <= (others => '0');
            end if;
            s_w64 <= signed(resize(s_w & "000000", 21));
            if k_bs3 = '1' then
                v_b := resize(s_rows, 12) + 7;  s_bmax <= resize(v_b(11 downto 3), 10);
            else
                v_b := resize(s_rows, 12) + 3;  s_bmax <= v_b(11 downto 2);
            end if;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
            end loop;
            av(1 to C_LAT) <= av(0 to C_LAT - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;

    -- generated avid (parity-locked: 6 clocks after the source's first sample, 7 on a line of the other parity)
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
    -- field start: a clock after the vblank zone begins the finder starts on the front header set.  If the engine is
    -- parked at WAIT, the front set first becomes the one it last chose (with its palette and codes) and the engine
    -- starts its next pass; if not (a pass still running), the finder draws the set it has and the engine finishes and
    -- waits for the next field.  Three such fields in a row put the engine back on hold; it restarts from word 0.
    ---------------------------------------------------------------------------
    p_field : process(clk)
    begin
        if rising_edge(clk) then
            f_go    <= '0';
            wd_hold <= '0';
            s_zgo_d <= s_zgo;
            if s_zgo = '1' then
                sr_cur <= '0';
            end if;
            if s_zgo_d = '1' then
                sr_cur <= '1';
                if u_park = '1' and u_go = '0' then
                    f_go <= '1'; f_hs <= o_hs; wd_n <= (others => '0');
                    s_pal <= s_paln; c_code <= c_coden;
                elsif wd_n = 2 then
                    wd_hold <= '1'; wd_n <= (others => '0');
                else
                    wd_n <= wd_n + 1;
                end if;
            end if;
        end if;
    end process p_field;

    ---------------------------------------------------------------------------
    -- [C] engine (Bishop II's): one pass a field, parked at WAIT until the next field starts
    ---------------------------------------------------------------------------
    p_ueng : process(clk)
        variable v_r      : signed(23 downto 0);
        variable v_op     : integer range 0 to 31;
        variable v_op2    : integer range 0 to 31;
        variable v_stl    : boolean;
        variable v_jmp    : boolean;
        variable v_fa     : std_logic_vector(23 downto 0);
        variable v_sum    : signed(24 downto 0);
        variable v_s26    : signed(25 downto 0);
        variable v_blt    : std_logic;
        variable v_bt     : signed(23 downto 0);
    begin
        if rising_edge(clk) then
            u_wlast <= u_we;
            u_we  <= '0';
            u_owe <= '0';
            m_eng <= '0';
            x_we  <= '0';
            c_we  <= '0';

            if u_hold = '1' then
                u_st   <= "000";
                u_pc   <= (others => '0');
                u_gwt  <= (others => '0');
                u_go   <= '0';
                u_park <= '1';
                if f_go = '1' then
                    u_hold <= '0';
                    u_park <= '0';
                end if;
            else
                if f_go = '1' then u_go <= '1'; end if;
                case to_integer(u_st) is
                    when 0 =>                      -- fetch (after a jump only)
                        u_st <= "001";
                    when 1 =>                      -- decode: operand A's address goes straight off the ROM output
                        u_ir <= u_rom;
                        u_st <= "010";
                    when 2 =>                      -- operand A (the previous result lands on this read's edge)
                        if u_wlast = '1' and unsigned(u_ir(18 downto 11)) = u_wa then
                            v_fa := u_wd;
                        else
                            v_fa := rf_q;
                        end if;
                        u_sh <= signed(v_fa);
                        u_st <= "011";
                    when 3 =>                      -- operand B; pre-decode
                        v_op2 := to_integer(unsigned(u_ir(31 downto 27)));
                        case v_op2 is
                            when 3 | 15 | 16 | 19 | 20 | 22 =>
                                u_b <= signed(not rf_q);  u_cin <= '1';
                            when others =>
                                u_b <= signed(rf_q);      u_cin <= '0';
                        end case;
                        if v_op2 = 15 then u_ismin <= '1'; else u_ismin <= '0'; end if;
                        if v_op2 = 22 then u_isabs <= '1'; else u_isabs <= '0'; end if;
                        u_ctlr <= u_ctlv;
                        case v_op2 is
                            when 1 | 4 | 5 | 10 => u_rsel <= "000"; u_rwr <= '1';   -- MOV SHR SHL STX
                            when 2 | 3        => u_rsel <= "001"; u_rwr <= '1';   -- ADD SUB
                            when 6            => u_rsel <= "010"; u_rwr <= '1';   -- AND
                            when 7            => u_rsel <= "011"; u_rwr <= '1';   -- LDI
                            when 9            => u_rsel <= "100"; u_rwr <= '1';   -- MRD
                            when 11 | 14      => u_rsel <= "101"; u_rwr <= '1';   -- SIN XLD
                            when 15 | 16 | 22 => u_rsel <= "110"; u_rwr <= '1';   -- MIN MAX ABS
                            when 12           => u_rsel <= "111"; u_rwr <= '1';   -- CTL
                            when others       => u_rsel <= "000"; u_rwr <= '0';
                        end case;
                        u_shc <= unsigned(u_ir(6 downto 3));
                        if v_op2 = 10 then         -- STX: the register operand B names
                            u_wa <= unsigned(rf_q(7 downto 0));
                        else
                            u_wa <= unsigned(u_ir(26 downto 19));
                        end if;
                        u_st  <= "100";
                    when others =>                 -- execute: everything read here is a register
                        v_op  := to_integer(unsigned(u_ir(31 downto 27)));
                        v_stl := false;
                        v_jmp := false;
                        v_s26 := (u_sh(23) & u_sh & '1') + (u_b(23) & u_b & u_cin);
                        v_sum := v_s26(25 downto 1);
                        v_blt := v_sum(24);
                        v_bt  := not u_b;
                        case to_integer(u_rsel) is
                            when 0 => v_r := u_sh;
                            when 1 => v_r := v_sum(23 downto 0);
                            when 2 => v_r := u_sh and u_b;
                            when 3 => v_r := resize(signed(u_ir(18 downto 0)), 24);
                            when 4 =>
                                if u_ir(0) = '1' then v_r := m_acc(34 downto 11);
                                else                  v_r := m_acc(23 downto 0); end if;
                            when 5 => v_r := u_romr;
                            when 6 =>
                                if u_isabs = '1' then          -- ABS: B (u_b holds not B), or 0 - B from the adder
                                    if u_b(23) = '1' then v_r := v_bt; else v_r := v_sum(23 downto 0); end if;
                                elsif (u_bltr xor u_ismin) = '0' then v_r := u_sh;
                                else v_r := v_bt; end if;
                            when others => v_r := u_ctlr;
                        end case;

                        case v_op is
                            when 4 | 5 =>                  -- SHR / SHL, serial
                                if u_shc /= 0 then
                                    if v_op = 4 then u_sh <= shift_right(u_sh, 1);
                                    else             u_sh <= shift_left(u_sh, 1); end if;
                                    u_shc <= u_shc - 1;
                                    v_stl := true;
                                end if;
                            when 8 =>                      -- MUL (i3(0): round)
                                m_eng <= '1'; m_rnd <= u_ir(0);
                            when 9 =>                      -- MRD waits for the product
                                if m_rdy = '0' or m_eng = '1' then v_stl := true; end if;
                            when 15 | 16 =>                -- MIN / MAX: compare, then select
                                if u_gwt = 0 then
                                    u_bltr <= v_blt;
                                    u_gwt  <= "001";
                                    v_stl  := true;
                                else
                                    u_gwt <= (others => '0');
                                end if;
                            when 11 | 14 =>                -- SIN / XLD: 0 address, 1 the RAM, 2 into fabric, 3 the result
                                if u_gwt = 0 then
                                    qs_ang <= unsigned(u_sh(9 downto 0));
                                    x_ra   <= unsigned(u_sh(9 downto 0));
                                end if;
                                if u_gwt = 3 then
                                    if v_op = 11 then
                                        if qs_n2 = '1' then u_romr <= -signed(resize(qs_d, 24));
                                        else u_romr <= signed(resize(qs_d, 24)); end if;
                                    else
                                        u_romr <= signed(x_d);
                                    end if;
                                end if;
                                if u_gwt = 4 then
                                    u_gwt <= (others => '0');
                                else
                                    u_gwt <= u_gwt + 1;
                                    v_stl := true;
                                end if;
                            when 13 =>                     -- OUT: p_ports writes from the operand register
                                u_owe <= '1';
                            when 24 =>                     -- XST: the point / work RAM at the address operand B holds
                                x_we <= '1'; x_wa <= unsigned(u_b(9 downto 0)); x_wd <= std_logic_vector(u_sh);
                            when 25 =>                     -- CSW: the course store
                                c_we <= '1'; c_wa <= unsigned(u_b(9 downto 0));
                                c_wd <= std_logic_vector(u_sh(15 downto 0));
                            when 21 =>                     -- WAIT: parked until the next field starts
                                if u_go = '1' then
                                    u_go   <= '0';
                                    u_park <= '0';
                                else
                                    u_park <= '1';
                                    v_stl  := true;
                                end if;
                            when 17 => v_jmp := true;
                                       u_pc <= unsigned(u_ir(9 downto 0));
                            when 18 => if u_sh /= 0 then
                                           v_jmp := true;
                                           u_pc <= unsigned(u_ir(9 downto 0));
                                       end if;
                            when 19 => if v_blt = '1' then
                                           v_jmp := true;
                                           u_pc <= unsigned(u_ir(25 downto 19)) & unsigned(u_ir(2 downto 0));
                                       end if;
                            when 20 => if v_blt = '0' then
                                           v_jmp := true;
                                           u_pc <= unsigned(u_ir(25 downto 19)) & unsigned(u_ir(2 downto 0));
                                       end if;
                            when 23 => v_jmp := true;
                                       u_pc <= unsigned(u_sh(9 downto 0));
                            when others => null;
                        end case;

                        if v_stl then
                            u_st <= "100";
                        elsif v_jmp then
                            u_st <= "000";
                        else
                            u_st <= "001";
                            u_pc <= u_pc + 1;
                        end if;
                        u_wd <= std_logic_vector(v_r);
                        if u_rwr = '1' and not v_stl then
                            u_we <= '1';
                        end if;
                end case;
            end if;
            if wd_hold = '1' then u_hold <= '1'; end if;
        end if;
    end process p_ueng;

    with to_integer(unsigned(u_ir(14 downto 11))) select u_ctlv <=
        signed(resize(unsigned(registers_in(0)), 24)) when 0,
        signed(resize(unsigned(registers_in(1)), 24)) when 1,
        signed(resize(unsigned(registers_in(2)), 24)) when 2,
        signed(resize(unsigned(registers_in(3)), 24)) when 3,
        signed(resize(unsigned(registers_in(4)), 24)) when 4,
        signed(resize(unsigned(registers_in(5)), 24)) when 5,
        signed(resize(unsigned(registers_in(6)(4 downto 0)), 24)) when 6,
        signed(resize(unsigned(registers_in(7)), 24)) when 7,
        to_signed(s_cls, 24)                          when 8,
        signed(resize(unsigned(s_tid), 24))           when 9,
        signed(resize(s_peak, 24))                    when 10,
        signed(resize(cm_lt, 24))                     when 11,
        signed(resize(cm_lb, 24))                     when 12,
        (others => '0')                               when others;

    -- the code ROM: words 0 .. 511 and 512 .. 767
    u_fa <= u_pc + 1 when u_st = "100" else u_pc;
    p_urom : process(clk)
    begin
        if rising_edge(clk) then
            u_roma   <= C_UCODE_A(to_integer(u_fa(8 downto 0)));
            u_romb   <= C_UCODE_B(to_integer(u_fa(7 downto 0)));
            u_romsel <= u_fa(9);
        end if;
    end process p_urom;
    u_rom <= u_romb when u_romsel = '1' else u_roma;

    rf_ra <= unsigned(u_rom(18 downto 11)) when u_st = "001" else unsigned(u_ir(10 downto 3));
    p_rf : process(clk)
    begin
        if rising_edge(clk) then
            if u_we = '1' then
                rf_l(to_integer(u_wa)) <= u_wd(15 downto 0);
                rf_h(to_integer(u_wa)) <= u_wd(23 downto 16);
            end if;
            rf_ql <= rf_l(to_integer(rf_ra));
            rf_qh <= rf_h(to_integer(rf_ra));
        end if;
    end process p_rf;
    rf_q <= rf_qh & rf_ql;

    p_qrom : process(clk)
        variable v_i : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if qs_ang(8) = '1' then v_i := not qs_ang(7 downto 0); else v_i := qs_ang(7 downto 0); end if;
            qs_q  <= C_QSIN(to_integer(v_i));
            qs_n1 <= qs_ang(9);
            qs_d  <= unsigned(qs_q);
            qs_n2 <= qs_n1;
        end if;
    end process p_qrom;

    -- point RAM (0 .. 511) and work RAM (512 .. 767): read at x_ra, written by XST a clock after its execute
    p_prl : process(clk) begin if rising_edge(clk) then
        if x_we = '1' and x_wa(9) = '0' then pr_l(to_integer(x_wa(8 downto 0))) <= x_wd(15 downto 0); end if;
        pr_ql <= pr_l(to_integer(x_ra(8 downto 0))); end if; end process;
    p_prh : process(clk) begin if rising_edge(clk) then
        if x_we = '1' and x_wa(9) = '0' then pr_h(to_integer(x_wa(8 downto 0))) <= x_wd(23 downto 16); end if;
        pr_qh <= pr_h(to_integer(x_ra(8 downto 0))); end if; end process;
    p_wrl : process(clk) begin if rising_edge(clk) then
        if x_we = '1' and x_wa(9) = '1' then wr_l(to_integer(x_wa(7 downto 0))) <= x_wd(15 downto 0); end if;
        wr_ql <= wr_l(to_integer(x_ra(7 downto 0))); end if; end process;
    p_wrh : process(clk) begin if rising_edge(clk) then
        if x_we = '1' and x_wa(9) = '1' then wr_h(to_integer(x_wa(7 downto 0))) <= x_wd(23 downto 16); end if;
        wr_qh <= wr_h(to_integer(x_ra(7 downto 0))); end if; end process;
    p_xd : process(clk)
    begin
        if rising_edge(clk) then
            x_sel <= x_ra(9);
            if x_sel = '1' then x_d <= wr_qh & wr_ql; else x_d <= pr_qh & pr_ql; end if;
        end if;
    end process p_xd;

    p_ports : process(clk)
    begin
        if rising_edge(clk) then
            if u_owe = '1' then
                case to_integer(unsigned(u_ir(22 downto 19))) is
                    when 0      => s_paln <= unsigned(u_sh(1 downto 0));
                    when 1 to 8 => c_coden(to_integer(unsigned(u_ir(22 downto 19))) - 1) <= unsigned(u_sh(3 downto 0));
                    when 10     => o_hs <= u_sh(0);
                    when others => null;
                end case;
            end if;
        end if;
    end process p_ports;

    -- multiplier: A (12 bits) x B (24 bits), a nibble of B a clock (six), the accumulator shifted 4 down each time;
    -- loaded with 2^34 for a rounded product (2^34 / 2^24 = the 1024 that MRD 1's 11-bit shift rounds with).  Ready
    -- 9 clocks after the MUL's execute.
    p_mul : process(clk)
        variable v_n   : signed(4 downto 0);
        variable v_sg  : std_logic;
    begin
        if rising_edge(clk) then
            if m_eng = '0' then
                m_bs <= "0000" & m_bs(23 downto 4);
                if m_k /= "110" then m_k <= m_k + 1; end if;
            end if;
            if m_k = "101" then v_sg := m_bs(3); else v_sg := '0'; end if;  -- the top nibble carries the sign
            v_n := signed(v_sg & m_bs(3 downto 0));
            m_pp  <= m_a * v_n;
            m_ppk <= m_k;
            if m_ppk /= "110" then
                m_acc <= shift_right(m_acc, 4) + shift_left(resize(m_pp, 37), 20);
                if m_ppk = "101" then m_rdy <= '1'; end if;
            end if;
            if m_eng = '1' then
                m_a <= u_sh(11 downto 0); m_bs <= std_logic_vector(u_b); m_k <= "000"; m_ppk <= "110";
                m_rdy <= '0';
                if m_rnd = '1' then m_acc <= shift_left(to_signed(1, 37), 34);
                else m_acc <= (others => '0'); end if;
            end if;
        end if;
    end process p_mul;

    -- the active table's peak count over a field, for the engine's edge guard
    p_peak : process(clk)
    begin
        if rising_edge(clk) then
            if s_zgo = '1' then
                s_peak <= s_pk; s_pk <= (others => '0');
            elsif act_n > s_pk then
                s_pk <= act_n;
            end if;
        end if;
    end process p_peak;

    ---------------------------------------------------------------------------
    -- [H] camera: (Y - 64)+ / 16 at pixel 8 of every 16 on rows 0, 4, 8, ... summed; the sum so far becomes the top
    -- half's as the row count passes half the last field's, the rest the bottom half's at the field start
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_y : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            v_y := unsigned(data_in.y);
            if v_y > 64 then v_y := v_y - 64; else v_y := (others => '0'); end if;
            cm_d <= v_y(9 downto 4);
            if data_in.avid = '1' and s_hcnt(3 downto 0) = "1000" and s_row(1 downto 0) = "01" then
                cm_s <= '1';
            else
                cm_s <= '0';
            end if;
            if s_row > s_rows(10 downto 1) then cm_hb <= '1'; else cm_hb <= '0'; end if;
            cm_hbq <= cm_hb;
            if s_zgo = '1' then
                cm_lb <= cm_acc; cm_acc <= (others => '0');
            elsif cm_hb = '1' and cm_hbq = '0' then
                cm_lt <= cm_acc; cm_acc <= (others => '0');
            elsif cm_s = '1' then
                cm_acc <= cm_acc + cm_d;
            end if;
        end if;
    end process p_cam;

    -- course store: the engine writes (the back header set and regions), the finder reads (the front ones)
    p_cs : process(clk)
    begin
        if rising_edge(clk) then
            if c_we = '1' then cs_ram(to_integer(c_wa)) <= c_wd; end if;
            if fen = '1' then cs_q <= cs_ram(to_integer(cs_ra)); end if;
        end if;
    end process p_cs;

    ---------------------------------------------------------------------------
    -- [E] finder.  The control (sc_st): 0 the next band; per plane 1 .. 4 the header's four words (base, n | hw |
    -- rank, x0, y0), 5 .. 11 the plane's scales and its head point through the multipliers, 12 its steps, a step every
    -- two clocks; 13 the band's last records.  Behind it a step takes two slots: B the course store, C into fabric, D
    -- the operands, M and E the multipliers (slot 0 the step's offset, slot 1 its products), F the point (exact
    -- running sums), H the corner cut Q (slot 1 of the step in E) and R the clock after, I the bank pair V + o, V - o
    -- with its rows and band test, J that pair and the one before it on the same banks: bank A's edge, bank B's edge
    -- and, at the course's two ends, the cap.  A pair with an edge to append holds the whole pipeline (stall_r) until
    -- the edge unit has taken its edges.
    ---------------------------------------------------------------------------
    fen <= not stall_r;

    -- the multipliers' operands (registered into stage D): the plane's set-up in states 6 .. 8, otherwise the step
    -- in stage C
    p_fmin : process(sc_st, sc_hw, sc_vx, sc_vy, q_c, k_sx, k_sy, k_csx, k_csy, sc_kx, sc_ky, pc_s)
    begin
        if pc_s = '0' then             -- slot 0: the offset, o = (-(dy * KX) >> 7, (dx * KY) >> 7)
            fm_d(0) <= signed(q_c(7 downto 0));  fm_c(0) <= sc_kx;
            fm_d(1) <= signed(q_c(15 downto 8)); fm_c(1) <= sc_ky;
        else                           -- slot 1: the step, D = (dx * SX, dy * SY)
            fm_d(0) <= signed(q_c(15 downto 8)); fm_c(0) <= k_sx;
            fm_d(1) <= signed(q_c(7 downto 0));  fm_c(1) <= k_sy;
        end if;
        case sc_st is
            when 6 =>
                fm_d(0) <= signed(resize(sc_hw, 8)); fm_c(0) <= k_csx;
                fm_d(1) <= signed(resize(sc_hw, 8)); fm_c(1) <= k_csy;
            when 7 =>
                fm_d(0) <= resize(sc_vx(13 downto 7), 8);       fm_c(0) <= k_sx;
                fm_d(1) <= resize(signed(q_c(13 downto 7)), 8); fm_c(1) <= k_sy;
            when 8 =>
                fm_d(0) <= signed('0' & std_logic_vector(sc_vx(6 downto 0))); fm_c(0) <= k_sx;
                fm_d(1) <= signed('0' & std_logic_vector(sc_vy(6 downto 0))); fm_c(1) <= k_sy;
            when others => null;
        end case;
    end process p_fmin;

    p_fmul : process(clk)
    begin
        if rising_edge(clk) then
            if fen = '1' then
                fm_dr <= fm_d;
                fm_cr <= fm_c;
                for i in 0 to 1 loop
                    fm_lo(i) <= fm_cr(i) * unsigned(fm_dr(i)(3 downto 0));
                    fm_hi(i) <= signed('0' & fm_cr(i)) * fm_dr(i)(7 downto 4);
                    fm_p(i)  <= signed(resize(fm_lo(i), 21)) + shift_left(resize(fm_hi(i), 21), 4);
                end loop;
            end if;
        end if;
    end process p_fmul;

    -- the edges of the pair entering J (from I) against the pair in J: bank A, bank B, the cap
    p_mask : process(i_ar, i_br, i_ai, i_bi, j_car, j_cbr, j_cai, j_cbi, pi_f, pi_l, pi_s)
        variable v_hd, v_cap : std_logic;
    begin
        v_hd  := not (pi_f and not pi_s);                   -- not the course's first pair (Q of its first step)
        v_cap := (pi_f and not pi_s) or (pi_l and pi_s);    -- the course's first or last pair
        jm_nxt(0) <= f_edge(j_car, i_ar, j_cai, i_ai) and v_hd;
        jm_nxt(1) <= f_edge(j_cbr, i_br, j_cbi, i_bi) and v_hd;
        jm_nxt(2) <= f_edge(i_ar, i_br, i_ai, i_bi) and v_cap;
        if j_car < i_ar then jl_nxt(0) <= '1'; else jl_nxt(0) <= '0'; end if;
        if j_cbr < i_br then jl_nxt(1) <= '1'; else jl_nxt(1) <= '0'; end if;
        if i_ar < i_br then jl_nxt(2) <= '1'; else jl_nxt(2) <= '0'; end if;
    end process p_mask;

    p_fnd : process(clk)
        variable v_hdr  : unsigned(9 downto 0);
        variable v_uw, v_up, v_vw, v_vp, v_bp : std_logic;
        variable v_ax, v_bx, v_ay, v_by : signed(25 downto 0);
        variable v_xa, v_xb, v_ya, v_yb : signed(20 downto 0);
        variable v_ra, v_rb, v_bnd : signed(12 downto 0);
        variable v_i    : integer range 0 to 2;
        variable v_left : std_logic_vector(2 downto 0);
        variable v_ux, v_vx, v_tx, v_bxx : signed(19 downto 0);
        variable v_ur, v_vr, v_rt, v_rbt : signed(12 downto 0);
        variable v_d1, v_d2, v_d : signed(20 downto 0);
        variable v_d13  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            v_hdr := "1111" & f_hs & sc_p & "00";
            if k_bs3 = '1' then sc_lead <= resize(wk_nxt(10 downto 3), 11) + 1;
            else                sc_lead <= resize(wk_nxt(10 downto 2), 11) + 1; end if;
            v_bnd := signed(resize(sc_band, 13));

            if fen = '1' then
                -- ---- control and stage A ----
                pa_v <= '0';
                case sc_st is
                    when 0 =>
                        if sr_cur = '1' and sc_nb < s_bmax and resize(sc_nb, 11) <= sc_lead then
                            sc_band <= sc_nb;
                            if sc_nb = 0 then sc_b0 <= '1'; else sc_b0 <= '0'; end if;
                            sc_p    <= (others => '0');
                            sc_st   <= 1;
                        end if;
                    when 1 => cs_ra <= v_hdr + 2; sc_st <= 2;
                    when 2 => cs_ra <= v_hdr + 3; sc_st <= 3;
                    when 3 => cs_ra <= v_hdr;     sc_st <= 4;
                    when 4 => cs_ra <= v_hdr + 1; sc_base <= unsigned(q_c(9 downto 0)); sc_st <= 5;
                    when 5 =>
                        sc_n    <= unsigned(q_c(6 downto 0));
                        sc_hw   <= unsigned(q_c(11 downto 7));
                        sc_rank <= unsigned(q_c(14 downto 12));
                        if q_c(6 downto 0) = "0000000" then          -- an empty plane
                            if sc_p = 7 then sc_st <= 13;
                            else sc_p <= sc_p + 1; sc_st <= 1; end if;
                        else
                            sc_st <= 6;
                        end if;
                    when 6 =>
                        sc_vx <= resize(signed(q_c), 14) - k_x0;
                        sc_st <= 7;
                    when 7 =>
                        sc_vy <= resize(signed(q_c), 14);
                        sc_st <= 8;
                    when 8 =>                      -- (the operands of state 6 are in the multipliers)
                        sc_st <= 9;
                    when 9 =>
                        sc_kx <= unsigned(fm_p(0)(16 downto 5));
                        sc_ky <= unsigned(fm_p(1)(16 downto 5));
                        sc_st <= 10;
                    when 10 =>
                        sc_hix <= fm_p(0); sc_hiy <= fm_p(1);
                        sc_st <= 11;
                    when 11 =>
                        sc_j  <= (others => '0');
                        sc_ph <= '0';
                        sc_st <= 12;
                    when 12 =>
                        pa_v <= '1';
                        pa_s <= sc_ph;
                        p_rk(0) <= sc_rank;
                        if sc_j = 0 then pa_f <= '1'; else pa_f <= '0'; end if;
                        if sc_j = sc_n - 1 then pa_l <= '1'; else pa_l <= '0'; end if;
                        if sc_ph = '0' then
                            cs_ra <= sc_base + resize(sc_j, 10);
                            sc_ph <= '1';
                        else
                            sc_ph <= '0';
                            sc_j  <= sc_j + 1;
                            if sc_j = sc_n - 1 then
                                if sc_p = 7 then sc_st <= 13;
                                else sc_p <= sc_p + 1; sc_st <= 1; end if;
                            end if;
                        end if;
                    when others =>                 -- the band is done once every record of it is in the table
                        if pa_v = '0' and pb_v = '0' and pc_v = '0' and pd_v = '0' and pm_v = '0' and pe_v = '0'
                           and ph_v = '0' and pi_v = '0' and f_busy = '0' then
                            sc_nb <= sc_nb + 1;
                            sc_st <= 0;
                        end if;
                end case;

                -- ---- B, C: the course store word into fabric; M, E: the multipliers (p_fmul) ----
                pb_v <= pa_v; pb_s <= pa_s; pb_f <= pa_f; pb_l <= pa_l; p_rk(1) <= p_rk(0);
                pc_v <= pb_v; pc_s <= pb_s; pc_f <= pb_f; pc_l <= pb_l; p_rk(2) <= p_rk(1);
                q_c  <= cs_q;
                pd_v <= pc_v; pd_s <= pc_s; pd_f <= pc_f; pd_l <= pc_l; p_rk(3) <= p_rk(2);
                pm_v <= pd_v; pm_s <= pd_s; pm_f <= pd_f; pm_l <= pd_l; p_rk(4) <= p_rk(3);
                pe_v <= pm_v; pe_s <= pm_s; pe_f <= pm_f; pe_l <= pm_l; p_rk(5) <= p_rk(4);

                -- ---- F: the point and the step's offset ----
                if sc_st = 11 then                 -- the head point (no step is in E now)
                    fa_x <= shift_left(resize(sc_hix, 26), 7) + resize(fm_p(0), 26);
                    fa_y <= shift_left(resize(sc_hiy, 26), 7) + resize(fm_p(1), 26) + 1024;
                elsif pe_v = '1' and pe_s = '1' then
                    fa_x <= fa_x + resize(fm_p(0), 26);
                    fa_y <= fa_y + resize(fm_p(1), 26);
                end if;
                if pe_v = '1' and pe_s = '0' then
                    o_fx <= -resize(shift_right(fm_p(0), 7), 14);
                    o_fy <= resize(shift_right(fm_p(1), 7), 14);
                end if;

                -- ---- H: Q = P + D / 4 as the step's products arrive, R = Q + D / 2 the clock after ----
                if pe_v = '1' and pe_s = '1' then
                    v_ax := fa_x; v_bx := shift_right(resize(fm_p(0), 26), 2);
                    v_ay := fa_y; v_by := shift_right(resize(fm_p(1), 26), 2);
                else
                    v_ax := v_hx; v_bx := shift_right(resize(d_hx, 26), 1);
                    v_ay := v_hy; v_by := shift_right(resize(d_hy, 26), 1);
                end if;
                if (pe_v = '1' and pe_s = '1') or (ph_v = '1' and ph_s = '0') then
                    v_hx <= v_ax + v_bx;
                    v_hy <= v_ay + v_by;
                end if;
                if pe_v = '1' and pe_s = '1' then
                    d_hx <= fm_p(0); d_hy <= fm_p(1);
                    o_hx <= o_fx;    o_hy <= o_fy;
                    ph_v <= '1'; ph_s <= '0'; ph_f <= pe_f; ph_l <= pe_l; p_rk(6) <= p_rk(5);
                elsif ph_v = '1' and ph_s = '0' then
                    ph_s <= '1';
                else
                    ph_v <= '0';
                end if;

                -- ---- I: the bank pair, its rows and the band test ----
                pi_v <= ph_v; pi_s <= ph_s; pi_f <= ph_f; pi_l <= ph_l; p_rk(7) <= p_rk(6);
                if ph_v = '1' then
                    v_xa := v_hx(25 downto 5) + resize(o_hx, 21);
                    v_xb := v_hx(25 downto 5) - resize(o_hx, 21);
                    v_ya := v_hy(25 downto 5) + resize(o_hy, 21);
                    v_yb := v_hy(25 downto 5) - resize(o_hy, 21);
                    v_ra := v_ya(18 downto 6);
                    v_rb := v_yb(18 downto 6);
                    i_ax <= v_xa(19 downto 0); i_ar <= v_ra;
                    i_bx <= v_xb(19 downto 0); i_br <= v_rb;
                    if k_bs3 = '1' then
                        if (v_ra(12) = '1' and sc_b0 = '1') or (v_ra(12) = '0' and shift_right(v_ra, 3) = v_bnd) then
                            i_ai <= '1'; else i_ai <= '0'; end if;
                        if (v_rb(12) = '1' and sc_b0 = '1') or (v_rb(12) = '0' and shift_right(v_rb, 3) = v_bnd) then
                            i_bi <= '1'; else i_bi <= '0'; end if;
                    else
                        if (v_ra(12) = '1' and sc_b0 = '1') or (v_ra(12) = '0' and shift_right(v_ra, 2) = v_bnd) then
                            i_ai <= '1'; else i_ai <= '0'; end if;
                        if (v_rb(12) = '1' and sc_b0 = '1') or (v_rb(12) = '0' and shift_right(v_rb, 2) = v_bnd) then
                            i_bi <= '1'; else i_bi <= '0'; end if;
                    end if;
                end if;

                -- ---- J: the pair moves in, the one in J becomes the one before; its edges hold the pipeline ----
                if pi_v = '1' then
                    j_pax <= j_cax; j_par <= j_car; j_pai <= j_cai; j_paw <= j_caw; j_pap <= j_cap;
                    j_pbx <= j_cbx; j_pbr <= j_cbr; j_pbi <= j_cbi; j_pbw <= j_cbw; j_pbp <= j_cbp;
                    j_cax <= i_ax;  j_car <= i_ar;  j_cai <= i_ai;
                    j_cbx <= i_bx;  j_cbr <= i_br;  j_cbi <= i_bi;
                    if i_ax < s_w64(19 downto 0) then j_caw <= '1'; else j_caw <= '0'; end if;
                    if i_bx < s_w64(19 downto 0) then j_cbw <= '1'; else j_cbw <= '0'; end if;
                    if i_ar > 0 then j_cap <= '1'; else j_cap <= '0'; end if;
                    if i_br > 0 then j_cbp <= '1'; else j_cbp <= '0'; end if;
                    j_rk  <= p_rk(7);
                    if jm_nxt /= "000" then
                        j_pend  <= jm_nxt;
                        j_lt    <= jl_nxt;
                        stall_r <= '1';
                    end if;
                end if;
            end if;

            -- ---- the edge unit takes the held pair's edges, one a clock: ends, span, |dx| and its sign ----
            if stall_r = '1' and e_adv = '1' then
                if j_pend(0) = '1' then v_i := 0; elsif j_pend(1) = '1' then v_i := 1; else v_i := 2; end if;
                case v_i is
                    when 0      => v_ux := j_pax; v_ur := j_par; v_vx := j_cax; v_vr := j_car;
                                   v_uw := j_paw; v_up := j_pap; v_vw := j_caw; v_vp := j_cap;
                    when 1      => v_ux := j_pbx; v_ur := j_pbr; v_vx := j_cbx; v_vr := j_cbr;
                                   v_uw := j_pbw; v_up := j_pbp; v_vw := j_cbw; v_vp := j_cbp;
                    when others => v_ux := j_cax; v_ur := j_car; v_vx := j_cbx; v_vr := j_cbr;
                                   v_uw := j_caw; v_up := j_cap; v_vw := j_cbw; v_vp := j_cbp;
                end case;
                if j_lt(v_i) = '1' then
                    v_tx := v_ux; v_rt := v_ur; v_bxx := v_vx; v_rbt := v_vr; v_bp := v_vp;
                else
                    v_tx := v_vx; v_rt := v_vr; v_bxx := v_ux; v_rbt := v_ur; v_bp := v_up;
                end if;
                v_d1 := resize(v_bxx, 21) - resize(v_tx, 21);
                v_d2 := resize(v_tx, 21) - resize(v_bxx, 21);
                if v_d1(20) = '1' then v_d := v_d2; e2_sg <= '1'; else v_d := v_d1; e2_sg <= '0'; end if;
                if v_d(20 downto 14) /= "0000000" then e2_big <= '1'; else e2_big <= '0'; end if;
                e2_adx <= unsigned(v_d(13 downto 0));
                e2_tx  <= v_tx;
                e2_rt  <= v_rt; e2_rb <= v_rbt;
                v_d13  := v_rbt - v_rt;
                e2_n   <= unsigned(v_d13(6 downto 0));
                e2_rk  <= j_rk;
                e2_ok <= v_bp and (v_uw or v_vw);     -- the bottom below the top; not wholly right of the picture
                e2_v <= '1';
                v_left := j_pend;
                v_left(v_i) := '0';
                j_pend <= v_left;
                if v_left = "000" then stall_r <= '0'; end if;
            elsif e_adv = '1' then
                e2_v <= '0';
            end if;

            if s_zgo = '1' then
                sc_st   <= 0;
                sc_nb   <= (others => '0');
                stall_r <= '0';
                j_pend  <= (others => '0');
                pa_v <= '0'; pb_v <= '0'; pc_v <= '0'; pd_v <= '0'; pm_v <= '0'; pe_v <= '0'; ph_v <= '0';
                pi_v <= '0';
                e2_v <= '0';
            end if;
        end if;
    end process p_fnd;
    -- the edge unit moves when its edge is dropped, taken by the divider, or there is none
    e_adv  <= '1' when e2_v = '0' or e2_ok = '0' or dv_st = 0 else '0';
    f_busy <= '1' when stall_r = '1' or e2_v = '1' or dv_st /= 0 or sc_app = '1' else '0';

    -- the divider: 12 quotient bits (two a clock) of (|dx| + rows / 2) / rows (0 for a one-row edge, 4095 past it);
    -- an edge that starts above the picture is moved down to row 0 (rows x slope, serially); then the append
    p_div : process(clk)
        variable v_r1, v_r2 : unsigned(7 downto 0);
        variable v_q1, v_q2 : std_logic;
        variable v_nrt : signed(12 downto 0);
        variable v_a   : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            sc_app <= '0';
            app_go <= '0';
            case dv_st is
                when 0 =>
                    if e2_v = '1' and e2_ok = '1' then
                        dv_tx <= e2_tx; dv_rt <= e2_rt; dv_rb <= e2_rb; dv_n <= e2_n;
                        dv_sg <= e2_sg; dv_rk <= e2_rk;
                        if e2_big = '1' then v_a := (others => '1'); else v_a := e2_adx; end if;
                        dv_num <= resize(v_a, 15) + resize(e2_n(6 downto 1), 15);
                        dv_st <= 1;
                    end if;
                when 1 =>
                    dv_r <= resize(dv_num(14 downto 12), 8);
                    if dv_n = 1 then
                        dv_q <= (others => '0'); dv_st <= 3; dv_cnt <= (others => '0');
                    elsif resize(dv_num(14 downto 12), 7) >= dv_n then
                        dv_q <= (others => '1'); dv_st <= 3; dv_cnt <= (others => '0');
                    else
                        dv_st <= 2; dv_cnt <= to_unsigned(5, 3);
                    end if;
                    v_nrt  := -dv_rt;
                    dv_j   <= unsigned(v_nrt(6 downto 0));
                    dv_acc <= (others => '0');
                when 2 =>                          -- restoring, two quotient bits a clock
                    v_r1 := dv_r(6 downto 0) & dv_num(11);
                    if v_r1 >= resize(dv_n, 8) then v_r1 := v_r1 - resize(dv_n, 8); v_q1 := '1'; else v_q1 := '0'; end if;
                    v_r2 := v_r1(6 downto 0) & dv_num(10);
                    if v_r2 >= resize(dv_n, 8) then v_r2 := v_r2 - resize(dv_n, 8); v_q2 := '1'; else v_q2 := '0'; end if;
                    dv_r <= v_r2;
                    dv_num(11 downto 0) <= dv_num(9 downto 0) & "00";
                    dv_q <= dv_q(9 downto 0) & v_q1 & v_q2;
                    if dv_cnt = 0 then dv_st <= 3; else dv_cnt <= dv_cnt - 1; end if;
                when 3 =>                          -- above the picture: x moves on by (rows above) x slope
                    if dv_rt(12) = '1' then
                        if dv_j(6) = '1' then dv_acc <= shift_left(dv_acc, 1) + resize(dv_q, 19);
                        else dv_acc <= shift_left(dv_acc, 1); end if;
                        dv_j <= dv_j(5 downto 0) & '0';
                        dv_cnt <= dv_cnt + 1;
                        if dv_cnt = 6 then
                            dv_rt <= (others => '0');
                            dv_n  <= unsigned(dv_rb(6 downto 0));
                            dv_st <= 4;
                        end if;
                    else
                        dv_st <= 4;
                    end if;
                when others =>                     -- the append: as soon as the table's write port is free
                    if sc_app = '0' and app_go = '0' and act_n /= 255 then
                        app_go <= '1';
                    end if;
                    if app_go = '1' then
                        sc_app <= '1';             -- the record (p_rec) is written from dv_* this clock
                        app_go <= '0';
                        dv_st  <= 0;
                    end if;
            end case;
            if s_zgo = '1' then
                dv_st  <= 0;
                sc_app <= '0';
                app_go <= '0';
            end if;
        end if;
    end process p_div;

    -- the record: rows to wait, rank, rows, slope, x (moved down to row 0 for an edge from above the picture)
    p_rec : process(dv_sg, dv_tx, dv_acc, dv_rt, wk_nxt, dv_rk, dv_n, dv_q)
        variable v_x : signed(19 downto 0);
        variable v_q : signed(12 downto 0);
    begin
        if dv_sg = '1' then v_x := dv_tx - signed(resize(dv_acc, 20));
        else                v_x := dv_tx + signed(resize(dv_acc, 20)); end if;
        v_q := dv_rt - signed(resize(wk_nxt, 13));
        if v_q < 0 then v_q := (others => '0');
        elsif v_q > 31 then v_q := to_signed(31, 13); end if;
        ap_rec <= '0' & std_logic_vector(v_q(4 downto 0)) & std_logic_vector(dv_rk) & std_logic_vector(dv_n)
                  & dv_sg & std_logic_vector(dv_q) & std_logic_vector(v_x(18 downto 0));
    end process p_rec;

    ---------------------------------------------------------------------------
    -- active table.  The walker's write-back and the append share the write port: the walker holds a clock for an
    -- append (wk_en), and a walk neither starts nor ends while an append is landing.
    ---------------------------------------------------------------------------
    aw_we <= ac_we or sc_app;
    aw_a  <= act_n when sc_app = '1' else ac_wa;
    aw_d  <= ap_rec when sc_app = '1' else ac_wd;
    p_ac0 : process(clk) begin if rising_edge(clk) then
        if aw_we = '1' then ac0(to_integer(aw_a)) <= aw_d(15 downto 0); end if;
        if wk_en = '1' then ac_q(15 downto 0) <= ac0(to_integer(wk_i)); end if; end if; end process;
    p_ac1 : process(clk) begin if rising_edge(clk) then
        if aw_we = '1' then ac1(to_integer(aw_a)) <= aw_d(31 downto 16); end if;
        if wk_en = '1' then ac_q(31 downto 16) <= ac1(to_integer(wk_i)); end if; end if; end process;
    p_ac2 : process(clk) begin if rising_edge(clk) then
        if aw_we = '1' then ac2(to_integer(aw_a)) <= aw_d(47 downto 32); end if;
        if wk_en = '1' then ac_q(47 downto 32) <= ac2(to_integer(wk_i)); end if; end if; end process;

    ---------------------------------------------------------------------------
    -- [F] walker.  A row is walked once its band has been searched and the beam is on the row before it (or in the
    -- vblank, for row 0).  A record a clock: R1 the table, R2 into fabric, R3 the step and the write-back; a live
    -- record's toggle then reads (T1) and writes (T2) the line buffer.  Records appended during the walk are copied.
    -- A toggle lands only while the beam is still on the row before the walked one (a late walk draws nothing).
    ---------------------------------------------------------------------------
    wk_en <= not app_go;
    p_wk : process(clk)
        variable v_q    : unsigned(4 downto 0);
        variable v_n    : unsigned(6 downto 0);
        variable v_x, v_x1 : signed(18 downto 0);
        variable v_m    : unsigned(11 downto 0);
        variable v_c    : unsigned(9 downto 0);
        variable v_keep : boolean;
        variable v_rec  : std_logic_vector(46 downto 0);
        variable v_wb   : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if sc_app = '1' then act_n <= act_n + 1; end if;
            if k_bs3 = '1' then v_wb := resize(wk_nxt(10 downto 3), 10); else v_wb := resize(wk_nxt(10 downto 2), 10); end if;
            if wk_nxt <= s_row and v_wb < sc_nb and s_zgo = '0' and cl_run = '0' then
                wk_can <= '1';
            else
                wk_can <= '0';
            end if;
            if wk_row = s_row then wk_tgok <= '1'; else wk_tgok <= '0'; end if;

            ac_we <= '0';
            t1_v  <= '0';
            if wk_st = 0 then
                r1_v <= '0'; r2_v <= '0';
                if wk_can = '1' and sc_app = '0' and app_go = '0' then
                    wk_row <= wk_nxt;
                    wk_nxt <= wk_nxt + 1;
                    wk_end <= act_n;
                    wk_i <= (others => '0'); wk_j <= (others => '0');
                    wk_st <= 1;
                end if;
            elsif wk_en = '1' then
                -- R0 / R1: the next read
                if wk_i /= act_n then
                    r1_v <= '1';
                    if wk_i >= wk_end then r1_cp <= '1'; else r1_cp <= '0'; end if;
                    wk_i <= wk_i + 1;
                else
                    r1_v <= '0';
                end if;
                -- R2
                r2_v <= r1_v; r2_cp <= r1_cp;
                r2_rec <= ac_q(46 downto 0);
                -- R3
                if r2_v = '1' then
                    v_q := unsigned(r2_rec(46 downto 42));
                    v_n := unsigned(r2_rec(38 downto 32));
                    v_m := unsigned(r2_rec(30 downto 19));
                    v_x := signed(r2_rec(18 downto 0));
                    v_rec := r2_rec;
                    v_keep := true;
                    if r2_cp = '1' then
                        null;
                    elsif v_q /= 0 then
                        v_rec(46 downto 42) := std_logic_vector(v_q - 1);
                    else
                        if r2_rec(31) = '1' then v_x1 := v_x - signed(resize(v_m, 19));
                        else v_x1 := v_x + signed(resize(v_m, 19)); end if;
                        v_rec(38 downto 32) := std_logic_vector(v_n - 1);
                        v_rec(18 downto 0)  := std_logic_vector(v_x1);
                        v_keep := (v_n /= 1);
                        -- the toggle: left of the picture -> cell 0, right of it -> none
                        if k_csh = '1' then v_c := unsigned(v_x(16 downto 7)); else v_c := unsigned(v_x(15 downto 6)); end if;
                        if v_x(18) = '1' then v_c := (others => '0'); end if;
                        if wk_tgok = '1' and resize(v_x, 21) < s_w64 then t1_v <= '1'; end if;
                        t1_a <= v_c;
                        for i in 0 to 7 loop
                            if to_integer(unsigned(r2_rec(41 downto 39))) = i then t1_m(i) <= '1'; else t1_m(i) <= '0'; end if;
                        end loop;
                        t1_b <= wk_row(0);
                    end if;
                    if v_keep then
                        ac_we <= '1'; ac_wa <= wk_j; ac_wd <= '0' & v_rec;
                        wk_j  <= wk_j + 1;
                    end if;
                end if;
                -- the end of the walk: everything read and stepped, no append landing
                if wk_i = act_n and r1_v = '0' and r2_v = '0' and sc_app = '0' then
                    act_n <= wk_j;
                    wk_st <= 0;
                end if;
            end if;

            -- T1 -> T2: the toggle read-modify-write (the previous toggle's write is forwarded)
            t2_v <= t1_v; t2_a <= t1_a; t2_m <= t1_m; t2_b <= t1_b;
            if t1_a = t2_a and t2_v = '1' then t2_fwd <= '1'; else t2_fwd <= '0'; end if;
            t_wdr <= t_wd;

            if s_zgo = '1' then
                act_n  <= (others => '0');
                wk_nxt <= (others => '0');
                wk_st  <= 0;
                r1_v <= '0'; r2_v <= '0'; t1_v <= '0'; t2_v <= '0';
            end if;
        end if;
    end process p_wk;
    p_twd : process(t2_fwd, t_wdr, t2_b, lba_q, lbb_q, t2_m)
        variable v_q : std_logic_vector(7 downto 0);
    begin
        if t2_fwd = '1' then v_q := t_wdr;
        elsif t2_b = '0' then v_q := lba_q;
        else v_q := lbb_q; end if;
        t_wd <= v_q xor t2_m;
    end process p_twd;

    -- vblank sweep: both banks emptied (the bank built past the last row is never shown)
    p_cl : process(clk)
    begin
        if rising_edge(clk) then
            if s_zgo = '1' then
                cl_run <= '1'; cl_a <= (others => '0');
            elsif cl_run = '1' then
                cl_a <= cl_a + 1;
                if cl_a = 1023 then cl_run <= '0'; end if;
            end if;
        end if;
    end process p_cl;

    -- the bank being built takes the walker's toggles; the other the display read and its clear
    lba_ra <= t1_a when s_row(0) = '0' else x_cx;
    lbb_ra <= t1_a when s_row(0) = '1' else x_cx;
    lba_we <= '1' when cl_run = '1' else (t2_v and not t2_b) when s_row(0) = '0' else av(1) and p1_l;
    lbb_we <= '1' when cl_run = '1' else (t2_v and t2_b) when s_row(0) = '1' else av(1) and p1_l;
    lba_wa <= cl_a when cl_run = '1' else t2_a when s_row(0) = '0' else p1_cx;
    lbb_wa <= cl_a when cl_run = '1' else t2_a when s_row(0) = '1' else p1_cx;
    lba_wd <= t_wd when cl_run = '0' and s_row(0) = '0' else (others => '0');
    lbb_wd <= t_wd when cl_run = '0' and s_row(0) = '1' else (others => '0');
    p_lba : process(clk) begin if rising_edge(clk) then
        if lba_we = '1' then lba(to_integer(lba_wa)) <= lba_wd; end if;
        lba_q <= lba(to_integer(lba_ra)); end if; end process;
    p_lbb : process(clk) begin if rising_edge(clk) then
        if lbb_we = '1' then lbb(to_integer(lbb_wa)) <= lbb_wd; end if;
        lbb_q <= lbb(to_integer(lbb_ra)); end if; end process;

    ---------------------------------------------------------------------------
    -- [G] pixel path.  0: the cell's address; 1: it arrives (and is cleared behind the beam); 2: parity per plane;
    -- 3: the top plane; 4: ink (against the cell to the left and the row store) and the row store's write;
    -- 5: the colour; 6: to 10 bits and the gate; 7, 8: [1 2 1]; 9: luma scale and the blanking gate.
    ---------------------------------------------------------------------------
    x_cx <= dx0(10 downto 1) when k_csh = '1' else dx0(9 downto 0);
    p_rs : process(clk) begin if rising_edge(clk) then
        if rs_we = '1' then rs_ram(to_integer(rs_wa)) <= rs_wd; end if;
        rs_q <= rs_ram(to_integer(x_cx)); end if; end process;

    p_pix : process(clk)
        variable v_t, v_s : unsigned(3 downto 0);
        variable v_ink, v_vch : boolean;
    begin
        if rising_edge(clk) then
            if g_avid = '1' then dx0 <= dx0 + 1; else dx0 <= (others => '0'); end if;
            -- 0 -> 1
            p1_cx <= x_cx;
            if k_csh = '0' or dx0(0) = '0' then p1_f <= '1'; else p1_f <= '0'; end if;
            if k_csh = '0' or dx0(0) = '1' then p1_l <= '1'; else p1_l <= '0'; end if;
            if x_cx = 0 then p1_c0 <= '1'; else p1_c0 <= '0'; end if;
            -- 1 -> 2
            if s_row(0) = '1' then p2_lb <= lba_q; else p2_lb <= lbb_q; end if;
            p2_rs <= unsigned(rs_q);
            p2_f <= p1_f; p2_l <= p1_l; p2_c0 <= p1_c0; p2_cx <= p1_cx;
            -- 2 -> 3: parity through the cell
            if av(2) = '0' then
                s_par <= (others => '0');
            elsif p2_f = '1' then
                s_par <= s_par xor p2_lb;
            end if;
            p3_rs <= p2_rs; p3_l <= p2_l; p3_c0 <= p2_c0; p3_cx <= p2_cx;
            -- 3 -> 4: the top plane
            v_t := (others => '0');
            for i in 0 to 7 loop
                if s_par(i) = '1' then v_t := to_unsigned(i + 1, 4); end if;
            end loop;
            p4_t <= v_t;
            p4_rs <= p3_rs; p4_l <= p3_l; p4_c0 <= p3_c0; p4_cx <= p3_cx;
            if s_row = 1 then s_first <= '1'; else s_first <= '0'; end if;
            -- 4 -> 5: ink
            v_s := p4_rs;
            v_ink := (p4_t /= t_prev) and p4_c0 = '0';
            v_vch := false;
            if s_first = '0' then
                v_vch := (v_s /= 15) and (p4_t /= v_s);
                if v_vch or (k_ra = '1' and v_s = 15) then v_ink := true; end if;
            end if;
            -- the colour code: 0 the ground, 15 the ink (S8 Banks), else the top rank's code
            s_banks <= registers_in(6)(1);
            if v_ink and s_banks = '1' then p5_idx <= to_unsigned(15, 4);
            elsif p4_t = 0 then p5_idx <= to_unsigned(0, 4);
            else p5_idx <= c_code(to_integer(p4_t(2 downto 0) - 1)); end if;     -- T 1 .. 8: rank T - 1
            rs_we <= av(4) and p4_l;
            rs_wa <= p4_cx;
            if k_ra = '1' and v_vch then rs_wd <= "1111"; else rs_wd <= std_logic_vector(p4_t); end if;
            if p4_l = '1' then t_prev <= p4_t; end if;
            -- 5 -> 6: the colour
            p6_col <= f_pal(to_integer(s_pal & p5_idx));
            -- 6 -> 7: ten bits, the gate
            if av(6) = '0' then
                s_y7 <= to_unsigned(64, 10); s_u7 <= to_unsigned(512, 10); s_v7 <= to_unsigned(512, 10);
            else
                s_y7 <= unsigned(p6_col(23 downto 16)) & "00";
                s_u7 <= unsigned(p6_col(15 downto 8)) & "00";
                s_v7 <= unsigned(p6_col(7 downto 0)) & "00";
            end if;
        end if;
    end process p_pix;

    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_d1(0) <= s_y7; s_d1(1) <= s_u7; s_d1(2) <= s_v7;
            s_d2 <= s_d1;
            v_s := resize(s_y7, 12) + shift_left(resize(s_d1(0), 12), 1) + resize(s_d2(0), 12);
            s_y9 <= v_s(11 downto 2);
            v_s := resize(s_u7, 12) + shift_left(resize(s_d1(1), 12), 1) + resize(s_d2(1), 12);
            s_u9 <= v_s(11 downto 2);
            v_s := resize(s_v7, 12) + shift_left(resize(s_d1(2), 12), 1) + resize(s_d2(2), 12);
            s_v9 <= v_s(11 downto 2);
            if s_y9 > 64 then v_dl := s_y9 - 64; else v_dl := (others => '0'); end if;
            if av(C_AV - 1) = '1' then
                s_y10 <= s_y9 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_u10 <= s_u9; s_v10 <= s_v9;
            else
                s_y10 <= to_unsigned(64, 10); s_u10 <= to_unsigned(512, 10); s_v10 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y10);
    data_out.u       <= std_logic_vector(s_u10);
    data_out.v       <= std_logic_vector(s_v10);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= data_in.field_n;
    data_out.avid    <= av(C_AV);
end architecture oxbow;
