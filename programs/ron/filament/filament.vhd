-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Filament
-- Author:              czartroniks
--
-- A curtain of up to 758 threads of light hangs from the top of the screen. Working down the picture, every line
-- pushes each thread toward the brighter side of the scene, two springs join it to its neighbours, drag slows it, and
-- a weak hold keeps it on its hook. Where the picture is bright the threads crowd into veins; with little drag they
-- overshoot, cross and braid. Light runs down them.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), field start s_fld, counters
--   p_osc     the built-in picture; p_lvl source, auto level, camera strength; p_srv the picture's 2 % / 98 % points
--   p_mu      one serial multiplier / divider; p_ctl the once-a-field sequence: glides, coefficients, time
--   p_plan    60 x 34 cells of light through the contrast curve, eased from field to field; for every line the
--             difference between neighbouring cells (the pull) at the cell borders
--   p_wctl    when the threads take a step: a run-in of 13 .. 56 steps before the first line, then one step a line,
--             always one line ahead of the picture
--   p_walk    the step: two clocks a thread. Clock numbers count from the clock that holds a thread's read address:
--             2 .. 10 pull at its place, 4 .. 10 springs, 11 .. 15 the four products and their sum, 16 speed, 17 place,
--             19 write back, 20 .. 23 two dabs of light, each split over two pixels
--   g_sum     the line sums, even / odd pixels x two lines, 8 bits: add with forwarding, or show and clear
--   p_shade   line sums -> fat threads -> log curve -> colour
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it. s_av(N) = that stage holds a pixel.
--   t4  input and Osc    t10 s_l, s_u, s_v    t16 line sums addressed    t26 the thread light    t32 s_ey, s_eu, s_ev
--   t36 data_out

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture filament of program_top is

    constant C_E   : natural := 32;            -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_SAT : natural := 70;            -- colour gain in 1/32 (70 = 2.2)
    constant C_GY  : natural := 34;            -- plan rows

    ---------------------------------------------------------------------------
    -- Helpers
    ---------------------------------------------------------------------------
    -- a (signed) x g (unsigned), the full product: one add row per bit of g
    function f_mul(a : signed; g : unsigned) return signed is
        constant n : natural := a'length;
        constant m : natural := g'length;
        variable aa  : signed(n downto 0);
        variable gg  : unsigned(m - 1 downto 0);
        variable acc : signed(n downto 0);
        variable sh  : signed(n downto 0);
        variable p   : signed(n + m - 1 downto 0);
    begin
        aa  := resize(a, n + 1);
        gg  := g;
        acc := (others => '0');
        if gg(0) = '1' then
            acc := aa;
        end if;
        for k in 1 to m - 1 loop
            p(k - 1) := acc(0);
            sh := shift_right(acc, 1);
            if gg(k) = '1' then
                acc := sh + aa;
            else
                acc := sh;
            end if;
        end loop;
        p(n + m - 1 downto m - 1) := acc;
        return p;
    end function;

    -- a held knob follows once it is 4 or more counts away
    function f_move(k, h : unsigned(9 downto 0)) return boolean is
        variable d : signed(10 downto 0);
    begin
        d := signed(resize(k, 11)) - signed(resize(h, 11));
        return not (d(10 downto 2) = "000000000" or d(10 downto 2) = "111111111");
    end function;

    -- 0 .. 63 -> its square / 32 (0 .. 124)
    function f_sq6(t : unsigned(5 downto 0)) return unsigned is
        type t_sq is array (0 to 63) of unsigned(6 downto 0);
        variable r : t_sq;
    begin
        for i in 0 to 63 loop
            r(i) := to_unsigned((i * i) / 32, 7);
        end loop;
        return r(to_integer(t));
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_plan is array (0 to 2047) of std_logic_vector(7 downto 0);

    signal r_rs  : t_r16  := (others => (others => '0'));   -- syncs alignment (13 spare bits)
    signal r_pl  : t_plan := (others => (others => '0'));   -- the plan: row x 60 + column
    signal r_acc : t_r16  := (others => (others => '0'));   -- a cell row's running sums
    signal r_sl  : t_r16  := (others => (others => '0'));   -- the pull at the cell borders, this line and the next

    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_plq  : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_acq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_slq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_rs  : signal is true;
    attribute no_rw_check of r_pl  : signal is true;
    attribute no_rw_check of r_acc : signal is true;
    attribute no_rw_check of r_sl  : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";   -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                       -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                       -- 24 .. 30 fields a second (else 50 / 60)
    signal s_r50  : std_logic := '0';                       -- the 25 / 50 (24) family
    signal s_vstep : unsigned(2 downto 0) := "010";         -- 1080-line units a pixel, in halves
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_cm1  : unsigned(4 downto 0)  := to_unsigned(31, 5);     -- plan cell width - 1
    signal s_inc  : unsigned(15 downto 0) := to_unsigned(2063, 16);  -- plan rows a line, 0.16

    ---------------------------------------------------------------------------
    -- Generated avid
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    signal s1_y, s2_y, s3_y, s4_y : unsigned(9 downto 0) := (others => '0');
    signal s1_u, s2_u, s3_u, s4_u : unsigned(9 downto 0) := (others => '0');
    signal s1_v, s2_v, s3_v, s4_v : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(C_LAT - 1 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_ln   : unsigned(10 downto 0) := (others => '0');        -- the active line, 0 at the top
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_ra, o_rb, o_rc, o_op : unsigned(11 downto 0) := (others => '0');
    signal o_t    : unsigned(5 downto 0) := (others => '0');
    signal o_n    : std_logic := '0';
    signal o_s    : signed(7 downto 0) := (others => '0');
    signal o_acc  : signed(10 downto 0) := (others => '0');
    signal o_r    : unsigned(7 downto 0) := (others => '0');
    signal o_a8   : signed(7 downto 0) := (others => '0');
    signal o_ma, o_mb : unsigned(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);
    signal s4_ou, s4_ov : signed(7 downto 0) := (others => '0');

    -- level
    signal s5_y   : unsigned(9 downto 0) := (others => '0');
    signal s5_u, s5_v, s6_c : signed(9 downto 0) := (others => '0');
    signal s6_d   : signed(10 downto 0) := (others => '0');
    signal s7_pa  : signed(15 downto 0) := (others => '0');
    signal s7_pb  : signed(14 downto 0) := (others => '0');
    signal s7_ca  : signed(13 downto 0) := (others => '0');
    signal s7_cb  : signed(12 downto 0) := (others => '0');
    signal s8_p   : unsigned(18 downto 0) := (others => '0');
    signal s9_l   : unsigned(13 downto 0) := (others => '0');
    signal s8_c, s9_c : signed(9 downto 0) := (others => '0');
    signal s_l    : unsigned(9 downto 0) := (others => '0');
    signal s_u, s_v : signed(9 downto 0) := (others => '0');

    -- the 2 % / 98 % points
    signal s_lo   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_hi   : unsigned(9 downto 0) := to_unsigned(940, 10);
    signal s_lot, s_hit : unsigned(9 downto 0) := (others => '0');
    signal s_clo, s_chi : unsigned(10 downto 0) := (others => '0');
    signal s_flo, s_fhi, s_blo, s_bhi, s_smp : std_logic := '0';
    signal s_sel  : unsigned(2 downto 0) := (others => '0');
    signal s_vpar : unsigned(1 downto 0) := "00";
    signal s_rng  : unsigned(9 downto 0) := to_unsigned(876, 10);
    signal s_g    : unsigned(8 downto 0) := to_unsigned(74, 9);      -- gain x 64, camera strength in it
    signal s_cg   : unsigned(6 downto 0) := to_unsigned(C_SAT, 7);   -- colour gain x 32, camera strength in it
    signal s_off  : unsigned(8 downto 0) := (others => '0');         -- the grey the picture fades to at K6 = 0

    -- serial multiplier / divider: a x b, or b / a
    signal m_go, m_dv, m_busy : std_logic := '0';
    signal m_a, m_d, m_hi : unsigned(11 downto 0) := (others => '0');
    signal m_b, m_lo : unsigned(15 downto 0) := (others => '0');
    signal m_cnt  : unsigned(3 downto 0) := (others => '0');

    -- control sequence
    signal st     : unsigned(5 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_h6   : unsigned(9 downto 0) := to_unsigned(1023, 10);
    signal s_k6   : unsigned(8 downto 0) := to_unsigned(256, 9);     -- camera strength 0 .. 256
    signal s_ff   : unsigned(1 downto 0) := "00";                    -- the first fields after power-up
    signal s_pgo  : std_logic := '0';

    -- plan: cells
    signal c_h    : unsigned(4 downto 0) := (others => '0');
    signal c_t    : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(6 downto 0) := (others => '0');
    signal c_run, c_pre, c_v1, c_end, c_bk, c_gl, c_nr : std_logic := '0';
    signal c_ls   : unsigned(1 downto 0) := (others => '0');
    signal c_ln   : unsigned(3 downto 0) := (others => '0');
    signal c_cnt, c_fst, c_lst : std_logic := '0';
    signal s_fy   : unsigned(21 downto 0) := (others => '0');        -- plan rows, 6.16, of the line being prepared
    signal s_va, s_vb, s_vd : unsigned(11 downto 0) := (others => '0');
    signal s_adr, s_swa : unsigned(11 downto 0) := (others => '0');
    signal s_swd  : unsigned(7 downto 0) := (others => '0');
    signal s_swe  : std_logic := '0';
    signal s_cs   : unsigned(10 downto 0) := (others => '0');
    signal s_ac1, s_ca : unsigned(13 downto 0) := (others => '0');
    signal s_awe  : std_logic;
    signal s_sq1, s_sq2, s_rb : unsigned(7 downto 0) := (others => '0');
    signal s_df   : signed(8 downto 0) := (others => '0');
    signal s_stp  : signed(8 downto 0) := (others => '0');
    signal s_ma   : signed(8 downto 0) := (others => '0');
    signal s_mb   : unsigned(6 downto 0) := (others => '0');
    signal s_mp   : signed(15 downto 0) := (others => '0');
    signal s_wa, s_wc : unsigned(6 downto 0) := (others => '0');
    signal s_sum  : signed(17 downto 0) := (others => '0');
    signal s_rwa  : unsigned(6 downto 0) := (others => '0');
    signal s_rwd  : signed(10 downto 0) := (others => '0');
    signal s_rp   : unsigned(9 downto 0) := (others => '0');
    signal s_cf   : unsigned(6 downto 0) := (others => '0');
    signal s_tm, s_rb2 : unsigned(7 downto 0) := (others => '0');
    signal s_cmx  : unsigned(4 downto 0) := (others => '0');
    signal s_rwe  : std_logic := '0';

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the engine's light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

    -- raster constants of the walk
    constant C_PUL : natural := 245;
    signal s_nc   : unsigned(6 downto 0) := to_unsigned(60, 7);
    signal s_mx   : unsigned(9 downto 0) := to_unsigned(767, 10);
    signal s_cls  : std_logic_vector(2 downto 0) := "000";
    signal s_lk, s_ld, s_lp : unsigned(7 downto 0) := (others => '0');
    signal s_lsm, s_hsh : unsigned(1 downto 0) := "00";
    signal s_yi   : unsigned(4 downto 0) := to_unsigned(4, 5);
    signal s_npre : unsigned(5 downto 0) := to_unsigned(56, 6);
    signal w_slq_f : std_logic_vector(10 downto 0);
    signal s_xl1, s_xl2 : unsigned(10 downto 0) := (others => '1');

    -- controls
    type t_kv is array (0 to 3) of unsigned(12 downto 0);
    type t_tk is array (0 to 3) of unsigned(15 downto 0);
    signal k_v    : t_kv := (others => (others => '0'));             -- pitch (4.9), pull, spread, momentum
    signal k_m    : std_logic_vector(3 downto 0) := (others => '0');
    signal k_j    : unsigned(1 downto 0) := "00";
    signal k_d, k_s : signed(13 downto 0) := (others => '0');
    signal k_e, k_c : std_logic := '0';
    signal k_n    : unsigned(1 downto 0) := "00";
    signal k_l    : signed(11 downto 0) := (others => '0');
    signal k_x    : unsigned(15 downto 0) := (others => '0');
    signal k_r    : unsigned(10 downto 0) := (others => '0');
    signal k_i    : unsigned(11 downto 0) := (others => '0');
    signal s_ks, s_kd, s_kp : unsigned(9 downto 0) := (others => '0');   -- spring, drag, pull
    signal s_fat  : unsigned(3 downto 0) := (others => '0');
    signal s_w0   : unsigned(6 downto 0) := (others => '0');
    signal s_h4   : unsigned(9 downto 0) := (others => '0');
    signal s_k5   : unsigned(7 downto 0) := (others => '0');
    signal s_set  : unsigned(2 downto 0) := (others => '0');
    signal s_pg   : unsigned(3 downto 0) := (others => '0');
    signal s_sld  : unsigned(16 downto 0) := (others => '0');
    signal s_seed : std_logic_vector(15 downto 0) := x"ACE1";
    signal s_h0   : unsigned(19 downto 0) := (others => '0');
    signal s_tk   : t_tk := (others => (others => '0'));

    -- thread store: place (11.7, + 64) & speed (4.10)
    type t_th is array (0 to 767) of std_logic_vector(31 downto 0);
    signal r_th   : t_th := (others => (others => '0'));
    signal w_q    : std_logic_vector(31 downto 0) := (others => '0');
    attribute no_rw_check of r_th : signal is true;

    -- walk: control
    signal w_g    : std_logic_vector(2 downto 1) := "00";
    signal w_go, w_init, w_dep, w_bank, w_run, w_ph, w_lim, w_pst, w_act : std_logic := '0';
    signal w_dr   : unsigned(5 downto 0) := (others => '0');
    signal w_cnt  : unsigned(5 downto 0) := (others => '0');
    signal w_y    : unsigned(3 downto 0) := (others => '0');
    signal w_yp   : unsigned(11 downto 0) := (others => '0');
    signal w_i, w_l, w_w, w_ra : unsigned(9 downto 0) := (others => '0');
    signal va     : std_logic_vector(23 downto 0) := (others => '0');
    -- walk: datapath
    signal w_hn, w_hl : unsigned(19 downto 0) := (others => '0');
    signal w_xr, w_xh, w_xl : unsigned(17 downto 0) := (others => '0');
    signal w_xm   : unsigned(17 downto 0) := (others => '0');
    signal w_xu   : unsigned(10 downto 0) := (others => '0');
    signal w_sb   : std_logic := '0';
    signal w_sa   : unsigned(5 downto 0) := (others => '0');
    signal w_f1, w_f2 : unsigned(4 downto 0) := (others => '0');
    signal w_sq, w_s0, w_s1, w_pl : signed(10 downto 0) := (others => '0');
    signal w_df   : signed(11 downto 0) := (others => '0');
    signal w_ip   : signed(16 downto 0) := (others => '0');
    signal w_lp1  : unsigned(18 downto 0) := (others => '0');
    signal w_lp2  : signed(19 downto 0) := (others => '0');
    signal w_la, w_lb, w_lc : signed(11 downto 0) := (others => '0');
    signal w_v1, w_v2, w_vn, w_vo : signed(13 downto 0) := (others => '0');
    signal w_x1, w_x2, w_x3, w_x4, w_xc : unsigned(17 downto 0) := (others => '0');
    signal w_hd   : signed(18 downto 0) := (others => '0');
    signal w_hc   : signed(19 downto 0) := (others => '0');
    signal w_pk   : signed(16 downto 0) := (others => '0');
    signal w_pp   : signed(15 downto 0) := (others => '0');
    signal w_pd   : signed(18 downto 0) := (others => '0');
    signal w_p2   : signed(15 downto 0) := (others => '0');
    signal w_t1   : signed(17 downto 0) := (others => '0');
    signal w_e    : signed(18 downto 0) := (others => '0');
    signal w_bs, w_ga, w_gs : signed(23 downto 0) := (others => '0');
    signal w_xn   : unsigned(17 downto 0) := (others => '0');
    signal w_h    : std_logic_vector(15 downto 0) := (others => '0');
    signal w_yk, w_yl : unsigned(9 downto 0) := (others => '0');
    signal w_pm   : signed(11 downto 0) := (others => '0');
    signal w_wt, w_wd : unsigned(6 downto 0) := (others => '0');
    signal w_dx   : unsigned(17 downto 0) := (others => '0');
    signal w_px, w_py : unsigned(10 downto 0) := (others => '0');
    signal w_fr   : unsigned(3 downto 0) := (others => '0');
    signal w_ok, w_oy : std_logic := '0';
    signal w_wf   : signed(11 downto 0) := (others => '0');
    signal w_hu   : unsigned(7 downto 0) := (others => '0');

    -- line sums: (0) = even pixels, (1) = odd ones
    type t_ln is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_a2 is array (0 to 1) of unsigned(9 downto 0);
    type t_w2 is array (0 to 1) of unsigned(6 downto 0);
    type t_d2 is array (0 to 1) of unsigned(7 downto 0);
    signal b_a    : t_a2 := (others => (others => '0'));
    signal b_w    : t_w2 := (others => (others => '0'));
    signal b_v    : std_logic := '0';
    signal b_v1, b_v2, b_v3 : std_logic := '0';
    signal b_d    : t_d2;
    signal x_a, x_c : unsigned(9 downto 0) := (others => '0');
    signal x_ce   : std_logic := '0';

    -- shade
    constant C_R  : natural := 16;                                   -- the stage the line sums are addressed from
    type t_pal is array (0 to 511) of std_logic_vector(7 downto 0);
    constant C_LOG : t_r16 := (
        x"0000", x"0600", x"0C00", x"1200", x"1700", x"1C00", x"2100", x"2600",
        x"2A00", x"2E00", x"3200", x"3600", x"3A00", x"3D00", x"4100", x"4400",
        x"4700", x"4A00", x"4D00", x"5000", x"5300", x"5600", x"5900", x"5B00",
        x"5E00", x"6000", x"6300", x"6500", x"6700", x"6900", x"6C00", x"6E00",
        x"7000", x"7200", x"7400", x"7600", x"7800", x"7A00", x"7B00", x"7D00",
        x"7F00", x"8100", x"8200", x"8400", x"8600", x"8700", x"8900", x"8B00",
        x"8C00", x"8E00", x"8F00", x"9100", x"9200", x"9400", x"9500", x"9600",
        x"9800", x"9900", x"9A00", x"9C00", x"9D00", x"9E00", x"A000", x"A100",
        x"A200", x"A300", x"A400", x"A600", x"A700", x"A800", x"A900", x"AA00",
        x"AB00", x"AD00", x"AE00", x"AF00", x"B000", x"B100", x"B200", x"B300",
        x"B400", x"B500", x"B600", x"B700", x"B800", x"B900", x"BA00", x"BB00",
        x"BC00", x"BD00", x"BE00", x"BE00", x"BF00", x"C000", x"C100", x"C200",
        x"C300", x"C400", x"C500", x"C500", x"C600", x"C700", x"C800", x"C900",
        x"CA00", x"CA00", x"CB00", x"CC00", x"CD03", x"CE06", x"CE09", x"CF0B",
        x"D00E", x"D111", x"D114", x"D216", x"D319", x"D41C", x"D41E", x"D521",
        x"D623", x"D726", x"D729", x"D82B", x"D92E", x"D930", x"DA33", x"DB35",
        x"DB37", x"DC3A", x"DD3C", x"DD3F", x"DE41", x"DF43", x"DF46", x"E048",
        x"E14A", x"E14D", x"E24F", x"E351", x"E353", x"E456", x"E458", x"E55A",
        x"E65C", x"E65F", x"E761", x"E763", x"E865", x"E967", x"E969", x"EA6B",
        x"EA6D", x"EB70", x"EB72", x"EC74", x"ED76", x"ED78", x"EE7A", x"EE7C",
        x"EF7E", x"EF80", x"F082", x"F084", x"F186", x"F288", x"F289", x"F38B",
        x"F38D", x"F48F", x"F491", x"F593", x"F595", x"F697", x"F698", x"F79A",
        x"F79C", x"F89E", x"F8A0", x"F9A2", x"F9A3", x"FAA5", x"FAA7", x"FBA9",
        x"FBAA", x"FCAC", x"FCAE", x"FDB0", x"FDB1", x"FEB3", x"FEB5", x"FFB6",
        x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8",
        x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8",
        x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8",
        x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8",
        x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8",
        x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8",
        x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8",
        x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8", x"FFB8");
    constant C_PAL : t_pal := (
        x"46", x"54", x"62", x"6F", x"7D", x"8B", x"99", x"A5", x"B0", x"BB", x"C6", x"D0", x"DB", x"E6", x"DD", x"D2",
        x"C8", x"BE", x"B4", x"A9", x"9F", x"95", x"8B", x"81", x"77", x"6D", x"6D", x"6C", x"6C", x"6B", x"6B", x"46",
        x"5C", x"54", x"4C", x"44", x"3C", x"34", x"2C", x"24", x"1C", x"14", x"0C", x"04", x"FC", x"F3", x"EC", x"E4",
        x"DC", x"D4", x"CC", x"C4", x"C2", x"CB", x"D5", x"DF", x"E9", x"F3", x"04", x"15", x"25", x"36", x"36", x"5C",
        x"E4", x"DA", x"D0", x"C6", x"BC", x"B2", x"A8", x"AC", x"B9", x"C5", x"D2", x"DE", x"EA", x"F7", x"01", x"0B",
        x"15", x"1F", x"29", x"33", x"3C", x"42", x"49", x"4F", x"55", x"5B", x"55", x"50", x"4A", x"44", x"44", x"E4",
        x"3C", x"40", x"45", x"49", x"4E", x"53", x"57", x"5C", x"60", x"65", x"69", x"70", x"76", x"7D", x"84", x"8A",
        x"91", x"98", x"9E", x"A5", x"AB", x"B3", x"BA", x"C2", x"C9", x"D1", x"D8", x"E0", x"E7", x"EF", x"EF", x"3C",
        x"0F", x"09", x"04", x"FF", x"F9", x"F4", x"EE", x"E9", x"E4", x"DE", x"D9", x"D6", x"D3", x"D0", x"CE", x"CB",
        x"C8", x"C6", x"C3", x"C0", x"BE", x"C0", x"C4", x"C9", x"CD", x"D1", x"D5", x"DA", x"DE", x"E2", x"E2", x"0F",
        x"33", x"37", x"3B", x"3F", x"43", x"48", x"4C", x"50", x"54", x"58", x"5D", x"5A", x"56", x"51", x"4D", x"49",
        x"45", x"41", x"3D", x"39", x"34", x"30", x"2B", x"26", x"22", x"1D", x"18", x"14", x"0F", x"0A", x"0A", x"33",
        x"38", x"3E", x"44", x"4A", x"50", x"56", x"5C", x"62", x"68", x"6E", x"74", x"79", x"80", x"89", x"91", x"99",
        x"A1", x"AA", x"B2", x"BA", x"C2", x"CB", x"D2", x"D7", x"DC", x"E1", x"E6", x"EB", x"F0", x"F6", x"F6", x"38",
        x"43", x"42", x"41", x"41", x"40", x"3F", x"3E", x"3E", x"3D", x"3C", x"3B", x"3B", x"39", x"35", x"32", x"2E",
        x"2B", x"27", x"24", x"20", x"1D", x"1A", x"16", x"11", x"0D", x"08", x"03", x"FF", x"FA", x"F6", x"F6", x"43",
        x"ED", x"E9", x"E5", x"E2", x"DE", x"DA", x"D6", x"D3", x"CF", x"CB", x"C8", x"C4", x"C2", x"C4", x"C6", x"C8",
        x"CA", x"CC", x"CE", x"D0", x"D2", x"D4", x"D7", x"DE", x"E4", x"EB", x"F2", x"F8", x"FF", x"06", x"06", x"ED",
        x"5F", x"67", x"6F", x"77", x"7F", x"86", x"8E", x"96", x"9E", x"A5", x"AD", x"B2", x"B6", x"BB", x"BF", x"C4",
        x"C8", x"CC", x"D1", x"D5", x"DA", x"DD", x"E0", x"E3", x"E6", x"E9", x"EC", x"EF", x"F2", x"F5", x"F5", x"5F",
        x"0A", x"06", x"02", x"FE", x"FA", x"F6", x"F2", x"EF", x"EB", x"E7", x"E3", x"DD", x"D8", x"D2", x"CC", x"C6",
        x"C0", x"BA", x"B4", x"AE", x"A8", x"AC", x"B3", x"BA", x"C1", x"C9", x"D0", x"D7", x"DE", x"E5", x"E5", x"0A",
        x"C4", x"C3", x"C2", x"C1", x"C0", x"C0", x"BF", x"BE", x"BD", x"BC", x"BB", x"C0", x"C7", x"CE", x"D5", x"DB",
        x"E2", x"E9", x"EF", x"F6", x"FD", x"FF", x"00", x"01", x"02", x"03", x"04", x"05", x"06", x"06", x"06", x"C4",
        x"37", x"3B", x"3F", x"43", x"48", x"4C", x"50", x"54", x"58", x"5C", x"61", x"65", x"6A", x"6E", x"73", x"77",
        x"7C", x"80", x"85", x"89", x"8E", x"96", x"A0", x"AA", x"B4", x"BE", x"C8", x"D2", x"DC", x"E6", x"E6", x"37",
        x"50", x"50", x"50", x"50", x"4F", x"4F", x"4F", x"4F", x"4F", x"4E", x"4E", x"4A", x"44", x"3F", x"3A", x"34",
        x"2F", x"2A", x"24", x"1F", x"1A", x"16", x"14", x"11", x"0F", x"0C", x"0A", x"07", x"05", x"02", x"02", x"50",
        x"FE", x"01", x"05", x"09", x"0C", x"10", x"14", x"17", x"1B", x"1F", x"22", x"26", x"29", x"2D", x"30", x"34",
        x"37", x"3B", x"3E", x"42", x"45", x"42", x"3B", x"35", x"2F", x"29", x"22", x"1C", x"16", x"10", x"10", x"FE",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00");
    signal r_hu   : t_ln := (others => (others => '0'));             -- launch place by 4-pixel bin, two lines
    attribute no_rw_check of r_hu : signal is true;
    signal h_a    : unsigned(9 downto 0) := (others => '0');
    signal h_q, h_pq : std_logic_vector(7 downto 0) := (others => '0');
    signal h_h    : unsigned(4 downto 0) := (others => '0');
    signal h_pa   : unsigned(8 downto 0) := (others => '0');
    signal h_y    : unsigned(7 downto 0) := (others => '0');
    signal h_u, h_v : signed(7 downto 0) := (others => '0');
    signal f_a    : unsigned(11 downto 0) := (others => '0');        -- tint light 9.3
    signal f_c1, f_c2 : signed(12 downto 0) := (others => '0');      -- tint colour 10.3, U and V taking turns
    signal x_x    : unsigned(10 downto 0) := (others => '0');
    signal x_e, x_o, x_p0, x_p1, x_p2, x_pc, x_pd : unsigned(7 downto 0) := (others => '0');
    signal x_lr   : unsigned(8 downto 0) := (others => '0');
    signal x_fm   : signed(13 downto 0) := (others => '0');
    signal x_ix   : unsigned(7 downto 0) := (others => '0');
    signal x_lq   : std_logic_vector(15 downto 0) := (others => '0');
    signal x_g, x_g1, x_h, x_h1, x_h2 : unsigned(7 downto 0) := (others => '0');
    signal x_gp, x_gc : unsigned(7 downto 0) := (others => '0');
    signal x_cm   : signed(9 downto 0) := (others => '0');
    signal x_ta   : unsigned(8 downto 0) := (others => '0');
    signal x_ya, x_yb : signed(13 downto 0) := (others => '0');
    signal x_ys   : unsigned(10 downto 0) := (others => '0');
    signal x_y1, x_y2, x_y3 : unsigned(9 downto 0) := (others => '0');
    signal x_ca, x_cb : signed(13 downto 0) := (others => '0');
    signal x_cs, x_cu : signed(9 downto 0) := (others => '0');

    -- a 16-bit shift register, eight steps on, and eight back
    function f_step(a : std_logic_vector(15 downto 0)) return std_logic_vector is
        variable r : std_logic_vector(15 downto 0);
    begin
        r := a;
        for i in 0 to 7 loop
            r := r(14 downto 0) & (r(15) xor r(13) xor r(12) xor r(10));
        end loop;
        return r;
    end function;
    function f_back(a : std_logic_vector(15 downto 0)) return std_logic_vector is
        variable r : std_logic_vector(15 downto 0);
    begin
        r := a;
        for i in 0 to 7 loop
            r := (r(0) xor r(14) xor r(13) xor r(11)) & r(15 downto 1);
        end loop;
        return r;
    end function;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cm1 <= to_unsigned(15, 5);   -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cm1 <= to_unsigned(15, 5);   -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_wm1 <= to_unsigned(1279, 11); s_cm1 <= to_unsigned(20, 5);   -- 720p (21, 21, 22)
                when others     => s_vc <= "00"; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11); s_cm1 <= to_unsigned(31, 5);   -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_slow <= '0'; s_r50 <= '0';   -- 60 fields
                when 1 | 5 | 8 | 12          => s_slow <= '0'; s_r50 <= '1';   -- 50
                when 11 | 3 | 9              => s_slow <= '1'; s_r50 <= '1';   -- 25, 24
                when others                  => s_slow <= '1'; s_r50 <= '0';   -- 30
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 34 x 65536 / lines a field
                when 0          => s_inc <= to_unsigned(9284, 16);
                when 4          => s_inc <= to_unsigned(4642, 16);
                when 8          => s_inc <= to_unsigned(7737, 16);
                when 12         => s_inc <= to_unsigned(3868, 16);
                when 5 | 6 | 14 => s_inc <= to_unsigned(3095, 16);
                when 1 | 2 | 10 => s_inc <= to_unsigned(4126, 16);
                when others     => s_inc <= to_unsigned(2063, 16);
            end case;
            -- the walk's constants. 480 / 576 have half the threads
            s_nc <= to_unsigned(60, 7);
            s_mx <= to_unsigned(767, 10);
            if s_vc(1) = '1' then
                s_nc <= to_unsigned(45, 7);
                s_mx <= to_unsigned(383, 10);
            end if;
            s_cls <= '0' & s_vc;
            if s_il = '1' then
                s_cls <= '1' & s_vc;
            end if;
            -- log2 (x 64) of the spring's, drag's and pull's factor for this raster; lines between plan samples;
            -- pulse phase a line; run-in steps
            case s_cls is
                when "000"  => s_lk <= to_unsigned(0, 8);   s_ld <= to_unsigned(0, 8);   s_lp <= to_unsigned(0, 8);
                               s_lsm <= "11"; s_yi <= to_unsigned(4, 5);  s_npre <= to_unsigned(56, 6);
                when "001"  => s_lk <= to_unsigned(75, 8);  s_ld <= to_unsigned(37, 8);  s_lp <= to_unsigned(37, 8);
                               s_lsm <= "01"; s_yi <= to_unsigned(6, 5);  s_npre <= to_unsigned(27, 6);
                when "010"  => s_lk <= to_unsigned(41, 8);  s_ld <= to_unsigned(58, 8);  s_lp <= to_unsigned(52, 8);
                               s_lsm <= "01"; s_yi <= to_unsigned(8, 5);  s_npre <= to_unsigned(27, 6);
                when "011"  => s_lk <= to_unsigned(75, 8);  s_ld <= to_unsigned(75, 8);  s_lp <= to_unsigned(86, 8);
                               s_lsm <= "00"; s_yi <= to_unsigned(10, 5); s_npre <= to_unsigned(27, 6);
                when "110"  => s_lk <= to_unsigned(169, 8); s_ld <= to_unsigned(122, 8); s_lp <= to_unsigned(180, 8);
                               s_lsm <= "00"; s_yi <= to_unsigned(16, 5); s_npre <= to_unsigned(13, 6);
                when "111"  => s_lk <= to_unsigned(203, 8); s_ld <= to_unsigned(139, 8); s_lp <= to_unsigned(214, 8);
                               s_lsm <= "00"; s_yi <= to_unsigned(19, 5); s_npre <= to_unsigned(13, 6);
                when others => s_lk <= to_unsigned(128, 8); s_ld <= to_unsigned(64, 8);  s_lp <= to_unsigned(128, 8);
                               s_lsm <= "01"; s_yi <= to_unsigned(9, 5);  s_npre <= to_unsigned(27, 6);
            end case;
            -- the hold's factor: 1, 2, 4 or 16
            case s_cls is
                when "000"         => s_hsh <= "00";
                when "001"         => s_hsh <= "01";
                when "110" | "111" => s_hsh <= "11";
                when others        => s_hsh <= "10";
            end case;
            s_xl1 <= s_wm1 + 65;                       -- places are held + 64: the right edge
            s_xl2 <= s_wm1 + 119;                      -- and the furthest a thread may go
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid. It starts 3 or 4 clocks after the source's first avid
    -- rise of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (saturating vote), and ends after the timing's
    -- width (or at hsync). The encoders pair Cb / Cr by counting from hsync.
    ---------------------------------------------------------------------------
    g_go <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    p_gavid : process(clk)
    begin
        if rising_edge(clk) then
            g_hsq <= data_in.hsync_n;
            g_hsr <= g_hsq and not data_in.hsync_n;    -- hsync_n falling
            g_avq <= data_in.avid;
            g_avr <= data_in.avid and not g_avq;       -- avid rising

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

            if g_go = '1' then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Input latch, field start, counters
    ---------------------------------------------------------------------------
    p_in : process(clk)
    begin
        if rising_edge(clk) then
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);              -- the hardware carries Cr on u and Cb on v
            s1_v  <= unsigned(data_in.u);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;  s2_u <= s1_u;  s2_v <= s1_v;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;  s3_u <= s2_u;  s3_v <= s2_v;
            s4_y  <= s3_y;  s4_u <= s3_u;  s4_v <= s3_v;
            s_av  <= s_av(C_LAT - 2 downto 5) & g_avid;

            s_fld <= '0';
            if g_avid = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            if g_avid = '1' and s_av(5) = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;                        -- (runs on after the line: later stages use its low bits)
            end if;
            if s_fld = '1' then
                s_ln <= (others => '0');
            elsif s_av(7) = '1' and s_av(6) = '0' then
                s_ln <= s_ln + 1;
            end if;

            s_wp <= s_wp + 1;
        end if;
    end process;

    -- syncs: written at t2, read so that s_rs_q is t(C_LAT - 1)
    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= "0000000000000" & s2_fn & s2_vs & s2_hs;
            s_rs_q <= r_rs(to_integer(s_wp - (C_LAT - 4)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: three travelling waves on a 4-pixel grid, one square table shared, summed and clipped into lights.
    -- The value of the group of four that began 8 pixels ago; before that the value at the line's start.
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_y, v_x, v_r : unsigned(11 downto 0);
        variable v_q  : unsigned(7 downto 0);
        variable v_a  : unsigned(10 downto 0);
        variable v_v  : signed(9 downto 0);
        variable v_m, v_l : unsigned(6 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            -- the three phases at the line's start (1024 a period; the plan's row count is the height)
            v_y  := s_fy(21 downto 10) + s_fy(21 downto 12);
            o_ra <= shift_right(v_y, 2) + s_fc(11 downto 0);
            o_rb <= not shift_right(v_y, 1) - s_fc(11 downto 0);
            o_rc <= shift_right(v_y, 1) + s_fc(12 downto 1);

            if g_go = '1' then
                o_ph <= "00";
            else
                o_ph <= o_ph + 1;
            end if;
            if g_avid = '0' then
                o_vx <= (others => '0');
            else
                o_vx <= o_vx + resize(s_vstep, 13);
            end if;
            -- the group in the pipe when the line starts is dropped
            if g_go = '1' then
                o_ok <= '0';
            elsif o_ph = 1 and g_avid = '1' and s_av(5) = '1' and s_x(2) = '1' then
                o_ok <= '1';
            elsif g_avid = '0' then
                o_ok <= '1';
            end if;

            case o_ph is
                when "00"   => v_r := o_ra; v_x := o_vx(12 downto 1);
                when "01"   => v_r := o_rb; v_x := shift_right(o_vx(12 downto 1), 1);
                when others => v_r := o_rc; v_x := shift_right(o_vx(12 downto 1), 2);
            end case;
            o_op <= v_r + v_x;

            -- up and down over half a period, then a parabola: 124 at the crest, 0 at the crossing
            if o_op(8) = '1' then v_q := not o_op(7 downto 0); else v_q := o_op(7 downto 0); end if;
            o_t <= not v_q(7 downto 2);
            o_n <= o_op(9);
            if o_n = '1' then
                o_s <= signed('1' & f_sq6(o_t)) + 4;                      -- -(124 - sq)
            else
                o_s <= to_signed(124, 8) - signed('0' & f_sq6(o_t));
            end if;
            -- colour: a slow up-and-down along the first two waves, as sign and size
            if o_ph = 1 then
                o_ma <= (o_op(9) xor o_op(10)) & (o_op(8 downto 2) xor (6 downto 0 => not o_op(9)));
            end if;
            if o_ph = 2 then
                o_mb <= (o_op(9) xor o_op(10)) & (o_op(8 downto 2) xor (6 downto 0 => not o_op(9)));
            end if;

            if o_ph = 2 then
                o_acc <= to_signed(13, 11);
            else
                o_acc <= o_acc + resize(o_s, 11);
            end if;
            -- the light's ramp, x 1.5, clipped at 0 and 160; the wave itself stays on it as a little shading
            v_a := resize(unsigned(o_acc(9 downto 0)), 11) + resize(unsigned(o_acc(9 downto 1)), 11);
            if o_ph = 2 then
                if o_acc(10) = '1' then
                    o_r <= (others => '0');
                elsif v_a(10 downto 8) /= "000" or (v_a(7) = '1' and v_a(6 downto 5) /= "00") then
                    o_r <= to_unsigned(160, 8);
                else
                    o_r <= v_a(7 downto 0);
                end if;
                o_a8 <= resize(shift_right(o_acc, 3), 8);
            end if;

            if o_ph = 3 then
                v_m := o_ma(6 downto 0); v_n := o_ma(7);
            else
                v_m := o_mb(6 downto 0); v_n := o_mb(7);
            end if;
            if o_r(7) = '1' or v_m < o_r(6 downto 0) then v_l := v_m; else v_l := o_r(6 downto 0); end if;
            if o_ok = '1' then
                if o_ph = 3 then
                    v_v := signed(resize(o_r, 10)) + resize(o_a8, 10) + 44;
                    if v_v < 16 then
                        s4_oy <= to_unsigned(16, 8);
                    elsif v_v > 235 then
                        s4_oy <= to_unsigned(235, 8);
                    else
                        s4_oy <= unsigned(v_v(7 downto 0));
                    end if;
                    s4_ou <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
                if o_ph = 0 then
                    s4_ov <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Source, level, camera strength.  s_l = (y - lo) x gain + grey, 0 .. 1023 at t10; s_u, s_v beside it
    -- (one multiplier: u of the even pixel, v of the odd one, both held for the pair)
    ---------------------------------------------------------------------------
    p_lvl : process(clk)
        variable v_d : signed(10 downto 0);
        variable v_c : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            if s_sw(4) = '1' then
                s5_y <= s4_oy & "00";
                s5_u <= resize(s4_ou, 10);
                s5_v <= resize(s4_ov, 10);
            else
                s5_y <= s4_y;
                s5_u <= signed((not s4_u(9)) & s4_u(8 downto 0));
                s5_v <= signed((not s4_v(9)) & s4_v(8 downto 0));
            end if;

            v_d := signed(resize(s5_y, 11)) - signed(resize(s_lo, 11));
            if v_d(10) = '1' then
                s6_d <= (others => '0');
            else
                s6_d <= v_d;
            end if;
            if s_x(0) = '0' then s6_c <= s5_u; else s6_c <= s5_v; end if;

            s7_pa <= f_mul(s6_d, s_g(4 downto 0));
            s7_pb <= f_mul(s6_d, s_g(8 downto 5));
            s7_ca <= f_mul(s6_c, s_cg(3 downto 0));
            s7_cb <= f_mul(s6_c, s_cg(6 downto 4));

            s8_p  <= unsigned(resize(s7_pa, 19)) + unsigned(shift_left(resize(s7_pb, 19), 5));
            v_c   := resize(s7_ca, 17) + shift_left(resize(s7_cb, 17), 4);
            if v_c(16 downto 14) = "000" or v_c(16 downto 14) = "111" then
                s8_c <= v_c(14 downto 5);
            else
                s8_c <= (9 => v_c(16), others => not v_c(16));
            end if;

            s9_l <= resize(s8_p(18 downto 6), 14) + resize(s_off, 14);
            s9_c <= s8_c;
            if s_av(9) = '0' then                     -- the last pixel stands for what is right of it
                null;
            elsif s9_l(13 downto 10) /= "0000" then
                s_l <= (others => '1');
            else
                s_l <= s9_l(9 downto 0);
            end if;
            if s_x(0) = '0' and s_av(9) = '1' then                      -- pixel 2m at t9 (s_x is t5: 2m + 4)
                s_u <= s9_c;
                s_v <= s8_c;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Auto level: every 8th pixel of every 4th line. One field counts the samples beyond each bound (too many
    -- = the bound moves out by 32), the next those beyond a line 8 inside it, or 32 inside it every other time
    -- (too few = it moves in by as much).
    ---------------------------------------------------------------------------
    p_srv : process(clk)
    begin
        if rising_edge(clk) then
            -- "enough" is 1024 samples at 1080p, 512 at 1080i / 720p, 256 / 128 at SD; half that for moving in
            case s_vc is
                when "00"   => s_sel <= '0' & s_il & s_vpar(0);
                when "01"   => s_sel <= '0' & '1' & s_vpar(0);
                when others => s_sel <= '1' & s_il & s_vpar(0);
            end case;
            s_smp <= '0';
            if s_av(5) = '1' and s_x(2 downto 0) = "000" and s_ln(1 downto 0) = "00" then
                s_smp <= '1';
            end if;
            s_blo <= '0';
            if s5_y < s_lot then s_blo <= '1'; end if;
            s_bhi <= '0';
            if s5_y > s_hit then s_bhi <= '1'; end if;
            if s_fld = '1' then
                s_clo <= (others => '0');
                s_chi <= (others => '0');
            elsif s_smp = '1' then
                if s_blo = '1' then s_clo <= s_clo + 1; end if;
                if s_bhi = '1' then s_chi <= s_chi + 1; end if;
            end if;
            -- the flags hold what the field reached
            if st = 2 then
                s_flo <= '0';
                s_fhi <= '0';
            else
                case s_sel is
                    when "000"  => s_flo <= s_flo or s_clo(10); s_fhi <= s_fhi or s_chi(10);
                    when "001"  => s_flo <= s_flo or s_clo(9);  s_fhi <= s_fhi or s_chi(9);
                    when "010"  => s_flo <= s_flo or s_clo(9);  s_fhi <= s_fhi or s_chi(9);
                    when "011"  => s_flo <= s_flo or s_clo(8);  s_fhi <= s_fhi or s_chi(8);
                    when "100"  => s_flo <= s_flo or s_clo(8);  s_fhi <= s_fhi or s_chi(8);
                    when "101"  => s_flo <= s_flo or s_clo(7);  s_fhi <= s_fhi or s_chi(7);
                    when "110"  => s_flo <= s_flo or s_clo(7);  s_fhi <= s_fhi or s_chi(7);
                    when others => s_flo <= s_flo or s_clo(6);  s_fhi <= s_fhi or s_chi(6);
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Serial multiplier (m_a x m_b -> m_hi & m_lo) and divider (m_b / m_a -> m_lo), 16 clocks
    ---------------------------------------------------------------------------
    p_mu : process(clk)
        variable v_a, v_b, v_s : unsigned(12 downto 0);
        variable v_r : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            if m_go = '1' then
                m_busy <= '1';
                m_cnt  <= (others => '1');
                m_hi   <= (others => '0');
                m_lo   <= m_b;
                m_d    <= m_a;
            elsif m_busy = '1' then
                m_cnt <= m_cnt - 1;
                if m_cnt = 0 then
                    m_busy <= '0';
                end if;
                if m_dv = '1' then
                    v_a := m_hi & m_lo(15);
                    v_r := resize(v_a, 14) - resize(m_d, 14);
                    if v_r(13) = '0' then
                        m_hi <= v_r(11 downto 0);
                        m_lo <= m_lo(14 downto 0) & '1';
                    else
                        m_hi <= v_a(11 downto 0);
                        m_lo <= m_lo(14 downto 0) & '0';
                    end if;
                else
                    v_b := (others => '0');
                    if m_lo(0) = '1' then
                        v_b := resize(m_d, 13);
                    end if;
                    v_s  := resize(m_hi, 13) + v_b;
                    m_hi <= v_s(12 downto 1);
                    m_lo <= v_s(0) & m_lo(15 downto 1);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Once a field, in vertical blanking: the controls, the level's two bounds and its gain, the plan's first line
    ---------------------------------------------------------------------------
    p_ctl : process(clk)
        variable v_tg : unsigned(12 downto 0);
        variable v_sm : unsigned(13 downto 0);
        variable v_c  : unsigned(8 downto 0);
        variable v_ac : signed(11 downto 0);
        variable v_z  : unsigned(12 downto 0);
        variable v_kl : unsigned(11 downto 0);
        variable v_kk : unsigned(11 downto 0);
        variable v_fa : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            m_go  <= '0';
            s_pgo <= '0';
            if s_fld = '1' then
                st <= to_unsigned(1, 6);
            else
                case to_integer(st) is
                    when 0 => null;
                    when 1 =>
                        if f_move(unsigned(registers_in(5)), s_h6) then
                            s_h6 <= unsigned(registers_in(5));
                        end if;
                        s_sw <= registers_in(6)(4 downto 0);
                        if s_slow = '1' then
                            s_fc <= s_fc + 2;
                        else
                            s_fc <= s_fc + 1;
                        end if;
                        if s_ff /= 3 then
                            s_ff <= s_ff + 1;
                        end if;
                        s_rng <= s_hi - s_lo;
                        st <= st + 1;
                    when 2 =>
                        s_k6 <= resize(s_h6(9 downto 2), 9) + resize(s_h6(9 downto 9), 9);
                        if s_vpar(0) = '0' then
                            if s_flo = '1' then
                                if s_lo < 96 then s_lo <= to_unsigned(64, 10); else s_lo <= s_lo - 32; end if;
                            end if;
                            if s_fhi = '1' then
                                if s_hi > 908 then s_hi <= to_unsigned(940, 10); else s_hi <= s_hi + 32; end if;
                            end if;
                        elsif s_vpar(1) = '0' then
                            if s_rng >= 212 then
                                if s_flo = '0' then s_lo <= s_lo + 8; end if;
                                if s_fhi = '0' then s_hi <= s_hi - 8; end if;
                            end if;
                        elsif s_rng >= 260 then
                            if s_flo = '0' then s_lo <= s_lo + 32; end if;
                            if s_fhi = '0' then s_hi <= s_hi - 32; end if;
                        end if;
                        s_vpar <= s_vpar + 1;
                        st <= st + 1;
                    when 3 =>
                        s_rng <= s_hi - s_lo;
                        if s_vpar(0) = '0' then
                            s_lot <= s_lo;
                            s_hit <= s_hi;
                        elsif s_vpar(1) = '0' then
                            s_lot <= s_lo + 8;
                            s_hit <= s_hi - 8;
                        else
                            s_lot <= s_lo + 32;
                            s_hit <= s_hi - 32;
                        end if;
                        st <= st + 1;
                    when 4 =>
                        m_a  <= resize(s_rng, 12);
                        m_b  <= to_unsigned(65472, 16);
                        m_dv <= '1';
                        m_go <= '1';
                        st   <= st + 1;
                    when 5 =>                                             -- gain x camera strength
                        if m_go = '0' and m_busy = '0' then
                            m_a  <= resize(m_lo(8 downto 0), 12);
                            m_b  <= resize(s_k6, 16);
                            m_dv <= '0';
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 6 =>
                        if m_go = '0' and m_busy = '0' then
                            s_g  <= m_hi(0) & m_lo(15 downto 8);
                            m_a  <= to_unsigned(C_SAT, 12);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 7 =>
                        if m_go = '0' and m_busy = '0' then
                            s_cg <= m_lo(14 downto 8);
                            m_a  <= to_unsigned(430, 12);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 8 =>
                        if m_go = '0' and m_busy = '0' then
                            s_off <= to_unsigned(430, 9) - (m_hi(0) & m_lo(15 downto 8));
                            m_a   <= resize(unsigned(registers_in(0)(9 downto 1)), 12) + 240;
                            case s_vc is                                  -- width x 32 (SD: half the threads)
                                when "00"   => m_b <= to_unsigned(61440, 16);
                                when "01"   => m_b <= to_unsigned(40960, 16);
                                when others => m_b <= to_unsigned(46592, 16);
                            end case;
                            m_dv <= '1';
                            m_go <= '1';
                            k_j  <= "00";
                            st   <= st + 1;
                        end if;
                    -- 9 .. 12: glide the pitch, pull, spread and momentum (k_v rotates)
                    when 9 =>
                        if m_go = '0' and m_busy = '0' then
                            case k_j is
                                when "00"   => v_tg := m_lo(8 downto 0) & "0000";
                                when "01"   => v_tg := unsigned(registers_in(1)) & "000";
                                when "10"   => v_tg := unsigned(registers_in(2)) & "000";
                                when others => v_tg := unsigned(registers_in(7)) & "000";
                            end case;
                            k_d <= signed(resize(v_tg, 14)) - signed(resize(k_v(0), 14));
                            k_e <= '0';
                            if v_tg(12 downto 3) = 0 or v_tg(12 downto 3) = 1023 then
                                k_e <= '1';
                            end if;
                            st <= st + 1;
                        end if;
                    when 10 =>                                            -- 4 counts away: off it goes, until it is there
                        if k_d = 0 then
                            k_m(0) <= '0';
                        elsif k_e = '1' or not (k_d(13 downto 5) = "000000000" or k_d(13 downto 5) = "111111111") then
                            k_m(0) <= '1';
                        end if;
                        if s_slow = '1' then
                            k_s <= shift_right(k_d, 2);
                        else
                            k_s <= shift_right(k_d, 3);
                        end if;
                        k_c <= '0';                                       -- never less than one count
                        if k_d(13) = '0' and k_d /= 0 then
                            k_c <= '1';
                        end if;
                        if s_ff /= 3 then
                            k_s <= k_d;
                            k_c <= '0';
                        end if;
                        st <= st + 1;
                    when 11 =>
                        if k_m(0) = '1' or s_ff /= 3 then
                            v_sm := (k_v(0) & '1') + (unsigned(k_s(12 downto 0)) & k_c);
                            k_v(3) <= v_sm(13 downto 1);
                        else
                            k_v(3) <= k_v(0);
                        end if;
                        k_v(0 to 2) <= k_v(1 to 3);
                        k_m <= k_m(0) & k_m(3 downto 1);
                        k_j <= k_j + 1;
                        if k_j = 3 then
                            st <= st + 1;
                        else
                            st <= to_unsigned(9, 6);
                        end if;
                    -- 12 .. 17: spring, drag, pull = 2 ^ (constant - momentum x a + knob x b), three times round
                    when 12 =>
                        m_dv <= '0';
                        m_a  <= resize(k_v(3)(12 downto 3), 12);
                        k_n  <= (not k_j(0) and not k_j(1)) & k_j(1);     -- then spread, nothing (its pitch x 0), pull
                        case k_j is
                            when "00"   => k_l <= to_signed(363, 12) + signed(resize(s_lk, 12)); m_b <= to_unsigned(216, 16);
                            when "01"   => k_l <= to_signed(555, 12) + signed(resize(s_ld, 12)); m_b <= to_unsigned(374, 16);
                            when others => k_l <= to_signed(C_PUL, 12) + signed(resize(s_lp, 12)); m_b <= to_unsigned(80, 16);
                        end case;
                        m_go <= '1';
                        st   <= st + 1;
                    when 13 =>
                        if m_go = '0' and m_busy = '0' then
                            k_l <= k_l - signed(resize(m_hi(3 downto 0) & m_lo(15 downto 10), 12));
                            m_a <= resize(k_v(to_integer(k_n))(12 downto 3), 12);
                            case k_j is
                                when "00"   => m_b <= to_unsigned(297, 16);
                                when "01"   => m_b <= (others => '0');
                                when others => m_b <= to_unsigned(256, 16);
                            end case;
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 14 =>
                        if m_go = '0' and m_busy = '0' then
                            k_l <= k_l + signed(resize(m_hi(3 downto 0) & m_lo(15 downto 10), 12));
                            st  <= st + 1;
                        end if;
                    when 15 =>                                            -- the most the walk takes: spring 0.45
                        case k_j is
                            when "00"   => v_ac := to_signed(566, 12);
                            when "01"   => v_ac := to_signed(607, 12);
                            when others => v_ac := to_signed(639, 12);
                        end case;
                        if k_l > v_ac then
                            k_l <= v_ac;
                        end if;
                        st <= st + 1;
                    when 16 =>
                        k_x <= to_unsigned(64, 16) + resize(unsigned(k_l(5 downto 0)), 16);
                        st  <= st + 1;
                    when 17 =>
                        if k_l(9 downto 6) /= 0 then
                            k_x <= shift_left(k_x, 1);
                            k_l(9 downto 6) <= k_l(9 downto 6) - 1;
                        else
                            case k_j is
                                when "00"   => s_ks <= k_x(15 downto 6);
                                when "01"   => s_kd <= k_x(15 downto 6);
                                when others => s_kp <= k_x(15 downto 6);
                            end case;
                            k_j <= k_j + 1;
                            if k_j = 2 then
                                st <= st + 1;
                            else
                                st <= to_unsigned(12, 6);
                            end if;
                        end if;
                    -- the light of one thread, and how fat it is
                    when 18 =>
                        k_n <= "00";
                        m_a <= resize(k_v(0)(12 downto 3), 12);
                        case s_vc & s_sw(0) is
                            when "000"         => m_b <= to_unsigned(72, 16);
                            when "001"         => m_b <= to_unsigned(60, 16);
                            when "010"         => m_b <= to_unsigned(72, 16);
                            when "011"         => m_b <= to_unsigned(60, 16);
                            when "100" | "110" => m_b <= to_unsigned(100, 16);
                            when others        => m_b <= to_unsigned(80, 16);
                        end case;
                        m_go <= '1';
                        if s_vc = "00" then
                            v_fa := '0' & k_v(0)(12 downto 8);            -- 2 x pitch
                            if v_fa < 5 then
                                s_fat <= (others => '0');
                            elsif v_fa > 12 then
                                s_fat <= to_unsigned(8, 4);
                            else
                                s_fat <= resize(v_fa - 5, 4);
                            end if;
                        else
                            s_fat <= '0' & k_v(0)(12 downto 10);
                        end if;
                        st <= st + 1;
                    when 19 =>
                        k_c <= '0';
                        if f_move(unsigned(registers_in(3)), s_h4) then
                            k_c <= '1';
                        end if;
                        if m_go = '0' and m_busy = '0' then
                            case s_vc & s_sw(0) is
                                when "000"  => v_c := to_unsigned(41, 9);
                                when "001"  => v_c := to_unsigned(33, 9);
                                when "010" | "100" | "110" => v_c := to_unsigned(28, 9);
                                when others => v_c := to_unsigned(22, 9);
                            end case;
                            s_w0 <= m_lo(15 downto 9) + v_c(6 downto 0);
                            st   <= st + 1;
                        end if;
                    -- colour set, drift, the four pulse clocks
                    when 20 =>
                        if k_c = '1' then
                            s_h4 <= unsigned(registers_in(3));
                        end if;
                        s_k5 <= unsigned(registers_in(4)(9 downto 2));
                        st <= st + 1;
                    when 21 =>
                        v_z    := resize(s_h4 & "00", 13) + resize(s_h4 & '0', 13);
                        s_set  <= v_z(12 downto 10);
                        if s_slow = '1' then
                            k_r <= '0' & s_k5 & "00";
                        else
                            k_r <= "00" & s_k5 & '0';
                        end if;
                        st <= st + 1;
                    when 22 =>
                        s_pg <= resize(s_set & '0', 4) + resize(s_set, 4) - 3;
                        s_sld <= s_sld + resize(k_r(10 downto 1), 17);
                        k_c   <= '0';
                        if s_sld(16 downto 4) >= k_v(0) then
                            k_c <= '1';
                        end if;
                        st <= st + 1;
                    when 23 =>                                            -- a whole pitch: thread i is now where thread i - 1 was
                        if k_c = '1' then
                            s_sld(16 downto 4) <= s_sld(16 downto 4) - k_v(0);
                            s_seed <= f_back(s_seed);
                        end if;
                        st <= st + 1;
                    when 24 =>
                        s_h0 <= resize("100" & s_sld(16 downto 4), 20) - resize(k_v(0) & '0', 20);   -- one pitch left of the first thread
                        k_j  <= "00";
                        st   <= st + 2;
                    when 26 =>                                            -- speeds 1.5, 2, 2.5, 3
                        if k_j(1) = '0' then v_kk := resize(k_r, 12); else v_kk := k_r & '0'; end if;
                        if k_j(0) = '0' then v_kl := resize(k_r(10 downto 1), 12); else v_kl := resize(k_r, 12); end if;
                        k_i <= v_kk + v_kl;
                        st <= st + 1;
                    when 27 =>
                        s_tk(3) <= s_tk(0) + resize(k_i, 16);
                        s_tk(0 to 2) <= s_tk(1 to 3);
                        k_j <= k_j + 1;
                        if k_j = 3 then
                            s_pgo <= '1';                                 -- the plan's first line, then the run-in
                            st <= (others => '0');
                        else
                            st <= to_unsigned(26, 6);
                        end if;
                    when others => st <= (others => '0');
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The plan. While a line is drawn the cells below it are summed (8 x 8 samples a cell; 8 x 4 on the
    -- interlaced SD timings), and the plan is worked out for the next line, a column at a time: 9 steps a cell.
    ---------------------------------------------------------------------------
    p_rpl : process(clk)
    begin
        if rising_edge(clk) then
            if s_swe = '1' then
                r_pl(to_integer(s_swa)) <= std_logic_vector(s_swd);
            end if;
            s_plq <= r_pl(to_integer(s_adr));
        end if;
    end process;

    s_awe <= '1' when c_h = 1 and c_v1 = '1' and c_cnt = '1' else '0';

    p_racc : process(clk)
    begin
        if rising_edge(clk) then
            if s_awe = '1' then
                r_acc(to_integer('0' & c_gp)) <= "00" & std_logic_vector(s_ca);
            end if;
            s_acq <= r_acc(to_integer('0' & c_g));
        end if;
    end process;

    p_rsl : process(clk)
    begin
        if rising_edge(clk) then
            if s_rwe = '1' then
                r_sl(to_integer('0' & s_rwa)) <= "00000" & std_logic_vector(s_rwd);
            end if;
            s_slq <= r_sl(to_integer('0' & w_sb & w_sa));
        end if;
    end process;

    p_plan : process(clk)
        variable v_smp : std_logic;
        variable v_fy  : unsigned(22 downto 0);
        variable v_cy  : unsigned(16 downto 0);
        variable v_m8  : unsigned(7 downto 0);
        variable v_k   : signed(8 downto 0);
        variable v_e   : signed(8 downto 0);
        variable v_b   : unsigned(11 downto 0);
        variable v_t   : unsigned(6 downto 0);
        variable v_d   : signed(8 downto 0);
        variable v_ls  : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            -------------------------------------------------------------------
            -- cells: c_h = the clock within a cell, 0 when the cell's first pixel is at t10; c_g = the column
            -------------------------------------------------------------------
            c_end <= '0';
            c_gl  <= '0';
            if c_g = s_nc then c_gl <= '1'; end if;
            s_cmx <= s_cm1;
            if s_vc = "01" and c_t = 2 then s_cmx <= to_unsigned(21, 5); end if;
            if (s_av(9) = '1' and s_av(10) = '0') or s_pgo = '1' then
                c_h   <= (others => '0');
                c_g   <= (others => '0');
                c_t   <= (others => '0');
                c_v1  <= '0';
                c_run <= '1';
                c_pre <= s_pgo;
            else
                if c_h = s_cmx then
                    c_h  <= (others => '0');
                    if c_t = 2 then c_t <= (others => '0'); else c_t <= c_t + 1; end if;
                    c_gp <= c_g;
                    if c_run = '1' then
                        c_g  <= c_g + 1;
                        c_v1 <= not c_pre;
                    end if;
                else
                    c_h <= c_h + 1;
                end if;
                if c_h = 15 then
                    if c_run = '1' and c_gl = '1' then                          -- one cell after the last
                        c_run <= '0';
                        c_v1  <= '0';
                        c_end <= '1';
                    end if;
                end if;
            end if;

            -------------------------------------------------------------------
            -- down the screen: s_fy is the line being prepared, one below the line being drawn
            -------------------------------------------------------------------
            v_cy := resize(s_fy(15 downto 0), 17) + resize(s_inc, 17);
            if s_fld = '1' then
                s_fy  <= resize(s_inc(15 downto 1), 22);
                s_va  <= (others => '0');
                s_vb  <= (others => '0');
                s_vd <= to_unsigned(60, 12);
                c_ls  <= (others => '0');
                c_ln  <= (others => '0');
                c_nr  <= '0';
            elsif c_end = '1' then
                c_bk <= not c_bk;
                s_fy <= (s_fy(21 downto 16) + v_cy(16 downto 16)) & v_cy(15 downto 0);
                if v_cy(16) = '1' then
                    s_va <= s_vb;
                    s_vb <= s_vd;
                    if s_fy(21 downto 16) /= C_GY - 2 then
                        s_vd <= s_vd + 60;
                    end if;
                end if;
                c_nr <= v_cy(16);
                if c_pre = '0' then
                    if c_nr = '1' then
                        c_ls <= (others => '0');
                        c_ln <= (others => '0');
                    elsif c_ls /= s_lsm then
                        c_ls <= c_ls + 1;
                    else
                        c_ls <= (others => '0');
                        if c_ln(3) = '0' then
                            c_ln <= c_ln + 1;
                        end if;
                    end if;
                end if;
            end if;
            c_cnt <= '0';
            if c_ls = 0 and c_ln(3) = '0' and not (s_vc(1) = '1' and s_il = '1' and c_ln(2) = '1') then
                c_cnt <= '1';
            end if;
            c_fst <= '0';
            if c_ln = 0 then c_fst <= '1'; end if;
            c_lst <= '0';
            if c_ln = 7 or (s_vc(1) = '1' and s_il = '1' and c_ln = 3) then c_lst <= '1'; end if;

            -------------------------------------------------------------------
            -- capture: a cell's eight samples on this line, then onto its sum over the lines above
            -------------------------------------------------------------------
            case s_vc is
                when "00"   => v_smp := c_h(1) and not c_h(0);
                when "01"   => v_smp := c_h(0) and (c_h(4) or c_h(3) or c_h(2) or c_h(1)) and not (c_h(4) and (c_h(2) or c_h(1)));
                when others => v_smp := c_h(0);
            end case;
            if c_h = 0 then
                s_cs <= (others => '0');
            elsif v_smp = '1' then
                s_cs <= s_cs + resize(s_l(9 downto 2) xor (7 downto 0 => s_sw(2)), 11);
            end if;
            if c_fst = '1' then
                s_ac1 <= (others => '0');
            else
                s_ac1 <= unsigned(s_acq(13 downto 0));
            end if;
            if c_h = 0 then
                s_ca <= s_ac1 + resize(s_cs, 14);
            end if;

            -- ease: the store moves toward the new mean by 1/8 (1/4 at 24 .. 30 fields), and stays put within 3
            if s_vc(1) = '1' and s_il = '1' then v_m8 := s_ca(12 downto 5); else v_m8 := s_ca(13 downto 6); end if;
            -- the contrast curve on the cell: light x (0.375 + 0.31 x light + ..), about light ^ 1.5
            s_cf <= to_unsigned(48, 7) + resize(v_m8(7 downto 2), 7) + resize(v_m8(7 downto 4), 7);
            if c_h = 11 then
                s_tm <= unsigned(s_mp(14 downto 7));
            end if;
            s_df <= signed(resize(s_tm, 9)) - signed(resize(s_rb2, 9));
            if s_df(8) = '1' then
                v_k := to_signed(3, 9);
            elsif s_slow = '1' then
                v_k := to_signed(0, 9);
            else
                v_k := to_signed(4, 9);
            end if;
            v_e := s_df + v_k;
            if s_slow = '1' then
                s_stp <= shift_right(v_e, 2);
            else
                s_stp <= shift_right(v_e, 3);
            end if;
            s_swe <= '0';
            if c_h = 14 then
                if s_ff /= 3 then
                    s_swd <= s_tm;
                else
                    s_swd <= s_rb2 + unsigned(s_stp(7 downto 0));
                end if;
                s_swa <= s_vb + resize(c_gp, 12);
                s_swe <= c_v1 and c_cnt and c_lst;
            end if;

            -------------------------------------------------------------------
            -- the next line, one column a cell: b + (a - b) (1 - t)^2 / 2 + (c - b) t^2 / 2, a / b / c = the rows
            -- above / at / below
            -------------------------------------------------------------------
            case to_integer(c_h) is
                when 0      => v_b := s_va;
                when 1      => v_b := s_vb;
                when others => v_b := s_vd;
            end case;
            s_adr <= v_b + resize(c_g, 12);
            s_sq1 <= unsigned(s_plq);
            s_sq2 <= s_sq1;
            if c_h = 4 then
                s_rb2 <= s_rb;
                s_rb <= s_sq1;
            end if;
            v_t := s_fy(15 downto 9);
            v_d := signed(resize(s_sq2, 9)) - signed(resize(s_sq1, 9));
            case to_integer(c_h) is
                when 4      => s_ma <= v_d;                               s_mb <= s_wa;
                when 5      => s_ma <= not v_d;                           s_mb <= s_wc;
                when 6      => s_ma <= signed(resize(v_t, 9));            s_mb <= v_t;
                when 7      => s_ma <= signed(resize(not v_t, 9));        s_mb <= not v_t;
                when others => s_ma <= signed(resize(v_m8, 9));           s_mb <= s_cf;
            end case;
            s_mp <= resize(f_mul(s_ma, s_mb), 16);
            if c_h = 5 then
                s_sum <= signed(resize(s_rb & "10000000", 18));
            else
                s_sum <= s_sum + resize(s_mp, 18);
            end if;
            if c_h = 8 then
                s_wc <= unsigned(s_mp(13 downto 7));
            end if;
            if c_h = 9 then
                s_wa <= unsigned(s_mp(13 downto 7));
            end if;
            -- the pull at the border left of column c_g (none at the two ends of the line)
            s_rwe <= '0';
            if c_h = 8 then
                s_rwa <= (not c_bk) & c_g(5 downto 0);
                s_rwd <= signed(resize(unsigned(s_sum(15 downto 6)), 11)) + signed('1' & s_rp) + 1;
                if c_g = 0 or c_gl = '1' then
                    s_rwd <= (others => '0');
                end if;
                s_rp  <= not unsigned(s_sum(15 downto 6));
                s_rwe <= c_run;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- When the threads take a step, and into which line store. The run-in starts once the plan's first line is
    -- there; its last step draws line 0. Then a step a line, for the line below.
    ---------------------------------------------------------------------------
    p_wctl : process(clk)
    begin
        if rising_edge(clk) then
            w_g   <= w_g(1) & g_go;
            w_go  <= '0';
            w_pst <= c_end and c_pre;
            if s_fld = '1' then
                w_bank <= not w_bank;                  -- the store shown last is clean; the other one is cleared now
                w_cnt  <= (others => '0');
                w_act  <= '0';
            elsif w_pst = '1' then
                w_go   <= '1';
                w_init <= '1';
                w_dep  <= '0';
                w_cnt  <= s_npre;
                w_y    <= (others => '0');
                w_yp   <= (others => '0');
                w_sb   <= c_bk;
            elsif w_g(2) = '1' then
                w_go   <= '1';
                w_init <= '0';
                w_dep  <= '1';
                w_cnt  <= (others => '0');
                w_bank <= not w_bank;
                w_y    <= w_y + 1;
                w_yp   <= w_yp + resize(s_yi, 12);
                w_sb   <= c_bk;
            elsif w_act = '1' and w_go = '0' and w_dr = 63 then
                w_act <= '0';
                if w_cnt /= 0 then
                    w_go   <= '1';
                    w_init <= '0';
                    w_cnt  <= w_cnt - 1;
                    w_y    <= w_y + 1;
                    if w_cnt = 1 then
                        w_dep <= '1';
                    end if;
                end if;
            end if;
            if w_go = '1' then
                w_act <= '1';
            end if;
            -- 34 clocks after the last thread was read everything is written
            if w_go = '1' or w_run = '1' then
                w_dr <= to_unsigned(29, 6);
            elsif w_dr /= 63 then
                w_dr <= w_dr + 1;
            end if;
        end if;
    end process;

    p_rth : process(clk)
    begin
        if rising_edge(clk) then
            if va(19) = '1' and w_ph = '1' then
                r_th(to_integer(w_w)) <= std_logic_vector(w_xc) & std_logic_vector(w_vo);
            end if;
            w_q <= r_th(to_integer(w_ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The step. Every thread is read twice: for its neighbours' springs and its place, and nine clocks later for
    -- the sum. Even clocks have w_ph = '0'.
    ---------------------------------------------------------------------------
    p_walk : process(clk)
        variable v_xr  : unsigned(17 downto 0);
        variable v_g5  : unsigned(4 downto 0);
        variable v_ks, v_kd, v_kp : unsigned(4 downto 0);
        variable v_hh  : signed(23 downto 0);
        variable v_xs  : unsigned(20 downto 0);
        variable v_wt  : unsigned(8 downto 0);
        variable v_tk  : unsigned(9 downto 0);
        variable v_hu, v_hv : unsigned(7 downto 0);
        variable v_r   : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            va   <= va(22 downto 0) & va(0);
            w_ph <= not w_ph;
            w_lim <= '0';
            if w_hn(19 downto 9) > s_xl1 then
                w_lim <= '1';
            end if;
            if w_go = '1' then
                w_ph  <= '0';
                w_run <= '1';
                w_i   <= (others => '0');
                w_l   <= (others => '0');
                w_w   <= (others => '0');
                w_hn  <= s_h0;
                w_hl  <= s_h0;
                w_h   <= s_seed;
                va    <= (others => '0');
            elsif w_ph = '1' then
                w_ra  <= w_i;
                va(0) <= w_run and not w_lim;
                w_i   <= w_i + 1;
                if w_lim = '1' or w_i = s_mx then
                    w_run <= '0';
                end if;
                w_hn  <= w_hn + resize(k_v(0), 20);
                if va(9) = '1' then
                    w_hl <= w_hl + resize(k_v(0), 20);
                end if;
                if va(19) = '1' then
                    w_w <= w_w + 1;
                end if;
                if va(15) = '1' then
                    w_h <= f_step(w_h);
                end if;
            else
                w_ra <= w_l;
                if va(8) = '1' then
                    w_l <= w_l + 1;
                end if;
            end if;

            if w_ph = '1' then
                -- 1: the thread, or a hook outside either end of the curtain
                if w_init = '1' or va(1) = '0' then
                    v_xr := w_hn(19 downto 2);
                else
                    v_xr := unsigned(w_q(31 downto 14));
                end if;
                w_xr <= v_xr;
                w_xh <= not w_xr;                                               -- (kept inverted: a subtraction less)
                w_xl <= not w_xh;
                -- 3: in 1080-line units
                case s_vc is
                    when "00"   => w_xu <= w_xm(17 downto 7);
                    when "01"   => w_xu <= w_xm(17 downto 7) + w_xm(17 downto 8);
                    when others => w_xu <= w_xm(16 downto 6);
                end case;
                w_sa  <= w_xu(10 downto 5) + 1;                                 -- 5
                w_f1  <= w_xu(4 downto 0);
                w_f2  <= w_f1;                                                  -- 7
                w_s0  <= not w_sq;
                w_s1  <= not w_s0;                                                  -- 9
                w_ip  <= f_mul(w_df, w_f2);
                w_lp2 <= signed(resize(w_lp1, 20)) + signed("1" & w_xh & '1') + 1;   -- 5
                w_hd  <= signed(resize(w_hl(19 downto 2), 19)) + signed('1' & w_x1) + 1; -- 11
                -- 13: speed, dither below it, the hold
                case s_hsh is
                    when "00"   => v_hh := resize(w_hc, 24);
                    when "01"   => v_hh := shift_left(resize(w_hc, 24), 1);
                    when "10"   => v_hh := shift_left(resize(w_hc, 24), 2);
                    when others => v_hh := shift_left(resize(w_hc, 24), 4);
                end case;
                v_r  := w_y(0) & w_y(1) & w_y(2) & w_y(3) & "000";
                w_bs <= resize(w_v2 & signed(v_r), 24) + v_hh;
            else
                -- 2: from the left edge of the picture
                if w_xr(17 downto 13) = 0 then
                    w_xm <= (others => '0');
                else
                    w_xm <= (w_xr(17 downto 13) - 1) & w_xr(12 downto 0);
                end if;
                w_sa  <= w_xu(10 downto 5);                                     -- 4
                w_lp1 <= resize(w_xl, 19) + resize(w_xr, 19);
                if w_lp2(19 downto 11) = "000000000" or w_lp2(19 downto 11) = "111111111" then   -- 6
                    w_la <= w_lp2(11 downto 0);
                else
                    w_la <= (11 => w_lp2(19), others => not w_lp2(19));
                end if;
                w_lb  <= w_la;                                                  -- 8
                w_df  <= resize(w_sq, 12) + resize(w_s0, 12) + 1;
                w_lc  <= w_lb;                                                  -- 10
                w_pl  <= w_s1 + resize(w_ip(16 downto 5), 11);
                if w_init = '1' then
                    w_x1 <= not w_hl(19 downto 2);
                    w_v1 <= (others => '1');
                else
                    w_x1 <= not unsigned(w_q(31 downto 14));
                    w_v1 <= not signed(w_q(13 downto 0));
                end if;
                w_v2  <= not w_v1;                                                  -- 12
                w_x2  <= not w_x1;
                w_x3  <= w_x2;
                w_x4  <= w_x3;                                                  -- 16
                if s_sw(3) = '0' then
                    w_hc <= resize(shift_right(w_hd, 3), 20);
                elsif w_hd(18 downto 15) = "0000" or w_hd(18 downto 15) = "1111" then
                    w_hc <= shift_left(resize(w_hd, 20), 2);
                else
                    w_hc <= (19 => w_hd(18), 18 => w_hd(18), 17 => w_hd(18), others => not w_hd(18));
                end if;
            end if;
            w_sq <= signed(w_slq_f);

            -- 11 / 12: low and high half of each factor
            if w_ph = '1' then
                v_ks := s_ks(4 downto 0); v_kd := s_kd(4 downto 0); v_kp := s_kp(4 downto 0);
            else
                v_ks := s_ks(9 downto 5); v_kd := s_kd(9 downto 5); v_kp := s_kp(9 downto 5);
            end if;
            w_pk <= f_mul(w_lc, v_ks);
            w_pd <= f_mul(w_v1, v_kd);
            w_pp <= f_mul(w_pl, v_kp);
            -- 12 / 13, 13 / 14
            w_t1 <= resize(w_pk, 18) + resize(w_pd(18 downto 3), 18);               -- (w_v1 is minus the speed)
            w_p2 <= w_pp xor (15 downto 0 => s_sw(1));                          -- S8: the other way
            w_e  <= resize(w_t1, 19) + resize(w_p2, 19);
            -- 14 / 15
            w_ga <= w_bs + resize(w_e, 24);
            w_gs <= w_ga + (w_e & "00000");

            if w_ph = '0' then
                -- 16: the speed, less than 4 (interlaced 8) pixels a line
                if (w_gs(23 downto 20) = "0000" or w_gs(23 downto 20) = "1111") and (w_gs(20) = w_gs(19) or s_il = '1') then
                    w_vn <= w_gs(20 downto 7);
                else
                    w_vn <= (13 => w_gs(23), 12 => w_gs(23) xor s_il, others => not w_gs(23));
                end if;
                -- 18
                w_vo <= w_vn;
                if w_xn(17 downto 10) = 0 then
                    w_xc <= to_unsigned(1024, 18);
                elsif w_xn(17 downto 7) > s_xl2 then
                    w_xc <= s_xl2 & "0000000";
                else
                    w_xc <= w_xn;
                end if;
                -- 16: the pulse's phase on this thread and line
                case w_h(1 downto 0) is
                    when "00"   => v_tk := s_tk(0)(15 downto 6);
                    when "01"   => v_tk := s_tk(1)(15 downto 6);
                    when "10"   => v_tk := s_tk(2)(15 downto 6);
                    when others => v_tk := s_tk(3)(15 downto 6);
                end case;
                w_yk <= w_yp(11 downto 2) - v_tk;
                -- 18
                if s_sw(0) = '1' and w_yl(9 downto 7) = "111" then
                    w_pm <= f_mul(signed('0' & s_w0), w_yl(6 downto 3));
                else
                    w_pm <= (others => '0');
                end if;
                -- 20: half the thread's light (it is laid down in two dabs)
                v_wt := resize(s_w0(6 downto 1), 9) + resize(unsigned(w_pm(10 downto 2)), 9);
                if v_wt(8 downto 7) /= "00" then
                    w_wt <= (others => '1');
                else
                    w_wt <= v_wt(6 downto 0);
                end if;
            else
                -- 17
                v_xs := (w_x4 & w_y(1) & w_y(2) & w_y(3)) + unsigned(resize(w_vn, 21));
                w_xn <= v_xs(20 downto 3);
                w_yl <= w_yk + unsigned(w_h(15 downto 6));
            end if;

            -- 19 / 20: the dab at the new place, and one half a step back
            if w_ph = '1' then
                w_dx <= w_xc;
            else
                w_dx <= w_xc - unsigned(resize(w_vo(13 downto 4), 18));
            end if;
            -- 20 / 21
            w_px <= (w_dx(17 downto 13) - 1) & w_dx(12 downto 7);
            w_fr <= w_dx(6 downto 3);
            w_ok <= '0';
            if w_dx(17 downto 13) /= 0 and w_dx(17 downto 7) < s_xl1 and va(20) = '1' and w_dep = '1' then
                w_ok <= '1';
            end if;
            -- 21 / 22
            w_wf <= f_mul(signed('0' & w_wt), w_fr);
            w_wd <= w_wt;
            w_py <= w_px;
            w_oy <= w_ok;
            -- 22 / 23
            b_v <= w_oy;
            if w_py(0) = '0' then
                b_a(0) <= w_py(10 downto 1);
                b_w(0) <= w_wd - unsigned(w_wf(10 downto 4));
                b_a(1) <= w_py(10 downto 1);
                b_w(1) <= unsigned(w_wf(10 downto 4));
            else
                b_a(0) <= w_py(10 downto 1) + 1;
                b_w(0) <= unsigned(w_wf(10 downto 4));
                b_a(1) <= w_py(10 downto 1);
                b_w(1) <= w_wd - unsigned(w_wf(10 downto 4));
            end if;
            -- the hook's place across the picture, 0 .. 239 (w_hl is five threads on by now)
            v_hu := w_hl(19 downto 12) - 8;
            v_hv := (others => '0');                                  -- x 1, 1.5, 2.5
            if s_vc /= "00" then v_hv := shift_right(v_hu, 1); end if;
            if s_vc(1) = '1' then v_hu := shift_left(v_hu, 1); end if;
            w_hu <= v_hu + v_hv;
        end if;
    end process;
    w_slq_f <= s_slq(10 downto 0);

    ---------------------------------------------------------------------------
    -- The line sums. The store w_bank takes the dabs: read (b_a), latch, add, write, a dab a clock; the three dabs
    -- before it may still be on their way, so their results are taken from the pipe. The other store is shown,
    -- and cleared behind the read.
    ---------------------------------------------------------------------------
    p_bv : process(clk)
    begin
        if rising_edge(clk) then
            b_v1 <= b_v;
            b_v2 <= b_v1;
            b_v3 <= b_v2;
        end if;
    end process;

    g_sum : for p in 0 to 1 generate
        signal r_l0, r_l1 : t_ln := (others => (others => '0'));
        attribute no_rw_check of r_l0 : signal is true;
        attribute no_rw_check of r_l1 : signal is true;
        signal q0, q1 : std_logic_vector(7 downto 0) := (others => '0');
        signal a1, a2, a3 : unsigned(9 downto 0) := (others => '0');
        signal w1, w2 : unsigned(6 downto 0) := (others => '0');
        signal n2, s3, s4 : unsigned(7 downto 0) := (others => '0');
        signal h1, h1d, h2, h3 : std_logic := '0';
        signal ra0, ra1, wa0, wa1 : unsigned(9 downto 0);
        signal wd0, wd1 : std_logic_vector(7 downto 0);
        signal we0, we1 : std_logic;
    begin
        ra0 <= b_a(p) when w_bank = '0' else x_a;
        ra1 <= b_a(p) when w_bank = '1' else x_a;
        wa0 <= a3 when w_bank = '0' else x_c;
        wa1 <= a3 when w_bank = '1' else x_c;
        wd0 <= std_logic_vector(s3) when w_bank = '0' else (others => '0');
        wd1 <= std_logic_vector(s3) when w_bank = '1' else (others => '0');
        we0 <= b_v3 when w_bank = '0' else x_ce;
        we1 <= b_v3 when w_bank = '1' else x_ce;
        b_d(p) <= unsigned(q1) when w_bank = '0' else unsigned(q0);

        p_l0 : process(clk)
        begin
            if rising_edge(clk) then
                if we0 = '1' then
                    r_l0(to_integer(wa0)) <= wd0;
                end if;
                q0 <= r_l0(to_integer(ra0));
            end if;
        end process;
        p_l1 : process(clk)
        begin
            if rising_edge(clk) then
                if we1 = '1' then
                    r_l1(to_integer(wa1)) <= wd1;
                end if;
                q1 <= r_l1(to_integer(ra1));
            end if;
        end process;

        p_add : process(clk)
            variable v_q : unsigned(7 downto 0);
            variable v_s : unsigned(8 downto 0);
        begin
            if rising_edge(clk) then
                a1 <= b_a(p); a2 <= a1; a3 <= a2;
                w1 <= b_w(p); w2 <= w1;
                h1 <= '0'; h2 <= '0'; h3 <= '0';
                if b_a(p) = a1 and b_v1 = '1' then h1 <= '1'; end if;
                if b_a(p) = a2 and b_v2 = '1' then h2 <= '1'; end if;
                if b_a(p) = a3 and b_v3 = '1' then h3 <= '1'; end if;
                h1d <= h1;
                if h2 = '1' then
                    n2 <= s3;
                elsif h3 = '1' then
                    n2 <= s4;
                elsif w_bank = '0' then
                    n2 <= unsigned(q0);
                else
                    n2 <= unsigned(q1);
                end if;
                if h1d = '1' then v_q := s3; else v_q := n2; end if;
                v_s := resize(v_q, 9) + resize(w2, 9);
                if v_s(8) = '1' then
                    s3 <= (others => '1');
                else
                    s3 <= v_s(7 downto 0);
                end if;
                s4 <= s3;
            end if;
        end process;
    end generate;

    ---------------------------------------------------------------------------
    -- Launch place by 4-pixel bin: the last thread through it wins
    ---------------------------------------------------------------------------
    p_rhu : process(clk)
    begin
        if rising_edge(clk) then
            if w_ok = '1' and w_ph = '1' then
                r_hu(to_integer(w_bank & w_px(10 downto 2))) <= std_logic_vector(w_hu);
            end if;
            h_q <= r_hu(to_integer(h_a));
        end if;
    end process;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            h_pq <= C_PAL(to_integer(h_pa));
            x_lq <= C_LOG(to_integer(x_ix));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Shade
    ---------------------------------------------------------------------------
    p_shade : process(clk)
        variable v_ci : signed(9 downto 0);
        variable v_ai : unsigned(8 downto 0);
        variable v_cd : signed(13 downto 0);
        variable v_ad : signed(12 downto 0);
        variable v_s  : unsigned(9 downto 0);
        variable v_p  : signed(17 downto 0);
        variable v_y  : unsigned(11 downto 0);
        variable v_c, v_k : signed(9 downto 0);
        variable v_h  : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- tint: by launch place (Y, U, V read in turn, four clocks a bin) ..
            h_a <= (not w_bank) & s_x(10 downto 2);
            case s_x(1 downto 0) is
                when "11"   => if s_av(8) = '1' then h_h <= unsigned(h_q(7 downto 3)); end if;
                               h_u <= signed(h_pq);
                when "00"   => h_pa <= s_pg & h_h;
                               h_v <= signed(h_pq);
                when "01"   => h_pa <= (s_pg + 1) & h_h;
                when others => h_pa <= (s_pg + 2) & h_h;
                               h_y <= unsigned(h_pq);
            end case;
            -- .. or the picture's own; then a soft filter along the line (it lags by 14 pixels, as the threads do)
            if s_set = 0 then
                v_ai := to_unsigned(200, 9) + resize(s_l(9 downto 4), 9) + resize(s_l(9 downto 5), 9);
                if s_x(0) = '0' then v_ci := s_u; else v_ci := s_v; end if;
            else
                v_ai := resize(h_y, 9);
                if s_x(0) = '0' then v_ci := h_u & "00"; else v_ci := h_v & "00"; end if;
            end if;
            f_c2 <= f_c1;
            v_cd := resize(v_ci & "000", 14) - resize(f_c2, 14);
            v_ad := signed(resize(v_ai & "000", 13)) - signed(resize(f_a, 13));
            if s_av(19) = '0' then
                f_c1 <= v_ci & "000";
                f_a  <= v_ai & "000";
            else
                f_c1 <= f_c2 + resize(shift_right(v_cd, 3), 13);
                if s_x(0) = '1' then
                    f_a <= f_a + unsigned(resize(shift_right(v_ad, 3), 12));
                end if;
            end if;

            -- line sums: x_x = the pixel at t16
            if s_av(C_R - 1) = '1' and s_av(C_R) = '0' then
                x_x <= (others => '0');
            else
                x_x <= x_x + 1;
            end if;
            x_a  <= x_x(10 downto 1);
            x_ce <= s_av(C_R + 2) or s_nav(10);
            if x_x(0) = '0' then
                x_c <= x_a;
                x_e <= b_d(0);
                x_o <= b_d(1);
            end if;
            if s_av(C_R + 3) = '0' then                        -- t20
                x_p0 <= (others => '0');
            elsif x_x(0) = '1' then
                x_p0 <= x_e;
            else
                x_p0 <= x_o;
            end if;
            x_p1 <= x_p0;
            x_p2 <= x_p1;
            x_lr <= resize(x_p0, 9) + resize(x_p2, 9);         -- t22
            x_pc <= x_p1;
            x_fm <= f_mul(signed('0' & x_lr), s_fat);          -- t23
            x_pd <= x_pc;
            v_s  := resize(x_pd, 10) + resize(unsigned(x_fm(12 downto 3)), 10);
            if v_s(9 downto 8) /= "00" then                    -- t24
                x_ix <= (others => '1');
            else
                x_ix <= v_s(7 downto 0);
            end if;
            x_g  <= unsigned(x_lq(15 downto 8));               -- t26
            x_h  <= unsigned(x_lq(7 downto 0));

            -- light: tint x thread, white-hot where many meet; paper: the ground less it
            if s_sw(2) = '0' then
                x_ta <= f_a(11 downto 3);
            elsif s_set = 0 then
                x_ta <= to_unsigned(241, 9) - resize(f_a(11 downto 6), 9);
            else
                x_ta <= to_unsigned(241, 9) - resize(f_a(11 downto 5), 9) - resize(f_a(11 downto 6), 9);
            end if;
            x_ya <= f_mul(signed('0' & x_ta), x_g(3 downto 0));   -- t27
            x_yb <= f_mul(signed('0' & x_ta), x_g(7 downto 4));
            x_h1 <= x_h;
            v_p  := resize(x_ya, 18) + shift_left(resize(x_yb, 18), 4);
            x_ys <= unsigned(v_p(16 downto 6));                   -- t28
            x_h2 <= x_h1;
            if s_sw(2) = '0' then
                v_y := resize(x_ys, 12) + resize(x_h2, 12);
            else
                v_y := to_unsigned(962, 12) - resize(x_ys, 12);
            end if;
            if v_y(11) = '1' then                                 -- t29
                x_y1 <= (others => '0');
            elsif v_y(10) = '1' then
                x_y1 <= (others => '1');
            else
                x_y1 <= v_y(9 downto 0);
            end if;
            x_y2 <= x_y1;
            x_y3 <= x_y2;
            s_ey <= x_y3;                                         -- t32

            -- colour: the pair's mean light x tint, U then V (less of the picture's own colour where it is white-hot;
            -- paper: from the warm ground to a dark blue-ish ink)
            v_h := (others => '1');
            if s_set = 0 and s_sw(2) = '0' then v_h := not unsigned(x_lq(7 downto 0)); end if;
            x_gc <= unsigned(x_lq(15 downto 8)) + v_h + 1;        -- t26
            x_g1 <= x_gc;
            if s_x(0) = '0' then                                  -- pixel 2m + 1 at t26
                v_s  := resize(x_gc, 10) + resize(x_g1, 10);
                x_gp <= v_s(8 downto 1);                          -- t28, t29
            end if;
            v_c := f_c2(12 downto 3);
            v_k := (others => '0');
            if s_sw(2) = '1' then
                if s_set = 0 then v_c := shift_right(v_c, 3); else v_c := shift_right(v_c, 1); end if;
                if s_x(0) = '1' then v_k := to_signed(-12, 10); else v_k := to_signed(34, 10); end if;
            end if;
            x_cm <= v_c + v_k;                                    -- t28, t29
            x_ca <= f_mul(x_cm, x_gp(3 downto 0));                -- t29, t30
            x_cb <= f_mul(x_cm, x_gp(7 downto 4));
            v_p  := resize(x_ca, 18) + shift_left(resize(x_cb, 18), 4);
            v_k  := (others => '0');
            if s_sw(2) = '1' then
                if s_x(0) = '1' then v_k := to_signed(8, 10); else v_k := to_signed(-20, 10); end if;
            end if;
            x_cs <= v_p(17 downto 8) + v_k;                       -- t30, t31
            x_cu <= x_cs;
            if s_x(0) = '0' then                                  -- t32, t33
                s_eu <= x_cu;
                s_ev <= x_cs;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), black / neutral outside the line, [1 2 1] / 4, gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if s_av(C_E) = '1' then                                           -- (outside the line the last pixel stays)
                v_y   := resize(s_ey, 14) + resize(s_ey & '0', 14) + resize(s_ey & "000", 14);
                s_oy0 <= v_y(13 downto 4);
                s_ou0 <= s_eu;
                s_ov0 <= s_ev;
            end if;
            -- C_E + 3
            s_oy1 <= s_oy0;
            v_s   := resize(s_oy0, 12) + resize(s_oy1 & '0', 12) + resize(s_oy2, 12) + 2;
            s_oyf <= v_s(11 downto 2);
            s_ou1 <= s_ou0;
            v_c   := resize(s_ou0, 12) + resize(s_ou1 & '0', 12) + resize(s_ou2, 12) + 2;
            s_ouf <= v_c(11 downto 2);
            s_ov1 <= s_ov0;
            v_c   := resize(s_ov0, 12) + resize(s_ov1 & '0', 12) + resize(s_ov2, 12) + 2;
            s_ovf <= v_c(11 downto 2);
            if s_av(C_E + 2) = '0' then                                       -- the first pixel is its own neighbour on the left, as the last is on the right
                s_oy2 <= s_oy0;
                s_ou2 <= s_ou0;
                s_ov2 <= s_ov0;
            else
                s_oy2 <= s_oy1;
                s_ou2 <= s_ou1;
                s_ov2 <= s_ov1;
            end if;

            -- C_E + 4 (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if s_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                s_out.u <= (not s_ovf(9)) & std_logic_vector(s_ovf(8 downto 0));
                s_out.v <= (not s_ouf(9)) & std_logic_vector(s_ouf(8 downto 0));
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(C_LAT - 1);
            s_out.field_n <= s_rs_q(2);
            s_out.vsync_n <= s_rs_q(1);
            s_out.hsync_n <= s_rs_q(0);
        end if;
    end process;

    data_out <= s_out;

end architecture;
