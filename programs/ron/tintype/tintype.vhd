-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Tintype
-- Author:              czartroniks
--
-- A long-exposure plate. A small store holds a slow average of the scene (the
-- plate). Where the live picture agrees with the plate the live picture shows,
-- sharp, in a wet-plate tone; where they differ the plate shows instead, so
-- whatever moves dissolves into a soft ghost and whatever holds still for the
-- length of the exposure develops. Fresh Plate wipes the plate to black.
--
-- Engine:
--   tone     luma + Blue x the blue-difference signal (a blue-sensitive plate)
--   plate    the tone averaged over cells (16 x 16 pixels at 1080p / 720p,
--            8 x 8 at 480p / 576p; 8 or 4 field lines tall on interlaced
--            timings), one byte a cell, 8192 cells: every field each cell
--            moves toward its new average by 2^-(2 + n / 4), n = 0 .. 39
--            (Exposure), the remainder rounded at random so slow exposures
--            still move
--   fog      four bits for every two cells along a row: it rises 4 a field
--            toward (|new - plate| - threshold) / 2 and falls 1 a field
--   display  plate and fog read back with a straight blend between cells;
--            picture = live + (plate - live) x fog
--   dress    dark corners, a ragged dark edge with cut corners, dust, grain
--   output   tone to luma (white 765) with a tint from a table, or the
--            camera's own colour where the live picture shows; blanked
--            outside a generated avid (parity-locked start)
--
-- The store is updated in horizontal blanking, 24 cells after each line, a row
-- only after the display has finished with it for the field (the last rows in
-- vertical blanking); the display reads it only during the line and just
-- before it, so every field is drawn from one state of the plate.
--
-- Latency: 16 clocks in every mode. processing_delay_clks = 16.
--
-- Register map:
--   registers_in(0)    K1 Fog      how small a change turns to fog; top half: fog everywhere
--   registers_in(1)    K2 Plate    dark corners, ragged edge, dust and grain
--   registers_in(2)    K3 Blue     how blue-sensitive the plate is
--   registers_in(3)    K4 Develop  darker / lighter
--   registers_in(4)    K5 Tint     silver / sepia / selenium / cyanotype / hand tinted / colour
--   registers_in(5)    K6 Camera   camera strength (contrast and colour)
--   registers_in(6)(0) S7  Fresh Plate  every flip wipes the plate
--   registers_in(6)(1) S8  Record  Average / Brightest
--   registers_in(6)(2) S9  Sharp   Still / Moving
--   registers_in(6)(3) S10 Print   Positive / Negative
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Exposure  a tenth of a second .. about a minute
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture tintype of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 16;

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

    -- a glide: g += (k - g) / 8, g in eighths of a count
    function f_glide(k : unsigned(9 downto 0); g : unsigned(12 downto 0)) return unsigned is
        variable d : signed(13 downto 0);
        variable s : signed(13 downto 0);
    begin
        d := signed('0' & k & "000") - signed('0' & g);
        s := signed('0' & g) + shift_right(d, 3);
        return unsigned(s(12 downto 0));
    end function;

    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);  -- 480i
            when 4          => return to_unsigned(576, 12);   -- 480p
            when 8          => return to_unsigned(960, 12);   -- 576i
            when 12         => return to_unsigned(480, 12);   -- 576p
            when 5 | 6 | 14 => return to_unsigned(384, 12);   -- 720p
            when 1 | 2 | 10 => return to_unsigned(512, 12);   -- 1080i
            when others     => return to_unsigned(256, 12);   -- 1080p
        end case;
    end function;

    function f_clamp10(v : signed) return unsigned is
    begin
        if v < 0 then
            return to_unsigned(0, 10);
        elsif v > 1023 then
            return to_unsigned(1023, 10);
        else
            return unsigned(v(9 downto 0));
        end if;
    end function;

    function f_lfsr(l : unsigned(15 downto 0)) return unsigned is
    begin
        return l(14 downto 0) & (l(15) xor l(13) xor l(12) xor l(10));
    end function;

    ---------------------------------------------------------------------------
    -- Tables
    --   C_PAL  four tints x 64 tones: U (8) & V (8), BT.601, about 128
    ---------------------------------------------------------------------------
    type t_pal is array (0 to 255) of natural range 0 to 65535;
    constant C_PAL : t_pal := (
        33151, 33151, 33151, 33151, 33152, 33152, 33152, 33152,
        32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896,
        32896, 32896, 32640, 32641, 32641, 32641, 32385, 32385,
        32385, 32130, 32130, 32130, 31874, 31875, 31619, 31619,
        31619, 31364, 31364, 31364, 31364, 31108, 31108, 31108,
        31108, 30852, 30852, 30853, 30853, 30597, 30597, 30597,
        30597, 30341, 30341, 30341, 30085, 30086, 30086, 29830,
        29830, 29830, 29830, 29574, 29574, 29574, 29318, 29319,
        30603, 30603, 30603, 30602, 30602, 30858, 30857, 30857,
        30602, 30602, 30347, 30092, 29837, 29582, 29327, 29071,
        28816, 28817, 28561, 28306, 28051, 27795, 27796, 27541,
        27285, 27030, 27030, 26775, 26519, 26264, 26265, 26009,
        26009, 25753, 25753, 25753, 25753, 25497, 25497, 25497,
        25497, 25496, 25240, 25240, 25240, 25239, 25239, 25239,
        25239, 25238, 25238, 25238, 25237, 25237, 24980, 24980,
        24980, 24979, 24979, 25234, 25234, 25233, 25233, 25232,
        34441, 34441, 34440, 34184, 34184, 34184, 34183, 34183,
        34184, 34184, 34441, 34442, 34442, 34699, 34700, 34700,
        34957, 34957, 34958, 34958, 34959, 35215, 35216, 35216,
        35216, 35217, 35217, 35217, 35218, 35218, 35475, 35475,
        35475, 35219, 35218, 35218, 35218, 35218, 35217, 35217,
        35217, 35216, 34960, 34960, 34959, 34959, 34959, 34958,
        34702, 34701, 34701, 34701, 34700, 34700, 34443, 34443,
        34443, 34442, 34442, 34441, 34185, 34184, 34184, 34183,
        39281, 39025, 38770, 38259, 38003, 37747, 37748, 37492,
        37492, 37747, 38258, 38513, 38767, 39022, 39278, 39533,
        39788, 40043, 40298, 40553, 40808, 40807, 41063, 41318,
        41317, 41572, 41827, 41827, 42082, 42081, 42337, 42336,
        42336, 42081, 41826, 41315, 41059, 40804, 40549, 40294,
        40039, 39784, 39529, 39273, 39018, 38763, 38508, 38253,
        37997, 37742, 37487, 37232, 36977, 36721, 36466, 36211,
        35956, 35700, 35445, 35190, 34935, 34679, 34424, 34169);

    ---------------------------------------------------------------------------
    -- Memories
    --   r_pl  the plate, one byte a cell (row base + column)
    --   r_ky  the fog, four bits for two cells
    --   r_qa  column sums of the cell row being gathered
    --   r_qf  the averages of the last two finished cell rows (even rows, odd rows)
    ---------------------------------------------------------------------------
    type t_pl is array (0 to 8191) of std_logic_vector(7 downto 0);
    type t_ky is array (0 to 4095) of std_logic_vector(3 downto 0);
    type t_qa is array (0 to 127) of std_logic_vector(15 downto 0);
    type t_qf is array (0 to 255) of std_logic_vector(7 downto 0);
    signal r_pl : t_pl := (others => (others => '0'));
    signal r_ky : t_ky := (others => (others => '0'));
    signal r_qa : t_qa := (others => (others => '0'));
    signal r_qf : t_qf := (others => (others => '0'));

    signal s_pq  : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_kq  : std_logic_vector(3 downto 0)  := (others => '0');
    signal q_aq  : std_logic_vector(15 downto 0) := (others => '0');
    signal q_fq  : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_rq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_pl : signal is true;
    attribute no_rw_check of r_ky : signal is true;
    attribute no_rw_check of r_qa : signal is true;
    attribute no_rw_check of r_qf : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_sd      : std_logic := '0';                                  -- 720-pixel timings
    signal s_hd      : std_logic := '1';                                  -- 1920-pixel timings
    signal s_c16     : std_logic := '1';                                  -- cells 16 pixels wide (8 at SD)
    signal s_csy     : unsigned(1 downto 0) := "10";                      -- cells 4 / 8 / 16 field lines tall
    signal s_nc      : unsigned(6 downto 0) := to_unsigned(120, 7);       -- cell columns
    signal s_ncm1    : unsigned(6 downto 0) := to_unsigned(119, 7);
    signal s_rmax    : unsigned(6 downto 0) := to_unsigned(68, 7);        -- the most cell rows the store takes
    signal s_slow    : std_logic := '0';                                  -- 1080p: 30 pictures a second or fewer
    signal s_p2      : std_logic := '0';                                  -- 1080p: dust two lines tall
    signal s_hw      : unsigned(9 downto 0) := to_unsigned(960, 10);      -- half the virtual width
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fstep   : unsigned(3 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end): aurora / cubist
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Pixel path ("tN" = N clocks after data_in; g_avid is t4, s_av(k) is t(4 + k))
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v : unsigned(9 downto 0) := (others => '0');
    signal s2_y, s2_u, s2_v : unsigned(9 downto 0) := (others => '0');
    signal s3_yl, s3_yh, s3_ul, s3_uh, s3_vl, s3_vh : signed(13 downto 0) := (others => '0');
    signal s4_y, s4_u, s4_v : unsigned(9 downto 0) := (others => '0');
    signal s5_yb  : unsigned(10 downto 0) := (others => '0');
    signal s5_tl  : signed(13 downto 0) := (others => '0');
    signal s5_th  : signed(12 downto 0) := (others => '0');
    signal s5_du, s5_dv, s6_du, s6_dv, s7_du, s7_dv, s8_du, s8_dv : signed(9 downto 0) := (others => '0');
    signal s6_l, s7_l, s8_l, s9_l : unsigned(9 downto 0) := (others => '0');
    signal s8_w, s8_cw : unsigned(7 downto 0) := (others => '0');
    signal s8_d   : signed(10 downto 0) := (others => '0');
    signal s9_pl, s9_ph : signed(14 downto 0) := (others => '0');
    signal s9_ul, s9_uh, s9_vl, s9_vh : signed(13 downto 0) := (others => '0');
    signal s10_v, s11_v, s12_v : unsigned(9 downto 0) := (others => '0');
    signal s10_cu, s10_cv, s11_cu, s11_cv, s12_cu, s12_cv, s13_cu, s13_cv, s14_cu, s14_cv : signed(9 downto 0) := (others => '0');
    signal s13_y, s14_y, s15_y, s15_u, s15_v : unsigned(9 downto 0) := (others => '0');
    signal s14_r  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pad  : unsigned(7 downto 0) := (others => '0');

    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 15) := (others => (others => '0'));
    signal s_av   : std_logic_vector(11 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_obar, s_oblk, s_obar2, s_oblk2 : std_logic := '0';
    signal s_ou1, s_ou2 : unsigned(11 downto 0) := (others => '0');
    signal s_oy, s_ou, s_ov : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Plate store: gather
    ---------------------------------------------------------------------------
    signal q_in   : unsigned(7 downto 0) := (others => '0');
    signal q_iav  : std_logic := '0';
    signal q_ivd  : std_logic_vector(5 downto 0) := (others => '0');
    signal q_xc   : unsigned(3 downto 0) := (others => '0');
    signal q_cx   : unsigned(6 downto 0) := (others => '0');
    signal q_hs   : unsigned(11 downto 0) := (others => '0');
    signal q_s0, q_s1 : unsigned(7 downto 0) := (others => '0');
    signal q_dp0, q_dp1 : std_logic := '0';
    signal q_dc0, q_dc1 : unsigned(6 downto 0) := (others => '0');
    signal q_ar   : std_logic_vector(15 downto 0) := (others => '0');
    signal q_awd  : unsigned(12 downto 0) := (others => '0');
    signal q_awe, q_fwe : std_logic := '0';
    signal q_awa  : unsigned(6 downto 0) := (others => '0');
    signal q_fwd  : unsigned(7 downto 0) := (others => '0');
    signal q_ly   : unsigned(3 downto 0) := (others => '0');
    signal q_rdone : std_logic := '0';
    signal q_rows : unsigned(6 downto 0) := (others => '0');
    signal q_fwa, q_fra : unsigned(7 downto 0) := (others => '0');
    signal s_nrows : unsigned(6 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Plate store: the pass that exposes a finished cell row
    ---------------------------------------------------------------------------
    signal u_le   : unsigned(3 downto 0) := (others => '1');
    signal u_run, u_vb : std_logic := '0';
    signal u_row  : unsigned(6 downto 0) := (others => '0');
    signal s_fld2 : std_logic := '0';
    signal u_k    : unsigned(6 downto 0) := (others => '0');
    signal u_cc   : unsigned(6 downto 0) := (others => '0');
    signal u_base : unsigned(12 downto 0) := (others => '0');
    signal u_ra   : unsigned(12 downto 0) := (others => '0');
    signal u_v    : std_logic_vector(0 to 6) := (others => '0');
    signal u1_c, u2_c, u3_c, u4_c, u5_c, u6_c : unsigned(7 downto 0) := (others => '0');
    signal u2_m, u3_m, u4_m, u5_m, u6_m : unsigned(7 downto 0) := (others => '0');
    signal u2_ky, u3_ky, u4_ky, u5_ky, u6_ky : unsigned(3 downto 0) := (others => '0');
    signal u3_d, u3_nd : signed(8 downto 0) := (others => '0');
    signal u3_ad  : unsigned(7 downto 0) := (others => '0');
    signal u3_gt, u4_gt, u5_gt, u6_gt : std_logic := '0';
    signal u4_p   : signed(14 downto 0) := (others => '0');
    signal u4_kt, u5_kt, u6_kt, u_kte : unsigned(3 downto 0) := (others => '0');
    signal u5_sh  : signed(23 downto 0) := (others => '0');
    signal u6_dl  : signed(7 downto 0) := (others => '0');
    signal u_lf   : unsigned(15 downto 0) := x"B5C3";
    signal u_wp, u_wa : unsigned(12 downto 0) := (others => '0');
    signal u_we, u_kwe : std_logic := '0';
    signal u_wd   : unsigned(7 downto 0) := (others => '0');
    signal u_kwd  : unsigned(3 downto 0) := (others => '0');
    signal s_ra   : unsigned(12 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Plate store: read back
    ---------------------------------------------------------------------------
    signal q_oav, q_oavd : std_logic := '0';
    signal q_p    : unsigned(3 downto 0) := (others => '0');
    signal q_pr   : unsigned(6 downto 0) := (others => '0');
    signal q_b0, q_b1 : unsigned(12 downto 0) := (others => '0');
    signal q_fy   : unsigned(3 downto 0) := (others => '0');
    signal q_xq   : unsigned(3 downto 0) := (others => '0');
    signal q_fs   : unsigned(2 downto 0) := (others => '0');
    signal q_fk   : unsigned(6 downto 0) := (others => '0');
    signal q_pre  : unsigned(1 downto 0) := (others => '0');
    signal q_ra   : unsigned(12 downto 0) := (others => '0');
    signal q_a, q_bb : unsigned(7 downto 0) := (others => '0');
    signal q_ka, q_kb : unsigned(3 downto 0) := (others => '0');
    signal q_df   : signed(8 downto 0) := (others => '0');
    signal q_kdf  : signed(4 downto 0) := (others => '0');
    signal q_m    : signed(12 downto 0) := (others => '0');
    signal q_km   : signed(8 downto 0) := (others => '0');
    signal q_v1, q_vn : unsigned(9 downto 0) := (others => '0');
    signal q_k1, q_kn : unsigned(7 downto 0) := (others => '0');
    signal q_acc  : unsigned(13 downto 0) := (others => '0');
    signal q_kacc : unsigned(11 downto 0) := (others => '0');
    signal q_d    : signed(11 downto 0) := (others => '0');
    signal q_kd   : signed(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Dress ("dN" is valid with the pixel at t(4 + N))
    ---------------------------------------------------------------------------
    signal d_vx   : unsigned(12 downto 0) := (others => '0');
    signal d1_dxa, d1_dya : unsigned(9 downto 0) := (others => '0');
    signal d1_s   : unsigned(8 downto 0) := (others => '0');
    signal d1_t   : unsigned(7 downto 0) := (others => '0');
    signal d2_sq  : unsigned(15 downto 0) := to_unsigned(57600, 16);    -- (dx / 4)^2, stepped along the line
    signal d2_x8  : unsigned(7 downto 0) := to_unsigned(240, 8);
    signal d_ma, d_macc : unsigned(15 downto 0) := (others => '0');       -- (dy / 4)^2, one bit a clock after the line
    signal d_mb   : unsigned(7 downto 0) := (others => '0');
    signal d_mn   : unsigned(3 downto 0) := (others => '0');
    signal d2_wob : unsigned(5 downto 0) := (others => '0');
    signal d2_e12, d2_e3, d3_e : signed(11 downto 0) := (others => '0');
    signal d3_dx2, d3_dy2 : unsigned(15 downto 0) := (others => '0');
    signal d3_bwt : signed(7 downto 0) := (others => '0');
    signal d4_r   : unsigned(11 downto 0) := (others => '0');
    signal d4_db, d5_db, d6_dark : unsigned(9 downto 0) := (others => '0');
    signal d5_gl  : signed(15 downto 0) := (others => '0');
    signal d5_gh  : signed(14 downto 0) := (others => '0');
    signal d6_gr  : signed(5 downto 0) := (others => '0');
    signal s_doff : signed(11 downto 0) := (others => '0');
    signal s_pl   : unsigned(15 downto 0) := x"7A31";
    signal s_pe   : std_logic := '0';
    signal s_dk, s_wh : std_logic := '0';
    signal s_hg   : signed(2 downto 0) := (others => '0');
    signal s_ll   : unsigned(15 downto 0) := x"C0DE";
    signal s_seed : unsigned(15 downto 0) := x"C0DE";
    signal s_lsh  : unsigned(4 downto 0) := (others => '0');
    signal s_odd  : std_logic := '0';

    ---------------------------------------------------------------------------
    -- Controls
    ---------------------------------------------------------------------------
    signal s_cv   : std_logic := '0';
    signal s_st   : std_logic := '0';
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6, s_h12 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_fcq  : unsigned(11 downto 0) := (others => '0');
    signal s_cu   : unsigned(4 downto 0) := (others => '0');     -- fields of fast exposure left
    signal s_wc   : unsigned(1 downto 0) := (others => '0');     -- fields of wiping left
    signal s_gain : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_kt   : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal s_dev  : signed(9 downto 0) := (others => '0');
    signal s_bw   : signed(7 downto 0) := to_signed(-54, 8);
    signal s_amt  : unsigned(4 downto 0) := (others => '0');
    signal s_ec   : unsigned(10 downto 0) := to_unsigned(1500, 11);
    signal s_thd  : unsigned(4 downto 0) := (others => '0');
    signal s_thl  : unsigned(2 downto 0) := (others => '0');
    signal s_gs   : unsigned(2 downto 0) := (others => '0');
    signal s_pz   : unsigned(1 downto 0) := (others => '0');
    signal s_prom : std_logic := '1';
    signal s_cm   : unsigned(1 downto 0) := (others => '0');
    signal s_jx   : unsigned(11 downto 0) := to_unsigned(160, 12);
    signal u_q    : unsigned(3 downto 0) := (others => '0');
    signal u_r    : unsigned(1 downto 0) := (others => '0');
    signal u_lo   : unsigned(6 downto 0) := to_unsigned(9, 7);
    signal u_fl   : unsigned(3 downto 0) := (others => '0');

    signal s_out : t_video_stream_yuv444_30b;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_vstep_y <= f_vstep_y(s_tid);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 =>
                    s_sd <= '1'; s_hd <= '0'; s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11); s_c16 <= '0';
                    s_nc <= to_unsigned(90, 7); s_ncm1 <= to_unsigned(89, 7); s_hw <= to_unsigned(720, 10);
                when 5 | 6 | 14 =>
                    s_sd <= '0'; s_hd <= '0'; s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11); s_c16 <= '1';
                    s_nc <= to_unsigned(80, 7); s_ncm1 <= to_unsigned(79, 7); s_hw <= to_unsigned(960, 10);
                when others =>
                    s_sd <= '0'; s_hd <= '1'; s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11); s_c16 <= '1';
                    s_nc <= to_unsigned(120, 7); s_ncm1 <= to_unsigned(119, 7); s_hw <= to_unsigned(960, 10);
            end case;
            s_p2   <= '0';
            s_slow <= '0';
            s_rmax <= to_unsigned(72, 7);
            case to_integer(unsigned(s_tid)) is
                when 0 | 8          => s_csy <= "00";                                    -- 480i, 576i
                when 4 | 12         => s_csy <= "01";                                    -- 480p, 576p
                when 1 | 2 | 10     => s_csy <= "01"; s_rmax <= to_unsigned(68, 7);      -- 1080i
                when 5 | 6 | 14     => s_csy <= "10";                                    -- 720p
                when others         => s_csy <= "10"; s_rmax <= to_unsigned(68, 7);      -- 1080p
                                       s_p2 <= '1'; s_slow <= '1';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_fstep <= "0100";   -- 60 fields
                when 1 | 5 | 8 | 12          => s_fstep <= "0101";   -- 50
                when 11                      => s_fstep <= "1010";   -- 25
                when 3 | 9                   => s_fstep <= "1010";   -- 24
                when others                  => s_fstep <= "1000";   -- 30
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid. It starts 3 or 4 clocks after the source's first avid
    -- rise of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (saturating vote), and ends after the timing's
    -- width (or at hsync). The encoders pair Cb / Cr by counting from hsync.
    ---------------------------------------------------------------------------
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

            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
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
    -- Pixel path
    ---------------------------------------------------------------------------
    p_px : process(clk)
        variable v_ls : std_logic;
        variable v_xp, v_yi, v_u1, v_u2, v_bx : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
        variable v_e  : signed(10 downto 0);
        variable v_q  : signed(17 downto 0);
        variable v_r  : signed(11 downto 0);
        variable v_e9 : unsigned(9 downto 0);
        variable v_du, v_dv : signed(10 downto 0);
        variable v_t  : signed(16 downto 0);
        variable v_l  : signed(12 downto 0);
        variable v_k8, v_w, v_nw : unsigned(7 downto 0);
        variable v_m  : signed(19 downto 0);
        variable v_c  : signed(18 downto 0);
        variable v_cc : signed(9 downto 0);
        variable v_a  : signed(11 downto 0);
        variable v_u10 : unsigned(9 downto 0);
        variable v_ru, v_rv : signed(9 downto 0);
        variable v_s  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- t1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 15 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(10 downto 1) & g_avid;

            -- vertical blanking = no active video for 1024 clocks
            s_fld <= '0';
            if s_av(1) = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            -- the virtual line (1080-line units); the virtual pixel is d_vx, which rests at 0 between lines
            v_ls := g_avid and not s_av(1);
            if v_ls = '1' then
                if s_nav(10) = '1' then
                    s_vy <= (others => '0');
                else
                    s_vy <= s_vy + resize(s_vstep_y, 19);
                end if;
            end if;

            -- the Osc source, two stages ahead of t2 (it sits a few pixels right, and the line's first pixels
            -- repeat the pattern's left edge; nothing depends on that):
            -- still diagonal bands and colour ramps, with two movers over them: a bar that never stops and
            -- a block that jumps and waits
            v_xp := d_vx(12 downto 1);
            v_yi := resize(s_vy(18 downto 8), 12);
            v_bx := v_xp - resize(s_fcq(10 downto 0) & '0', 12);
            s_obar <= '0';
            if v_bx(10 downto 7) = "0000" and v_yi >= 96 and v_yi < 416 then
                s_obar <= '1';
            end if;
            s_oblk <= '0';
            if v_xp >= s_jx and v_xp < s_jx + 192 and v_yi >= 640 and v_yi < 896 then
                s_oblk <= '1';
            end if;
            s_ou1 <= v_xp + v_yi;
            s_ou2 <= v_xp - v_yi;

            v_u1 := s_ou1;
            v_u2 := s_ou2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            if v_u2(9) = '1' then v_t4 := not v_u2(8 downto 1); else v_t4 := v_u2(8 downto 1); end if;
            if v_u1(10) = '1' then v_t5 := not v_u1(9 downto 2); else v_t5 := v_u1(9 downto 2); end if;
            s_oy <= to_unsigned(64, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10);
            s_ou <= to_unsigned(256, 10) + resize(v_t4 & '0', 10);
            s_ov <= to_unsigned(256, 10) + resize(v_t5 & '0', 10);
            s_obar2 <= s_obar;
            s_oblk2 <= s_oblk;

            -- t2: the source
            if s_sw(4) = '1' then
                if s_obar2 = '1' then
                    s2_y <= to_unsigned(800, 10);
                    s2_u <= to_unsigned(400, 10);
                    s2_v <= to_unsigned(580, 10);
                elsif s_oblk2 = '1' then
                    s2_y <= to_unsigned(180, 10);
                    s2_u <= to_unsigned(720, 10);
                    s2_v <= to_unsigned(420, 10);
                else
                    s2_y <= s_oy;
                    s2_u <= s_ou;
                    s2_v <= s_ov;
                end if;
            else
                s2_y <= s1_y;
                s2_u <= s1_u;
                s2_v <= s1_v;
            end if;

            -- t3, t4: camera strength, (x - 512) * gain / 32 + 512
            v_e := signed('0' & s2_y) - 512;
            s3_yl <= f_mul(v_e, s_gain(2 downto 0));
            s3_yh <= f_mul(v_e, s_gain(5 downto 3));
            v_e := signed('0' & s2_u) - 512;
            s3_ul <= f_mul(v_e, s_gain(2 downto 0));
            s3_uh <= f_mul(v_e, s_gain(5 downto 3));
            v_e := signed('0' & s2_v) - 512;
            s3_vl <= f_mul(v_e, s_gain(2 downto 0));
            s3_vh <= f_mul(v_e, s_gain(5 downto 3));
            v_q  := resize(s3_yl, 18) + shift_left(resize(s3_yh, 18), 3);
            v_r  := resize(shift_right(v_q, 5), 12) + 512;
            s4_y <= unsigned(v_r(9 downto 0));
            v_q  := resize(s3_ul, 18) + shift_left(resize(s3_uh, 18), 3);
            v_r  := resize(shift_right(v_q, 5), 12) + 512;
            s4_u <= unsigned(v_r(9 downto 0));
            v_q  := resize(s3_vl, 18) + shift_left(resize(s3_vh, 18), 3);
            v_r  := resize(shift_right(v_q, 5), 12) + 512;
            s4_v <= unsigned(v_r(9 downto 0));

            -- t5, t6: the plate's tone = luma above black (x 1.156) + Blue x (U - 512) / 16
            if s4_y > 64 then v_e9 := s4_y - 64; else v_e9 := (others => '0'); end if;
            s5_yb <= resize(v_e9, 11) + resize(v_e9(9 downto 3), 11) + resize(v_e9(9 downto 5), 11);
            v_du  := signed('0' & s4_u) - 512;
            v_dv  := signed('0' & s4_v) - 512;
            s5_tl <= f_mul(v_du, s_kt(2 downto 0));
            s5_th <= f_mul(v_du, s_kt(4 downto 3));
            s5_du <= v_du(9 downto 0);
            s5_dv <= v_dv(9 downto 0);
            v_t  := resize(s5_tl, 17) + shift_left(resize(s5_th, 17), 3);
            v_l  := signed(resize(s5_yb, 13)) + resize(shift_right(v_t, 4), 13);
            s6_l <= f_clamp10(v_l);
            s6_du <= s5_du; s6_dv <= s5_dv;

            -- t7: the plate and the fog arrive from the store
            s7_l  <= s6_l;
            s7_du <= s6_du; s7_dv <= s6_dv;

            -- t8: plate - live; the fog as a weight 0 .. 255 (Sharp Moving turns it over); how much of the
            --     camera's colour is kept (none where the plate shows)
            v_k8 := q_kacc(11 downto 4);
            v_w  := v_k8 + resize(v_k8(7 downto 4), 8);
            if s_sw(2) = '1' then
                v_w := not v_w;
            end if;
            v_nw  := not v_w;
            s8_w  <= v_w;
            s8_d  <= signed(resize(q_acc(13 downto 4), 11)) - signed(resize(s7_l, 11));
            s8_l  <= s7_l;
            s8_du <= s7_du; s8_dv <= s7_dv;
            case s_cm is
                when "10"   => s8_cw <= v_nw;
                when "01"   => s8_cw <= '0' & v_nw(7 downto 1);
                when others => s8_cw <= (others => '0');
            end case;

            -- t9, t10: live + (plate - live) x weight / 256; colour x its weight
            s9_pl <= f_mul(s8_d, s8_w(3 downto 0));
            s9_ph <= f_mul(s8_d, s8_w(7 downto 4));
            s9_l  <= s8_l;
            s9_ul <= f_mul(s8_du, s8_cw(3 downto 0));
            s9_uh <= f_mul(s8_du, s8_cw(7 downto 4));
            s9_vl <= f_mul(s8_dv, s8_cw(3 downto 0));
            s9_vh <= f_mul(s8_dv, s8_cw(7 downto 4));
            v_m   := resize(s9_pl, 20) + shift_left(resize(s9_ph, 20), 4);
            v_l   := signed(resize(s9_l, 13)) + resize(shift_right(v_m, 8), 13);
            s10_v <= f_clamp10(v_l);
            v_c   := resize(s9_ul, 19) + shift_left(resize(s9_uh, 19), 4);
            v_cc  := resize(shift_right(v_c, 8), 10);
            if s_sw(3) = '1' then s10_cu <= -v_cc; else s10_cu <= v_cc; end if;
            v_c   := resize(s9_vl, 19) + shift_left(resize(s9_vh, 19), 4);
            v_cc  := resize(shift_right(v_c, 8), 10);
            if s_sw(3) = '1' then s10_cv <= -v_cc; else s10_cv <= v_cc; end if;

            -- t11: Develop, then the negative
            v_a   := signed(resize(s10_v, 12)) + resize(s_dev, 12);
            v_u10 := f_clamp10(v_a);
            if s_sw(3) = '1' then
                v_u10 := not v_u10;
            end if;
            s11_v  <= v_u10;
            s11_cu <= s10_cu; s11_cv <= s10_cv;

            -- t12: the plate's dress: dust, then the dark edge, corners and grain
            if s_dk = '1' then
                v_u10 := (others => '0');
            elsif s_wh = '1' then
                v_u10 := (others => '1');
            else
                v_u10 := s11_v;
            end if;
            v_a   := signed(resize(v_u10, 12)) + s_doff;
            s12_v <= f_clamp10(v_a);
            s12_cu <= s11_cu; s12_cv <= s11_cv;

            -- t13: luma = 64 + tone x 11 / 16 (white 765); the tint table is read
            s13_y <= to_unsigned(64, 10) + resize(s12_v(9 downto 1), 10) + resize(s12_v(9 downto 3), 10)
                     + resize(s12_v(9 downto 4), 10);
            s13_cu <= s12_cu; s13_cv <= s12_cv;
            -- t14
            s14_r <= s_rq;
            s14_y <= s13_y;
            s14_cu <= s13_cu; s14_cv <= s13_cv;
            -- t15: tint + the camera's colour
            if s_prom = '1' then
                v_ru := signed(resize(unsigned(s14_r(15 downto 8)), 10)) - 128;
                v_rv := signed(resize(unsigned(s14_r(7 downto 0)), 10)) - 128;
            else
                v_ru := (others => '0');
                v_rv := (others => '0');
            end if;
            v_s   := to_signed(512, 13) + shift_left(resize(v_ru, 13), 2) + resize(s14_cu, 13);
            s15_u <= f_clamp10(v_s);
            v_s   := to_signed(512, 13) + shift_left(resize(v_rv, 13), 2) + resize(s14_cv, 13);
            s15_v <= f_clamp10(v_s);
            s15_y <= s14_y;

            -- t16: gate
            if s_av(11) = '1' then
                s_out.y <= std_logic_vector(s15_y);
                s_out.u <= std_logic_vector(s15_v);
                s_out.v <= std_logic_vector(s15_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(11);
            s_out.field_n <= s_sy(15)(2);
            s_out.vsync_n <= s_sy(15)(1);
            s_out.hsync_n <= s_sy(15)(0);
        end if;
    end process;

    data_out <= s_out;

    s_pad <= s_pz & s12_v(9 downto 4);

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            s_rq <= std_logic_vector(to_unsigned(C_PAL(to_integer(s_pad)), 16));
        end if;
    end process;

    q_in  <= s6_l(9 downto 2);
    q_iav <= s_av(2);
    q_oav <= s_av(2);

    ---------------------------------------------------------------------------
    -- Plate store, gather: the sum of each cell along the line, added to the
    -- cell's column sum (read, re-register, add, write: one block RAM); on the
    -- cell row's last line the average goes to r_qf
    ---------------------------------------------------------------------------
    p_qacc : process(clk)
        variable v_sum  : unsigned(11 downto 0);
        variable v_new  : unsigned(12 downto 0);
        variable v_last : boolean;
        variable v_ch1  : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            q_ivd <= q_ivd(4 downto 0) & q_iav;
            if s_c16 = '1' then v_last := (q_xc = 15); else v_last := (q_xc(2 downto 0) = 7); end if;
            case s_csy is
                when "10"   => v_ch1 := to_unsigned(15, 4);
                when "01"   => v_ch1 := to_unsigned(7, 4);
                when others => v_ch1 := to_unsigned(3, 4);
            end case;

            -- a0
            q_dp0 <= '0';
            v_sum := q_hs + resize(q_in, 12);
            if q_iav = '1' then
                if v_last then
                    q_xc  <= (others => '0');
                    q_hs  <= (others => '0');
                    q_dp0 <= '1';
                    q_dc0 <= q_cx;
                    if s_c16 = '1' then q_s0 <= v_sum(11 downto 4); else q_s0 <= v_sum(10 downto 3); end if;
                    if q_cx /= 127 then q_cx <= q_cx + 1; end if;
                else
                    q_xc <= q_xc + 1;
                    q_hs <= v_sum;
                end if;
            elsif q_ivd(5) = '0' then
                q_xc <= (others => '0');
                q_hs <= (others => '0');
                q_cx <= (others => '0');
            end if;
            -- a1
            q_ar  <= q_aq;
            q_s1  <= q_s0;
            q_dp1 <= q_dp0;
            q_dc1 <= q_dc0;
            -- a2
            if q_ly = 0 then
                v_new := resize(q_s1, 13);
            else
                v_new := unsigned(q_ar(12 downto 0)) + resize(q_s1, 13);
            end if;
            q_awd <= v_new;
            q_awe <= q_dp1;
            q_awa <= q_dc1;
            q_fwe <= '0';
            if q_ly = v_ch1 and q_rows /= s_rmax then
                q_fwe <= q_dp1;
            end if;
            case s_csy is
                when "10"   => q_fwd <= v_new(11 downto 4);
                when "01"   => q_fwd <= v_new(10 downto 3);
                when others => q_fwd <= v_new(9 downto 2);
            end case;

            -- the end of a line (6 clocks after it, so the last cell is through)
            q_rdone <= '0';
            if q_ivd(5) = '1' and q_ivd(4) = '0' then
                if q_ly = v_ch1 then
                    q_ly    <= (others => '0');
                    q_rdone <= '1';
                else
                    q_ly <= q_ly + 1;
                end if;
            end if;
            if s_fld = '1' then
                q_ly <= (others => '0');
            end if;
        end if;
    end process;

    p_rqa : process(clk)
    begin
        if rising_edge(clk) then
            if q_awe = '1' then
                r_qa(to_integer(q_awa)) <= "000" & std_logic_vector(q_awd);
            end if;
            q_aq <= r_qa(to_integer(q_cx));
        end if;
    end process;

    p_rqf : process(clk)
    begin
        if rising_edge(clk) then
            if q_fwe = '1' then
                r_qf(to_integer(q_fwa)) <= std_logic_vector(q_fwd);
            end if;
            q_fq <= r_qf(to_integer(q_fra));
        end if;
    end process;

    q_fwa <= q_rows(0) & q_awa;
    q_fra <= u_row(0) & u_k;

    -- one read port for the pass and the display
    s_ra <= u_ra when u_v(0) = '1' else q_ra;

    p_rpl : process(clk)
    begin
        if rising_edge(clk) then
            if u_we = '1' then
                r_pl(to_integer(u_wa)) <= std_logic_vector(u_wd);
            end if;
            s_pq <= r_pl(to_integer(s_ra));
        end if;
    end process;

    p_rky : process(clk)
    begin
        if rising_edge(clk) then
            if u_kwe = '1' then
                r_ky(to_integer(u_wa(12 downto 1))) <= std_logic_vector(u_kwd);
            end if;
            s_kq <= r_ky(to_integer(s_ra(12 downto 1)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Plate store, the pass. A finished cell row is exposed onto the plate 24
    -- cells at a time, starting 8 clocks after a line's end, and only once the
    -- display has read that row for the last time this field (its row counter
    -- is two past it): a row changed while the display still blends from it
    -- shows as a comb of lines wherever the plate or the fog is moving. So a
    -- whole field is drawn from the store as vertical blanking left it. The
    -- rows still waiting at the field's end run in vertical blanking, and only
    -- then does the next field start for the store (s_fld2). One cell a clock:
    --   u0  address                      u1  block RAM
    --   u2  plate, fog, new average      u3  difference
    --   u4  x mantissa; fog target       u5  shift
    --   u6  + random remainder           u7  new plate, new fog
    ---------------------------------------------------------------------------
    p_upd : process(clk)
        variable v_d, v_nd : signed(8 downto 0);
        variable v_pa, v_pb, v_pc : signed(14 downto 0);
        variable v_t   : unsigned(7 downto 0);
        variable v_kt, v_kn : unsigned(3 downto 0);
        variable v_rnd : unsigned(15 downto 0);
        variable v_s   : signed(23 downto 0);
        variable v_n   : signed(9 downto 0);
        variable v_k5  : unsigned(4 downto 0);
        variable v_pend, v_ok, v_idle : boolean;
    begin
        if rising_edge(clk) then
            -- clocks since the line's end
            if s_av(2) = '1' then
                u_le <= (others => '0');
            elsif u_le /= 15 then
                u_le <= u_le + 1;
            end if;

            -- u0: the cells go out
            v_pend := (u_row /= q_rows);
            v_ok   := u_vb = '1' or resize(q_pr, 8) >= resize(u_row, 8) + 2;
            v_idle := u_v = "0000000" and u_we = '0';
            u_v  <= u_run & u_v(0 to 5);
            u_ra <= u_base + resize(u_k, 13);
            if u_run = '1' then
                u_k <= u_k + 1;
                if u_k = s_ncm1 then
                    u_run  <= '0';
                    u_k    <= (others => '0');
                    u_row  <= u_row + 1;
                    u_base <= u_base + resize(s_nc, 13);
                elsif u_cc = 0 then
                    u_run <= '0';
                else
                    u_cc <= u_cc - 1;
                end if;
            elsif v_pend then
                if u_k /= 0 then
                    -- a pass under way: its next cells
                    if u_vb = '1' then
                        u_run <= '1';
                        u_cc  <= to_unsigned(127, 7);
                    elsif u_le = 8 then
                        u_run <= '1';
                        u_cc  <= to_unsigned(23, 7);
                    end if;
                elsif v_ok and v_idle then
                    -- the next row's pass
                    if u_vb = '1' then
                        u_run <= '1';
                        u_cc  <= to_unsigned(127, 7);
                        u_wp  <= u_base;
                    elsif u_le = 8 then
                        u_run <= '1';
                        u_cc  <= to_unsigned(23, 7);
                        u_wp  <= u_base;
                    end if;
                end if;
            end if;

            -- a finished cell row is counted; vertical blanking finishes the field's rows, then the next
            -- field starts for the store
            if q_rdone = '1' and q_rows /= s_rmax then
                q_rows <= q_rows + 1;
            end if;
            s_fld2 <= '0';
            if s_fld = '1' then
                u_vb <= '1';
            elsif u_vb = '1' and not v_pend and u_run = '0' and v_idle then
                u_vb    <= '0';
                s_fld2  <= '1';
                s_nrows <= q_rows;
                q_rows  <= (others => '0');
                u_row   <= (others => '0');
                u_base  <= (others => '0');
            end if;

            -- u1: the new average out of r_qf
            u1_c <= unsigned(q_fq);
            -- u2: block RAM data into fabric
            u2_m  <= unsigned(s_pq);
            u2_ky <= unsigned(s_kq);
            u2_c  <= u1_c;
            -- u3: new - plate, both ways round
            v_d  := signed('0' & u2_c) - signed('0' & u2_m);
            v_nd := signed('0' & u2_m) - signed('0' & u2_c);
            u3_d  <= v_d;
            u3_nd <= v_nd;
            if v_d(8) = '1' then
                u3_ad <= unsigned(v_nd(7 downto 0));
                u3_gt <= '0';
            else
                u3_ad <= unsigned(v_d(7 downto 0));
                u3_gt <= '1';
            end if;
            u3_m <= u2_m; u3_c <= u2_c; u3_ky <= u2_ky;
            -- u4: difference x 32 / 27 / 23 / 19 (quarter octaves), three gated operands
            v_pa := shift_left(resize(u3_d, 15), 5);
            v_pb := (others => '0');
            v_pc := (others => '0');
            case u_r is
                when "01"   => v_pb := shift_left(resize(u3_nd, 15), 2); v_pc := resize(u3_nd, 15);
                when "10"   => v_pb := shift_left(resize(u3_nd, 15), 3); v_pc := resize(u3_nd, 15);
                when "11"   => v_pa := shift_left(resize(u3_d, 15), 4);
                               v_pb := shift_left(resize(u3_d, 15), 1);  v_pc := resize(u3_d, 15);
                when others => null;
            end case;
            u4_p <= v_pa + v_pb + v_pc;
            --     the fog this cell asks for: 0 under the threshold, then 1 + half the excess
            if u3_ad < resize(u_lo, 8) then
                v_kt := (others => '0');
            else
                v_t := u3_ad - resize(u_lo, 8);
                if v_t(7 downto 1) > 13 then
                    v_kt := (others => '1');
                else
                    v_kt := v_t(4 downto 1) + 1;
                end if;
            end if;
            if v_kt < u_fl then
                v_kt := u_fl;
            end if;
            u4_kt <= v_kt;
            u4_m <= u3_m; u4_c <= u3_c; u4_ky <= u3_ky; u4_gt <= u3_gt;
            -- u5: x 2^(9 - q)
            case to_integer(u_q) is
                when 0      => u5_sh <= shift_left(resize(u4_p, 24), 9);
                when 1      => u5_sh <= shift_left(resize(u4_p, 24), 8);
                when 2      => u5_sh <= shift_left(resize(u4_p, 24), 7);
                when 3      => u5_sh <= shift_left(resize(u4_p, 24), 6);
                when 4      => u5_sh <= shift_left(resize(u4_p, 24), 5);
                when 5      => u5_sh <= shift_left(resize(u4_p, 24), 4);
                when 6      => u5_sh <= shift_left(resize(u4_p, 24), 3);
                when 7      => u5_sh <= shift_left(resize(u4_p, 24), 2);
                when 8      => u5_sh <= shift_left(resize(u4_p, 24), 1);
                when others => u5_sh <= resize(u4_p, 24);
            end case;
            u5_m <= u4_m; u5_c <= u4_c; u5_ky <= u4_ky; u5_gt <= u4_gt; u5_kt <= u4_kt;
            -- u6: + a random 16 bits, / 65536 (the remainder rounded at random)
            v_rnd := u_lf(0) & u_lf(5) & u_lf(10) & u_lf(15) & u_lf(3) & u_lf(8) & u_lf(13) & u_lf(2)
                     & u_lf(7) & u_lf(12) & u_lf(1) & u_lf(6) & u_lf(11) & u_lf(4) & u_lf(9) & u_lf(14);
            v_s   := u5_sh + signed(resize(v_rnd, 24));
            u6_dl <= v_s(23 downto 16);
            if u_v(5) = '1' then
                u_lf <= f_lfsr(u_lf);
            end if;
            u6_m <= u5_m; u6_c <= u5_c; u6_ky <= u5_ky; u6_gt <= u5_gt; u6_kt <= u5_kt;
            -- u7: the new plate; the fog for a pair of cells (the larger asking), up 4 or down 1 a field
            v_n := signed(resize(u6_m, 10)) + resize(u6_dl, 10);
            if s_wc /= 0 then
                u_wd <= (others => '0');
            elsif s_sw(1) = '1' and u6_gt = '1' then
                u_wd <= u6_c;
            elsif v_n < 0 then
                u_wd <= (others => '0');
            elsif v_n > 255 then
                u_wd <= (others => '1');
            else
                u_wd <= unsigned(v_n(7 downto 0));
            end if;
            v_kt := u6_kt;
            if u_kte > v_kt then
                v_kt := u_kte;
            end if;
            v_k5 := resize(u6_ky, 5) + 4;
            if v_kt > u6_ky then
                if v_k5 < resize(v_kt, 5) then
                    v_kn := v_k5(3 downto 0);
                else
                    v_kn := v_kt;
                end if;
            elsif v_kt < u6_ky then
                v_kn := u6_ky - 1;
            else
                v_kn := u6_ky;
            end if;
            if s_wc /= 0 then
                v_kn := (others => '1');
            end if;
            u_kwd <= v_kn;
            u_we  <= u_v(6);
            u_kwe <= u_v(6) and u_wp(0);
            u_wa  <= u_wp;
            if u_v(6) = '1' then
                u_wp <= u_wp + 1;
                if u_wp(0) = '0' then
                    u_kte <= u6_kt;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Plate store, read back: for every cell column of the line, the rows
    -- above and below blended by the line's place between them; along the line
    -- a straight ramp from one column's value to the next. Rows past the last
    -- finished row repeat it.
    ---------------------------------------------------------------------------
    p_qrd : process(clk)
        variable v_bnd, v_go, v_blk, v_cross : boolean;
        variable v_fy   : unsigned(3 downto 0);
        variable v_r    : signed(11 downto 0);
        variable v_res  : unsigned(9 downto 0);
        variable v_kr   : signed(9 downto 0);
        variable v_kres : unsigned(7 downto 0);
        variable v_dd   : signed(10 downto 0);
        variable v_kd   : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            q_oavd <= q_oav;
            v_go  := false;
            v_blk := (u_le < 9) or u_run = '1' or u_v(0) = '1' or u_v(1) = '1' or u_vb = '1';

            -- line number + half a cell -> the row above and the blend
            case s_csy is
                when "10"   => v_cross := (q_p = 15);            v_fy := q_p;
                when "01"   => v_cross := (q_p(2 downto 0) = 7); v_fy := q_p(2 downto 0) & '0';
                when others => v_cross := (q_p(1 downto 0) = 3); v_fy := q_p(1 downto 0) & "00";
            end case;
            if q_pr = 0 or q_pr >= s_nrows then
                q_fy <= (others => '0');
            else
                q_fy <= v_fy;
            end if;
            if s_fld2 = '1' then
                case s_csy is
                    when "10"   => q_p <= to_unsigned(8, 4);
                    when "01"   => q_p <= to_unsigned(4, 4);
                    when others => q_p <= to_unsigned(2, 4);
                end case;
                q_pr  <= (others => '0');
                q_b0  <= (others => '0');
                q_b1  <= (others => '0');
                q_pre <= "11";
            elsif q_oavd = '1' and q_oav = '0' then
                q_p   <= q_p + 1;
                q_pre <= "11";
                if v_cross then
                    if q_pr < s_nrows then
                        q_b0 <= q_b1;
                    end if;
                    if resize(q_pr, 8) + 1 < resize(s_nrows, 8) then
                        q_b1 <= q_b1 + resize(s_nc, 13);
                    end if;
                    if q_pr /= 127 then
                        q_pr <= q_pr + 1;
                    end if;
                end if;
            end if;

            -- before the line (and after the pass's cells have gone out): columns 0 and 1
            if q_pre = "11" and q_fs = 0 and not v_blk then
                q_pre <= "10"; q_fk <= to_unsigned(0, 7); v_go := true;
            elsif q_pre = "10" and q_fs = 0 then
                q_pre <= "01"; q_fk <= to_unsigned(1, 7); v_go := true;
            end if;

            -- along the line
            if s_c16 = '1' then v_bnd := (q_xq = 0); else v_bnd := (q_xq(2 downto 0) = 0); end if;
            v_dd := signed(resize(q_vn, 11)) - signed(resize(q_v1, 11));
            v_kd := signed(resize(q_kn, 9)) - signed(resize(q_k1, 9));
            if q_oav = '1' then
                q_xq <= q_xq + 1;
                if v_bnd then
                    q_acc  <= q_v1 & "0000";
                    q_kacc <= q_k1 & "0000";
                    if s_c16 = '1' then
                        q_d  <= resize(v_dd, 12);
                        q_kd <= resize(v_kd, 10);
                    else
                        q_d  <= shift_left(resize(v_dd, 12), 1);
                        q_kd <= shift_left(resize(v_kd, 10), 1);
                    end if;
                    q_v1 <= q_vn;
                    q_k1 <= q_kn;
                    if q_fk /= s_ncm1 then
                        q_fk <= q_fk + 1;
                    end if;
                    v_go := true;
                else
                    q_acc  <= unsigned(signed(q_acc) + resize(q_d, 14));
                    q_kacc <= unsigned(signed(q_kacc) + resize(q_kd, 12));
                end if;
            else
                if s_c16 = '1' then q_xq <= to_unsigned(8, 4); else q_xq <= to_unsigned(4, 4); end if;
                if q_pre = "00" or q_pre = "01" then
                    q_acc  <= q_v1 & "0000";
                    q_kacc <= q_k1 & "0000";
                end if;
                q_d  <= (others => '0');
                q_kd <= (others => '0');
            end if;

            -- one column: two reads, the blend (seven clocks)
            v_r    := signed(resize(q_a & "00", 12)) + resize(shift_right(q_m, 2), 12);
            v_res  := unsigned(v_r(9 downto 0));
            v_kr   := signed(resize(q_ka & "0000", 10)) + resize(q_km, 10);
            v_kres := unsigned(v_kr(7 downto 0));
            case to_integer(q_fs) is
                when 1 => q_ra <= q_b0 + resize(q_fk, 13);   q_fs <= to_unsigned(2, 3);
                when 2 => q_ra <= q_b1 + resize(q_fk, 13);   q_fs <= to_unsigned(3, 3);
                when 3 => q_a  <= unsigned(s_pq); q_ka <= unsigned(s_kq); q_fs <= to_unsigned(4, 3);
                when 4 => q_bb <= unsigned(s_pq); q_kb <= unsigned(s_kq); q_fs <= to_unsigned(5, 3);
                when 5 =>
                    q_df  <= signed(resize(q_bb, 9)) - signed(resize(q_a, 9));
                    q_kdf <= signed(resize(q_kb, 5)) - signed(resize(q_ka, 5));
                    q_fs  <= to_unsigned(6, 3);
                when 6 =>
                    q_m  <= f_mul(q_df, q_fy);
                    q_km <= f_mul(q_kdf, q_fy);
                    q_fs <= to_unsigned(7, 3);
                when 7 =>
                    if q_pre = "10" then
                        q_v1 <= v_res;
                        q_k1 <= v_kres;
                    else
                        q_vn <= v_res;
                        q_kn <= v_kres;
                    end if;
                    if q_pre = "01" then q_pre <= "00"; end if;
                    q_fs <= (others => '0');
                when others => null;
            end case;
            if v_go then
                q_fs <= to_unsigned(1, 3);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Dress. Dark corners: ((dx / 4)^2 + (dy / 4)^2 - 128^2) x Plate. Edge:
    -- the distance to the nearest side (and to a corner cut), against a width
    -- that wanders along the edge. Dust and grain from a shift register loaded
    -- from the line's seed, the same every field until the plate is wiped.
    ---------------------------------------------------------------------------
    p_dress : process(clk)
        variable v_x   : unsigned(11 downto 0);
        variable v_y   : unsigned(10 downto 0);
        variable v_sx  : signed(12 downto 0);
        variable v_sy  : signed(11 downto 0);
        variable v_ax  : unsigned(12 downto 0);
        variable v_ay  : unsigned(11 downto 0);
        variable v_d8  : unsigned(7 downto 0);
        variable v_t1  : unsigned(7 downto 0);
        variable v_t2  : unsigned(6 downto 0);
        variable v_e1, v_e2 : signed(11 downto 0);
        variable v_rr  : signed(17 downto 0);
        variable v_b   : signed(12 downto 0);
        variable v_g   : signed(18 downto 0);
        variable v_dk  : unsigned(11 downto 0);
        variable v_bk, v_wk : unsigned(11 downto 0);
        variable v_h1, v_h2 : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            -- the virtual pixel (half units) of the pixel at t4
            if g_avid = '1' then
                d_vx <= d_vx + resize(s_vstep_x, 13);
            else
                d_vx <= (others => '0');
            end if;

            -- d1: distances from the centre
            v_x  := d_vx(12 downto 1);
            v_y  := s_vy(18 downto 8);
            v_sx := signed(resize(v_x, 13)) - signed(resize(s_hw, 13));
            v_sy := signed(resize(v_y, 12)) - 540;
            v_ax := unsigned(abs(v_sx));
            v_ay := unsigned(abs(v_sy));
            d1_dxa <= v_ax(9 downto 0);
            d1_dya <= v_ay(9 downto 0);
            d1_s   <= v_x(8 downto 0) + v_y(8 downto 0);
            d1_t   <= v_x(7 downto 0) - v_y(7 downto 0);

            -- d2: (dx / 4)^2. dx / 4 moves by one at most from pixel to pixel, so the square is stepped:
            --     (x + 1)^2 = x^2 + 2 x + 1, (x - 1)^2 = x^2 - 2 x + 1; between lines it rests at the
            --     left edge's value. The edge's wander; the distance to the nearest side
            v_d8 := d1_dxa(9 downto 2);
            if s_av(1) = '0' then
                d2_x8 <= s_hw(9 downto 2);
                if s_sd = '1' then
                    d2_sq <= to_unsigned(32400, 16);
                else
                    d2_sq <= to_unsigned(57600, 16);
                end if;
            else
                if v_d8 > d2_x8 then
                    d2_sq <= d2_sq + resize(d2_x8 & '0', 16) + 1;
                elsif v_d8 < d2_x8 then
                    d2_sq <= d2_sq - resize(d2_x8 & '0', 16) + 1;
                end if;
                d2_x8 <= v_d8;
            end if;
            --     (dy / 4)^2 for the next line: eight add-and-shift steps after this line's end
            if s_av(2) = '1' and s_av(1) = '0' then
                d_ma   <= resize(d1_dya(9 downto 2), 16);
                d_mb   <= d1_dya(9 downto 2);
                d_macc <= (others => '0');
                d_mn   <= to_unsigned(8, 4);
            elsif d_mn /= 0 then
                if d_mb(0) = '1' then
                    d_macc <= d_macc + d_ma;
                end if;
                d_ma <= d_ma(14 downto 0) & '0';
                d_mb <= '0' & d_mb(7 downto 1);
                d_mn <= d_mn - 1;
            end if;
            if d1_s(8) = '1' then v_t1 := not d1_s(7 downto 0); else v_t1 := d1_s(7 downto 0); end if;
            if d1_t(7) = '1' then v_t2 := not d1_t(6 downto 0); else v_t2 := d1_t(6 downto 0); end if;
            d2_wob <= resize(v_t1(7 downto 3), 6) + resize(v_t2(6 downto 3), 6) + resize(s_pl(9 downto 7), 6);
            v_e1 := signed(resize(s_hw, 12)) - signed(resize(d1_dxa, 12));
            v_e2 := to_signed(540, 12) - signed(resize(d1_dya, 12));
            if v_e1 < v_e2 then d2_e12 <= v_e1; else d2_e12 <= v_e2; end if;
            d2_e3 <= signed(resize(s_ec, 12)) - signed(resize(d1_dxa, 12)) - signed(resize(d1_dya, 12));

            -- d3
            d3_dx2 <= d2_sq;
            if d_mn = 0 then
                d3_dy2 <= d_macc;
            end if;
            if d2_e12 < d2_e3 then d3_e <= d2_e12; else d3_e <= d2_e3; end if;
            d3_bwt <= signed(resize(d2_wob, 8)) + s_bw;

            -- d4: radius^2 past the clear middle; the edge's darkness (32 a virtual pixel)
            v_rr := signed(resize(d3_dx2, 18)) + signed(resize(d3_dy2, 18)) - 16384;
            if v_rr < 0 then
                d4_r <= (others => '0');
            else
                d4_r <= unsigned(v_rr(15 downto 4));
            end if;
            v_b := resize(d3_bwt, 13) - resize(d3_e, 13);
            if v_b <= 0 then
                d4_db <= (others => '0');
            elsif v_b > 31 then
                d4_db <= (others => '1');
            else
                d4_db <= unsigned(v_b(4 downto 0)) & "00000";
            end if;

            -- d5, d6: corners x Plate; + edge; grain x Plate
            d5_gl <= f_mul(signed('0' & d4_r), s_amt(2 downto 0));
            d5_gh <= f_mul(signed('0' & d4_r), s_amt(4 downto 3));
            d5_db <= d4_db;
            v_g  := resize(d5_gl, 19) + shift_left(resize(d5_gh, 19), 3);
            v_dk := unsigned(resize(shift_right(v_g, 7), 12)) + resize(d5_db, 12);
            if v_dk > 1023 then
                d6_dark <= (others => '1');
            else
                d6_dark <= v_dk(9 downto 0);
            end if;
            d6_gr <= f_mul(s_hg, s_gs);

            -- d7 (beside t11)
            s_doff <= resize(d6_gr, 12) - signed(resize(d6_dark, 12));

            -- dust: the shift register starts from the line's seed and steps every pixel (every second at 1080)
            if s_av(5) = '1' and s_av(6) = '0' then
                s_pl <= s_ll;
                s_pe <= '0';
            elsif s_av(5) = '1' then
                s_pe <= not s_pe;
                if s_hd = '0' or s_pe = '1' then
                    s_pl <= f_lfsr(s_pl);
                end if;
            end if;
            --     the test value is (register xor constant) + the register rotated: bits picked straight from
            --     the register pass the test again three pixels on a quarter of the time (dashed runs of dust)
            v_h1 := (s_pl xor x"A5C3") + (s_pl(10 downto 0) & s_pl(15 downto 11));
            v_h2 := (s_pl xor x"3C69") + (s_pl(6 downto 0) & s_pl(15 downto 7));
            v_bk := v_h1(15 downto 4);
            v_wk := v_h2(15 downto 4);
            s_hg <= signed(v_h1(3 downto 1));
            s_dk <= '0';
            s_wh <= '0';
            if v_bk < resize(s_thd, 12) then s_dk <= '1'; end if;
            if v_wk < resize(s_thl, 12) then s_wh <= '1'; end if;

            -- the next line's seed: sixteen steps on (at 1080p the same for both lines of a pair)
            if s_fld = '1' then
                s_ll  <= s_seed;
                s_odd <= '0';
                s_lsh <= to_unsigned(16, 5);
            elsif s_av(6) = '1' and s_av(5) = '0' then
                s_odd <= not s_odd;
                if s_p2 = '0' or s_odd = '1' then
                    s_lsh <= to_unsigned(16, 5);
                end if;
            elsif s_lsh /= 0 then
                s_ll  <= s_ll(14 downto 0) & (s_ll(15) xor s_ll(14) xor s_ll(12) xor s_ll(3));
                s_lsh <= s_lsh - 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Controls, every field. All knobs hold inside +-3 counts (they follow
    -- freely for the first 15 fields). The plate is wiped at the first field
    -- and at every flip of Fresh Plate. For 16 fields after the first field, a
    -- move of Blue or Camera or a flip of Source the exposure is the shortest,
    -- so the plate catches the changed picture up.
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_sw  : std_logic_vector(4 downto 0);
        variable v_cu, v_wp : boolean;
        variable v_i16 : unsigned(15 downto 0);
        variable v_i   : unsigned(5 downto 0);
        variable v_z5  : unsigned(12 downto 0);
        variable v_dv  : signed(10 downto 0);
        variable v_n   : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                v_cu := false;
                v_wp := false;
                v_k := unsigned(registers_in(0));
                if s_nf /= 15 or f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(1));
                if s_nf /= 15 or f_move(v_k, s_h2) then s_h2 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_nf /= 15 then
                    s_h3 <= v_k;
                elsif f_move(v_k, s_h3) then
                    s_h3 <= v_k;
                    v_cu := true;
                end if;
                v_k := unsigned(registers_in(3));
                if s_nf /= 15 or f_move(v_k, s_h4) then s_h4 <= v_k; end if;
                v_k := unsigned(registers_in(4));
                if s_nf /= 15 or f_move(v_k, s_h5) then s_h5 <= v_k; end if;
                v_k := unsigned(registers_in(5));
                if s_nf /= 15 then
                    s_h6 <= v_k;
                elsif f_move(v_k, s_h6) then
                    s_h6 <= v_k;
                    v_cu := true;
                end if;
                v_k := unsigned(registers_in(7));
                if s_nf /= 15 or f_move(v_k, s_h12) then s_h12 <= v_k; end if;
                if s_nf /= 15 then s_nf <= s_nf + 1; end if;

                v_sw := registers_in(6)(4 downto 0);
                if s_cv = '0' then
                    v_wp := true;
                    v_cu := true;
                else
                    if v_sw(0) /= s_sw(0) then v_wp := true; end if;
                    if v_sw(4) /= s_sw(4) then v_cu := true; end if;
                end if;
                s_sw  <= v_sw;
                s_cv  <= '1';
                s_fcq <= s_fcq + resize(s_fstep, 12);
                if v_cu then
                    s_cu <= to_unsigned(16, 5);
                elsif s_cu /= 0 then
                    s_cu <= s_cu - 1;
                end if;
                if v_wp then
                    s_wc   <= "10";
                    s_seed <= s_seed(11 downto 0) & (s_seed(15 downto 12) xor s_seed(13 downto 10) xor s_seed(12 downto 9) xor s_seed(10 downto 7));
                elsif s_wc /= 0 then
                    s_wc <= s_wc - 1;
                end if;
                s_st <= '1';
            elsif s_st = '1' then
                s_st <= '0';
                -- Exposure: 40 quarter-octave steps (one octave shorter at 30 pictures a second)
                v_i16 := resize(s_h12 & "00000", 16) + resize(s_h12 & "000", 16);
                v_i   := v_i16(15 downto 10);
                if s_slow = '1' then
                    if v_i < 4 then v_i := (others => '0'); else v_i := v_i - 4; end if;
                end if;
                if s_cu /= 0 then
                    v_i := (others => '0');
                end if;
                u_q <= v_i(5 downto 2);
                u_r <= v_i(1 downto 0);
                -- Fog: bottom half = the threshold 66 .. 3; top half = fog everywhere 0 .. 15
                if s_h1(9) = '0' then
                    u_lo <= to_unsigned(3, 7) + resize(not s_h1(8 downto 3), 7);
                    u_fl <= (others => '0');
                else
                    u_lo <= to_unsigned(3, 7);
                    u_fl <= s_h1(8 downto 5);
                end if;
                s_kt   <= s_h3(9 downto 5);
                s_gain <= resize(s_h6(9 downto 5), 6) + resize(s_h6(9 downto 9), 6);
                v_dv   := signed('0' & s_h4) - 512;
                s_dev  <= v_dv(10 downto 1);
                -- Plate
                s_bw  <= signed(resize(s_h2(9 downto 4), 8)) - 54;
                s_amt <= s_h2(9 downto 5);
                s_ec  <= resize(s_hw, 11) + 540 - resize(s_h2(9 downto 2), 11);
                s_thd <= s_h2(9 downto 5);
                s_thl <= s_h2(9 downto 7);
                s_gs  <= s_h2(9 downto 7);
                -- Tint: six steps
                v_z5 := resize(s_h5 & "00", 13) + resize(s_h5 & '0', 13);
                case to_integer(v_z5(12 downto 10)) is
                    when 0      => s_pz <= "00"; s_prom <= '1'; s_cm <= "00";    -- silver
                    when 1      => s_pz <= "01"; s_prom <= '1'; s_cm <= "00";    -- sepia
                    when 2      => s_pz <= "10"; s_prom <= '1'; s_cm <= "00";    -- selenium
                    when 3      => s_pz <= "11"; s_prom <= '1'; s_cm <= "00";    -- cyanotype
                    when 4      => s_pz <= "01"; s_prom <= '1'; s_cm <= "01";    -- sepia + half the camera's colour
                    when others => s_pz <= "00"; s_prom <= '0'; s_cm <= "10";    -- the camera's colour
                end case;
                -- the Osc block's place: one of four, a new one every 1024 counts of the field clock
                v_n  := s_fcq(11 downto 10);
                s_jx <= to_unsigned(160, 12) + resize(v_n & "00000000", 12) + resize(v_n & "000000", 12);
            end if;
        end if;
    end process;

end architecture tintype;
