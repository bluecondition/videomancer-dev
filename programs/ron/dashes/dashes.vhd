-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Dashes
-- Author:              czartroniks
--
-- The picture as rounded strokes. The screen is ruled into bands; each band
-- is cut into strokes, and a stroke runs for as long as the picture keeps
-- its colour. A bare wall is a few long bars, a face a crowd of short ones.
--
-- Engine:
--   bands    a band is N lines (Band, 10 .. 39 lines of a 1080-line screen).
--            Its first line is unlit and is the line that is measured
--   steps    along that line the picture is averaged in steps (8 pixels at
--            1080p, 5 at 720p, 4 at SD), camera strength applied
--   strokes  one step at a time: the step joins the stroke while its
--            distance from the stroke's running mean (|dY| + (|dU| + |dV|) / 2)
--            stays under Run, else it starts a new one. Last field's breaks
--            are kept (one bit a step, per band) and move the threshold a
--            quarter either way, so stroke ends hold still on a noisy picture
--   tables   per step: its stroke's number, its place from the stroke's
--            start and (written back when the stroke closes) from its end;
--            per stroke: mean colour, length class, tone class; per step
--            again: the running mean there (Tone = Follow)
--   draw     on the band's other lines every pixel looks its step up. In
--            half-pixel units of a 1080-line screen: dl, dr = distances to
--            the stroke's ends (less the gap), r = corner radius, t = how far
--            the line is into the rounded part, dx = max(r - dl, r - dr, 0);
--            lit when dx^2 + t^2 + 2 c dx t <= r^2 (c = 0 round, 1 pointed).
--            Long strokes are also cut every 512 units by gaps that travel
--            (Speed), opposite ways on alternate bands
--   colour   stroke colour x a shade down the band (flat or tube), then the
--            picture's own colour or two inks blended by brightness, on a
--            ground; [1 2 1] on Y, U and V, blanked outside a generated avid
--            (parity-locked start)
--
-- Latency: 24 clocks in every mode. processing_delay_clks = 24.
--
-- Register map:
--   registers_in(0)    K1 Band     band height
--   registers_in(1)    K2 Gap      space between strokes and between bands
--   registers_in(2)    K3 Ends     square .. round .. pointed
--   registers_in(3)    K4 Speed    how fast the cuts in long strokes travel
--   registers_in(4)    K5 Palette  natural / paper / vivid / chalk / ink / blueprint / amber / neon
--   registers_in(5)    K6 Video    camera strength
--   registers_in(6)(0) S7  Stroke  Filled / Outline
--   registers_in(6)(1) S8  Shade   Flat / Tube
--   registers_in(6)(2) S9  Tone    Flat / Follow
--   registers_in(6)(3) S10 Weight  Even / By Tone
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Run     how much the colour may change before a stroke ends
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture dashes of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 24;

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

    -- x squared as a lookup (a multiplier of x by x gives adders with both inputs on one net, which
    -- the stock router cannot route)
    function f_sqt(x : unsigned) return unsigned is
        variable v : unsigned(2 * x'length - 1 downto 0) := (others => '0');
    begin
        for i in 0 to 2 ** x'length - 1 loop
            if to_integer(x) = i then
                v := to_unsigned(i * i, 2 * x'length);
            end if;
        end loop;
        return v;
    end function;

    -- a step's place in its stroke, from either end: 0, 1, 2, 3 = further
    function f_fs(n : unsigned(5 downto 0)) return std_logic_vector is
    begin
        if n(5 downto 2) /= "0000" then
            return "11";
        else
            return std_logic_vector(n(1 downto 0));
        end if;
    end function;

    ---------------------------------------------------------------------------
    -- Tables
    --   C_INV  256 / n
    --   C_PAL  the palettes
    ---------------------------------------------------------------------------
    type t_inv is array (0 to 63) of natural range 0 to 511;   -- 256 / n
    constant C_INV : t_inv := (
        511, 256, 128, 85, 64, 51, 43, 37, 32, 28, 26, 23, 21, 20, 18, 17,
        16, 15, 14, 13, 13, 12, 12, 11, 11, 10, 10, 9, 9, 9, 9, 8,
        8, 8, 8, 7, 7, 7, 7, 7, 6, 6, 6, 6, 6, 6, 6, 5,
        5, 5, 5, 5, 5, 5, 5, 5, 5, 4, 4, 4, 4, 4, 4, 4);
    -- picture (1) / inks (0), vivid, ground Y U V, ink at black Y U V, ink at white Y U V (BT.601)
    type t_pal is array (0 to 7, 0 to 10) of natural range 0 to 1023;
    constant C_PAL : t_pal := (
        (1, 0, 96, 516, 511, 64, 512, 512, 828, 512, 512),    -- Natural
        (1, 0, 760, 490, 520, 64, 512, 512, 828, 512, 512),    -- Paper
        (1, 1, 83, 516, 511, 64, 512, 512, 828, 512, 512),    -- Vivid
        (0, 0, 128, 511, 491, 163, 511, 504, 800, 484, 517),    -- Chalk
        (0, 0, 760, 470, 531, 113, 534, 508, 755, 467, 532),    -- Ink
        (0, 0, 192, 670, 444, 290, 715, 411, 800, 529, 494),    -- Blueprint
        (0, 0, 80, 503, 520, 178, 446, 607, 726, 231, 668),    -- Amber
        (0, 0, 100, 582, 530, 432, 578, 882, 800, 184, 586));    -- Neon

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16 is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_r32 is array (0 to 255) of std_logic_vector(31 downto 0);
    type t_rhd is array (0 to 2047) of std_logic_vector(15 downto 0);

    signal r_st : t_r16 := (others => (others => '0'));    -- step: stroke (8) & from start (2) & from end (2)
    signal r_sl : t_r16 := (others => (others => '0'));    -- stroke: length class (2) & tone class (2)
    signal r_sc : t_r32 := (others => (others => '0'));    -- stroke: Y U V
    signal r_fc : t_r32 := (others => (others => '0'));    -- step: the running mean there, Y U V
    signal r_hd : t_rhd := (others => (others => '0'));    -- last field's breaks, a bit a step

    signal s_stq, s_slq, s_hq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_scq, s_fcq : std_logic_vector(31 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_st : signal is true;
    attribute no_rw_check of r_sl : signal is true;
    attribute no_rw_check of r_sc : signal is true;
    attribute no_rw_check of r_fc : signal is true;
    attribute no_rw_check of r_hd : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fstep   : unsigned(3 downto 0) := (others => '0');
    signal s_spx     : unsigned(2 downto 0) := "111";                    -- pixels in a step - 1
    signal s_stw     : unsigned(4 downto 0) := to_unsigned(16, 5);       -- a step in half units
    signal s_lpv     : unsigned(8 downto 0) := to_unsigned(256, 9);      -- lines per 1080-line unit x 256

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end): aurora / cubist
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side ("tN" = N clocks after data_in; g_avid is t4, s_av(i) is t(4 + i))
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v, s2_y, s3_e : unsigned(9 downto 0) := (others => '0');
    signal s2_u, s2_v, s3_u, s3_v, s4_u, s4_v : unsigned(7 downto 0) := (others => '0');
    signal s4_l   : unsigned(8 downto 0) := (others => '0');
    signal s5_y, s5_u, s5_v : unsigned(7 downto 0) := (others => '0');
    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 23) := (others => (others => '0'));
    signal s_av   : std_logic_vector(19 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_x5   : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Strokes ("Ak" = k clocks after a step's last pixel is added)
    ---------------------------------------------------------------------------
    signal s_px   : unsigned(2 downto 0) := (others => '0');             -- pixel in the step
    signal s_cj   : unsigned(7 downto 0) := (others => '0');             -- step
    signal s_px2  : unsigned(2 downto 0) := (others => '0');             -- the same for the t14 pixel
    signal s_cj2  : unsigned(7 downto 0) := (others => '0');
    signal s_acy, s_acu, s_acv : unsigned(10 downto 0) := (others => '0');
    signal s_smy, s_smu, s_smv : unsigned(10 downto 0) := (others => '0');
    signal s_p    : std_logic_vector(7 downto 0) := (others => '0');
    signal s_j0, s_j1, s_j2, s_j3, s_j4, s_j5, s_j6 : unsigned(7 downto 0) := (others => '0');
    signal s_my, s_mu, s_mv : unsigned(7 downto 0) := (others => '0');
    signal s_xy, s_xu, s_xv : unsigned(7 downto 0) := (others => '0');
    signal s_gy_m, s_gu_m, s_gv_m : unsigned(10 downto 0) := (others => '0');   -- the stroke's running mean, 8.3
    signal s_dly, s_dlu, s_dlv : signed(11 downto 0) := (others => '0');
    signal s_dly4, s_dlu4, s_dlv4, s_dly5, s_dlu5, s_dlv5 : signed(11 downto 0) := (others => '0');
    signal s_dsy4, s_dsu4, s_dsv4, s_dsy5, s_dsu5, s_dsv5 : signed(11 downto 0) := (others => '0');
    signal s_ady, s_adu, s_adv : unsigned(8 downto 0) := (others => '0');
    signal s_d, s_te : unsigned(10 downto 0) := (others => '0');
    signal s_brk  : std_logic := '0';
    signal s_n    : unsigned(5 downto 0) := (others => '0');
    signal s_id   : unsigned(7 downto 0) := (others => '0');
    signal s_kv   : std_logic := '0';
    signal s_hq2, s_hnew : std_logic_vector(15 downto 0) := (others => '0');
    signal s_lastj : unsigned(7 downto 0) := (others => '0');
    signal s_flc  : unsigned(3 downto 0) := (others => '0');
    signal s_fl5, s_fl6 : std_logic := '0';

    signal s_stwe, s_slwe, s_fcwe, s_hwe : std_logic := '0';
    signal s_stwa, s_slwa, s_fcwa : unsigned(7 downto 0) := (others => '0');
    signal s_stwd : std_logic_vector(15 downto 0) := (others => '0');
    signal s_slwd : std_logic_vector(3 downto 0) := (others => '0');
    signal s_scwd, s_fcwd : std_logic_vector(23 downto 0) := (others => '0');
    signal s_hwa  : unsigned(10 downto 0) := (others => '0');
    signal s_hwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_b1v, s_b2v : std_logic := '0';
    signal s_b1a, s_b2a : unsigned(7 downto 0) := (others => '0');
    signal s_b1d, s_b2d : std_logic_vector(11 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Lines and bands
    ---------------------------------------------------------------------------
    signal s_ln   : unsigned(5 downto 0) := (others => '0');             -- line in the band
    signal s_bnd  : unsigned(6 downto 0) := (others => '0');             -- band
    signal s_dy   : signed(14 downto 0) := (others => '0');              -- line - band centre, 1/256 unit
    signal s_lst  : unsigned(2 downto 0) := (others => '0');
    signal s_la   : signed(7 downto 0) := (others => '0');
    signal s_mag  : unsigned(6 downto 0) := (others => '0');
    signal s_neg  : std_logic := '0';
    signal s_ul   : signed(12 downto 0) := (others => '0');
    signal s_uh   : signed(11 downto 0) := (others => '0');
    signal s_u7   : unsigned(7 downto 0) := (others => '0');
    signal s_sqs : unsigned(15 downto 0) := (others => '0');
    signal s_sqm : unsigned(7 downto 0) := (others => '0');
    signal s_sq   : unsigned(7 downto 0) := (others => '0');
    signal s_ady_n, s_ady_l : unsigned(5 downto 0) := (others => '0');
    signal s_gn_n, s_gn_l : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal s_gc_l : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal s_ana_l, s_odd_l : std_logic := '0';
    signal s_bnd_l : unsigned(6 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Draw
    ---------------------------------------------------------------------------
    signal s_sub6 : unsigned(4 downto 0) := (others => '0');
    signal s_q6   : unsigned(9 downto 0) := (others => '0');
    signal s7_id  : unsigned(7 downto 0) := (others => '0');
    signal s7_fs, s7_fe : unsigned(1 downto 0) := (others => '0');
    signal s7_sub : unsigned(4 downto 0) := (others => '0');
    signal s7_q   : unsigned(9 downto 0) := (others => '0');
    signal s8_dl, s8_dr, s8_dlc, s8_drc : signed(7 downto 0) := (others => '0');
    signal s9_dl, s9_dr, s9_dlc, s9_drc : signed(7 downto 0) := (others => '0');
    signal s9_len, s9_wt : unsigned(1 downto 0) := (others => '0');
    signal s10_dl, s10_dr, s11_dl, s11_dr, s12_dl, s12_dr, s13_dl, s13_dr : signed(7 downto 0) := (others => '0');
    signal s10_hhs, s10_hw, s11_hhs, s11_r0, s12_hhs, s12_r, s13_r, s13_a, s13_rin : unsigned(5 downto 0) := (others => '0');
    signal s13_rl, s13_rr : signed(8 downto 0) := (others => '0');
    signal s13_hin : signed(7 downto 0) := (others => '0');
    signal s14_t, s14_dx, s14_r, s14_rin : unsigned(5 downto 0) := (others => '0');
    signal s14_iok, s15_iok, s16_iok, s17_iok, s18_iok : std_logic := '0';
    signal s15_cl, s15_ch : signed(9 downto 0) := (others => '0');
    signal s15_dxs, s15_ts, s15_rs, s15_is : unsigned(11 downto 0) := (others => '0');
    signal s15_dxm, s15_tm, s15_rm, s15_im : unsigned(5 downto 0) := (others => '0');
    signal s16_dx2, s16_t2, s16_cr, s16_r2, s16_i2 : unsigned(11 downto 0) := (others => '0');
    signal s17_d2a : unsigned(12 downto 0) := (others => '0');
    signal s17_crc : unsigned(13 downto 0) := (others => '0');
    signal s17_r2, s17_i2, s18_r2, s18_i2 : unsigned(11 downto 0) := (others => '0');
    signal s18_d2 : unsigned(14 downto 0) := (others => '0');
    signal s19_lit, s19_inn, s20_on : std_logic := '0';
    type t_id is array (natural range <>) of unsigned(7 downto 0);
    signal s_idd  : t_id(8 to 14) := (others => (others => '0'));
    signal s16_y, s16_u, s16_v : unsigned(7 downto 0) := (others => '0');
    signal s17_ll, s17_lh : signed(12 downto 0) := (others => '0');
    signal s17_pu, s17_pv : signed(14 downto 0) := (others => '0');
    signal s18_l  : unsigned(7 downto 0) := (others => '0');
    signal s18_cu, s18_cv : signed(9 downto 0) := (others => '0');
    signal s19_yl, s19_yh : signed(14 downto 0) := (others => '0');
    signal s19_iu, s19_iv : signed(15 downto 0) := (others => '0');
    signal s19_cu, s19_cv : signed(11 downto 0) := (others => '0');
    signal s20_y, s20_u, s20_v : unsigned(9 downto 0) := (others => '0');
    signal s21_y, s21_u, s21_v, s22_y, s22_u, s22_v : unsigned(9 downto 0) := (others => '0');
    signal s23_y, s23_u, s23_v, s23_py, s23_pu, s23_pv : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls and the field sequencer
    ---------------------------------------------------------------------------
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6, s_h12 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_st   : unsigned(3 downto 0) := (others => '0');
    signal s_frst : std_logic := '0';
    signal s_bandv : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal s_gh   : unsigned(4 downto 0) := to_unsigned(8, 5);
    signal s_gh2  : unsigned(3 downto 0) := to_unsigned(4, 4);
    signal s_k16, s_c16 : unsigned(4 downto 0) := (others => '0');
    signal s_spd  : unsigned(4 downto 0) := (others => '0');
    signal s_phi  : unsigned(9 downto 0) := (others => '0');
    signal s_zi   : unsigned(2 downto 0) := (others => '0');
    signal s_vk   : unsigned(4 downto 0) := (others => '1');
    signal s_vfull : std_logic := '1';
    signal s_tsq : unsigned(19 downto 0) := (others => '0');
    signal s_tsm : unsigned(9 downto 0) := (others => '0');
    signal s_t    : unsigned(9 downto 0) := to_unsigned(26, 10);
    signal s_thi, s_tlo : unsigned(10 downto 0) := (others => '0');
    signal s_nl   : signed(11 downto 0) := (others => '0');
    signal s_nh   : signed(10 downto 0) := (others => '0');
    signal s_nln  : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal s_nm1  : unsigned(5 downto 0) := to_unsigned(15, 6);
    signal s_bl, s_bh : signed(15 downto 0) := (others => '0');
    signal s_half : unsigned(13 downto 0) := to_unsigned(2048, 14);
    signal s_bandh : unsigned(7 downto 0) := to_unsigned(32, 8);
    signal s_hh   : unsigned(5 downto 0) := to_unsigned(12, 6);
    signal s_hw1, s_hw2, s_hw3 : unsigned(5 downto 0) := (others => '0');
    signal s_hhw0, s_hhw1, s_hhw2 : unsigned(5 downto 0) := to_unsigned(1, 6);
    signal s_inv  : unsigned(8 downto 0) := to_unsigned(21, 9);
    signal s_pic, s_viv : std_logic := '1';
    signal s_gy, s_gu, s_gv, s_ay, s_au, s_av2 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_by, s_bu, s_bv : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_dby, s_dbu, s_dbv : signed(10 downto 0) := (others => '0');
    signal s_fcq2 : unsigned(11 downto 0) := (others => '0');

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
                    s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11);
                    s_spx <= "011"; s_stw <= to_unsigned(16, 5);
                when 5 | 6 | 14 =>
                    s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11);
                    s_spx <= "100"; s_stw <= to_unsigned(15, 5);
                when others =>
                    s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11);
                    s_spx <= "111"; s_stw <= to_unsigned(16, 5);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0          => s_lpv <= to_unsigned(58, 9);      -- 480i
                when 4          => s_lpv <= to_unsigned(114, 9);     -- 480p
                when 8          => s_lpv <= to_unsigned(68, 9);      -- 576i
                when 12         => s_lpv <= to_unsigned(137, 9);     -- 576p
                when 5 | 6 | 14 => s_lpv <= to_unsigned(171, 9);     -- 720p
                when 1 | 2 | 10 => s_lpv <= to_unsigned(128, 9);     -- 1080i
                when others     => s_lpv <= to_unsigned(256, 9);     -- 1080p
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
    -- Input side: latch, field detect, 8-bit luma and chroma (or the Osc source)
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_go : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- t1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 23 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(18 downto 1) & g_avid;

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

            -- virtual coordinates (1080-line units; x in half units), one clock ahead of g_avid
            v_go := '0';
            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
                v_go := '1';
            end if;
            if v_go = '1' then
                s_vx <= (others => '0');
                if s_nav(10) = '1' then
                    s_vy <= (others => '0');
                else
                    s_vy <= s_vy + resize(s_vstep_y, 19);
                end if;
            else
                s_vx <= s_vx + resize(s_vstep_x, 13);
            end if;
            s_x5 <= s_vx(9 downto 0);
            v_yi := resize(s_vy(18 downto 8), 12);
            s_o1 <= v_yi + resize(s_fcq2(11 downto 2), 12);
            s_o2 <= v_yi - resize(s_fcq2(11 downto 1), 12);

            -- t2 .. t4: luma above black as 0 .. 255 (x 0.289); chroma to 8 bits
            s2_y <= s1_y; s2_u <= s1_u(9 downto 2); s2_v <= s1_v(9 downto 2);
            if s2_y > 64 then s3_e <= s2_y - 64; else s3_e <= (others => '0'); end if;
            s3_u <= s2_u; s3_v <= s2_v;
            s4_l <= resize(s3_e(9 downto 2), 9) + resize(s3_e(9 downto 5), 9) + resize(s3_e(9 downto 7), 9);
            s4_u <= s3_u; s4_v <= s3_v;

            -- t5: the source. Osc = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            if v_u2(9) = '1' then v_t4 := not v_u2(8 downto 1); else v_t4 := v_u2(8 downto 1); end if;
            if v_u1(10) = '1' then v_t5 := not v_u1(9 downto 2); else v_t5 := v_u1(9 downto 2); end if;
            if s_sw(4) = '1' then
                s5_y <= resize(v_t1(7 downto 1), 8) + resize(v_t2, 8);
                s5_u <= to_unsigned(64, 8) + resize(v_t4(7 downto 1), 8);
                s5_v <= to_unsigned(64, 8) + resize(v_t5(7 downto 1), 8);
            else
                if s4_l(8) = '1' then
                    s5_y <= to_unsigned(255, 8);
                else
                    s5_y <= s4_l(7 downto 0);
                end if;
                s5_u <= s4_u;
                s5_v <= s4_v;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_rst : process(clk)
    begin
        if rising_edge(clk) then
            if s_stwe = '1' then
                r_st(to_integer(s_stwa)) <= s_stwd;
            end if;
            s_stq <= r_st(to_integer(s_cj));
        end if;
    end process;

    p_rsl : process(clk)
    begin
        if rising_edge(clk) then
            if s_slwe = '1' then
                r_sl(to_integer(s_slwa)) <= x"000" & s_slwd;
            end if;
            s_slq <= r_sl(to_integer(s7_id));
        end if;
    end process;

    p_rsc : process(clk)
    begin
        if rising_edge(clk) then
            if s_slwe = '1' then
                r_sc(to_integer(s_slwa)) <= x"00" & s_scwd;
            end if;
            s_scq <= r_sc(to_integer(s_idd(14)));
        end if;
    end process;

    p_rfc : process(clk)
    begin
        if rising_edge(clk) then
            if s_fcwe = '1' then
                r_fc(to_integer(s_fcwa)) <= x"00" & s_fcwd;
            end if;
            s_fcq <= r_fc(to_integer(s_cj2));
        end if;
    end process;

    p_rhd : process(clk)
    begin
        if rising_edge(clk) then
            if s_hwe = '1' then
                r_hd(to_integer(s_hwa)) <= s_hwd;
            end if;
            s_hq <= r_hd(to_integer(s_bnd_l & s_j0(7 downto 4)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Strokes: the measured line, a step at a time
    ---------------------------------------------------------------------------
    p_ana : process(clk)
        variable v_ls, v_le : std_logic;
        variable v_sy, v_su, v_sv : unsigned(10 downto 0);
        variable v_m  : unsigned(10 downto 0);
        variable v_dd : signed(8 downto 0);
        variable v_pd : signed(13 downto 0);
        variable v_e  : signed(11 downto 0);
        variable v_ab : signed(11 downto 0);
        variable v_sh : integer range 1 to 5;
        variable v_a  : signed(11 downto 0);
        variable v_j  : unsigned(7 downto 0);
        variable v_id : unsigned(7 downto 0);
        variable v_fs : std_logic_vector(1 downto 0);
        variable v_nm1, v_nm2 : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            v_ls := g_avid and not s_av(1);
            v_le := s_av(2) and not s_av(1);

            s_p <= s_p(6 downto 0) & '0';

            -- t5: the pixel's place; the step's sums
            if v_ls = '1' then
                s_px <= (others => '0');
                s_cj <= (others => '0');
            elsif s_av(1) = '1' then
                if s_px = 0 then
                    v_sy := resize(s5_y, 11); v_su := resize(s5_u, 11); v_sv := resize(s5_v, 11);
                else
                    v_sy := s_acy + resize(s5_y, 11); v_su := s_acu + resize(s5_u, 11); v_sv := s_acv + resize(s5_v, 11);
                end if;
                s_acy <= v_sy; s_acu <= v_su; s_acv <= v_sv;
                if s_px = s_spx then
                    s_px   <= (others => '0');
                    s_cj   <= s_cj + 1;
                    s_p(0) <= s_ana_l;
                    s_j0   <= s_cj;
                    s_smy  <= v_sy; s_smu <= v_su; s_smv <= v_sv;
                else
                    s_px <= s_px + 1;
                end if;
            end if;

            -- the same counters for the t14 pixel (the colour memories are read late)
            if s_av(9) = '1' and s_av(10) = '0' then
                s_px2 <= (others => '0');
                s_cj2 <= (others => '0');
            elsif s_av(10) = '1' then
                if s_px2 = s_spx then
                    s_px2 <= (others => '0');
                    s_cj2 <= s_cj2 + 1;
                else
                    s_px2 <= s_px2 + 1;
                end if;
            end if;

            -- A1: the step's means (8, 5 or 4 pixels)
            s_j1 <= s_j0; s_j2 <= s_j1; s_j3 <= s_j2; s_j4 <= s_j3; s_j5 <= s_j4; s_j6 <= s_j5;
            if s_spx = 7 then
                s_my <= s_smy(10 downto 3); s_mu <= s_smu(10 downto 3); s_mv <= s_smv(10 downto 3);
            elsif s_spx = 3 then
                s_my <= s_smy(9 downto 2); s_mu <= s_smu(9 downto 2); s_mv <= s_smv(9 downto 2);
            else
                v_m := shift_right(s_smy, 2) - shift_right(s_smy, 4) + shift_right(s_smy, 6);
                if v_m > 255 then s_my <= (others => '1'); else s_my <= v_m(7 downto 0); end if;
                v_m := shift_right(s_smu, 2) - shift_right(s_smu, 4) + shift_right(s_smu, 6);
                if v_m > 255 then s_mu <= (others => '1'); else s_mu <= v_m(7 downto 0); end if;
                v_m := shift_right(s_smv, 2) - shift_right(s_smv, 4) + shift_right(s_smv, 6);
                if v_m > 255 then s_mv <= (others => '1'); else s_mv <= v_m(7 downto 0); end if;
            end if;

            -- A2: camera strength about mid grey
            if s_vfull = '1' then
                s_xy <= s_my; s_xu <= s_mu; s_xv <= s_mv;
            else
                v_dd := signed('0' & s_my) - 128;
                v_pd := f_mul(v_dd, s_vk);
                v_dd := to_signed(128, 9) + resize(shift_right(v_pd, 5), 9);
                s_xy <= unsigned(v_dd(7 downto 0));
                v_dd := signed('0' & s_mu) - 128;
                v_pd := f_mul(v_dd, s_vk);
                v_dd := to_signed(128, 9) + resize(shift_right(v_pd, 5), 9);
                s_xu <= unsigned(v_dd(7 downto 0));
                v_dd := signed('0' & s_mv) - 128;
                v_pd := f_mul(v_dd, s_vk);
                v_dd := to_signed(128, 9) + resize(shift_right(v_pd, 5), 9);
                s_xv <= unsigned(v_dd(7 downto 0));
            end if;

            -- A3: the step against the stroke's mean
            v_e := signed(shift_left(resize(s_xy, 12), 3)) - signed(resize(s_gy_m, 12));
            s_dly <= v_e;
            v_ab := abs(v_e);
            s_ady <= unsigned(v_ab(11 downto 3));
            v_e := signed(shift_left(resize(s_xu, 12), 3)) - signed(resize(s_gu_m, 12));
            s_dlu <= v_e;
            v_ab := abs(v_e);
            s_adu <= unsigned(v_ab(11 downto 3));
            v_e := signed(shift_left(resize(s_xv, 12), 3)) - signed(resize(s_gv_m, 12));
            s_dlv <= v_e;
            v_ab := abs(v_e);
            s_adv <= unsigned(v_ab(11 downto 3));
            s_hq2 <= s_hq;

            -- A4: the distance; the threshold (a quarter lower where the last field broke); the mean's step
            s_d <= resize(s_ady, 11) + resize(shift_right(resize(s_adu, 10) + resize(s_adv, 10), 1), 11);
            if s_hq2(to_integer(s_j3(3 downto 0))) = '1' then
                s_te <= s_tlo;
            else
                s_te <= s_thi;
            end if;
            if s_n(5 downto 4) /= "00" then v_sh := 5;
            elsif s_n(3) = '1' then v_sh := 4;
            elsif s_n(2) = '1' then v_sh := 3;
            elsif s_n(1) = '1' then v_sh := 2;
            else v_sh := 1;
            end if;
            s_dly4 <= s_dly; s_dlu4 <= s_dlu; s_dlv4 <= s_dlv;
            s_dsy4 <= shift_right(s_dly, v_sh);
            s_dsu4 <= shift_right(s_dlu, v_sh);
            s_dsv4 <= shift_right(s_dlv, v_sh);

            -- A5: break or go on
            if s_d >= s_te then s_brk <= '1'; else s_brk <= '0'; end if;
            s_dly5 <= s_dly4; s_dlu5 <= s_dlu4; s_dlv5 <= s_dlv4;
            s_dsy5 <= s_dsy4; s_dsu5 <= s_dsu4; s_dsv5 <= s_dsv4;

            -- after the line's last step: close the last stroke
            s_fl5 <= '0';
            s_fl6 <= s_fl5;
            if v_le = '1' and s_ana_l = '1' then
                s_flc <= to_unsigned(1, 4);
            elsif s_flc /= 0 then
                s_flc <= s_flc + 1;
                if s_flc = 11 then
                    s_fl5 <= '1';
                    s_flc <= (others => '0');
                end if;
            end if;

            -- A6: the tables. The step's own entry; when a stroke closes, its colour and the places of its
            -- last two steps from the end (on the two clocks after)
            s_stwe <= '0';
            s_slwe <= '0';
            s_fcwe <= '0';
            s_hwe  <= '0';
            if v_ls = '1' then
                s_kv  <= '0';
                s_id  <= (others => '0');
                s_n   <= (others => '0');
                s_b1v <= '0';
                s_b2v <= '0';
            elsif s_p(5) = '1' or s_fl5 = '1' then
                if s_p(5) = '1' then v_j := s_j5; else v_j := s_cj; end if;
                v_nm1 := s_n - 1;
                v_nm2 := s_n - 2;
                if s_kv = '1' and (s_brk = '1' or s_fl5 = '1') then
                    s_slwe <= '1';
                    s_slwa <= s_id;
                    s_slwd <= f_fs(v_nm1) & std_logic_vector(s_gy_m(10 downto 9));
                    s_scwd <= std_logic_vector(s_gy_m(10 downto 3)) & std_logic_vector(s_gu_m(10 downto 3))
                              & std_logic_vector(s_gv_m(10 downto 3));
                    s_b1v  <= '1';
                    s_b1a  <= v_j - 1;
                    s_b1d  <= std_logic_vector(s_id) & f_fs(v_nm1) & "00";
                    if s_n >= 2 then
                        s_b2v <= '1';
                        s_b2a <= v_j - 2;
                        s_b2d <= std_logic_vector(s_id) & f_fs(v_nm2) & "01";
                    end if;
                end if;
                if s_p(5) = '1' then
                    if s_kv = '0' or s_brk = '1' then
                        v_a := signed('0' & s_gy_m) + s_dly5; s_gy_m <= unsigned(v_a(10 downto 0));
                        v_a := signed('0' & s_gu_m) + s_dlu5; s_gu_m <= unsigned(v_a(10 downto 0));
                        v_a := signed('0' & s_gv_m) + s_dlv5; s_gv_m <= unsigned(v_a(10 downto 0));
                        s_n <= to_unsigned(1, 6);
                        if s_kv = '1' then v_id := s_id + 1; else v_id := s_id; end if;
                        v_fs := "00";
                        s_hnew(to_integer(s_j5(3 downto 0))) <= '1';
                    else
                        v_a := signed('0' & s_gy_m) + s_dsy5; s_gy_m <= unsigned(v_a(10 downto 0));
                        v_a := signed('0' & s_gu_m) + s_dsu5; s_gu_m <= unsigned(v_a(10 downto 0));
                        v_a := signed('0' & s_gv_m) + s_dsv5; s_gv_m <= unsigned(v_a(10 downto 0));
                        if s_n /= 63 then s_n <= s_n + 1; end if;
                        v_id := s_id;
                        v_fs := f_fs(s_n);
                        s_hnew(to_integer(s_j5(3 downto 0))) <= '0';
                    end if;
                    s_id    <= v_id;
                    s_kv    <= '1';
                    s_stwe  <= '1';
                    s_stwa  <= s_j5;
                    s_stwd  <= std_logic_vector(v_id) & v_fs & "11" & "0000";
                    s_lastj <= s_j5;
                end if;
            elsif s_b1v = '1' then
                s_stwe <= '1';
                s_stwa <= s_b1a;
                s_stwd <= s_b1d & "0000";
                s_b1v  <= '0';
            elsif s_b2v = '1' then
                s_stwe <= '1';
                s_stwa <= s_b2a;
                s_stwd <= s_b2d & "0000";
                s_b2v  <= '0';
            end if;

            -- A7: the running mean at this step; the band's breaks, sixteen steps a word
            if s_p(6) = '1' then
                s_fcwe <= '1';
                s_fcwa <= s_j6;
                s_fcwd <= std_logic_vector(s_gy_m(10 downto 3)) & std_logic_vector(s_gu_m(10 downto 3))
                          & std_logic_vector(s_gv_m(10 downto 3));
            end if;
            if (s_p(6) = '1' and s_j6(3 downto 0) = "1111") or s_fl6 = '1' then
                s_hwe <= '1';
                s_hwa <= s_bnd_l & s_lastj(7 downto 4);
                s_hwd <= s_hnew;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Lines and bands. The next line's values are worked out after a line
    -- ends and taken over at the next line's first pixel
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_ls, v_le : std_logic;
        variable v_b  : signed(7 downto 0);
        variable v_ab : signed(7 downto 0);
        variable v_u  : unsigned(17 downto 0);
        variable v_g  : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            v_ls := g_avid and not s_av(1);
            v_le := s_av(2) and not s_av(1);

            if s_frst = '1' then
                s_ln  <= (others => '0');
                s_bnd <= (others => '0');
                s_dy  <= -signed(resize(s_half, 15));
                s_lst <= to_unsigned(1, 3);
            elsif v_le = '1' then
                if s_ln = s_nm1 then
                    s_ln  <= (others => '0');
                    s_bnd <= s_bnd + 1;
                    s_dy  <= -signed(resize(s_half, 15));
                else
                    s_ln <= s_ln + 1;
                    s_dy <= s_dy + signed(resize(s_vstep_y, 15));
                end if;
                s_lst <= to_unsigned(1, 3);
            else
                case to_integer(s_lst) is
                    when 1 =>
                        s_la  <= resize(shift_right(s_dy, 7), 8);
                        s_lst <= to_unsigned(2, 3);
                    when 2 =>
                        -- |dy| for the shape; for the shade, dy (flat) or dy + a quarter (tube: lit from above)
                        v_ab := abs(s_la);
                        if v_ab > 63 then s_ady_n <= (others => '1'); else s_ady_n <= unsigned(v_ab(5 downto 0)); end if;
                        s_neg <= s_la(7);
                        if s_sw(1) = '1' then
                            v_b := s_la + signed(resize(s_hh(5 downto 2), 8));
                        else
                            v_b := s_la;
                        end if;
                        v_ab  := abs(v_b);
                        s_mag <= unsigned(v_ab(6 downto 0));
                        s_lst <= to_unsigned(3, 3);
                    when 3 =>
                        s_ul  <= f_mul(signed('0' & s_mag), s_inv(4 downto 0));
                        s_uh  <= f_mul(signed('0' & s_mag), s_inv(8 downto 5));
                        s_lst <= to_unsigned(4, 3);
                    when 4 =>
                        v_u := unsigned(resize(s_ul, 18)) + shift_left(unsigned(resize(s_uh, 18)), 5);
                        if v_u(17 downto 9) /= 0 then s_u7 <= (others => '1'); else s_u7 <= v_u(8 downto 1); end if;
                        s_lst <= to_unsigned(5, 3);
                    when 5 =>
                        s_sqs <= f_sqt(s_u7(7 downto 4)) & f_sqt(s_u7(3 downto 0));
                        s_sqm <= s_u7(7 downto 4) * s_u7(3 downto 0);
                        s_lst <= to_unsigned(6, 3);
                    when 6 =>
                        v_u := resize(s_sqs, 18) + shift_left(resize(s_sqm, 18), 5);
                        if v_u(17 downto 15) /= 0 then s_sq <= (others => '1'); else s_sq <= v_u(14 downto 7); end if;
                        s_lst <= to_unsigned(7, 3);
                    when 7 =>
                        if s_sw(1) = '1' then
                            v_g := to_signed(160, 10) - signed(resize(s_sq, 10)) - signed(resize(s_sq(7 downto 2), 10));
                            if v_g < 16 then v_g := to_signed(16, 10); end if;
                        elsif s_neg = '1' then
                            v_g := to_signed(128, 10) + signed(resize(s_u7(7 downto 3), 10));
                        else
                            v_g := to_signed(128, 10) - signed(resize(s_u7(7 downto 3), 10));
                        end if;
                        s_gn_n <= unsigned(v_g(7 downto 0));
                        s_lst  <= to_unsigned(0, 3);
                    when others =>
                        null;
                end case;
            end if;

            if v_ls = '1' then
                s_ady_l <= s_ady_n;
                s_gn_l  <= s_gn_n;
                if s_viv = '1' then
                    s_gc_l <= resize(s_gn_n(7 downto 3), 6) + resize(s_gn_n(7 downto 4), 6);
                else
                    s_gc_l <= resize(s_gn_n(7 downto 3), 6);
                end if;
                if s_ln = 0 then s_ana_l <= '1'; else s_ana_l <= '0'; end if;
                s_odd_l <= s_bnd(0);
                s_bnd_l <= s_bnd;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Draw
    ---------------------------------------------------------------------------
    p_draw : process(clk)
        variable v_s   : unsigned(5 downto 0);
        variable v_d   : signed(7 downto 0);
        variable v_q   : unsigned(9 downto 0);
        variable v_dl, v_dr : signed(7 downto 0);
        variable v_r0  : unsigned(5 downto 0);
        variable v_pr  : signed(11 downto 0);
        variable v_t   : signed(7 downto 0);
        variable v_x   : signed(8 downto 0);
        variable v_p   : unsigned(11 downto 0);
        variable v_pc  : signed(17 downto 0);
        variable v_l   : unsigned(16 downto 0);
        variable v_pd  : signed(13 downto 0);
        variable v_y   : signed(15 downto 0);
        variable v_c   : signed(12 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_f   : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- t6: the pixel's place in its step (half units, the pixel's middle); its place among the cuts
            case to_integer(s_vstep_x) is
                when 2      => v_s := resize(s_px & '0', 6) + 1;
                when 3      => v_s := resize(s_px & '0', 6) + resize(s_px, 6) + 1;
                when others => v_s := resize(s_px & "00", 6) + 2;
            end case;
            s_sub6 <= v_s(4 downto 0);
            if s_odd_l = '1' then
                s_q6 <= s_x5 - s_phi;
            else
                s_q6 <= s_x5 + s_phi;
            end if;

            -- t7: the step's entry
            s7_id  <= unsigned(s_stq(15 downto 8));
            s7_fs  <= unsigned(s_stq(7 downto 6));
            s7_fe  <= unsigned(s_stq(5 downto 4));
            s7_sub <= s_sub6;
            s7_q   <= s_q6;
            s_idd(8) <= s7_id;
            for i in 9 to 14 loop
                s_idd(i) <= s_idd(i - 1);
            end loop;

            -- t8: distances to the stroke's two ends and to the nearest cut on either side, less half the gap
            -- (127 = far)
            v_d := signed(resize(s7_sub, 8)) - signed(resize(s_gh2, 8));
            if s7_fs = 0 then
                s8_dl <= v_d;
            elsif s7_fs = 1 then
                s8_dl <= v_d + signed(resize(s_stw, 8));
            else
                s8_dl <= to_signed(127, 8);
            end if;
            v_d := signed(resize(s_stw, 8)) - signed(resize(s7_sub, 8)) - signed(resize(s_gh2, 8));
            if s7_fe = 0 then
                s8_dr <= v_d;
            elsif s7_fe = 1 then
                s8_dr <= v_d + signed(resize(s_stw, 8));
            else
                s8_dr <= to_signed(127, 8);
            end if;
            if s7_q(9 downto 6) = "0000" then
                s8_dlc <= signed(resize(s7_q(5 downto 0), 8)) - signed(resize(s_gh2, 8));
            else
                s8_dlc <= to_signed(127, 8);
            end if;
            v_q := not s7_q;
            if v_q(9 downto 6) = "0000" then
                s8_drc <= signed(resize(v_q(5 downto 0), 8)) - signed(resize(s_gh2, 8));
            else
                s8_drc <= to_signed(127, 8);
            end if;

            -- t9: the stroke's length and tone classes
            s9_len <= unsigned(s_slq(3 downto 2));
            s9_wt  <= unsigned(s_slq(1 downto 0));
            s9_dl  <= s8_dl; s9_dr <= s8_dr; s9_dlc <= s8_dlc; s9_drc <= s8_drc;

            -- t10: long strokes are cut; half height (by tone or even); half width by length
            v_dl := s9_dl;
            v_dr := s9_dr;
            if s9_len = 3 then
                if s9_dlc < v_dl then v_dl := s9_dlc; end if;
                if s9_drc < v_dr then v_dr := s9_drc; end if;
            end if;
            s10_dl <= v_dl;
            s10_dr <= v_dr;
            if s_sw(3) = '0' then
                s10_hhs <= s_hh;
            else
                case to_integer(s9_wt) is
                    when 0      => s10_hhs <= s_hhw0;
                    when 1      => s10_hhs <= s_hhw1;
                    when 2      => s10_hhs <= s_hhw2;
                    when others => s10_hhs <= s_hh;
                end case;
            end if;
            case to_integer(s9_len) is
                when 0      => s10_hw <= s_hw1;
                when 1      => s10_hw <= s_hw2;
                when 2      => s10_hw <= s_hw3;
                when others => s10_hw <= (others => '1');
            end case;

            -- t11: the largest corner radius that fits
            if s10_hw < s10_hhs then s11_r0 <= s10_hw; else s11_r0 <= s10_hhs; end if;
            s11_hhs <= s10_hhs; s11_dl <= s10_dl; s11_dr <= s10_dr;

            -- t12: x Ends
            v_pr := f_mul(signed('0' & s11_r0), s_k16);
            s12_r   <= unsigned(v_pr(9 downto 4));
            s12_hhs <= s11_hhs; s12_dl <= s11_dl; s12_dr <= s11_dr;

            -- t13
            s13_a   <= s12_hhs - s12_r;
            s13_rl  <= signed(resize(s12_r, 9)) - resize(s12_dl, 9);
            s13_rr  <= signed(resize(s12_r, 9)) - resize(s12_dr, 9);
            if s12_r > 4 then s13_rin <= s12_r - 4; else s13_rin <= (others => '0'); end if;
            s13_hin <= signed(resize(s12_hhs, 8)) - 4;
            s13_r   <= s12_r; s13_dl <= s12_dl; s13_dr <= s12_dr;

            -- t14: t = how far the line is into the rounded part; dx = how far the pixel is into a corner
            v_t := signed(resize(s_ady_l, 8)) - signed(resize(s13_a, 8));
            if v_t < 0 then s14_t <= (others => '0'); else s14_t <= unsigned(v_t(5 downto 0)); end if;
            if s13_rl > s13_rr then v_x := s13_rl; else v_x := s13_rr; end if;
            if v_x < 0 then
                s14_dx <= (others => '0');
            elsif v_x > 63 then
                s14_dx <= (others => '1');
            else
                s14_dx <= unsigned(v_x(5 downto 0));
            end if;
            s14_r   <= s13_r;
            s14_rin <= s13_rin;
            if s13_dl >= 4 and s13_dr >= 4 and signed(resize(s_ady_l, 8)) <= s13_hin then
                s14_iok <= '1';
            else
                s14_iok <= '0';
            end if;

            -- t15, t16: squares
            s15_dxs <= f_sqt(s14_dx(5 downto 3)) & f_sqt(s14_dx(2 downto 0));
            s15_dxm <= s14_dx(5 downto 3) * s14_dx(2 downto 0);
            s15_ts  <= f_sqt(s14_t(5 downto 3)) & f_sqt(s14_t(2 downto 0));
            s15_tm  <= s14_t(5 downto 3) * s14_t(2 downto 0);
            s15_cl  <= f_mul(signed('0' & s14_dx), s14_t(2 downto 0));
            s15_ch  <= f_mul(signed('0' & s14_dx), s14_t(5 downto 3));
            s15_rs  <= f_sqt(s14_r(5 downto 3)) & f_sqt(s14_r(2 downto 0));
            s15_rm  <= s14_r(5 downto 3) * s14_r(2 downto 0);
            s15_is  <= f_sqt(s14_rin(5 downto 3)) & f_sqt(s14_rin(2 downto 0));
            s15_im  <= s14_rin(5 downto 3) * s14_rin(2 downto 0);
            s15_iok <= s14_iok;

            v_p := s15_dxs + shift_left(resize(s15_dxm, 12), 4); s16_dx2 <= v_p;
            v_p := s15_ts + shift_left(resize(s15_tm, 12), 4);   s16_t2  <= v_p;
            v_p := unsigned(resize(s15_cl, 12)) + shift_left(unsigned(resize(s15_ch, 12)), 3);   s16_cr  <= v_p;
            v_p := s15_rs + shift_left(resize(s15_rm, 12), 4);   s16_r2  <= v_p;
            v_p := s15_is + shift_left(resize(s15_im, 12), 4);   s16_i2  <= v_p;
            s16_iok <= s15_iok;

            -- t17, t18: dx^2 + t^2 + 2 c dx t
            s17_d2a <= resize(s16_dx2, 13) + resize(s16_t2, 13);
            v_pc    := f_mul(signed('0' & s16_cr), s_c16);
            s17_crc <= unsigned(v_pc(16 downto 3));
            s17_r2  <= s16_r2; s17_i2 <= s16_i2; s17_iok <= s16_iok;
            s18_d2  <= resize(s17_d2a, 15) + resize(s17_crc, 15);
            s18_r2  <= s17_r2; s18_i2 <= s17_i2; s18_iok <= s17_iok;

            -- t19, t20: inside the stroke; inside its hollow
            if s18_d2 <= resize(s18_r2, 15) then s19_lit <= '1'; else s19_lit <= '0'; end if;
            if s18_iok = '1' and s18_d2 <= resize(s18_i2, 15) then s19_inn <= '1'; else s19_inn <= '0'; end if;
            s20_on <= s19_lit and not (s_sw(0) and s19_inn) and not s_ana_l;

            -- t16: the colour: the stroke's mean, or the running mean at this step
            if s_sw(2) = '1' then
                s16_y <= unsigned(s_fcq(23 downto 16)); s16_u <= unsigned(s_fcq(15 downto 8)); s16_v <= unsigned(s_fcq(7 downto 0));
            else
                s16_y <= unsigned(s_scq(23 downto 16)); s16_u <= unsigned(s_scq(15 downto 8)); s16_v <= unsigned(s_scq(7 downto 0));
            end if;

            -- t17, t18: x the band's shade (128 = 1)
            s17_ll <= f_mul(signed('0' & s16_y), s_gn_l(3 downto 0));
            s17_lh <= f_mul(signed('0' & s16_y), s_gn_l(7 downto 4));
            s17_pu <= f_mul(signed('0' & s16_u) - 128, s_gc_l);
            s17_pv <= f_mul(signed('0' & s16_v) - 128, s_gc_l);
            v_l := unsigned(resize(s17_ll, 17)) + shift_left(unsigned(resize(s17_lh, 17)), 4);
            if v_l(16 downto 15) /= 0 then s18_l <= (others => '1'); else s18_l <= v_l(14 downto 7); end if;
            s18_cu <= resize(shift_right(s17_pu, 4), 10);
            s18_cv <= resize(shift_right(s17_pv, 4), 10);

            -- t19, t20: the palette. Luma between two levels by brightness; chroma the picture's (x 4, or x 6)
            -- or between two inks
            s19_yl <= f_mul(s_dby, s18_l(3 downto 0));
            s19_yh <= f_mul(s_dby, s18_l(7 downto 4));
            s19_iu <= f_mul(s_dbu, s18_l(7 downto 3));
            s19_iv <= f_mul(s_dbv, s18_l(7 downto 3));
            s19_cu <= shift_left(resize(s18_cu, 12), 2);
            s19_cv <= shift_left(resize(s18_cv, 12), 2);
            v_y := signed(resize(s_ay, 16)) + resize(shift_right(resize(s19_yl, 20) + shift_left(resize(s19_yh, 20), 4), 8), 16);
            s20_y <= f_clamp10(v_y);
            if s_pic = '1' then
                v_c := to_signed(512, 13) + resize(s19_cu, 13);
            else
                v_c := signed(resize(s_au, 13)) + resize(shift_right(s19_iu, 5), 13);
            end if;
            if v_c < 16 then s20_u <= to_unsigned(16, 10); elsif v_c > 1007 then s20_u <= to_unsigned(1007, 10);
            else s20_u <= unsigned(v_c(9 downto 0)); end if;
            if s_pic = '1' then
                v_c := to_signed(512, 13) + resize(s19_cv, 13);
            else
                v_c := signed(resize(s_av2, 13)) + resize(shift_right(s19_iv, 5), 13);
            end if;
            if v_c < 16 then s20_v <= to_unsigned(16, 10); elsif v_c > 1007 then s20_v <= to_unsigned(1007, 10);
            else s20_v <= unsigned(v_c(9 downto 0)); end if;

            -- t21: stroke or ground
            if s20_on = '1' then
                s21_y <= s20_y; s21_u <= s20_u; s21_v <= s20_v;
            else
                s21_y <= s_gy; s21_u <= s_gu; s21_v <= s_gv;
            end if;

            -- t23: [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
            s22_y <= s21_y; s22_u <= s21_u; s22_v <= s21_v;
            s23_py <= s22_y; s23_pu <= s22_u; s23_pv <= s22_v;
            if s_av(17) = '1' then v_nx := s21_y; else v_nx := s22_y; end if;
            if s_av(19) = '1' then v_pv := s23_py; else v_pv := s22_y; end if;
            v_f := resize(v_nx, 12) + resize(s22_y & '0', 12) + resize(v_pv, 12) + 2;
            s23_y <= v_f(11 downto 2);
            if s_av(17) = '1' then v_nx := s21_u; else v_nx := s22_u; end if;
            if s_av(19) = '1' then v_pv := s23_pu; else v_pv := s22_u; end if;
            v_f := resize(v_nx, 12) + resize(s22_u & '0', 12) + resize(v_pv, 12) + 2;
            s23_u <= v_f(11 downto 2);
            if s_av(17) = '1' then v_nx := s21_v; else v_nx := s22_v; end if;
            if s_av(19) = '1' then v_pv := s23_pv; else v_pv := s22_v; end if;
            v_f := resize(v_nx, 12) + resize(s22_v & '0', 12) + resize(v_pv, 12) + 2;
            s23_v <= v_f(11 downto 2);

            -- t24: gate (U and V exchanged for the hardware)
            if s_av(19) = '1' then
                s_out.y <= std_logic_vector(s23_y);
                s_out.u <= std_logic_vector(s23_v);
                s_out.v <= std_logic_vector(s23_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(19);
            s_out.field_n <= s_sy(23)(2);
            s_out.vsync_n <= s_sy(23)(1);
            s_out.hsync_n <= s_sy(23)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Sequencer: once a field, in vertical blanking
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k  : unsigned(9 downto 0);
        variable v_w  : unsigned(14 downto 0);
        variable v_t  : unsigned(20 downto 0);
        variable v_n  : unsigned(14 downto 0);
        variable v_b  : unsigned(18 downto 0);
        variable v_h  : signed(8 downto 0);
        variable v_x  : unsigned(9 downto 0);
        variable v_q  : unsigned(10 downto 0);
        variable v_zi : integer range 0 to 7;
        variable v_e5 : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            v_zi   := to_integer(s_zi);
            s_frst <= '0';

            if s_fld = '1' then
                -- knobs hold inside +-3 counts (they follow freely for the first 15 fields)
                v_k := unsigned(registers_in(0));
                if s_nf /= 15 or f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(1));
                if s_nf /= 15 or f_move(v_k, s_h2) then s_h2 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_nf /= 15 or f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                v_k := unsigned(registers_in(3));
                if s_nf /= 15 or f_move(v_k, s_h4) then s_h4 <= v_k; end if;
                v_k := unsigned(registers_in(4));
                if s_nf /= 15 or f_move(v_k, s_h5) then s_h5 <= v_k; end if;
                v_k := unsigned(registers_in(5));
                if s_nf /= 15 or f_move(v_k, s_h6) then s_h6 <= v_k; end if;
                v_k := unsigned(registers_in(7));
                if s_nf /= 15 or f_move(v_k, s_h12) then s_h12 <= v_k; end if;
                if s_nf /= 15 then s_nf <= s_nf + 1; end if;
                s_sw   <= registers_in(6)(4 downto 0);
                s_fcq2 <= s_fcq2 + resize(s_fstep, 12);
                s_st   <= to_unsigned(1, 4);
            else
                case to_integer(s_st) is
                    when 1 =>
                        -- Band 10 .. 39 units; Gap 2 .. 17 half units; Ends: radius 0 .. 16 sixteenths over the
                        -- lower half, then the pointed term 0 .. 16 over the upper; Speed; Video; Run squared
                        v_w := resize(s_h1 & "00000", 15) - resize(s_h1 & '0', 15);
                        s_bandv <= to_unsigned(10, 6) + resize(v_w(14 downto 10), 6);
                        s_gh    <= to_unsigned(2, 5) + resize(s_h2(9 downto 6), 5);
                        if s_h3(8 downto 5) = 15 then
                            v_e5 := to_unsigned(16, 5);
                        else
                            v_e5 := resize(s_h3(8 downto 5), 5);
                        end if;
                        if s_h3(9) = '0' then
                            s_k16 <= v_e5;
                            s_c16 <= (others => '0');
                        else
                            s_k16 <= to_unsigned(16, 5);
                            s_c16 <= v_e5;
                        end if;
                        s_spd <= s_h4(9 downto 5);
                        s_zi  <= s_h5(9 downto 7);
                        s_vk  <= s_h6(9 downto 5);
                        if s_h6 >= 992 then s_vfull <= '1'; else s_vfull <= '0'; end if;
                        s_tsq <= f_sqt(s_h12(9 downto 5)) & f_sqt(s_h12(4 downto 0));
                        s_tsm <= s_h12(9 downto 5) * s_h12(4 downto 0);
                        s_st  <= to_unsigned(2, 4);
                    when 2 =>
                        s_nl <= f_mul(signed('0' & s_bandv), s_lpv(4 downto 0));
                        s_nh <= f_mul(signed('0' & s_bandv), s_lpv(8 downto 5));
                        v_t  := resize(s_tsq, 21) + shift_left(resize(s_tsm, 21), 6);
                        if s_h12 >= 1008 then
                            s_t <= (others => '1');
                        else
                            s_t <= v_t(20 downto 11);
                        end if;
                        if C_PAL(v_zi, 0) = 1 then s_pic <= '1'; else s_pic <= '0'; end if;
                        if C_PAL(v_zi, 1) = 1 then s_viv <= '1'; else s_viv <= '0'; end if;
                        s_gy  <= to_unsigned(C_PAL(v_zi, 2), 10);
                        s_gu  <= to_unsigned(C_PAL(v_zi, 3), 10);
                        s_gv  <= to_unsigned(C_PAL(v_zi, 4), 10);
                        s_ay  <= to_unsigned(C_PAL(v_zi, 5), 10);
                        s_au  <= to_unsigned(C_PAL(v_zi, 6), 10);
                        s_av2 <= to_unsigned(C_PAL(v_zi, 7), 10);
                        s_by  <= to_unsigned(C_PAL(v_zi, 8), 10);
                        s_bu  <= to_unsigned(C_PAL(v_zi, 9), 10);
                        s_bv  <= to_unsigned(C_PAL(v_zi, 10), 10);
                        s_st  <= to_unsigned(3, 4);
                    when 3 =>
                        -- lines in a band, 2 .. 40
                        v_n := unsigned(resize(s_nl, 15)) + shift_left(unsigned(resize(s_nh, 15)), 5) + 128;
                        if v_n(14 downto 8) < 2 then
                            s_nln <= to_unsigned(2, 6);
                        elsif v_n(14 downto 8) > 40 then
                            s_nln <= to_unsigned(40, 6);
                        else
                            s_nln <= v_n(13 downto 8);
                        end if;
                        v_q   := resize(s_t, 11) + resize(s_t(9 downto 2), 11);
                        s_thi <= v_q;
                        v_q   := resize(s_t, 11) - resize(s_t(9 downto 2), 11);
                        s_tlo <= v_q;
                        s_dby <= signed(resize(s_by, 11)) - signed(resize(s_ay, 11));
                        s_dbu <= signed(resize(s_bu, 11)) - signed(resize(s_au, 11));
                        s_dbv <= signed(resize(s_bv, 11)) - signed(resize(s_av2, 11));
                        s_st  <= to_unsigned(4, 4);
                    when 4 =>
                        s_bl  <= f_mul(signed('0' & s_vstep_y), s_nln(2 downto 0));
                        s_bh  <= f_mul(signed('0' & s_vstep_y), s_nln(5 downto 3));
                        s_nm1 <= s_nln - 1;
                        s_st  <= to_unsigned(5, 4);
                    when 5 =>
                        -- the band in 1/256 units: half of it, and its height in half units
                        v_b := unsigned(resize(s_bl, 19)) + shift_left(unsigned(resize(s_bh, 19)), 3);
                        s_half  <= v_b(14 downto 1);
                        s_bandh <= v_b(14 downto 7);
                        s_gh2   <= s_gh(4 downto 1);
                        s_st    <= to_unsigned(6, 4);
                    when 6 =>
                        v_h := signed(resize(s_bandh, 9)) - signed(resize(s_gh, 9));
                        if v_h < 2 then
                            s_hh <= to_unsigned(1, 6);
                        elsif v_h > 126 then
                            s_hh <= to_unsigned(63, 6);
                        else
                            s_hh <= unsigned(v_h(6 downto 1));
                        end if;
                        s_st <= to_unsigned(7, 4);
                    when 7 =>
                        -- half widths of strokes one, two and three steps long; three thinner half heights
                        if s_gh2 >= 7 then s_hw1 <= to_unsigned(1, 6); else s_hw1 <= to_unsigned(8, 6) - resize(s_gh2, 6); end if;
                        s_hw2 <= resize(s_stw, 6) - resize(s_gh2, 6);
                        s_hw3 <= resize(s_stw, 6) + 8 - resize(s_gh2, 6);
                        v_x := resize(s_hh & "00", 10) + resize(s_hh & '0', 10);
                        if v_x(9 downto 4) = 0 then s_hhw0 <= to_unsigned(1, 6); else s_hhw0 <= v_x(9 downto 4); end if;
                        v_x := resize(s_hh & "000", 10) + resize(s_hh, 10);
                        if v_x(9 downto 4) = 0 then s_hhw1 <= to_unsigned(1, 6); else s_hhw1 <= v_x(9 downto 4); end if;
                        v_x := resize(s_hh & "0000", 10) - resize(s_hh & '0', 10) - resize(s_hh, 10);
                        if v_x(9 downto 4) = 0 then s_hhw2 <= to_unsigned(1, 6); else s_hhw2 <= v_x(9 downto 4); end if;
                        s_inv <= to_unsigned(C_INV(to_integer(s_hh)), 9);
                        s_phi <= s_phi + resize(s_spd, 10);
                        s_st  <= to_unsigned(8, 4);
                    when 8 =>
                        s_frst <= '1';
                        s_st   <= to_unsigned(0, 4);
                    when others =>
                        null;
                end case;
            end if;
        end if;
    end process;

end architecture dashes;
