-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Spot
-- Author:              czartroniks
--
-- One colour is kept as the camera sees it, and glows. Everything else is
-- printed as a newspaper halftone in one ink. The slider turns the kept
-- colour round the wheel, so each coloured thing in the room lights in turn.
--
-- Engine:
--   key      chroma averaged over four pixels, measured along and across the
--            kept hue's direction: kept where it points the right way,
--            inside the slice (Width) and strong enough; smoothed over eight
--            pixels
--   screen   a turned dot screen: two phases count across and down the
--            screen in virtual 1080-line pixels, a cosine each, their sum
--            against the pixel's luma gives ink or paper (soft edge)
--   mix      print + (kept - print) x key
--   glow     a small store of last field's kept light (cells 32 pixels
--            square), smoothed and blended between cells, in the kept colour
--   output   [1 2 1] on Y, U and V (edges replicated), blanked outside a
--            generated avid (parity-locked start, fixed width)
--
-- Latency: 32 clocks in every mode. processing_delay_clks = 32.
--
-- Register map:
--   registers_in(0)    K1 Width    slice of the colour wheel that is kept
--   registers_in(1)    K2 Dots     dot pitch, 6 .. 24 pixels (1080)
--   registers_in(2)    K3 Glow     how strongly the kept colour spills
--   registers_in(3)    K4 Ink      four ink and paper sets
--   registers_in(4)    K5 Angle    turns the dot screen, 0 .. 90 degrees
--   registers_in(5)    K6 Video    camera strength (contrast and colour)
--   registers_in(6)(0) S7  Key     Keep / Drop
--   registers_in(6)(1) S8  Kept    As Seen / Flat Ink
--   registers_in(6)(2) S9  Screen  Dots / Lines
--   registers_in(6)(3) S10 Glow    Colour / White
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Hue     which colour is kept (0 = red)
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture spot of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 32;
    constant C_N_P : natural := 13;    -- picture ring: written at c4, out at c19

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

    ---------------------------------------------------------------------------
    -- Tables
    --   C_HK   the kept hue's direction in U, V (signed, length 127), 64 hues
    --   C_HT   that hue as a colour: Y gain (0 .. 220) & U & V (signed)
    --   C_ANG  cosine & sine (x 255) of the screen angle, 32 steps of 0 .. 90
    --   C_INVP 65536 / dot pitch, 6 .. 24 virtual pixels in 32 steps
    --   C_COS  31.5 + 31.5 cos, 64 steps a turn
    --   C_INK  paper and ink, 10-bit Y U V (BT.601)
    ---------------------------------------------------------------------------
    type t_hk is array (0 to 63) of natural range 0 to 65535;
    constant C_HK : t_hk := (
        55160, 52597, 50031, 47209, 44641, 41815, 39500, 37440,
        35892, 34600, 33820, 33297, 33029, 33272, 33771, 34525,
        35536, 37060, 38840, 40878, 42918, 44959, 47000, 49298,
        51853, 54664, 57733, 61058, 64385, 1921, 4994, 8069,
        10632, 13195, 15761, 18583, 21151, 23977, 26292, 28352,
        29900, 31192, 31972, 32495, 32763, 32520, 32021, 31267,
        30256, 28732, 26952, 24914, 22874, 20833, 18792, 16494,
        13939, 11128, 8059, 4734, 1407, 63871, 60798, 57723);
    type t_ht is array (0 to 63) of natural range 0 to 16777215;
    constant C_HT : t_ht := (
        6874194, 7462732, 8051270, 8705343, 9293881, 9882418, 10470700, 11059237,
        11647775, 12236312, 12824850, 13151755, 12824835, 12498171, 12236532, 11909612,
        11647972, 11321052, 10994133, 10732493, 10405573, 10078654, 10080186, 10213049,
        10346168, 10413750, 10546613, 10679732, 10812851, 10814897, 10947760, 11080879,
        11213998, 10625460, 10036922, 9382849, 8794311, 8205774, 7617492, 7028955,
        6440417, 5851880, 5263342, 4936437, 5263357, 5590021, 5851660, 6178580,
        6440220, 6767140, 7094059, 7355699, 7682619, 8009538, 8008006, 7875143,
        7742024, 7674442, 7541579, 7408460, 7275341, 7273295, 7140432, 7007313);
    type t_ang is array (0 to 31) of natural range 0 to 65535;
    constant C_ANG : t_ang := (
        65280, 65293, 65049, 64549, 64050, 63294, 62538, 61526,
        60514, 59245, 57720, 56195, 54414, 52632, 50594, 48555,
        46260, 43965, 41669, 39117, 36564, 33755, 30945, 28135,
        25324, 22256, 19188, 16119, 13050, 9724, 6654, 3583);
    type t_invp is array (0 to 31) of natural range 0 to 16383;
    constant C_INVP : t_invp := (
        10923, 10445, 9988, 9551, 9134, 8734, 8352, 7987,
        7638, 7304, 6984, 6679, 6387, 6107, 5840, 5585,
        5341, 5107, 4884, 4670, 4466, 4271, 4084, 3905,
        3734, 3571, 3415, 3266, 3123, 2986, 2856, 2731);
    type t_cos is array (0 to 63) of natural range 0 to 63;
    constant C_COS : t_cos := (
        63, 63, 62, 62, 61, 59, 58, 56, 54, 51, 49, 46, 44, 41, 38, 35,
        32, 28, 25, 22, 19, 17, 14, 12, 9, 7, 5, 4, 2, 1, 1, 0,
        0, 0, 1, 1, 2, 4, 5, 7, 9, 12, 14, 17, 19, 22, 25, 28,
        31, 35, 38, 41, 44, 46, 49, 51, 54, 56, 58, 59, 61, 62, 62, 63);
    type t_ink is array (0 to 3, 0 to 5) of natural range 0 to 1023;   -- paper Y U V, ink Y U V
    constant C_INK : t_ink := (
        (800, 473, 527, 163, 536, 504),
        (800, 503, 513, 253, 706, 438),
        (800, 436, 550, 269, 445, 586),
        (119, 521, 511, 800, 494, 515));

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_px is array (0 to 255) of std_logic_vector(31 downto 0);
    signal r_px : t_px := (others => (others => '0'));    -- the picture, to c19
    signal s_pxq : std_logic_vector(31 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_px : signal is true;

    ---------------------------------------------------------------------------
    -- Glow store: last field's cell averages of q_in (cells 32 pixels wide,
    -- 16 at SD; 32 / 16 / 8 field lines tall), smoothed [1 2 1] both ways as
    -- they are written, read back with a blend between cells (q_out).
    --   r_qa   column sums of the cell row being gathered
    --   r_qf   the finished cell row
    --   r_qp   the two cell rows before it
    --   r_qs   the store, 64 rows x 64 columns
    ---------------------------------------------------------------------------
    type t_q16 is array (0 to 63) of std_logic_vector(15 downto 0);
    type t_q8  is array (0 to 63) of std_logic_vector(7 downto 0);
    type t_qs  is array (0 to 4095) of std_logic_vector(7 downto 0);
    signal r_qa : t_q16 := (others => (others => '0'));
    signal r_qf : t_q8  := (others => (others => '0'));
    signal r_qp : t_q16 := (others => (others => '0'));
    signal r_qs : t_qs  := (others => (others => '0'));
    attribute no_rw_check of r_qa : signal is true;
    attribute no_rw_check of r_qf : signal is true;
    attribute no_rw_check of r_qp : signal is true;
    attribute no_rw_check of r_qs : signal is true;

    signal q_in   : unsigned(7 downto 0) := (others => '0');   -- value, beside q_iav
    signal q_iav  : std_logic := '0';                           -- input-side avid
    signal q_oav  : std_logic := '0';                           -- output-side avid; q_out is one clock behind it
    signal q_out  : unsigned(7 downto 0) := (others => '0');
    signal q_csx  : unsigned(2 downto 0) := "101";              -- log2 cell width
    signal q_csy  : unsigned(2 downto 0) := "101";              -- log2 cell height (field lines)

    -- gather
    signal q_ivd  : std_logic_vector(5 downto 0) := (others => '0');
    signal q_xc   : unsigned(4 downto 0) := (others => '0');
    signal q_cx   : unsigned(5 downto 0) := (others => '0');
    signal q_hs   : unsigned(12 downto 0) := (others => '0');
    signal q_s0, q_s1 : unsigned(7 downto 0) := (others => '0');
    signal q_dp0, q_dp1 : std_logic := '0';
    signal q_dc0, q_dc1 : unsigned(5 downto 0) := (others => '0');
    signal q_aq, q_ar : std_logic_vector(15 downto 0) := (others => '0');
    signal q_awd  : unsigned(12 downto 0) := (others => '0');
    signal q_awe, q_fwe : std_logic := '0';
    signal q_awa  : unsigned(5 downto 0) := (others => '0');
    signal q_fwd  : unsigned(7 downto 0) := (others => '0');
    signal q_ly   : unsigned(4 downto 0) := (others => '0');
    signal q_nc   : unsigned(5 downto 0) := (others => '0');
    signal q_rdone : std_logic := '0';

    -- copy passes
    signal q_fl   : unsigned(1 downto 0) := (others => '0');
    signal q_run, q_flush, q_frow : std_logic := '0';
    signal q_k    : unsigned(6 downto 0) := (others => '0');
    signal q_wrow : unsigned(5 downto 0) := (others => '0');
    signal q_fq   : std_logic_vector(7 downto 0) := (others => '0');
    signal q_pq   : std_logic_vector(15 downto 0) := (others => '0');
    signal q_cv   : std_logic_vector(4 downto 0) := (others => '0');
    signal q_cin  : std_logic_vector(4 downto 0) := (others => '0');   -- this step has a column to read
    type t_qk is array (0 to 4) of unsigned(6 downto 0);
    signal q_ck   : t_qk := (others => (others => '0'));
    signal q_f1, q_p1a, q_p1b : unsigned(7 downto 0) := (others => '0');
    signal q_sv, q_sv1, q_sv2 : unsigned(7 downto 0) := (others => '0');
    signal q_pwe  : std_logic := '0';
    signal q_pwa  : unsigned(5 downto 0) := (others => '0');
    signal q_pwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal q_swe  : std_logic := '0';
    signal q_swa  : unsigned(11 downto 0) := (others => '0');
    signal q_swd  : unsigned(7 downto 0) := (others => '0');

    -- read back
    signal q_oavd : std_logic := '0';
    signal q_p    : unsigned(10 downto 0) := (others => '0');
    signal q_y0   : unsigned(5 downto 0) := (others => '0');
    signal q_fy   : unsigned(4 downto 0) := (others => '0');
    signal q_xq   : unsigned(4 downto 0) := (others => '0');
    signal q_fs   : unsigned(3 downto 0) := (others => '0');
    signal q_fk   : unsigned(5 downto 0) := (others => '0');
    signal q_pre  : unsigned(1 downto 0) := (others => '0');
    signal q_ra   : unsigned(11 downto 0) := (others => '0');
    signal q_sq   : std_logic_vector(7 downto 0) := (others => '0');
    signal q_a, q_b : unsigned(7 downto 0) := (others => '0');
    signal q_df   : signed(8 downto 0) := (others => '0');
    signal q_m    : signed(13 downto 0) := (others => '0');
    signal q_v1, q_vn : unsigned(7 downto 0) := (others => '0');
    signal q_acc  : unsigned(12 downto 0) := (others => '0');
    signal q_d    : signed(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_xc      : unsigned(1 downto 0) := (others => '0');          -- 0 = 1080, 1 = 720, 2 = SD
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
    -- Pixel path ("cN" = N clocks after data_in; g_avid is c4, s_av(k) is c(4+k))
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v : unsigned(9 downto 0) := (others => '0');
    signal s2_y, s2_u, s2_v : unsigned(9 downto 0) := (others => '0');
    signal s3_yl, s3_yh, s3_ul, s3_uh, s3_vl, s3_vh : signed(13 downto 0) := (others => '0');
    signal s4_y, s4_u, s4_v : unsigned(9 downto 0) := (others => '0');
    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 31) := (others => (others => '0'));
    signal s_av   : std_logic_vector(27 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_wp   : unsigned(7 downto 0) := (others => '0');

    -- key
    signal s5r_u, s5r_v : unsigned(9 downto 0) := (others => '0');
    signal s5_u2, s6_u2, s7_u2, s5_v2, s6_v2, s7_v2 : unsigned(10 downto 0) := (others => '0');
    signal s6_bu, s6_bv : unsigned(11 downto 0) := (others => '0');
    signal s7_cu, s7_cv, s7_nu, s7_nv : signed(9 downto 0) := (others => '0');
    signal s8_l1, s8_l2, s8_l3, s8_l4 : signed(13 downto 0) := (others => '0');
    signal s8_h1, s8_h2, s8_h3, s8_h4 : signed(12 downto 0) := (others => '0');
    signal s9_p1, s9_p2, s9_p3, s9_p4 : signed(10 downto 0) := (others => '0');
    signal s10_al, s10_ac : signed(11 downto 0) := (others => '0');
    signal s11_aw : signed(16 downto 0) := (others => '0');
    signal s11_ab : unsigned(11 downto 0) := (others => '0');
    signal s11_al : signed(11 downto 0) := (others => '0');
    signal s12_k1, s12_k2, s13_k : unsigned(4 downto 0) := (others => '0');
    type t_k5 is array (0 to 7) of unsigned(4 downto 0);
    signal s_kd   : t_k5 := (others => (others => '0'));
    signal s14_ks : unsigned(7 downto 0) := (others => '0');

    -- screen
    signal s_pu, s_pv : unsigned(15 downto 0) := (others => '0');
    signal s17_cu, s17_cv : unsigned(5 downto 0) := (others => '0');
    signal s18_dot, s19_dot : unsigned(6 downto 0) := (others => '0');

    -- mix
    signal s19_y, s19_u, s19_v : unsigned(9 downto 0) := (others => '0');
    signal s20_a  : unsigned(2 downto 0) := (others => '0');
    signal s20_ky, s20_ku, s20_kv : unsigned(9 downto 0) := (others => '0');
    signal s20_k  : unsigned(4 downto 0) := (others => '0');
    signal s20_gi : unsigned(7 downto 0) := (others => '0');
    signal s21_py, s21_pu, s21_pv : unsigned(9 downto 0) := (others => '0');
    signal s21_ky, s21_ku, s21_kv : unsigned(9 downto 0) := (others => '0');
    signal s21_k, s22_k : unsigned(4 downto 0) := (others => '0');
    signal s22_dy, s22_du, s22_dv : signed(10 downto 0) := (others => '0');
    signal s22_py, s22_pu, s22_pv : unsigned(9 downto 0) := (others => '0');
    signal s23_my, s23_mu, s23_mv : signed(15 downto 0) := (others => '0');
    signal s23_py, s23_pu, s23_pv : unsigned(9 downto 0) := (others => '0');
    signal s24_y, s24_u, s24_v : signed(11 downto 0) := (others => '0');
    signal s25_gl : unsigned(7 downto 0) := (others => '0');
    signal s25_y, s25_u, s25_v : signed(11 downto 0) := (others => '0');
    signal s26_yl, s26_yh : signed(12 downto 0) := (others => '0');
    signal s26_ul, s26_uh, s26_vl, s26_vh : signed(11 downto 0) := (others => '0');
    signal s26_y, s26_u, s26_v : signed(11 downto 0) := (others => '0');
    signal s27_y, s27_u, s27_v : signed(13 downto 0) := (others => '0');
    signal s28_y, s28_u, s28_v : unsigned(9 downto 0) := (others => '0');
    signal s29_y, s29_u, s29_v : unsigned(9 downto 0) := (others => '0');
    signal s30_y, s30_u, s30_v : unsigned(9 downto 0) := (others => '0');
    signal s30_py, s30_pu, s30_pv : unsigned(9 downto 0) := (others => '0');
    signal s31_y, s31_u, s31_v : unsigned(9 downto 0) := (others => '0');
    signal s31_av : std_logic := '0';

    ---------------------------------------------------------------------------
    -- Controls and the field / line sequencer
    ---------------------------------------------------------------------------
    signal s_cv   : std_logic := '0';
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6 : unsigned(9 downto 0) := (others => '0');
    signal s_g12  : unsigned(12 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_gain : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_w    : unsigned(4 downto 0) := to_unsigned(4, 5);
    signal s_k3   : unsigned(3 downto 0) := (others => '0');
    signal s_hkq  : unsigned(15 downto 0) := (others => '0');
    signal s_htq  : unsigned(23 downto 0) := (others => '0');
    signal s_anq  : unsigned(15 downto 0) := (others => '0');
    signal s_ipq  : unsigned(13 downto 0) := (others => '0');
    signal s_kum, s_kvm : unsigned(6 downto 0) := (others => '0');
    signal s_kun, s_kvn : std_logic := '0';
    signal s_ty   : unsigned(7 downto 0) := (others => '0');
    signal s_tu, s_tv : signed(7 downto 0) := (others => '0');
    signal s_ppy, s_ppu, s_ppv : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_idy, s_idu, s_idv : signed(10 downto 0) := (others => '0');
    signal s_fcq  : unsigned(11 downto 0) := (others => '0');

    signal s_st   : unsigned(4 downto 0) := (others => '0');
    signal s_cl, s_ch, s_sl, s_sh : signed(18 downto 0) := (others => '0');
    signal s_dc, s_ds : unsigned(13 downto 0) := (others => '0');       -- phase a virtual pixel, along the two screen axes
    signal s_dcr, s_dsr : unsigned(14 downto 0) := (others => '0');     -- the same a real pixel
    signal s_pu0, s_pv0 : unsigned(15 downto 0) := (others => '0');
    signal s_vyl  : unsigned(18 downto 0) := (others => '0');
    signal s_n    : unsigned(3 downto 0) := (others => '0');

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
                    s_xc <= "10"; s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11); q_csx <= "100";
                when 5 | 6 | 14 =>
                    s_xc <= "01"; s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11); q_csx <= "101";
                when others =>
                    s_xc <= "00"; s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11); q_csx <= "101";
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8          => q_csy <= "011";     -- 480i, 576i
                when 1 | 2 | 10 | 4 | 12 => q_csy <= "100"; -- 1080i, 480p, 576p
                when others         => q_csy <= "101";     -- 1080p, 720p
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
    p_pix : process(clk)
        variable v_ls : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
        variable v_e  : signed(10 downto 0);
        variable v_q  : signed(17 downto 0);
        variable v_r  : signed(11 downto 0);
        variable v_b  : unsigned(11 downto 0);
        variable v_p  : signed(17 downto 0);
        variable v_m  : signed(17 downto 0);
        variable v_s  : signed(11 downto 0);
        variable v_ks : unsigned(8 downto 0);
        variable v_e9 : unsigned(9 downto 0);
        variable v_y7 : unsigned(7 downto 0);
        variable v_d  : signed(8 downto 0);
        variable v_c  : signed(11 downto 0);
        variable v_g1, v_g2, v_g3 : signed(10 downto 0);
        variable v_pr : signed(12 downto 0);
        variable v_gp : signed(13 downto 0);
        variable v_gm : signed(12 downto 0);
        variable v_yy : signed(16 downto 0);
        variable v_cc : signed(15 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_f  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- c1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 31 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(26 downto 1) & g_avid;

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

            -- virtual coordinates (1080-line units) for the Osc source
            v_ls := g_avid and not s_av(1);
            if v_ls = '1' then
                s_vx <= (others => '0');
                if s_nav(10) = '1' then
                    s_vy <= (others => '0');
                else
                    s_vy <= s_vy + resize(s_vstep_y, 19);
                end if;
            else
                s_vx <= s_vx + resize(s_vstep_x, 13);
            end if;
            v_yi := resize(s_vy(18 downto 8), 12);
            s_o1 <= v_yi + resize(s_fcq(11 downto 2), 12);
            s_o2 <= v_yi - resize(s_fcq(11 downto 1), 12);

            -- c2: the source. Osc = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            if v_u2(9) = '1' then v_t4 := not v_u2(8 downto 1); else v_t4 := v_u2(8 downto 1); end if;
            if v_u1(10) = '1' then v_t5 := not v_u1(9 downto 2); else v_t5 := v_u1(9 downto 2); end if;
            if s_sw(4) = '1' then
                s2_y <= to_unsigned(64, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10);
                s2_u <= to_unsigned(256, 10) + resize(v_t4 & '0', 10);
                s2_v <= to_unsigned(256, 10) + resize(v_t5 & '0', 10);
            else
                s2_y <= s1_y;
                s2_u <= s1_u;
                s2_v <= s1_v;
            end if;

            -- c3, c4: camera strength, (x - 512) * gain / 32 + 512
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
            s_wp <= s_wp + 1;

            -- c5 .. c7: chroma over four pixels, about neutral; its negative
            s5r_u <= s4_u;
            s5r_v <= s4_v;
            s5_u2 <= resize(s4_u, 11) + resize(s5r_u, 11);
            s5_v2 <= resize(s4_v, 11) + resize(s5r_v, 11);
            s6_u2 <= s5_u2; s7_u2 <= s6_u2;
            s6_v2 <= s5_v2; s7_v2 <= s6_v2;
            s6_bu <= resize(s5_u2, 12) + resize(s7_u2, 12);
            s6_bv <= resize(s5_v2, 12) + resize(s7_v2, 12);
            s7_cu <= signed(s6_bu(11 downto 2)) + to_signed(-512, 10);
            s7_cv <= signed(s6_bv(11 downto 2)) + to_signed(-512, 10);
            s7_nu <= to_signed(-512, 10) - signed(s6_bu(11 downto 2));
            s7_nv <= to_signed(-512, 10) - signed(s6_bv(11 downto 2));

            -- c8, c9: along = c . k, across = c x k (k = the kept hue's direction, as size and sign)
            if s_kun = '0' then
                s8_l1 <= f_mul(s7_cu, s_kum(3 downto 0)); s8_h1 <= f_mul(s7_cu, s_kum(6 downto 4));
                s8_l4 <= f_mul(s7_cv, s_kum(3 downto 0)); s8_h4 <= f_mul(s7_cv, s_kum(6 downto 4));
            else
                s8_l1 <= f_mul(s7_nu, s_kum(3 downto 0)); s8_h1 <= f_mul(s7_nu, s_kum(6 downto 4));
                s8_l4 <= f_mul(s7_nv, s_kum(3 downto 0)); s8_h4 <= f_mul(s7_nv, s_kum(6 downto 4));
            end if;
            if s_kvn = '0' then
                s8_l2 <= f_mul(s7_cv, s_kvm(3 downto 0)); s8_h2 <= f_mul(s7_cv, s_kvm(6 downto 4));
                s8_l3 <= f_mul(s7_cu, s_kvm(3 downto 0)); s8_h3 <= f_mul(s7_cu, s_kvm(6 downto 4));
            else
                s8_l2 <= f_mul(s7_nv, s_kvm(3 downto 0)); s8_h2 <= f_mul(s7_nv, s_kvm(6 downto 4));
                s8_l3 <= f_mul(s7_nu, s_kvm(3 downto 0)); s8_h3 <= f_mul(s7_nu, s_kvm(6 downto 4));
            end if;
            v_p := resize(s8_l1, 18) + shift_left(resize(s8_h1, 18), 4); s9_p1 <= v_p(17 downto 7);
            v_p := resize(s8_l2, 18) + shift_left(resize(s8_h2, 18), 4); s9_p2 <= v_p(17 downto 7);
            v_p := resize(s8_l3, 18) + shift_left(resize(s8_h3, 18), 4); s9_p3 <= v_p(17 downto 7);
            v_p := resize(s8_l4, 18) + shift_left(resize(s8_h4, 18), 4); s9_p4 <= v_p(17 downto 7);
            -- c10
            s10_al <= resize(s9_p1, 12) + resize(s9_p2, 12);
            s10_ac <= resize(s9_p3, 12) - resize(s9_p4, 12);
            -- c11: along x Width; |across|
            s11_aw <= f_mul(s10_al, s_w);
            s11_ab <= unsigned(abs(s10_ac));
            s11_al <= s10_al;
            -- c12: inside the slice (soft), strong enough (soft)
            v_m := resize(s11_aw, 18) - signed(resize(s11_ab & "000", 18));
            if v_m < 0 then
                s12_k1 <= (others => '0');
            elsif v_m(17 downto 4) > 16 then
                s12_k1 <= to_unsigned(16, 5);
            else
                s12_k1 <= unsigned(v_m(8 downto 4));
            end if;
            v_s := s11_al - 24;
            if v_s < 0 then
                s12_k2 <= (others => '0');
            elsif v_s(11 downto 1) > 16 then
                s12_k2 <= to_unsigned(16, 5);
            else
                s12_k2 <= unsigned(v_s(5 downto 1));
            end if;
            -- c13: the smaller; Drop turns it over
            if s12_k1 < s12_k2 then
                if s_sw(0) = '1' then s13_k <= to_unsigned(16, 5) - s12_k1; else s13_k <= s12_k1; end if;
            else
                if s_sw(0) = '1' then s13_k <= to_unsigned(16, 5) - s12_k2; else s13_k <= s12_k2; end if;
            end if;
            -- c14: sum over eight pixels (emptied outside the line)
            s_kd(0) <= s13_k;
            for i in 1 to 7 loop
                s_kd(i) <= s_kd(i - 1);
            end loop;
            if s_av(9) = '0' then
                s14_ks <= (others => '0');
                for i in 0 to 7 loop
                    s_kd(i) <= (others => '0');
                end loop;
            else
                v_ks   := resize(s14_ks, 9) + resize(s13_k, 9) - resize(s_kd(7), 9);
                s14_ks <= v_ks(7 downto 0);
            end if;

            -- c16 .. c19: the dot screen
            if s_av(12) = '0' then
                s_pu <= s_pu0;
                s_pv <= s_pv0;
            else
                s_pu <= s_pu + resize(s_dcr, 16);
                s_pv <= s_pv - resize(s_dsr, 16);
            end if;
            s17_cu  <= to_unsigned(C_COS(to_integer(s_pu(15 downto 10))), 6);
            s17_cv  <= to_unsigned(C_COS(to_integer(s_pv(15 downto 10))), 6);
            if s_sw(2) = '1' then
                s18_dot <= s17_cu & '0';
            else
                s18_dot <= resize(s17_cu, 7) + resize(s17_cv, 7);
            end if;
            s19_dot <= s18_dot;

            -- c19: the picture, out of its ring
            s19_y <= unsigned(s_pxq(29 downto 20));
            s19_u <= unsigned(s_pxq(19 downto 10));
            s19_v <= unsigned(s_pxq(9 downto 0));

            -- c20: ink amount 0 .. 4 (soft edge of the dot); the kept colour; kept light for the glow
            if s19_y > 64 then v_e9 := s19_y - 64; else v_e9 := (others => '0'); end if;
            v_y7 := resize(v_e9(9 downto 3), 8) + resize(v_e9(9 downto 6), 8);
            v_d  := signed(resize(s19_dot, 9)) - signed(resize(v_y7, 9)) + 8;
            if v_d < 0 then
                s20_a <= "000";
            elsif v_d > 19 then
                s20_a <= "100";
            else
                s20_a <= unsigned(v_d(4 downto 2));
            end if;
            if s_sw(1) = '1' then
                s20_ky <= resize(s_ty & "00", 10) + 64;
                s20_ku <= unsigned(resize(shift_left(resize(s_tu, 11), 2), 10) + to_signed(-512, 10));
                s20_kv <= unsigned(resize(shift_left(resize(s_tv, 11), 2), 10) + to_signed(-512, 10));
            else
                s20_ky <= s19_y;
                v_c := signed(resize(s19_u, 12)) - 512;
                v_c := v_c + shift_right(v_c, 1) + 512;
                s20_ku <= f_clamp10(v_c);
                v_c := signed(resize(s19_v, 12)) - 512;
                v_c := v_c + shift_right(v_c, 1) + 512;
                s20_kv <= f_clamp10(v_c);
            end if;
            s20_k <= s14_ks(7 downto 3);
            v_gp  := f_mul(signed('0' & v_e9(9 downto 2)), s14_ks(7 downto 3));
            s20_gi <= unsigned(v_gp(11 downto 4));

            -- c21: the print: paper + ink amount x (ink - paper)
            if s20_a(2) = '1' then v_g1 := s_idy; else v_g1 := (others => '0'); end if;
            if s20_a(1) = '1' then v_g2 := shift_right(s_idy, 1); else v_g2 := (others => '0'); end if;
            if s20_a(0) = '1' then v_g3 := shift_right(s_idy, 2); else v_g3 := (others => '0'); end if;
            v_pr := signed(resize(s_ppy, 13)) + resize(v_g1, 13) + resize(v_g2, 13) + resize(v_g3, 13);
            s21_py <= unsigned(v_pr(9 downto 0));
            if s20_a(2) = '1' then v_g1 := s_idu; else v_g1 := (others => '0'); end if;
            if s20_a(1) = '1' then v_g2 := shift_right(s_idu, 1); else v_g2 := (others => '0'); end if;
            if s20_a(0) = '1' then v_g3 := shift_right(s_idu, 2); else v_g3 := (others => '0'); end if;
            v_pr := signed(resize(s_ppu, 13)) + resize(v_g1, 13) + resize(v_g2, 13) + resize(v_g3, 13);
            s21_pu <= unsigned(v_pr(9 downto 0));
            if s20_a(2) = '1' then v_g1 := s_idv; else v_g1 := (others => '0'); end if;
            if s20_a(1) = '1' then v_g2 := shift_right(s_idv, 1); else v_g2 := (others => '0'); end if;
            if s20_a(0) = '1' then v_g3 := shift_right(s_idv, 2); else v_g3 := (others => '0'); end if;
            v_pr := signed(resize(s_ppv, 13)) + resize(v_g1, 13) + resize(v_g2, 13) + resize(v_g3, 13);
            s21_pv <= unsigned(v_pr(9 downto 0));
            s21_ky <= s20_ky; s21_ku <= s20_ku; s21_kv <= s20_kv;
            s21_k  <= s20_k;

            -- c22 .. c24: print + (kept - print) x key / 16
            s22_dy <= signed(resize(s21_ky, 11)) - signed(resize(s21_py, 11));
            s22_du <= signed(resize(s21_ku, 11)) - signed(resize(s21_pu, 11));
            s22_dv <= signed(resize(s21_kv, 11)) - signed(resize(s21_pv, 11));
            s22_py <= s21_py; s22_pu <= s21_pu; s22_pv <= s21_pv;
            s22_k  <= s21_k;
            s23_my <= f_mul(s22_dy, s22_k);
            s23_mu <= f_mul(s22_du, s22_k);
            s23_mv <= f_mul(s22_dv, s22_k);
            s23_py <= s22_py; s23_pu <= s22_pu; s23_pv <= s22_pv;
            s24_y  <= signed(resize(s23_py, 12)) + resize(shift_right(s23_my, 4), 12);
            s24_u  <= signed(resize(s23_pu, 12)) + resize(shift_right(s23_mu, 4), 12);
            s24_v  <= signed(resize(s23_pv, 12)) + resize(shift_right(s23_mv, 4), 12);

            -- c25: glow x Glow / 8
            v_gm := f_mul(signed('0' & q_out), s_k3);
            if v_gm(12 downto 3) > 255 then
                s25_gl <= to_unsigned(255, 8);
            else
                s25_gl <= unsigned(v_gm(10 downto 3));
            end if;
            s25_y <= s24_y; s25_u <= s24_u; s25_v <= s24_v;

            -- c26, c27: the glow in the kept colour (or white)
            s26_yl <= f_mul(signed('0' & s_ty), s25_gl(3 downto 0));
            s26_yh <= f_mul(signed('0' & s_ty), s25_gl(7 downto 4));
            s26_ul <= f_mul(s_tu, s25_gl(3 downto 0));
            s26_uh <= f_mul(s_tu, s25_gl(7 downto 4));
            s26_vl <= f_mul(s_tv, s25_gl(3 downto 0));
            s26_vh <= f_mul(s_tv, s25_gl(7 downto 4));
            s26_y <= s25_y; s26_u <= s25_u; s26_v <= s25_v;
            v_yy  := resize(s26_yl, 17) + shift_left(resize(s26_yh, 17), 4);
            s27_y <= resize(shift_right(v_yy, 6), 14) + resize(s26_y, 14);
            v_cc  := resize(s26_ul, 16) + shift_left(resize(s26_uh, 16), 4);
            s27_u <= resize(shift_right(v_cc, 6), 14) + resize(s26_u, 14);
            v_cc  := resize(s26_vl, 16) + shift_left(resize(s26_vh, 16), 4);
            s27_v <= resize(shift_right(v_cc, 6), 14) + resize(s26_v, 14);

            -- c28: clamps
            if s27_y > 940 then
                s28_y <= to_unsigned(940, 10);
            elsif s27_y < 64 then
                s28_y <= to_unsigned(64, 10);
            else
                s28_y <= unsigned(s27_y(9 downto 0));
            end if;
            s28_u <= f_clamp10(s27_u);
            s28_v <= f_clamp10(s27_v);

            -- c30: [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
            s29_y <= s28_y; s29_u <= s28_u; s29_v <= s28_v;
            s30_py <= s29_y; s30_pu <= s29_u; s30_pv <= s29_v;
            if s_av(24) = '1' then v_nx := s28_y; else v_nx := s29_y; end if;
            if s_av(26) = '1' then v_pv := s30_py; else v_pv := s29_y; end if;
            v_f := resize(v_nx, 12) + resize(s29_y & '0', 12) + resize(v_pv, 12) + 2;
            s30_y <= v_f(11 downto 2);
            if s_av(24) = '1' then v_nx := s28_u; else v_nx := s29_u; end if;
            if s_av(26) = '1' then v_pv := s30_pu; else v_pv := s29_u; end if;
            v_f := resize(v_nx, 12) + resize(s29_u & '0', 12) + resize(v_pv, 12) + 2;
            s30_u <= v_f(11 downto 2);
            if s_av(24) = '1' then v_nx := s28_v; else v_nx := s29_v; end if;
            if s_av(26) = '1' then v_pv := s30_pv; else v_pv := s29_v; end if;
            v_f := resize(v_nx, 12) + resize(s29_v & '0', 12) + resize(v_pv, 12) + 2;
            s30_v <= v_f(11 downto 2);

            -- c31: one more stage (latency a multiple of four)
            s31_y <= s30_y; s31_u <= s30_u; s31_v <= s30_v;
            s31_av <= s_av(26);

            -- c32: gate
            if s31_av = '1' then
                s_out.y <= std_logic_vector(s31_y);
                s_out.u <= std_logic_vector(s31_v);
                s_out.v <= std_logic_vector(s31_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s31_av;
            s_out.field_n <= s_sy(31)(2);
            s_out.vsync_n <= s_sy(31)(1);
            s_out.hsync_n <= s_sy(31)(0);
        end if;
    end process;

    data_out <= s_out;

    q_in  <= s20_gi;
    q_iav <= s_av(16);
    q_oav <= s_av(19);

    p_rpx : process(clk)
    begin
        if rising_edge(clk) then
            r_px(to_integer(s_wp)) <= "00" & std_logic_vector(s4_y) & std_logic_vector(s4_u) & std_logic_vector(s4_v);
            s_pxq <= r_px(to_integer(s_wp - C_N_P));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Glow store, gather: the sum of each cell along the line, added to the
    -- cell's column sum (read, re-register, add, write: one block RAM)
    ---------------------------------------------------------------------------
    p_qacc : process(clk)
        variable v_sum : unsigned(12 downto 0);
        variable v_new : unsigned(12 downto 0);
        variable v_last : boolean;
        variable v_ch1 : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            q_ivd <= q_ivd(4 downto 0) & q_iav;
            if q_csx = 5 then v_last := (q_xc = 31); else v_last := (q_xc(3 downto 0) = 15); end if;
            case q_csy is
                when "101"  => v_ch1 := to_unsigned(31, 5);
                when "100"  => v_ch1 := to_unsigned(15, 5);
                when others => v_ch1 := to_unsigned(7, 5);
            end case;

            -- a0
            q_dp0 <= '0';
            v_sum := q_hs + resize(q_in, 13);
            if q_iav = '1' then
                if v_last then
                    q_xc  <= (others => '0');
                    q_hs  <= (others => '0');
                    q_dp0 <= '1';
                    q_dc0 <= q_cx;
                    if q_csx = 5 then q_s0 <= v_sum(12 downto 5); else q_s0 <= v_sum(11 downto 4); end if;
                    if q_cx /= 63 then q_cx <= q_cx + 1; end if;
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
            if q_ly = v_ch1 then
                q_fwe <= q_dp1;
            end if;
            case q_csy is
                when "101"  => q_fwd <= v_new(12 downto 5);
                when "100"  => q_fwd <= v_new(11 downto 4);
                when others => q_fwd <= v_new(10 downto 3);
            end case;

            -- the end of a line (6 clocks after it, so the last cell is through)
            q_rdone <= '0';
            if q_ivd(5) = '1' and q_ivd(4) = '0' then
                q_nc <= q_cx;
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
                r_qf(to_integer(q_awa)) <= std_logic_vector(q_fwd);
            end if;
            q_fq <= r_qf(to_integer(q_k(5 downto 0)));
        end if;
    end process;

    p_rqp : process(clk)
    begin
        if rising_edge(clk) then
            if q_pwe = '1' then
                r_qp(to_integer(q_pwa)) <= q_pwd;
            end if;
            q_pq <= r_qp(to_integer(q_k(5 downto 0)));
        end if;
    end process;

    p_rqs : process(clk)
    begin
        if rising_edge(clk) then
            if q_swe = '1' then
                r_qs(to_integer(q_swa)) <= std_logic_vector(q_swd);
            end if;
            q_sq <= r_qs(to_integer(q_ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Glow store, copy pass: when a cell row is finished, the row before it
    -- goes to the store smoothed [1 2 1] down (with its two neighbours) and
    -- [1 2 1] along. Three more passes at the end of the field write the
    -- last rows (the bottom row repeated).
    ---------------------------------------------------------------------------
    p_qcopy : process(clk)
        variable v_fin, v_m1, v_m2 : unsigned(7 downto 0);
        variable v_s : unsigned(9 downto 0);
        variable v_cur : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                q_fl <= "11";
            end if;
            if q_run = '0' then
                if q_rdone = '1' then
                    q_run <= '1'; q_flush <= '0'; q_k <= (others => '0');
                elsif q_fl /= 0 then
                    q_run <= '1'; q_flush <= '1'; q_k <= (others => '0');
                    q_fl  <= q_fl - 1;
                end if;
            else
                if q_k = resize(q_nc, 7) + 1 then
                    q_run <= '0';
                end if;
                q_k <= q_k + 1;
            end if;

            -- c0: r_qf / r_qp read (address q_k)
            q_cv  <= q_cv(3 downto 0) & q_run;
            q_ck(0) <= q_k;
            for i in 1 to 4 loop
                q_ck(i) <= q_ck(i - 1);
            end loop;
            if q_run = '1' and q_k < resize(q_nc, 7) then
                q_cin <= q_cin(3 downto 0) & '1';
            else
                q_cin <= q_cin(3 downto 0) & '0';
            end if;
            -- c1: re-register
            q_f1  <= unsigned(q_fq);
            q_p1a <= unsigned(q_pq(15 downto 8));     -- the row before
            q_p1b <= unsigned(q_pq(7 downto 0));      -- the row before that
            -- c2: down the screen
            if q_flush = '1' then v_fin := q_p1a; else v_fin := q_f1; end if;
            if q_frow = '1' and q_flush = '0' then
                v_m1 := v_fin; v_m2 := v_fin;
            else
                v_m1 := q_p1a; v_m2 := q_p1b;
            end if;
            v_s  := resize(v_m2, 10) + resize(v_m1 & '0', 10) + resize(v_fin, 10) + 2;
            q_sv <= v_s(9 downto 2);
            q_pwe <= q_cv(1) and q_cin(1);
            q_pwa <= q_ck(1)(5 downto 0);
            q_pwd <= std_logic_vector(v_fin) & std_logic_vector(v_m1);
            -- c3: along the line (ends repeated); column k - 1 goes to the store
            if q_cin(2) = '1' then v_cur := q_sv; else v_cur := q_sv1; end if;
            q_swe <= '0';
            if q_cv(2) = '1' then
                if q_ck(2) = 0 then
                    q_sv1 <= v_cur;
                    q_sv2 <= v_cur;
                else
                    v_s   := resize(q_sv2, 10) + resize(q_sv1 & '0', 10) + resize(v_cur, 10) + 2;
                    q_swd <= v_s(9 downto 2);
                    q_swa <= q_wrow & resize(q_ck(2) - 1, 6);
                    if q_frow = '0' or q_flush = '1' then
                        q_swe <= '1';
                    end if;
                    q_sv2 <= q_sv1;
                    q_sv1 <= v_cur;
                end if;
            end if;
            -- the end of a pass
            if q_cv(3) = '1' and q_cv(2) = '0' then
                if q_frow = '0' or q_flush = '1' then
                    q_wrow <= q_wrow + 1;
                end if;
                if q_flush = '0' then
                    q_frow <= '0';
                elsif q_fl = 0 then
                    q_frow <= '1';
                    q_wrow <= (others => '0');
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Glow store, read back: for every cell column of the line, the two rows
    -- above and below blended by the line's place between them; along the line
    -- a straight ramp between one column's value and the next
    ---------------------------------------------------------------------------
    p_qrd : process(clk)
        variable v_prow : unsigned(5 downto 0);
        variable v_bnd  : boolean;
        variable v_go   : boolean;
        variable v_r    : signed(10 downto 0);
        variable v_res  : unsigned(7 downto 0);
        variable v_dd   : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            q_oavd <= q_oav;
            v_go := false;

            -- line number + half a cell -> the row above and the blend
            if s_fld = '1' then
                case q_csy is
                    when "101"  => q_p <= to_unsigned(16, 11);
                    when "100"  => q_p <= to_unsigned(8, 11);
                    when others => q_p <= to_unsigned(4, 11);
                end case;
                q_pre <= "11";
            elsif q_oavd = '1' and q_oav = '0' then
                q_p   <= q_p + 1;
                q_pre <= "11";
            end if;
            case q_csy is
                when "101"  => v_prow := q_p(10 downto 5); q_fy <= q_p(4 downto 0);
                when "100"  => v_prow := q_p(9 downto 4);  q_fy <= q_p(3 downto 0) & '0';
                when others => v_prow := q_p(8 downto 3);  q_fy <= q_p(2 downto 0) & "00";
            end case;
            if v_prow = 0 then
                q_y0 <= (others => '0');
                q_fy <= (others => '0');
            else
                q_y0 <= v_prow - 1;
            end if;

            -- before the line: columns 0 and 1
            if q_pre = "11" and q_fs = 0 then
                q_pre <= "10"; q_fk <= to_unsigned(0, 6); v_go := true;
            elsif q_pre = "10" and q_fs = 0 then
                q_pre <= "01"; q_fk <= to_unsigned(1, 6); v_go := true;
            end if;

            -- along the line
            if q_csx = 5 then v_bnd := (q_xq = 0); else v_bnd := (q_xq(3 downto 0) = 0); end if;
            v_dd := signed(resize(q_vn, 10)) - signed(resize(q_v1, 10));
            if q_oav = '1' then
                q_xq <= q_xq + 1;
                if v_bnd then
                    q_acc <= q_v1 & "00000";
                    if q_csx = 5 then q_d <= v_dd; else q_d <= shift_left(v_dd, 1); end if;
                    q_v1  <= q_vn;
                    q_fk  <= q_fk + 1;
                    v_go  := true;
                else
                    q_acc <= unsigned(signed(q_acc) + resize(q_d, 13));
                end if;
            else
                if q_csx = 5 then q_xq <= to_unsigned(16, 5); else q_xq <= to_unsigned(8, 5); end if;
                if q_pre = "00" or q_pre = "01" then
                    q_acc <= q_v1 & "00000";
                end if;
                q_d <= (others => '0');
            end if;

            -- one column: two reads, the blend
            v_r   := signed(resize(q_a, 11)) + resize(shift_right(q_m, 5), 11);
            v_res := unsigned(v_r(7 downto 0));
            case to_integer(q_fs) is
                when 1 => q_ra <= q_y0 & q_fk;             q_fs <= q_fs + 1;
                when 2 =>                                  q_fs <= q_fs + 1;
                when 3 => q_ra <= (q_y0 + 1) & q_fk;       q_fs <= q_fs + 1;
                when 4 => q_a  <= unsigned(q_sq);          q_fs <= q_fs + 1;
                when 5 =>                                  q_fs <= q_fs + 1;
                when 6 => q_b  <= unsigned(q_sq);          q_fs <= q_fs + 1;
                when 7 => q_df <= signed(resize(q_b, 9)) - signed(resize(q_a, 9)); q_fs <= q_fs + 1;
                when 8 => q_m  <= f_mul(q_df, q_fy);       q_fs <= q_fs + 1;
                when 9 =>
                    if q_pre = "10" then
                        q_v1 <= v_res;
                    else
                        q_vn <= v_res;
                    end if;
                    if q_pre = "01" then q_pre <= "00"; end if;
                    q_fs <= (others => '0');
                when others => null;
            end case;
            if v_go then
                q_fs <= to_unsigned(1, 4);
            end if;
        end if;
    end process;
    q_out <= q_acc(12 downto 5);

    ---------------------------------------------------------------------------
    -- Sequencer. Every field: knobs, the kept hue, inks, the screen's steps.
    -- Every line (at the end of the screen's line): the next line's phases.
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_z   : integer range 0 to 3;
        variable v_m   : signed(22 downto 0);
        variable v_vy  : unsigned(18 downto 0);
    begin
        if rising_edge(clk) then
            s_hkq <= to_unsigned(C_HK(to_integer(s_g12(12 downto 7))), 16);
            s_htq <= to_unsigned(C_HT(to_integer(s_g12(12 downto 7))), 24);
            s_anq <= to_unsigned(C_ANG(to_integer(s_h5(9 downto 5))), 16);
            s_ipq <= to_unsigned(C_INVP(to_integer(s_h2(9 downto 5))), 14);
            v_z   := to_integer(s_h4(9 downto 8));

            if s_fld = '1' then
                -- knobs. Width, Dots, Glow, Ink, Angle and Video hold inside +-3 counts (they follow freely
                -- for the first 15 fields); Hue glides an eighth of the way a field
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
                if s_nf /= 15 then s_nf <= s_nf + 1; end if;
                if s_cv = '0' then
                    s_g12 <= unsigned(registers_in(7)) & "000";
                else
                    s_g12 <= f_glide(unsigned(registers_in(7)), s_g12);
                end if;
                s_cv  <= '1';
                s_sw  <= registers_in(6)(4 downto 0);
                s_fcq <= s_fcq + resize(s_fstep, 12);
                s_st  <= to_unsigned(1, 5);
            else
                case to_integer(s_st) is
                    when 1 =>
                        s_w    <= resize(s_h1(9 downto 5), 5);
                        if s_h1(9 downto 5) = 0 then s_w <= to_unsigned(1, 5); end if;
                        s_k3   <= s_h3(9 downto 6);
                        s_gain <= resize(s_h6(9 downto 5), 6) + resize(s_h6(9 downto 9), 6);
                        -- the kept hue: direction as size and sign, and its colour (white glow: no chroma)
                        if s_hkq(15) = '1' then
                            s_kum <= unsigned(-signed(s_hkq(14 downto 8)));
                        else
                            s_kum <= s_hkq(14 downto 8);
                        end if;
                        s_kun <= s_hkq(15);
                        if s_hkq(7) = '1' then
                            s_kvm <= unsigned(-signed(s_hkq(6 downto 0)));
                        else
                            s_kvm <= s_hkq(6 downto 0);
                        end if;
                        s_kvn <= s_hkq(7);
                        if s_sw(3) = '1' then
                            s_ty <= to_unsigned(200, 8);
                            s_tu <= (others => '0');
                            s_tv <= (others => '0');
                        else
                            s_ty <= s_htq(23 downto 16);
                            s_tu <= signed(s_htq(15 downto 8));
                            s_tv <= signed(s_htq(7 downto 0));
                        end if;
                        -- paper and ink
                        s_ppy <= to_unsigned(C_INK(v_z, 0), 10);
                        s_ppu <= to_unsigned(C_INK(v_z, 1), 10);
                        s_ppv <= to_unsigned(C_INK(v_z, 2), 10);
                        s_idy <= to_signed(C_INK(v_z, 3) - C_INK(v_z, 0), 11);
                        s_idu <= to_signed(C_INK(v_z, 4) - C_INK(v_z, 1), 11);
                        s_idv <= to_signed(C_INK(v_z, 5) - C_INK(v_z, 2), 11);
                        s_st  <= to_unsigned(2, 5);
                    when 2 =>
                        -- screen steps a virtual pixel: cos / pitch and sin / pitch
                        s_cl <= f_mul(signed('0' & s_ipq), s_anq(11 downto 8));
                        s_ch <= f_mul(signed('0' & s_ipq), s_anq(15 downto 12));
                        s_sl <= f_mul(signed('0' & s_ipq), s_anq(3 downto 0));
                        s_sh <= f_mul(signed('0' & s_ipq), s_anq(7 downto 4));
                        s_st <= to_unsigned(3, 5);
                    when 3 =>
                        v_m  := resize(s_cl, 23) + shift_left(resize(s_ch, 23), 4);
                        s_dc <= unsigned(v_m(21 downto 8));
                        v_m  := resize(s_sl, 23) + shift_left(resize(s_sh, 23), 4);
                        s_ds <= unsigned(v_m(21 downto 8));
                        s_st <= to_unsigned(4, 5);
                    when 4 =>
                        -- a real pixel: x 1, x 1.5, x 2
                        case s_xc is
                            when "00" =>
                                s_dcr <= resize(s_dc, 15);
                                s_dsr <= resize(s_ds, 15);
                            when "01" =>
                                s_dcr <= resize(s_dc, 15) + resize(s_dc(13 downto 1), 15);
                                s_dsr <= resize(s_ds, 15) + resize(s_ds(13 downto 1), 15);
                            when others =>
                                s_dcr <= s_dc & '0';
                                s_dsr <= s_ds & '0';
                        end case;
                        s_pu0 <= (others => '0');
                        s_pv0 <= (others => '0');
                        s_vyl <= (others => '0');
                        s_st  <= to_unsigned(0, 5);

                    -- line work: one step a virtual line
                    when 16 =>
                        v_vy  := s_vyl + resize(s_vstep_y, 19);
                        s_n   <= resize(v_vy(18 downto 8) - s_vyl(18 downto 8), 4);
                        s_vyl <= v_vy;
                        s_st  <= to_unsigned(17, 5);
                    when 17 =>
                        if s_n = 0 then
                            s_st <= to_unsigned(0, 5);
                        else
                            s_pu0 <= s_pu0 + resize(s_ds, 16);
                            s_pv0 <= s_pv0 + resize(s_dc, 16);
                            s_n   <= s_n - 1;
                        end if;
                    when others =>
                        if s_av(13) = '1' and s_av(12) = '0' then
                            s_st <= to_unsigned(16, 5);
                        end if;
                end case;
            end if;
        end if;
    end process;

end architecture spot;
