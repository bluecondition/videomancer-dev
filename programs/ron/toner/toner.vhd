-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Toner
-- Author:              czartroniks
--
-- A photocopy of a photocopy. The slider is the number of generations: each
-- one hardens the contrast, hollows the solid blacks while edges stay, lets
-- the toner spread, adds specks, drop-outs and drum streaks, and feeds the
-- paper a little more crooked.
--
-- Engine:
--   tone     luma against its own neighbourhood: a small store of last
--            field's cell averages (cells 32 pixels square), smoothed and
--            blended between cells, is the local average; copy = luma x a +
--            (luma - average) x Hollow + Exposure, then a steep contrast
--   spread   the darkest of up to nine pixels along the line
--   slip     the line is kept in a short ring and read back 99 pixels later
--            at a place that moves down the screen (the sheet is crooked)
--   dirt     specks and drop-outs from a shift register reseeded by the
--            line; streaks from a fixed pattern across the screen
--   output   toner on paper, [1 2 1] on Y, U and V (edges replicated),
--            blanked outside a generated avid (parity-locked start)
--
-- Latency: 128 clocks in every mode. processing_delay_clks = 128.
--
-- Register map:
--   registers_in(0)    K1 Exposure the copier's lighter / darker dial
--   registers_in(1)    K2 Hollow   how much solid areas are lost against edges
--   registers_in(2)    K3 Dirt     specks, drop-outs and streaks
--   registers_in(3)    K4 Slip     how crooked the paper feeds
--   registers_in(4)    K5 Paper    white / cream / pink / green / yellow
--   registers_in(5)    K6 Video    camera strength (contrast and colour)
--   registers_in(6)(0) S7  Copier  Black / Colour
--   registers_in(6)(1) S8  Drum    Still / Roll
--   registers_in(6)(2) S9  Print   Positive / Negative
--   registers_in(6)(3) S10 Dirt    Fresh / Fixed
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Generations  one .. six copies of a copy
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture toner of program_top is
    -- K5 has names: at program load the firmware writes the start name as its number (0 .. 4); a turned knob or a preset
    -- writes a 0 .. 1023 position. s_lbl5 = the position, or the middle of the named one's zone until a position has come.
    signal s_lbl5  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_live5_n : std_logic := '0';

    constant C_PROCESSING_DELAY_CLKS : natural := 128;
    constant C_N_R : natural := 99;    -- ring delay, input side (t5) to output side (r0)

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

    function f_min(a, b : unsigned(5 downto 0)) return unsigned is
    begin
        if a < b then return a; else return b; end if;
    end function;

    ---------------------------------------------------------------------------
    -- Tables
    --   C_GEN  for 32 steps of one .. six generations: a (5) & Hollow base (6)
    --          & contrast x 4 (7) & lift (7) & spread radius (3) & whole
    --          generations (3)
    --   C_STK  the drum's streak pattern (256 columns of 4 virtual pixels)
    --   C_PAP  paper, 10-bit Y U V (BT.601)
    ---------------------------------------------------------------------------
    type t_gen is array (0 to 31) of natural;
    constant C_GEN : t_gen := (
        949044361, 882992457, 885089801, 886146761,
        820094794, 822200330, 823257290, 758253962,
        759310930, 761424658, 695372755, 696437907,
        631434579, 632499667, 634613395, 568569683,
        570683420, 571748572, 505704860, 507826780,
        508900124, 443913180, 444986525, 378950941,
        381081053, 382162597, 384292517, 385382053,
        387520166, 388609702, 389707430, 391853734);
    type t_stk is array (0 to 255) of natural range 0 to 255;
    constant C_STK : t_stk := (
        129, 166, 101, 123, 98, 58, 149, 243, 121, 74, 1, 143, 14, 254, 88, 97,
        198, 93, 169, 164, 60, 44, 133, 240, 104, 115, 98, 36, 41, 102, 224, 39,
        51, 108, 168, 44, 48, 236, 40, 54, 139, 227, 62, 179, 28, 206, 126, 112,
        241, 206, 70, 196, 6, 17, 26, 253, 20, 183, 221, 60, 131, 250, 28, 241,
        48, 75, 152, 47, 8, 248, 180, 212, 0, 31, 246, 74, 13, 4, 122, 45,
        238, 58, 199, 243, 52, 69, 122, 133, 107, 44, 82, 84, 76, 12, 25, 119,
        194, 213, 250, 137, 52, 241, 212, 151, 141, 147, 232, 96, 9, 249, 36, 18,
        9, 72, 4, 46, 55, 104, 42, 217, 84, 55, 196, 145, 235, 250, 205, 99,
        219, 128, 145, 44, 165, 161, 99, 143, 188, 244, 201, 205, 130, 193, 158, 40,
        140, 52, 74, 70, 184, 25, 108, 29, 11, 61, 65, 138, 82, 175, 30, 192,
        44, 153, 40, 184, 232, 2, 24, 230, 76, 253, 207, 39, 220, 2, 56, 16,
        192, 64, 19, 133, 130, 89, 44, 35, 23, 198, 36, 91, 246, 104, 165, 166,
        240, 117, 97, 248, 223, 197, 100, 205, 49, 108, 157, 169, 173, 219, 97, 180,
        109, 130, 181, 115, 80, 176, 74, 135, 228, 149, 154, 252, 122, 48, 245, 34,
        142, 148, 88, 4, 151, 214, 221, 216, 204, 52, 225, 182, 242, 250, 195, 86,
        197, 198, 219, 133, 12, 156, 145, 224, 226, 10, 39, 198, 169, 191, 136, 56);
    type t_pap is array (0 to 7, 0 to 2) of natural range 0 to 1023;   -- paper Y U V
    constant C_PAP : t_pap := (
        (760, 503, 513),
        (760, 488, 520),
        (760, 504, 585),
        (760, 482, 462),
        (760, 334, 562),
        (760, 334, 562),
        (760, 334, 562),
        (760, 334, 562));

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r8  is array (0 to 511) of std_logic_vector(7 downto 0);
    type t_r16 is array (0 to 511) of std_logic_vector(15 downto 0);
    type t_r4  is array (0 to 255) of std_logic_vector(3 downto 0);

    signal r_l   : t_r8  := (others => (others => '0'));   -- luma
    signal r_c   : t_r16 := (others => (others => '0'));   -- chroma
    signal r_rs  : t_r4  := (others => (others => '0'));   -- avid and syncs

    signal s_ql  : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_qc  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rq  : std_logic_vector(3 downto 0)  := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_l  : signal is true;
    attribute no_rw_check of r_c  : signal is true;
    attribute no_rw_check of r_rs : signal is true;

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
    signal s_p2      : std_logic := '0';                                 -- 1080p: dirt two lines tall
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
    -- Input side ("tN" = N clocks after data_in; g_avid is t4)
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v : unsigned(9 downto 0) := (others => '0');
    signal s2_y, s2_u, s2_v : unsigned(9 downto 0) := (others => '0');
    signal s3_yl, s3_yh, s3_ul, s3_uh, s3_vl, s3_vh : signed(13 downto 0) := (others => '0');
    signal s4_y, s4_u, s4_v : unsigned(9 downto 0) := (others => '0');
    signal s5_l, s5_u8, s5_v8 : unsigned(7 downto 0) := (others => '0');
    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 5) := (others => (others => '0'));
    signal s_av   : std_logic_vector(2 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_wp   : unsigned(8 downto 0) := (others => '0');
    signal s_a0w  : unsigned(8 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Output side ("rN" = N clocks after the ring's avid register)
    ---------------------------------------------------------------------------
    signal s_avr  : std_logic_vector(21 downto 0) := (others => '0');
    signal s_sr   : t_sy(0 to 21) := (others => (others => '0'));
    signal s_xo, s_x11 : unsigned(10 downto 0) := (others => '0');
    signal s_a0r, s_a0c : unsigned(8 downto 0) := (others => '0');
    signal s_ral, s_rac : unsigned(8 downto 0) := (others => '0');
    signal s3_l   : unsigned(7 downto 0) := (others => '0');
    signal s4_e   : signed(8 downto 0) := (others => '0');
    signal s4_pa, s5_pa : signed(13 downto 0) := (others => '0');
    signal s5_bl, s5_bh : signed(11 downto 0) := (others => '0');
    signal s6_vv  : signed(8 downto 0) := (others => '0');
    signal s7_gl  : signed(12 downto 0) := (others => '0');
    signal s7_gh  : signed(11 downto 0) := (others => '0');
    type t_t6 is array (0 to 8) of unsigned(5 downto 0);
    signal s_tc   : t_t6 := (others => (others => '0'));               -- copy tone, r9 .. r17
    signal s14_ma, s14_mb, s14_mc, s15_t, s16_t : unsigned(5 downto 0) := (others => '0');
    signal s14_u, s14_v : unsigned(7 downto 0) := (others => '0');
    signal s15_cu, s15_cv : signed(8 downto 0) := (others => '0');
    signal s16_mu, s16_mv : signed(9 downto 0) := (others => '0');
    signal s17_yl, s17_yh : signed(13 downto 0) := (others => '0');
    signal s17_ul, s17_uh, s17_vl, s17_vh : signed(12 downto 0) := (others => '0');
    signal s18_y, s18_u, s18_v : signed(13 downto 0) := (others => '0');
    signal s19_y, s19_u, s19_v : unsigned(9 downto 0) := (others => '0');
    signal s20_y, s20_u, s20_v : unsigned(9 downto 0) := (others => '0');
    signal s21_y, s21_u, s21_v : unsigned(9 downto 0) := (others => '0');
    signal s21_py, s21_pu, s21_pv : unsigned(9 downto 0) := (others => '0');

    -- dirt
    signal s_pl   : unsigned(15 downto 0) := x"7A31";
    signal s_pe   : std_logic := '0';
    signal s_vxo  : unsigned(12 downto 0) := (others => '0');
    signal s_stq  : unsigned(7 downto 0) := (others => '0');
    signal s_dk, s_wh : std_logic := '0';
    signal s_sadd : signed(6 downto 0) := (others => '0');
    signal s_gr   : signed(2 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls and the field / line sequencer
    ---------------------------------------------------------------------------
    signal s_cv   : std_logic := '0';
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6 : unsigned(9 downto 0) := (others => '0');
    signal s_g12  : unsigned(12 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_gain : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_gq   : unsigned(30 downto 0) := (others => '0');
    signal s_a    : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal s_b    : unsigned(5 downto 0) := (others => '0');
    signal s_gc   : unsigned(6 downto 0) := to_unsigned(4, 7);
    signal s_c    : signed(9 downto 0) := (others => '0');
    signal s_r    : unsigned(2 downto 0) := (others => '0');
    signal s_g3   : unsigned(2 downto 0) := "001";
    signal s_b0   : unsigned(5 downto 0) := (others => '0');
    signal s_cb   : unsigned(6 downto 0) := (others => '0');
    signal s_pb, s_pd : signed(11 downto 0) := (others => '0');
    signal s_ps   : signed(11 downto 0) := (others => '0');
    signal s_sk   : signed(19 downto 0) := (others => '0');
    signal s_ta   : signed(19 downto 0) := (others => '0');
    signal s_offq : signed(19 downto 0) := (others => '0');
    signal s_off  : signed(8 downto 0) := (others => '0');
    signal s_creg : unsigned(3 downto 0) := (others => '0');
    signal s_thb  : unsigned(11 downto 0) := (others => '0');
    signal s_thw  : unsigned(11 downto 0) := (others => '0');
    signal s_nd, s_nl : unsigned(7 downto 0) := (others => '0');
    signal s_ppy  : unsigned(9 downto 0) := to_unsigned(760, 10);
    signal s_ppu, s_ppv : signed(9 downto 0) := (others => '0');       -- paper chroma about neutral
    signal s_fcq  : unsigned(11 downto 0) := (others => '0');

    signal s_st   : unsigned(4 downto 0) := (others => '0');
    signal s_vyl  : unsigned(18 downto 0) := (others => '0');
    signal s_n    : unsigned(3 downto 0) := (others => '0');
    signal s_seed : unsigned(15 downto 0) := x"C0DE";
    signal s_ll   : unsigned(15 downto 0) := x"C0DE";
    signal s_rc   : unsigned(2 downto 0) := (others => '0');
    signal s_lsh  : unsigned(4 downto 0) := (others => '0');
    signal s_odd  : std_logic := '0';
    signal s_roll : unsigned(12 downto 0) := (others => '0');

    constant C_INK_Y : natural := 125;

    signal s_out : t_video_stream_yuv444_30b;

begin

    p_lbl5 : process(clk)
    begin
        if rising_edge(clk) then
            s_lbl5 <= registers_in(4);
            if unsigned(registers_in(4)) >= 5 then
                s_live5_n <= '1';
            elsif s_live5_n = '0' then
                case registers_in(4)(2 downto 0) is
                    when "000"  => s_lbl5 <= std_logic_vector(to_unsigned(102, 10));
                    when "001"  => s_lbl5 <= std_logic_vector(to_unsigned(307, 10));
                    when "010"  => s_lbl5 <= std_logic_vector(to_unsigned(512, 10));
                    when "011"  => s_lbl5 <= std_logic_vector(to_unsigned(716, 10));
                    when others => s_lbl5 <= std_logic_vector(to_unsigned(921, 10));
                end case;
            end if;
        end if;
    end process p_lbl5;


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
                    s_xc <= "10"; s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11); q_csx <= "100"; s_creg <= to_unsigned(3, 4);
                when 5 | 6 | 14 =>
                    s_xc <= "01"; s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11); q_csx <= "101"; s_creg <= to_unsigned(4, 4);
                when others =>
                    s_xc <= "00"; s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11); q_csx <= "101"; s_creg <= to_unsigned(6, 4);
            end case;
            s_p2 <= '0';
            case to_integer(unsigned(s_tid)) is
                when 0 | 8          => q_csy <= "011";     -- 480i, 576i
                when 1 | 2 | 10 | 4 | 12 => q_csy <= "100"; -- 1080i, 480p, 576p
                when 5 | 6 | 14     => q_csy <= "101";     -- 720p
                when others         => q_csy <= "101"; s_p2 <= '1';   -- 1080p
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
    -- Input side: latch, field detect, Osc source, camera strength, rings
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_ls : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
        variable v_e  : signed(10 downto 0);
        variable v_q  : signed(17 downto 0);
        variable v_r  : signed(11 downto 0);
        variable v_e9 : unsigned(9 downto 0);
        variable v_l  : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- t1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 5 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(1) & g_avid;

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

            -- t2: the source. Osc = two sets of slow diagonal bands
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

            -- t5: luma above black as 0 .. 255 (x 0.289), chroma to 8 bits
            if s4_y > 64 then v_e9 := s4_y - 64; else v_e9 := (others => '0'); end if;
            v_l := resize(v_e9(9 downto 2), 9) + resize(v_e9(9 downto 5), 9) + resize(v_e9(9 downto 7), 9);
            if v_l(8) = '1' then
                s5_l <= to_unsigned(255, 8);
            else
                s5_l <= v_l(7 downto 0);
            end if;
            s5_u8 <= s4_u(9 downto 2);
            s5_v8 <= s4_v(9 downto 2);

            if s_av(1) = '1' and s_av(2) = '0' then
                s_a0w <= s_wp;         -- where pixel 0 of this line is being written
            end if;
            s_wp <= s_wp + 1;
        end if;
    end process;

    q_in  <= s5_l;
    q_iav <= s_av(1);
    q_oav <= s_avr(2);

    p_rl : process(clk)
    begin
        if rising_edge(clk) then
            r_l(to_integer(s_wp)) <= std_logic_vector(s5_l);
            s_ql <= r_l(to_integer(s_ral));
        end if;
    end process;

    p_rc : process(clk)
    begin
        if rising_edge(clk) then
            r_c(to_integer(s_wp)) <= std_logic_vector(s5_u8) & std_logic_vector(s5_v8);
            s_qc <= r_c(to_integer(s_rac));
        end if;
    end process;

    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp(7 downto 0))) <= s_av(1) & s_sy(5);
            s_rq <= r_rs(to_integer(s_wp(7 downto 0) - C_N_R));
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
    -- Output side
    ---------------------------------------------------------------------------
    p_rd : process(clk)
        variable v_v   : signed(15 downto 0);
        variable v_g   : signed(16 downto 0);
        variable v_t   : signed(14 downto 0);
        variable v_g1, v_g2, v_g3, v_g4, v_g5, v_g6, v_g7, v_g8 : unsigned(5 downto 0);
        variable v_d   : signed(8 downto 0);
        variable v_c   : signed(10 downto 0);
        variable v_cc  : signed(8 downto 0);
        variable v_y   : signed(17 downto 0);
        variable v_u   : signed(16 downto 0);
        variable v_bk  : unsigned(11 downto 0);
        variable v_wk  : unsigned(11 downto 0);
        variable v_ix  : unsigned(12 downto 0);
        variable v_sa  : signed(6 downto 0);
        variable v_t6  : unsigned(5 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_s   : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- r0: pixel number; the line's ring addresses (moved by the slip; colour: chroma out of register)
            s_avr <= s_avr(20 downto 0) & s_rq(3);
            s_sr(0) <= s_rq(2 downto 0);
            for i in 1 to 21 loop
                s_sr(i) <= s_sr(i - 1);
            end loop;
            if s_rq(3) = '1' then
                if s_avr(0) = '0' then
                    s_xo  <= (others => '0');
                    s_a0r <= unsigned(signed(s_a0w) + s_off);
                    if s_sw(0) = '1' then
                        s_a0c <= unsigned(signed(s_a0w) + s_off) + resize(s_creg, 9);
                    else
                        s_a0c <= unsigned(signed(s_a0w) + s_off);
                    end if;
                else
                    s_xo <= s_xo + 1;
                end if;
            end if;

            -- dirt (not tied to any pixel stage): a shift register loaded from the line's seed, stepped every
            -- pixel (every second pixel at 1080); streaks from the pattern at the virtual column (+ roll)
            if s_rq(3) = '1' and s_avr(0) = '0' then
                s_pl  <= s_ll;
                s_pe  <= '0';
                s_vxo <= (others => '0');
            elsif s_rq(3) = '1' then
                s_pe <= not s_pe;
                if s_xc /= "00" or s_pe = '1' then
                    s_pl <= s_pl(14 downto 0) & (s_pl(15) xor s_pl(13) xor s_pl(12) xor s_pl(10));
                end if;
                s_vxo <= s_vxo + resize(s_vstep_x, 13);
            end if;
            v_bk := s_pl(15) & s_pl(12) & s_pl(9) & s_pl(6) & s_pl(3) & s_pl(0) & s_pl(14) & s_pl(11) & s_pl(8) & s_pl(5) & s_pl(2) & s_pl(13);
            v_wk := s_pl(1) & s_pl(4) & s_pl(7) & s_pl(10) & s_pl(13) & s_pl(2) & s_pl(5) & s_pl(8) & s_pl(11) & s_pl(14) & s_pl(0) & s_pl(3);
            s_dk <= '0';
            s_wh <= '0';
            if v_bk < s_thb then s_dk <= '1'; end if;
            if v_wk < s_thw then s_wh <= '1'; end if;
            s_gr  <= signed(s_pl(6 downto 4));
            v_ix  := s_vxo + s_roll;
            s_stq <= to_unsigned(C_STK(to_integer(v_ix(10 downto 3))), 8);
            v_sa  := resize(s_gr, 7);
            if s_stq < s_nd then
                v_sa := v_sa - 22;
            elsif s_stq > 255 - s_nl then
                v_sa := v_sa + 38;
            end if;
            s_sadd <= v_sa;

            -- r1: addresses
            s_ral <= s_a0r + s_xo(8 downto 0);

            -- r3: luma; the local average arrives from the store
            s3_l <= unsigned(s_ql);
            -- r4: luma - average; luma x a
            s4_e  <= signed(resize(s3_l, 9)) - signed(resize(q_out, 9));
            s4_pa <= f_mul(signed('0' & s3_l), s_a);
            -- r5: (luma - average) x Hollow
            s5_bl <= f_mul(s4_e, s_b(2 downto 0));
            s5_bh <= f_mul(s4_e, s_b(5 downto 3));
            s5_pa <= s4_pa;
            -- r6: copy = (..) / 16 + lift and Exposure, about mid grey, held to +-255
            v_v := resize(s5_pa, 16) + resize(s5_bl, 16) + shift_left(resize(s5_bh, 16), 3);
            v_v := shift_right(v_v, 4) + resize(s_c, 16);
            if v_v > 255 then
                s6_vv <= to_signed(255, 9);
            elsif v_v < -255 then
                s6_vv <= to_signed(-255, 9);
            else
                s6_vv <= v_v(8 downto 0);
            end if;
            -- r7, r8: contrast (x G / 4), back to 0 .. 255, kept as 6 bits
            s7_gl <= f_mul(s6_vv, s_gc(3 downto 0));
            s7_gh <= f_mul(s6_vv, s_gc(6 downto 4));
            v_g := resize(s7_gl, 17) + shift_left(resize(s7_gh, 17), 4);
            v_t := resize(shift_right(v_g, 2), 15) + 128;
            if v_t < 0 then
                v_t6 := (others => '0');
            elsif v_t > 255 then
                v_t6 := (others => '1');
            else
                v_t6 := unsigned(v_t(7 downto 2));
            end if;
            if s_sw(2) = '1' then
                v_t6 := not v_t6;
            end if;
            -- r9 .. r17: toner spread: the darkest within the radius (pixel at r13)
            s_tc(0) <= v_t6;
            for i in 1 to 8 loop
                s_tc(i) <= s_tc(i - 1);
            end loop;
            v_g1 := s_tc(3); v_g2 := s_tc(5); v_g3 := s_tc(2); v_g4 := s_tc(6);
            v_g5 := s_tc(1); v_g6 := s_tc(7); v_g7 := s_tc(0); v_g8 := s_tc(8);
            if s_r < 1 then v_g1 := (others => '1'); v_g2 := (others => '1'); end if;
            if s_r < 2 then v_g3 := (others => '1'); v_g4 := (others => '1'); end if;
            if s_r < 3 then v_g5 := (others => '1'); v_g6 := (others => '1'); end if;
            if s_r < 4 then v_g7 := (others => '1'); v_g8 := (others => '1'); end if;
            s14_ma <= f_min(s_tc(4), f_min(v_g1, v_g2));
            s14_mb <= f_min(f_min(v_g3, v_g4), f_min(v_g5, v_g6));
            s14_mc <= f_min(v_g7, v_g8);
            s15_t  <= f_min(s14_ma, f_min(s14_mb, s14_mc));

            -- r16: dirt
            v_d := signed(resize(s15_t, 9)) + resize(s_sadd, 9);
            if s_dk = '1' then
                s16_t <= (others => '0');
            elsif s_wh = '1' then
                s16_t <= (others => '1');
            elsif v_d < 0 then
                s16_t <= (others => '0');
            elsif v_d > 63 then
                s16_t <= (others => '1');
            else
                s16_t <= unsigned(v_d(5 downto 0));
            end if;

            -- chroma: read eleven clocks later; colour copier = the camera's chroma pushed to flat colours
            if s_avr(11) = '1' then
                s_x11 <= s_x11 + 1;
            else
                s_x11 <= (others => '0');
            end if;
            s_rac <= s_a0c + s_x11(8 downto 0);          -- r12 (pixel at r11 has number s_x11)
            s14_u <= unsigned(s_qc(15 downto 8));
            s14_v <= unsigned(s_qc(7 downto 0));
            v_c := signed(resize(s14_u, 11)) - 128;
            v_c := shift_left(v_c, 1) + v_c;
            if v_c > 127 then v_cc := to_signed(127, 9); elsif v_c < -127 then v_cc := to_signed(-127, 9); else v_cc := v_c(8 downto 0); end if;
            s15_cu <= v_cc(7 downto 5) & "000000";
            v_c := signed(resize(s14_v, 11)) - 128;
            v_c := shift_left(v_c, 1) + v_c;
            if v_c > 127 then v_cc := to_signed(127, 9); elsif v_c < -127 then v_cc := to_signed(-127, 9); else v_cc := v_c(8 downto 0); end if;
            s15_cv <= v_cc(7 downto 5) & "000000";
            if s_sw(0) = '1' then
                s16_mu <= s_ppu + resize(s15_cu, 10);
                s16_mv <= s_ppv + resize(s15_cv, 10);
            else
                s16_mu <= s_ppu;
                s16_mv <= s_ppv;
            end if;

            -- r17, r18: toner (dark) to paper by the copy tone
            s17_yl <= f_mul(to_signed(760 - C_INK_Y, 11), s16_t(2 downto 0));
            s17_yh <= f_mul(to_signed(760 - C_INK_Y, 11), s16_t(5 downto 3));
            s17_ul <= f_mul(s16_mu, s16_t(2 downto 0));
            s17_uh <= f_mul(s16_mu, s16_t(5 downto 3));
            s17_vl <= f_mul(s16_mv, s16_t(2 downto 0));
            s17_vh <= f_mul(s16_mv, s16_t(5 downto 3));
            v_y   := resize(s17_yl, 18) + shift_left(resize(s17_yh, 18), 3);
            s18_y <= resize(shift_right(v_y, 6), 14) + C_INK_Y;
            v_u   := resize(s17_ul, 17) + shift_left(resize(s17_uh, 17), 3);
            s18_u <= resize(shift_right(v_u, 6), 14) + 512;
            v_u   := resize(s17_vl, 17) + shift_left(resize(s17_vh, 17), 3);
            s18_v <= resize(shift_right(v_u, 6), 14) + 512;

            -- r19: clamps
            s19_y <= f_clamp10(s18_y);
            s19_u <= f_clamp10(s18_u);
            s19_v <= f_clamp10(s18_v);

            -- r21: [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
            s20_y <= s19_y; s20_u <= s19_u; s20_v <= s19_v;
            s21_py <= s20_y; s21_pu <= s20_u; s21_pv <= s20_v;
            if s_avr(19) = '1' then v_nx := s19_y; else v_nx := s20_y; end if;
            if s_avr(21) = '1' then v_pv := s21_py; else v_pv := s20_y; end if;
            v_s := resize(v_nx, 12) + resize(s20_y & '0', 12) + resize(v_pv, 12) + 2;
            s21_y <= v_s(11 downto 2);
            if s_avr(19) = '1' then v_nx := s19_u; else v_nx := s20_u; end if;
            if s_avr(21) = '1' then v_pv := s21_pu; else v_pv := s20_u; end if;
            v_s := resize(v_nx, 12) + resize(s20_u & '0', 12) + resize(v_pv, 12) + 2;
            s21_u <= v_s(11 downto 2);
            if s_avr(19) = '1' then v_nx := s19_v; else v_nx := s20_v; end if;
            if s_avr(21) = '1' then v_pv := s21_pv; else v_pv := s20_v; end if;
            v_s := resize(v_nx, 12) + resize(s20_v & '0', 12) + resize(v_pv, 12) + 2;
            s21_v <= v_s(11 downto 2);

            -- r22: gate
            if s_avr(21) = '1' then
                s_out.y <= std_logic_vector(s21_y);
                s_out.u <= std_logic_vector(s21_v);
                s_out.v <= std_logic_vector(s21_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_avr(21);
            s_out.field_n <= s_sr(21)(2);
            s_out.vsync_n <= s_sr(21)(1);
            s_out.hsync_n <= s_sr(21)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Sequencer. Every field: knobs, the generation's numbers, paper, dirt
    -- levels, the slip. Every line (at the end of the output line): the next
    -- line's slip and its dirt seed.
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_z   : integer range 0 to 7;
        variable v_z5  : unsigned(12 downto 0);
        variable v_b   : unsigned(7 downto 0);
        variable v_dd  : unsigned(7 downto 0);
        variable v_cc  : signed(10 downto 0);
        variable v_vy  : unsigned(18 downto 0);
        variable v_o   : signed(9 downto 0);
        variable v_of  : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            s_gq <= to_unsigned(C_GEN(to_integer(s_g12(12 downto 8))), 31);
            v_z5 := resize(s_h5 & "00", 13) + resize(s_h5, 13);
            v_z  := to_integer(v_z5(12 downto 10));

            if s_fld = '1' then
                -- knobs. All six hold inside +-3 counts (they follow freely for the first 15 fields);
                -- Generations glides an eighth of the way a field
                v_k := unsigned(registers_in(0));
                if s_nf /= 15 or f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(1));
                if s_nf /= 15 or f_move(v_k, s_h2) then s_h2 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_nf /= 15 or f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                v_k := unsigned(registers_in(3));
                if s_nf /= 15 or f_move(v_k, s_h4) then s_h4 <= v_k; end if;
                v_k := unsigned(s_lbl5);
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
                -- fresh dirt every eight fields (Fixed: the same dirt always); the drum rolls
                if s_sw(3) = '0' then
                    if s_rc = 7 then
                        s_seed <= s_seed(11 downto 0) & (s_seed(15 downto 12) xor s_seed(13 downto 10) xor s_seed(12 downto 9) xor s_seed(10 downto 7));
                    end if;
                    s_rc <= s_rc + 1;
                end if;
                if s_sw(1) = '1' then
                    s_roll <= s_roll + 1;
                end if;
                s_st <= to_unsigned(1, 5);
            else
                case to_integer(s_st) is
                    when 1 =>
                        s_a    <= s_gq(30 downto 26);
                        s_b0   <= s_gq(25 downto 20);
                        s_gc   <= s_gq(19 downto 13);
                        s_cb   <= s_gq(12 downto 6);
                        s_r    <= s_gq(5 downto 3);
                        s_g3   <= s_gq(2 downto 0);
                        s_gain <= resize(s_h6(9 downto 5), 6) + resize(s_h6(9 downto 9), 6);
                        s_ppy  <= to_unsigned(C_PAP(v_z, 0), 10);
                        s_ppu  <= to_signed(C_PAP(v_z, 1) - 512, 10);
                        s_ppv  <= to_signed(C_PAP(v_z, 2) - 512, 10);
                        s_st   <= to_unsigned(2, 5);
                    when 2 =>
                        -- Hollow x base; Slip x generations; Dirt x generations
                        s_pb <= f_mul(signed('0' & s_b0), s_h2(9 downto 5));
                        s_ps <= f_mul(signed('0' & s_h4(9 downto 2)), s_g3);
                        s_pd <= resize(f_mul(signed('0' & s_h3(9 downto 5)), s_g3), 12);
                        s_st <= to_unsigned(3, 5);
                    when 3 =>
                        v_b := unsigned(s_pb(11 downto 4));
                        if v_b > 63 then s_b <= to_unsigned(63, 6); else s_b <= v_b(5 downto 0); end if;
                        s_sk  <= resize(shift_right(s_ps, 1), 20);
                        v_dd  := unsigned(s_pd(7 downto 0));
                        s_thb <= resize(v_dd(7 downto 1), 12) + resize(v_dd(7 downto 3), 12);
                        s_thw <= resize(v_dd & '0', 12) + resize(v_dd, 12);
                        s_nd  <= resize(v_dd(7 downto 3), 8);
                        s_nl  <= to_unsigned(4, 8) + resize(v_dd(7 downto 4), 8);
                        -- lift + Exposure (+-128), about mid grey
                        v_cc := signed(resize(s_cb, 11)) + signed(resize(s_h1(9 downto 2), 11)) - 256;
                        s_c  <= v_cc(9 downto 0);
                        s_st <= to_unsigned(4, 5);
                    when 4 =>
                        s_ta <= shift_left(s_sk, 9) + shift_left(s_sk, 5);
                        s_st <= to_unsigned(5, 5);
                    when 5 =>
                        -- the sheet is straight at the middle line (540)
                        s_offq <= shift_left(s_sk, 2) - s_ta;
                        s_vyl  <= (others => '0');
                        s_ll   <= s_seed;
                        s_odd  <= '0';
                        s_lsh  <= to_unsigned(16, 5);
                        s_st   <= to_unsigned(18, 5);

                    -- line work
                    when 16 =>
                        v_vy  := s_vyl + resize(s_vstep_y, 19);
                        s_n   <= resize(v_vy(18 downto 8) - s_vyl(18 downto 8), 4);
                        s_vyl <= v_vy;
                        s_odd <= not s_odd;
                        if s_p2 = '0' or s_odd = '1' then
                            s_lsh <= to_unsigned(16, 5);
                        end if;
                        s_st  <= to_unsigned(17, 5);
                    when 17 =>
                        if s_n = 0 then
                            s_st <= to_unsigned(18, 5);
                        else
                            s_offq <= s_offq + s_sk;
                            s_n    <= s_n - 1;
                        end if;
                    when 18 =>
                        -- the line's dirt seed: sixteen steps on
                        if s_lsh = 0 then
                            s_st <= to_unsigned(19, 5);
                        else
                            s_ll  <= s_ll(14 downto 0) & (s_ll(15) xor s_ll(14) xor s_ll(12) xor s_ll(3));
                            s_lsh <= s_lsh - 1;
                        end if;
                    when 19 =>
                        -- the slip in real pixels (/ 1, / 1.5, / 2), held to +-90
                        v_o := resize(shift_right(s_offq, 12), 10);
                        case s_xc is
                            when "00"   => v_of := v_o;
                            when "01"   => v_of := shift_right(v_o, 1) + shift_right(v_o, 3) + shift_right(v_o, 5);
                            when others => v_of := shift_right(v_o, 1);
                        end case;
                        if v_of > 90 then
                            s_off <= to_signed(90, 9);
                        elsif v_of < -90 then
                            s_off <= to_signed(-90, 9);
                        else
                            s_off <= v_of(8 downto 0);
                        end if;
                        s_st <= to_unsigned(0, 5);
                    when others =>
                        if s_avr(0) = '1' and s_rq(3) = '0' then
                            s_st <= to_unsigned(16, 5);
                        end if;
                end case;
            end if;
        end if;
    end process;

end architecture toner;
