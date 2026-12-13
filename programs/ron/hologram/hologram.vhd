-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Hologram
-- Author:              czartroniks
--
-- The picture as a projection in the air: one colour of light, drawn in
-- scanlines, outlines brighter than the surfaces they enclose, a soft glow
-- round everything, and a poor signal: bands slip sideways and a bright bar
-- rolls through.
--
-- Engine:
--   light    luma above black x Video; outlines from the difference across
--            two pixels either side and from the line above (one stored
--            line); light = solid x luma + outline x edge
--   slip     the light is kept in a short ring and read back 145 pixels
--            later at a place that moves by the line: bands of 32 lines slip
--            sideways together, by chance, a new draw every few fields
--   lines    every line has a gain: scanline bright or dark, plus the bar
--   glow     a small store of last field's light (cells 32 pixels square),
--            smoothed and blended between cells, added between the scanlines
--   colour   one hue from a table; above three quarters the light burns to
--            white; red and blue edges set three pixels apart
--   output   [1 2 1] on Y, U and V (edges replicated), blanked outside a
--            generated avid (parity-locked start, fixed width)
--
-- Latency: 176 clocks in every mode. processing_delay_clks = 176.
--
-- Register map:
--   registers_in(0)    K1 Lines    scanline pitch, 4 .. 24 lines (1080)
--   registers_in(1)    K2 Outline  solid figure .. outline only
--   registers_in(2)    K3 Light    colour of the light, round the wheel
--   registers_in(3)    K4 Glow     how much it spills
--   registers_in(4)    K5 Bar      speed of the rolling bar
--   registers_in(5)    K6 Video    camera strength
--   registers_in(6)(0) S7  Fringe  Off / On
--   registers_in(6)(1) S8  Ground  Black / Camera
--   registers_in(6)(2) S9  Bar     Bright / Dark
--   registers_in(6)(3) S10 Scan    Lines / Grid
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Signal  clean and steady .. breaking up
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture hologram of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 176;
    constant C_N_R : natural := 145;   -- ring delay, input side (t12) to output side (r0)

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
    -- Tables: C_TINT = the light's colour for 64 hues: Y gain (0 .. 220) &
    -- U & V (signed, per unit of light), BT.601
    ---------------------------------------------------------------------------
    type t_tint is array (0 to 63) of natural range 0 to 16777215;
    constant C_TINT : t_tint := (
        6414936, 7003473, 7657290, 8311363, 8899644, 9553717, 10207791, 10796072,
        11450145, 12103962, 12692499, 13019404, 12692483, 12365819, 12038643, 11777259,
        11450338, 11123418, 10796242, 10469322, 10142401, 9815481, 9817013, 9884596,
        10017971, 10151089, 10284208, 10417327, 10550701, 10618284, 10751403, 10818985,
        10952360, 10363823, 9710006, 9055933, 8467652, 7813579, 7159505, 6571224,
        5917151, 5263334, 4674797, 4347892, 4674813, 5001477, 5328653, 5590037,
        5916958, 6243878, 6571054, 6897974, 7224895, 7551815, 7550283, 7482700,
        7349325, 7216207, 7083088, 6949969, 6816595, 6749012, 6615893, 6548311);

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r8  is array (0 to 511) of std_logic_vector(7 downto 0);
    type t_r4  is array (0 to 255) of std_logic_vector(3 downto 0);
    type t_lb  is array (0 to 2047) of std_logic_vector(7 downto 0);

    signal r_v   : t_r8 := (others => (others => '0'));   -- the light
    signal r_g   : t_r8 := (others => (others => '0'));   -- camera luma (the ground)
    signal r_rs  : t_r4 := (others => (others => '0'));   -- avid and syncs
    signal r_lb  : t_lb := (others => (others => '0'));   -- the line above

    signal s_qv  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_qg  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_rq  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_lbq : std_logic_vector(7 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_v  : signal is true;
    attribute no_rw_check of r_g  : signal is true;
    attribute no_rw_check of r_rs : signal is true;
    attribute no_rw_check of r_lb : signal is true;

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
    -- Input side ("tN" = N clocks after data_in; g_avid is t4)
    ---------------------------------------------------------------------------
    signal s1_y   : unsigned(9 downto 0) := (others => '0');
    signal s2_y   : unsigned(9 downto 0) := (others => '0');
    signal s3_l, s3_h : signed(13 downto 0) := (others => '0');
    type t_l8 is array (natural range <>) of unsigned(7 downto 0);
    signal s_l    : t_l8(4 to 10) := (others => (others => '0'));       -- luma, t4 .. t10
    signal s_ab   : t_l8(6 to 8) := (others => (others => '0'));        -- the line above
    signal s_xi, s_xw : unsigned(10 downto 0) := (others => '0');
    signal s_l0   : std_logic := '1';                                   -- first line of the field
    signal s9_h, s9_v, s9_l : unsigned(7 downto 0) := (others => '0');
    signal s10_e, s10_l : unsigned(7 downto 0) := (others => '0');
    signal s11_pl : signed(12 downto 0) := (others => '0');
    signal s11_pe : signed(13 downto 0) := (others => '0');
    signal s12_v  : unsigned(7 downto 0) := (others => '0');
    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 12) := (others => (others => '0'));
    signal s_av   : std_logic_vector(9 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_wp   : unsigned(8 downto 0) := (others => '0');
    signal s_a0w, s_a0gw : unsigned(8 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Output side ("rN" = N clocks after the ring's avid register)
    ---------------------------------------------------------------------------
    signal s_avr  : std_logic_vector(16 downto 0) := (others => '0');
    signal s_sr   : t_sy(0 to 16) := (others => (others => '0'));
    signal s_xo   : unsigned(10 downto 0) := (others => '0');
    signal s_a0r, s_a0gr : unsigned(8 downto 0) := (others => '0');
    signal s_rav, s_rag : unsigned(8 downto 0) := (others => '0');
    signal s_xb   : std_logic_vector(4 downto 1) := (others => '0');    -- grid: dark pixel
    signal s3_v   : unsigned(7 downto 0) := (others => '0');
    signal s4_pl, s4_ph : signed(11 downto 0) := (others => '0');
    signal s_vt   : t_l8(5 to 11) := (others => (others => '0'));       -- light after the line gain, r5 .. r11
    signal s_gp   : t_l8(3 to 12) := (others => (others => '0'));       -- ground
    signal s9_dr, s9_db : signed(8 downto 0) := (others => '0');
    signal s9_vc  : unsigned(7 downto 0) := (others => '0');
    signal s10_gl, s10_vc : unsigned(7 downto 0) := (others => '0');
    signal s10_dr, s10_db : signed(8 downto 0) := (others => '0');
    signal s11_lt : unsigned(7 downto 0) := (others => '0');
    signal s11_hot : unsigned(6 downto 0) := (others => '0');
    signal s11_dr, s11_db : signed(8 downto 0) := (others => '0');
    signal s12_yl, s12_yh : signed(12 downto 0) := (others => '0');
    signal s12_ul, s12_uh, s12_vl, s12_vh : signed(11 downto 0) := (others => '0');
    signal s12_ex : unsigned(8 downto 0) := (others => '0');
    signal s12_fu, s12_fv : signed(10 downto 0) := (others => '0');
    signal s13_y, s13_u, s13_v : signed(13 downto 0) := (others => '0');
    signal s14_y, s14_u, s14_v : unsigned(9 downto 0) := (others => '0');
    signal s15_y, s15_u, s15_v : unsigned(9 downto 0) := (others => '0');
    signal s16_y, s16_u, s16_v : unsigned(9 downto 0) := (others => '0');
    signal s16_py, s16_pu, s16_pv : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls and the field / line sequencer
    ---------------------------------------------------------------------------
    signal s_cv   : std_logic := '0';
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h6 : unsigned(9 downto 0) := (others => '0');
    signal s_g12  : unsigned(12 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_gain : unsigned(5 downto 0) := to_unsigned(38, 6);
    signal s_ws   : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_we   : unsigned(4 downto 0) := to_unsigned(11, 5);
    signal s_k4   : unsigned(3 downto 0) := (others => '0');
    signal s_ty   : unsigned(7 downto 0) := (others => '0');
    signal s_tu, s_tv : signed(7 downto 0) := (others => '0');
    signal s_tq   : unsigned(23 downto 0) := (others => '0');
    signal s_fcq  : unsigned(11 downto 0) := (others => '0');

    signal s_st   : unsigned(4 downto 0) := (others => '0');
    signal s_pp   : unsigned(13 downto 0) := to_unsigned(1024, 14);   -- scanline pitch, virtual lines Q.8
    signal s_pa   : unsigned(14 downto 0) := (others => '0');
    signal s_pc, s_pn, s_lc : unsigned(4 downto 0) := to_unsigned(4, 5);
    signal s_vyl  : unsigned(18 downto 0) := (others => '0');
    signal s_by   : unsigned(14 downto 0) := (others => '0');         -- bar place, virtual lines Q.4 (0 = 128 above the top)
    signal s_bspd : unsigned(8 downto 0) := (others => '0');
    signal s_cn   : unsigned(3 downto 0) := (others => '0');
    signal s_sc   : unsigned(3 downto 0) := (others => '0');
    signal s_seed : unsigned(15 downto 0) := x"B5C3";
    signal s_bl   : unsigned(15 downto 0) := x"B5C3";
    signal s_jl   : unsigned(15 downto 0) := x"1D2F";
    signal s_band : unsigned(5 downto 0) := (others => '0');
    signal s_bsh  : unsigned(3 downto 0) := (others => '0');
    signal s_thr  : unsigned(7 downto 0) := (others => '0');
    signal s_bri  : std_logic := '1';
    signal s_dby  : unsigned(11 downto 0) := (others => '0');
    signal s_bump : unsigned(4 downto 0) := (others => '0');
    signal s_offn : signed(7 downto 0) := (others => '0');
    signal s_off  : signed(8 downto 0) := (others => '0');
    signal s_gl   : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_gld  : unsigned(5 downto 0) := to_unsigned(11, 6);       -- the gain of a dark grid pixel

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
    -- Input side: latch, field detect, Osc source, the light
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_ls : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
        variable v_e  : signed(10 downto 0);
        variable v_q  : signed(17 downto 0);
        variable v_h  : signed(10 downto 0);
        variable v_d  : signed(8 downto 0);
        variable v_m  : unsigned(7 downto 0);
        variable v_s  : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            -- t1: input latch
            s1_y  <= unsigned(data_in.y);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 12 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(8 downto 1) & g_avid;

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
            if s_sw(4) = '1' then
                s2_y <= to_unsigned(64, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10);
            else
                s2_y <= s1_y;
            end if;

            -- t3, t4: luma above black x Video, 0 .. 255
            v_e := signed('0' & s2_y) - 64;
            if v_e < 0 then
                v_e := (others => '0');
            end if;
            s3_l <= f_mul(v_e, s_gain(2 downto 0));
            s3_h <= f_mul(v_e, s_gain(5 downto 3));
            v_q  := resize(s3_l, 18) + shift_left(resize(s3_h, 18), 3);
            if v_q(17 downto 7) > 255 then
                s_l(4) <= to_unsigned(255, 8);
            else
                s_l(4) <= unsigned(v_q(14 downto 7));
            end if;
            for i in 5 to 10 loop
                s_l(i) <= s_l(i - 1);
            end loop;

            -- the line above: read at the pixel number (t4), written back two clocks later
            if g_avid = '1' then
                s_xi <= s_xi + 1;
            else
                s_xi <= (others => '0');
            end if;
            s_xw    <= s_xi;                -- t5
            s_ab(6) <= unsigned(s_lbq);     -- t6
            s_ab(7) <= s_ab(6);
            s_ab(8) <= s_ab(7);
            if s_fld = '1' then
                s_l0 <= '1';
            elsif s_av(9) = '1' and s_av(8) = '0' then
                s_l0 <= '0';
            end if;

            -- t9: differences about the pixel at t8: across (two pixels either side) and down
            v_h := signed(resize(s_l(6), 11)) + signed(resize(s_l(7), 11)) - signed(resize(s_l(9), 11)) - signed(resize(s_l(10), 11));
            v_h := abs(v_h);
            if s_av(2) = '1' and s_av(6) = '1' then
                s9_h <= unsigned(v_h(8 downto 1));
            else
                s9_h <= (others => '0');
            end if;
            v_d := signed(resize(s_l(8), 9)) - signed(resize(s_ab(8), 9));
            v_d := abs(v_d);
            if s_l0 = '0' then
                s9_v <= unsigned(v_d(7 downto 0));
            else
                s9_v <= (others => '0');
            end if;
            s9_l <= s_l(8);

            -- t10: outline = (the larger - 8) x 4
            if s9_h > s9_v then v_m := s9_h; else v_m := s9_v; end if;
            if v_m < 8 then
                s10_e <= (others => '0');
            elsif v_m > 71 then
                s10_e <= to_unsigned(255, 8);
            else
                v_m   := v_m - 8;
                s10_e <= v_m(5 downto 0) & "00";
            end if;
            s10_l <= s9_l;

            -- t11, t12: light = (solid x luma + outline x edge) / 16
            s11_pl <= f_mul(signed('0' & s10_l), s_ws);
            s11_pe <= f_mul(signed('0' & s10_e), s_we);
            v_s := resize(s11_pl, 15) + resize(s11_pe, 15);
            if s_av(7) = '0' then
                s12_v <= (others => '0');
            elsif v_s(14 downto 4) > 255 then
                s12_v <= to_unsigned(255, 8);
            else
                s12_v <= unsigned(v_s(11 downto 4));
            end if;

            if s_av(8) = '1' and s_av(9) = '0' then
                s_a0w <= s_wp;         -- where pixel 0 of this line's light is being written
            end if;
            if s_av(1) = '1' and s_av(2) = '0' then
                s_a0gw <= s_wp;        -- where pixel 0 of this line's luma is being written
            end if;
            s_wp <= s_wp + 1;
        end if;
    end process;

    q_in  <= s12_v;
    q_iav <= s_av(8);
    q_oav <= s_avr(8);

    p_rlb : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(1) = '1' then
                r_lb(to_integer(s_xw)) <= std_logic_vector(s_l(5));
            end if;
            s_lbq <= r_lb(to_integer(s_xi));
        end if;
    end process;

    p_rv : process(clk)
    begin
        if rising_edge(clk) then
            r_v(to_integer(s_wp)) <= std_logic_vector(s12_v);
            s_qv <= r_v(to_integer(s_rav));
        end if;
    end process;

    p_rg : process(clk)
    begin
        if rising_edge(clk) then
            r_g(to_integer(s_wp)) <= std_logic_vector(s_l(5));
            s_qg <= r_g(to_integer(s_rag));
        end if;
    end process;

    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp(7 downto 0))) <= s_av(8) & s_sy(12);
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
        variable v_p   : signed(14 downto 0);
        variable v_g   : unsigned(5 downto 0);
        variable v_gm  : signed(12 downto 0);
        variable v_lt  : unsigned(8 downto 0);
        variable v_lc  : unsigned(7 downto 0);
        variable v_y   : signed(16 downto 0);
        variable v_c   : signed(15 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_s   : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- r0: pixel number; the line's ring addresses (the light's moved by the slip)
            s_avr <= s_avr(15 downto 0) & s_rq(3);
            s_sr(0) <= s_rq(2 downto 0);
            for i in 1 to 16 loop
                s_sr(i) <= s_sr(i - 1);
            end loop;
            if s_rq(3) = '1' then
                if s_avr(0) = '0' then
                    s_xo   <= (others => '0');
                    s_a0r  <= unsigned(signed(s_a0w) + s_off);
                    s_a0gr <= s_a0gw;
                else
                    s_xo <= s_xo + 1;
                end if;
            end if;

            -- r1: addresses
            s_rav <= s_a0r + s_xo(8 downto 0);
            s_rag <= s_a0gr + s_xo(8 downto 0);
            if s_xc = "00" then s_xb(1) <= s_xo(2); else s_xb(1) <= s_xo(1); end if;
            s_xb(4 downto 2) <= s_xb(3 downto 1);

            -- r3: ring words
            s3_v    <= unsigned(s_qv);
            s_gp(3) <= unsigned(s_qg);
            for i in 4 to 12 loop
                s_gp(i) <= s_gp(i - 1);
            end loop;

            -- r4, r5: the line's gain (32 = 1): scanline and bar; the grid's dark pixels
            if s_sw(3) = '1' and s_xb(3) = '1' then v_g := s_gld; else v_g := s_gl; end if;
            s4_pl <= f_mul(signed('0' & s3_v), v_g(2 downto 0));
            s4_ph <= f_mul(signed('0' & s3_v), v_g(5 downto 3));
            v_p := resize(s4_pl, 15) + shift_left(resize(s4_ph, 15), 3);
            if v_p(14 downto 5) > 255 then
                s_vt(5) <= to_unsigned(255, 8);
            else
                s_vt(5) <= unsigned(v_p(12 downto 5));
            end if;
            for i in 6 to 11 loop
                s_vt(i) <= s_vt(i - 1);
            end loop;

            -- r9: the pixel at r8 and its neighbours three to either side (red and blue)
            s9_dr <= signed(resize(s_vt(11), 9)) - signed(resize(s_vt(8), 9));
            s9_db <= signed(resize(s_vt(5), 9)) - signed(resize(s_vt(8), 9));
            s9_vc <= s_vt(8);

            -- r10: glow x Glow / 8
            v_gm := f_mul(signed('0' & q_out), s_k4);
            if v_gm(12 downto 3) > 255 then
                s10_gl <= to_unsigned(255, 8);
            else
                s10_gl <= unsigned(v_gm(10 downto 3));
            end if;
            s10_vc <= s9_vc;
            s10_dr <= s9_dr;
            s10_db <= s9_db;

            -- r11: all the light; how far the pixel is above three quarters
            v_lt := resize(s10_vc, 9) + resize(s10_gl, 9);
            if v_lt(8) = '1' then
                s11_lt <= to_unsigned(255, 8);
            else
                s11_lt <= v_lt(7 downto 0);
            end if;
            if s10_vc > 192 then
                s11_hot <= resize(s10_vc - 192, 7);
            else
                s11_hot <= (others => '0');
            end if;
            s11_dr <= s10_dr;
            s11_db <= s10_db;

            -- r12: the colour's products; the extras (burn to white, the ground, the fringe)
            if s11_lt > 192 then v_lc := to_unsigned(192, 8); else v_lc := s11_lt; end if;
            s12_yl <= f_mul(signed('0' & s_ty), s11_lt(3 downto 0));
            s12_yh <= f_mul(signed('0' & s_ty), s11_lt(7 downto 4));
            s12_ul <= f_mul(s_tu, v_lc(3 downto 0));
            s12_uh <= f_mul(s_tu, v_lc(7 downto 4));
            s12_vl <= f_mul(s_tv, v_lc(3 downto 0));
            s12_vh <= f_mul(s_tv, v_lc(7 downto 4));
            if s_sw(1) = '1' then
                s12_ex <= resize(s11_hot & "00", 9) + resize(s_gp(11), 9);
            else
                s12_ex <= resize(s11_hot & "00", 9);
            end if;
            if s_sw(0) = '1' then
                s12_fu <= resize(s11_db, 11) + resize(shift_right(s11_db, 1), 11);
                s12_fv <= resize(s11_dr, 11) + resize(shift_right(s11_dr, 1), 11);
            else
                s12_fu <= (others => '0');
                s12_fv <= (others => '0');
            end if;

            -- r13: sums
            v_y   := resize(s12_yl, 17) + shift_left(resize(s12_yh, 17), 4);
            s13_y <= resize(shift_right(v_y, 6), 14) + signed(resize(s12_ex, 14)) + 64;
            v_c   := resize(s12_ul, 16) + shift_left(resize(s12_uh, 16), 4);
            s13_u <= resize(shift_right(v_c, 6), 14) + resize(s12_fu, 14) + 512;
            v_c   := resize(s12_vl, 16) + shift_left(resize(s12_vh, 16), 4);
            s13_v <= resize(shift_right(v_c, 6), 14) + resize(s12_fv, 14) + 512;

            -- r14: clamps
            if s13_y > 940 then
                s14_y <= to_unsigned(940, 10);
            else
                s14_y <= unsigned(s13_y(9 downto 0));
            end if;
            s14_u <= f_clamp10(s13_u);
            s14_v <= f_clamp10(s13_v);

            -- r16: [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
            s15_y <= s14_y; s15_u <= s14_u; s15_v <= s14_v;
            s16_py <= s15_y; s16_pu <= s15_u; s16_pv <= s15_v;
            if s_avr(14) = '1' then v_nx := s14_y; else v_nx := s15_y; end if;
            if s_avr(16) = '1' then v_pv := s16_py; else v_pv := s15_y; end if;
            v_s := resize(v_nx, 12) + resize(s15_y & '0', 12) + resize(v_pv, 12) + 2;
            s16_y <= v_s(11 downto 2);
            if s_avr(14) = '1' then v_nx := s14_u; else v_nx := s15_u; end if;
            if s_avr(16) = '1' then v_pv := s16_pu; else v_pv := s15_u; end if;
            v_s := resize(v_nx, 12) + resize(s15_u & '0', 12) + resize(v_pv, 12) + 2;
            s16_u <= v_s(11 downto 2);
            if s_avr(14) = '1' then v_nx := s14_v; else v_nx := s15_v; end if;
            if s_avr(16) = '1' then v_pv := s16_pv; else v_pv := s15_v; end if;
            v_s := resize(v_nx, 12) + resize(s15_v & '0', 12) + resize(v_pv, 12) + 2;
            s16_v <= v_s(11 downto 2);

            -- r17: gate
            if s_avr(16) = '1' then
                s_out.y <= std_logic_vector(s16_y);
                s_out.u <= std_logic_vector(s16_v);
                s_out.v <= std_logic_vector(s16_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_avr(16);
            s_out.field_n <= s_sr(16)(2);
            s_out.vsync_n <= s_sr(16)(1);
            s_out.hsync_n <= s_sr(16)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Sequencer. Every field: knobs, the colour, the bar's place, a new draw
    -- of slips every few fields. Every line (at the end of the output line):
    -- scanline, bar, and the next line's slip.
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_p8  : unsigned(7 downto 0);
        variable v_per : unsigned(3 downto 0);
        variable v_o   : unsigned(3 downto 0);
        variable v_d   : signed(12 downto 0);
        variable v_t   : unsigned(6 downto 0);
        variable v_b   : unsigned(5 downto 0);
        variable v_o7  : signed(6 downto 0);
        variable v_of  : signed(7 downto 0);
        variable v_j   : signed(2 downto 0);
        variable v_gl  : unsigned(6 downto 0);
        variable v_by  : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            s_tq <= to_unsigned(C_TINT(to_integer(s_h3(9 downto 4))), 24);
            v_p8 := s_g12(12 downto 5);

            if s_fld = '1' then
                -- knobs. Lines, Outline, Light, Glow and Video hold inside +-3 counts (they follow freely
                -- for the first 15 fields); Signal glides an eighth of the way a field
                v_k := unsigned(registers_in(0));
                if s_nf /= 15 or f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(1));
                if s_nf /= 15 or f_move(v_k, s_h2) then s_h2 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_nf /= 15 or f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                v_k := unsigned(registers_in(3));
                if s_nf /= 15 or f_move(v_k, s_h4) then s_h4 <= v_k; end if;
                v_k := unsigned(registers_in(5));
                if s_nf /= 15 or f_move(v_k, s_h6) then s_h6 <= v_k; end if;
                if s_nf /= 15 then s_nf <= s_nf + 1; end if;
                if s_cv = '0' then
                    s_g12 <= unsigned(registers_in(7)) & "000";
                else
                    s_g12 <= f_glide(unsigned(registers_in(7)), s_g12);
                end if;
                s_cv   <= '1';
                s_sw   <= registers_in(6)(4 downto 0);
                s_bspd <= resize(unsigned(registers_in(4)(9 downto 3)), 9) + resize(v_p8(7 downto 3), 9);
                s_fcq  <= s_fcq + resize(s_fstep, 12);
                -- a new draw of slips every 12 .. 5 fields
                v_per := to_unsigned(12, 4) - resize(v_p8(7 downto 5), 4);
                if s_sc >= v_per then
                    s_sc   <= (others => '0');
                    s_seed <= s_seed(11 downto 0) & (s_seed(15 downto 12) xor s_seed(13 downto 10) xor s_seed(12 downto 9) xor s_seed(10 downto 7));
                else
                    s_sc <= s_sc + 1;
                end if;
                s_st <= to_unsigned(1, 5);
            else
                case to_integer(s_st) is
                    when 1 =>
                        -- weights. Above 70 % Signal the figure drops to outline only in some draws
                        v_o := s_h2(9 downto 6);
                        if v_p8 > 180 and s_seed(3) = '1' then
                            s_ws <= (others => '0');
                        else
                            s_ws <= to_unsigned(15, 4) - v_o;
                        end if;
                        s_we   <= to_unsigned(6, 5) + resize(v_o, 5);
                        s_k4   <= s_h4(9 downto 6);
                        s_gain <= resize(s_h6(9 downto 5), 6) + resize(s_h6(9 downto 7), 6);
                        s_ty   <= s_tq(23 downto 16);
                        s_tu   <= signed(s_tq(15 downto 8));
                        s_tv   <= signed(s_tq(7 downto 0));
                        s_thr  <= resize(v_p8(7 downto 1), 8) + resize(v_p8(7 downto 3), 8);
                        -- scanline pitch 4 .. 24 virtual lines
                        s_pp <= to_unsigned(1024, 14) + resize(s_h1 & "00", 14) + resize(s_h1, 14);
                        s_pa <= (others => '0');
                        s_pc <= (others => '0');
                        s_cn <= s_fstep;
                        s_st <= to_unsigned(2, 5);
                    when 2 =>
                        -- the bar rolls down and comes round (1344 lines)
                        if s_cn = 0 then
                            s_st <= to_unsigned(3, 5);
                        else
                            v_by := resize(s_by, 16) + resize(s_bspd, 16);
                            if v_by >= 21504 then
                                v_by := v_by - 21504;
                            end if;
                            s_by <= v_by(14 downto 0);
                            s_cn <= s_cn - 1;
                        end if;
                    when 3 =>
                        -- the pitch in whole field lines (two at least)
                        if s_pa >= resize(s_pp, 15) then
                            if s_pc < 2 then s_pn <= to_unsigned(2, 5); else s_pn <= s_pc; end if;
                            s_st <= to_unsigned(4, 5);
                        else
                            s_pa <= s_pa + resize(s_vstep_y, 15);
                            s_pc <= s_pc + 1;
                        end if;
                    when 4 =>
                        s_vyl  <= (others => '0');
                        s_lc   <= (others => '0');
                        s_bl   <= s_seed;
                        s_band <= (others => '0');
                        s_bsh  <= to_unsigned(8, 4);
                        s_st   <= to_unsigned(18, 5);

                    -- line work
                    when 16 =>
                        s_vyl <= s_vyl + resize(s_vstep_y, 19);
                        if s_lc + 1 >= s_pn then
                            s_lc <= (others => '0');
                        else
                            s_lc <= s_lc + 1;
                        end if;
                        s_st <= to_unsigned(17, 5);
                    when 17 =>
                        if s_vyl(18 downto 13) /= s_band then
                            s_band <= s_vyl(18 downto 13);
                            s_bsh  <= to_unsigned(8, 4);
                        end if;
                        s_st <= to_unsigned(18, 5);
                    when 18 =>
                        -- a new band: eight steps of its draw
                        if s_bsh = 0 then
                            s_st <= to_unsigned(19, 5);
                        else
                            s_bl  <= s_bl(14 downto 0) & (s_bl(15) xor s_bl(13) xor s_bl(12) xor s_bl(10));
                            s_bsh <= s_bsh - 1;
                        end if;
                    when 19 =>
                        if s_lc & '0' < resize(s_pn, 6) + 1 then s_bri <= '1'; else s_bri <= '0'; end if;
                        v_d := signed(resize(s_vyl(18 downto 8), 13)) + 128 - signed(resize(s_by(14 downto 4), 13));
                        v_d := abs(v_d);
                        s_dby <= unsigned(v_d(11 downto 0));
                        s_jl  <= s_jl(14 downto 0) & (s_jl(15) xor s_jl(13) xor s_jl(12) xor s_jl(10));
                        s_st  <= to_unsigned(20, 5);
                    when 20 =>
                        if s_dby < 127 then
                            v_t := to_unsigned(127, 7) - s_dby(6 downto 0);
                            s_bump <= resize(v_t(6 downto 3), 5) + resize(v_t(6 downto 4), 5);
                        else
                            s_bump <= (others => '0');
                        end if;
                        -- the band's slip, in real pixels: +-96 at 1080, +-64 at 720p, +-40 at SD
                        v_o7 := signed(s_bl(15 downto 9));
                        case s_xc is
                            when "00"   => v_of := resize(v_o7, 8) + resize(shift_right(v_o7, 1), 8);
                            when "01"   => v_of := resize(v_o7, 8);
                            when others => v_of := resize(shift_right(v_o7, 1), 8) + resize(shift_right(v_o7, 3), 8);
                        end case;
                        if s_bl(7 downto 0) < s_thr then
                            s_offn <= v_of;
                        else
                            s_offn <= (others => '0');
                        end if;
                        s_st <= to_unsigned(21, 5);
                    when 21 =>
                        -- the line's gain: bright 32 / dark 11, the bar on top (or taken off)
                        if s_bri = '1' then v_b := to_unsigned(32, 6); else v_b := to_unsigned(11, 6); end if;
                        if s_sw(2) = '0' then
                            if s_bri = '1' then
                                v_gl := resize(v_b, 7) + resize(s_bump, 7);
                            else
                                v_gl := resize(v_b, 7) + resize(s_bump(4 downto 1), 7);
                            end if;
                        else
                            if s_bri = '1' then
                                v_gl := resize(v_b, 7) - resize(s_bump, 7);
                            else
                                v_gl := resize(v_b, 7) - resize(s_bump(4 downto 2), 7);
                            end if;
                        end if;
                        s_gl  <= v_gl(5 downto 0);
                        s_gld <= resize(v_gl(5 downto 2), 6) + resize(v_gl(5 downto 3), 6);
                        -- the line's own shake: +-1 above a quarter Signal, +-3 above three quarters
                        v_j := (others => '0');
                        if v_p8 > 192 then
                            v_j := signed(s_jl(2 downto 0));
                        elsif v_p8 > 64 then
                            v_j := resize(signed(s_jl(1 downto 0)), 3);
                        end if;
                        s_off <= resize(s_offn, 9) + resize(v_j, 9);
                        s_st  <= to_unsigned(0, 5);
                    when others =>
                        if s_avr(0) = '1' and s_rq(3) = '0' then
                            s_st <= to_unsigned(16, 5);
                        end if;
                end case;
            end if;
        end if;
    end process;

end architecture hologram;
