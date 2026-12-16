-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Onebit
-- Author:              czartroniks
--
-- The picture on a one-bit screen: every pixel is lit or unlit, and tone
-- comes from how the lit pixels are scattered. The scatter is error
-- diffusion (each pixel's rounding error is handed to six neighbours, as on
-- the first Macintosh), steadied by a fixed threshold pattern.
--
-- Engine:
--   cell     a screen pixel is a cell of cw x ch video pixels (3 x 3 at
--            1080p, 2 x 2 at 720p, 2 x 1 field line at 480i). Its tone is
--            the mean of its video: a sum along the line, then a column sum
--            in a line memory over the cell's lines
--   tone     (mean - 128) x Contrast x Video + 128 + Light, held to 0 .. 255
--   diffuse  on the last line of each cell row, one cell at a time:
--            v = tone + error in; lit = v >= threshold; error = v - 255 x lit;
--            error x Spread / 128 goes to the two cells to the right, the
--            three below and the one two rows below. Two clocks a cell
--            (decide, then scale), so cells may be 2 pixels wide. A line
--            memory holds, per column, the error for the next row and the
--            part for the row after
--   steady   threshold = 128 +- a fixed 8 x 8 pattern x Steady
--   screen   the row's bits are kept in a line memory and shown on the next
--            cell row. The field's first line is a row of its own (decided
--            from that line alone, shown from the second line on; the first
--            line itself is unlit). Lit and unlit colour, [1 2 1] on luma and
--            [1 2 2 2 2 2 2 2 1] on chroma, blanked outside a generated avid
--            (parity-locked start)
--
-- Latency: 16 clocks in every mode. processing_delay_clks = 16.
--
-- Register map:
--   registers_in(0)    K1 Contrast  0.5 .. 4.4 about mid grey
--   registers_in(1)    K2 Light     darker / lighter
--   registers_in(2)    K3 Spread    how much of the error is handed on
--   registers_in(3)    K4 Steady    how far the threshold follows the pattern
--   registers_in(4)    K5 Screen    paper / green / amber / plasma / LCD / pea / ice / neon
--   registers_in(5)    K6 Video     camera strength
--   registers_in(6)(0) S7  Pattern  Bayer / Hatch
--   registers_in(6)(1) S8  Invert   Off / On
--   registers_in(6)(2) S9  Grid     Off / On (a dark gap between screen pixels)
--   registers_in(6)(3) S10 Edges    Soft / Crisp
--   registers_in(6)(4) S11 Source   Video / Osc
--   registers_in(7)    P12 Pixel    the screen pixel's size, 16 steps
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture onebit of program_top is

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

    ---------------------------------------------------------------------------
    -- Tables
    --   C_SZ   per timing class (3 bits) & Pixel step (4 bits): cell width - 1
    --          (5) & cell height - 1 (5) & width shift (3) & height shift (3)
    --          & 64 x 2^(shifts) / (width x height) (8)
--   C_SZ1  64 x 2^(width shift) / width, for the one-line first row
    --   C_SCR  the screens, 10-bit Y U V (BT.601): lit, unlit
    ---------------------------------------------------------------------------
    type t_sz is array (0 to 127) of natural;
    constant C_SZ : t_sz := (
        1086066, 1626688, 2169764, 2710386, 3251028, 3791680, 4334794, 4875428,
        5416071, 5956722, 7038036, 8119360, 9203146, 10284452, 11365767, 12447090,
        1593664, 1593664, 2136713, 2660978, 3201609, 3725888, 4268982, 4793252,
        5333884, 5858162, 6923092, 7988032, 9055434, 10120356, 11185287, 12250226,
        543040, 1086066, 1086066, 1626688, 2169764, 2169764, 2710386, 3251028,
        3251028, 3791680, 4334794, 5416071, 5956722, 6497377, 7578697, 8119360,
        526400, 526400, 1052757, 1052757, 1593664, 1593664, 2120038, 2120038,
        2660978, 2660978, 3185250, 3725888, 4252274, 4776550, 5317525, 5841801,
        543040, 543040, 1086066, 1086066, 1626688, 1626688, 2153062, 2153062,
        2694025, 2694025, 3234658, 3775305, 4318066, 4859062, 5399701, 5940348,
        526400, 526400, 1069397, 1069397, 1593664, 1593664, 2136713, 2136713,
        2660978, 2660978, 3201609, 3725888, 4268982, 4793252, 5333884, 5858162,
        543040, 543040, 1086066, 1086066, 1626688, 1626688, 2169764, 2169764,
        2710386, 2710386, 3251028, 3808370, 4351158, 4891797, 5432444, 5973097,
        1086066, 1086066, 1086066, 1086066, 1086066, 1086066, 1086066, 1086066,
        1086066, 1086066, 1086066, 1086066, 1086066, 1086066, 1086066, 1086066);
    type t_sz1 is array (0 to 127) of natural range 0 to 255;
    constant C_SZ1 : t_sz1 := (
        85, 64, 102, 85, 73, 64, 114, 102, 93, 85, 73, 64, 114, 102, 93, 85,
        64, 64, 102, 85, 73, 64, 114, 102, 93, 85, 73, 64, 114, 102, 93, 85,
        64, 85, 85, 64, 102, 102, 85, 73, 73, 64, 114, 93, 85, 79, 68, 64,
        64, 64, 85, 85, 64, 64, 102, 102, 85, 85, 73, 64, 114, 102, 93, 85,
        64, 64, 85, 85, 64, 64, 102, 102, 85, 85, 73, 64, 114, 102, 93, 85,
        64, 64, 85, 85, 64, 64, 102, 102, 85, 85, 73, 64, 114, 102, 93, 85,
        64, 64, 85, 85, 64, 64, 102, 102, 85, 85, 73, 64, 114, 102, 93, 85,
        85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85);
    type t_scr is array (0 to 7, 0 to 5) of natural range 0 to 1023;   -- lit Y U V, unlit Y U V
    constant C_SCR : t_scr := (
        (760, 499, 496, 124, 518, 507),    -- Paper
        (666, 342, 201, 97, 503, 488),    -- Green
        (706, 243, 683, 103, 490, 528),    -- Amber
        (516, 302, 821, 121, 479, 572),    -- Plasma
        (760, 566, 465, 214, 729, 434),    -- LCD
        (610, 227, 503, 199, 465, 452),    -- Pea
        (760, 591, 338, 102, 551, 485),    -- Ice
        (529, 623, 812, 130, 625, 527));    -- Neon

    ---------------------------------------------------------------------------
    -- Memories (one word per cell column)
    ---------------------------------------------------------------------------
    type t_r16 is array (0 to 1023) of std_logic_vector(15 downto 0);
    type t_r8  is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_r1  is array (0 to 1023) of std_logic_vector(0 downto 0);

    signal r_vs  : t_r16 := (others => (others => '0'));   -- column sums of the cell row so far
    signal r_e   : t_r16 := (others => (others => '0'));   -- error for the next row (9) & for the row after (7)
    signal r_pu  : t_r8  := (others => (others => '0'));   -- the row above's tone (Edges)
    signal r_q   : t_r1  := (others => (others => '0'));   -- the row's bits

    signal s_vq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_eq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_puq : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_qo  : std_logic_vector(0 downto 0)  := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_vs : signal is true;
    attribute no_rw_check of r_e  : signal is true;
    attribute no_rw_check of r_pu : signal is true;
    attribute no_rw_check of r_q  : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls     : unsigned(2 downto 0) := (others => '0');          -- 1080p, 1080i, 720p, 480i, 480p, 576i, 576p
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
    signal s1_y, s2_y, s3_e : unsigned(9 downto 0) := (others => '0');
    signal s4_l   : unsigned(8 downto 0) := (others => '0');
    signal s5_l   : unsigned(7 downto 0) := (others => '0');
    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 15) := (others => (others => '0'));
    signal s_av   : std_logic_vector(12 downto 1) := (others => '0');    -- s_av(i) is t(4 + i)
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Cells ("cN" = N clocks after a cell's last pixel of the line is added)
    ---------------------------------------------------------------------------
    signal s_px   : unsigned(4 downto 0) := (others => '0');             -- pixel in the cell
    signal s_cj   : unsigned(9 downto 0) := (others => '0');             -- cell column
    signal s_ln   : unsigned(4 downto 0) := (others => '0');             -- line in the cell row
    signal s_cr   : unsigned(2 downto 0) := (others => '0');             -- cell row (for the pattern)
    signal s_first, s_cmp, s_l0 : std_logic := '0';
    signal s_hacc : unsigned(12 downto 0) := (others => '0');
    signal s_hs, s_hs1, s_hs2 : unsigned(7 downto 0) := (others => '0');
    signal s_cs   : std_logic_vector(0 to 7) := (others => '0');
    signal s_j0, s_j1, s_j2, s_j3, s_j4, s_j5, s_j6 : unsigned(9 downto 0) := (others => '0');
    signal s_vq2, s_vn : unsigned(12 downto 0) := (others => '0');
    signal s_m    : unsigned(7 downto 0) := (others => '0');
    signal s_pat  : signed(5 downto 0) := (others => '0');
    signal s_ml, s_mh : signed(13 downto 0) := (others => '0');
    signal s_tp   : signed(10 downto 0) := (others => '0');
    signal s_p, s_pl, s_pu, s_ps : unsigned(7 downto 0) := (others => '0');
    signal s_isj0 : std_logic := '0';
    signal s_thr  : signed(9 downto 0) := (others => '0');
    signal s_ea   : signed(8 downto 0) := (others => '0');
    signal s_eb, s_b7, s_b0, s_b1, s_b2 : signed(6 downto 0) := (others => '0');
    signal s_a7, s_at, s_am : signed(10 downto 0) := (others => '0');

    -- the diffusion loop
    signal s_pa, s_pt, s_pm : signed(10 downto 0) := (others => '0');
    signal s_base, s_baset, s_basem : signed(10 downto 0) := (others => '0');
    signal s_err  : signed(8 downto 0) := (others => '0');
    signal s_d, s_dp, s_dpp : signed(6 downto 0) := (others => '0');
    signal s_sb, s_sc : std_logic := '0';
    signal s_kv, s_iv, s_pv : std_logic := '0';
    signal s_k, s_ki, s_kp : unsigned(9 downto 0) := (others => '0');
    signal s_qwe  : std_logic := '0';
    signal s_qb   : std_logic_vector(0 downto 0) := (others => '0');
    signal s_qa   : unsigned(9 downto 0) := (others => '0');
    signal s_ewe  : std_logic := '0';
    signal s_wadr : unsigned(9 downto 0) := (others => '0');
    signal s_wa   : signed(8 downto 0) := (others => '0');
    signal s_wb   : signed(6 downto 0) := (others => '0');
    signal s_fc   : unsigned(4 downto 0) := (others => '0');
    signal s_fs, s_fs2 : std_logic := '0';
    signal s_nc, s_ncm1 : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Screen
    ---------------------------------------------------------------------------
    signal s_dja  : unsigned(9 downto 0) := (others => '0');
    signal s_gap6, s_gap7, s_top6, s_top7 : std_logic := '0';
    signal s_bit  : std_logic_vector(8 downto 0) := (others => '0');     -- s_bit(k) is t(8 + k)
    signal s_wy   : unsigned(2 downto 0) := (others => '0');
    signal s_wc   : unsigned(4 downto 0) := (others => '0');
    signal s14_y, s15_y : unsigned(9 downto 0) := (others => '0');
    signal s14_pu, s14_pv : signed(15 downto 0) := (others => '0');
    signal s15_u, s15_v : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls and the field sequencer
    ---------------------------------------------------------------------------
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6, s_h12 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_st   : unsigned(3 downto 0) := (others => '0');
    signal s_z    : unsigned(3 downto 0) := (others => '0');
    signal s_szq  : unsigned(23 downto 0) := (others => '0');
    signal s_cwm1 : unsigned(4 downto 0) := to_unsigned(2, 5);
    signal s_chm1 : unsigned(4 downto 0) := to_unsigned(2, 5);
    signal s_shx, s_shy : unsigned(2 downto 0) := "010";
    signal s_rho  : unsigned(7 downto 0) := to_unsigned(114, 8);
    signal s_gx, s_gy : std_logic := '0';
    signal s_gc   : unsigned(6 downto 0) := to_unsigned(20, 7);
    signal s_stn  : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_g1l, s_g1h : signed(10 downto 0) := (others => '0');
    signal s_g1   : unsigned(11 downto 0) := to_unsigned(640, 12);
    signal s_gfl, s_gfh : signed(16 downto 0) := (others => '0');
    signal s_gf, s_gf1, s_gfs : unsigned(9 downto 0) := to_unsigned(71, 10);
    signal s_szq1 : unsigned(7 downto 0) := (others => '0');
    signal s_rho1 : unsigned(7 downto 0) := to_unsigned(85, 8);
    signal s_cwm2 : unsigned(4 downto 0) := to_unsigned(1, 5);
    signal s_gx2  : std_logic := '0';
    signal s_lt   : signed(9 downto 0) := (others => '0');
    signal s_cf   : signed(10 downto 0) := (others => '0');
    signal s_gg   : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal s_ta   : unsigned(4 downto 0) := to_unsigned(3, 5);
    signal s_zi   : unsigned(2 downto 0) := (others => '0');
    signal s_yon, s_yoff, s_yl1, s_yl2, s_yl3 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uon, s_von, s_uoff, s_voff : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_dy, s_du, s_dv : signed(10 downto 0) := (others => '0');
    signal s_fcq  : unsigned(11 downto 0) := (others => '0');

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
                when 5 | 6 | 14 =>
                    s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11);
                when others =>
                    s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0          => s_cls <= "011";     -- 480i
                when 4          => s_cls <= "100";     -- 480p
                when 8          => s_cls <= "101";     -- 576i
                when 12         => s_cls <= "110";     -- 576p
                when 5 | 6 | 14 => s_cls <= "010";     -- 720p
                when 1 | 2 | 10 => s_cls <= "001";     -- 1080i
                when others     => s_cls <= "000";     -- 1080p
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
    -- Input side: latch, field detect, luma as 0 .. 255 (or the Osc source)
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_go : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- t1: input latch (luma only: the screen has its own colours)
            s1_y  <= unsigned(data_in.y);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 15 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(11 downto 1) & g_avid;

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

            -- virtual coordinates (1080-line units) for the Osc source, one clock ahead of g_avid so that
            -- the source's first pixel is the line's first pixel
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
            v_yi := resize(s_vy(18 downto 8), 12);
            s_o1 <= v_yi + resize(s_fcq(11 downto 2), 12);
            s_o2 <= v_yi - resize(s_fcq(11 downto 1), 12);

            -- t2 .. t4: luma above black as 0 .. 255 (x 0.289)
            s2_y <= s1_y;
            if s2_y > 64 then s3_e <= s2_y - 64; else s3_e <= (others => '0'); end if;
            s4_l <= resize(s3_e(9 downto 2), 9) + resize(s3_e(9 downto 5), 9) + resize(s3_e(9 downto 7), 9);

            -- t5: the source. Osc = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            if s_sw(4) = '1' then
                s5_l <= resize(v_t1(7 downto 1), 8) + resize(v_t2, 8);
            elsif s4_l(8) = '1' then
                s5_l <= to_unsigned(255, 8);
            else
                s5_l <= s4_l(7 downto 0);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_rvs : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs(3) = '1' then
                r_vs(to_integer(s_j3)) <= "000" & std_logic_vector(s_vn);
            end if;
            s_vq <= r_vs(to_integer(s_j0));
        end if;
    end process;

    p_re : process(clk)
    begin
        if rising_edge(clk) then
            if s_ewe = '1' then
                r_e(to_integer(s_wadr)) <= std_logic_vector(s_wa) & std_logic_vector(s_wb);
            end if;
            s_eq <= r_e(to_integer(s_j4));
        end if;
    end process;

    p_rpu : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs(6) = '1' and s_cmp = '1' then
                r_pu(to_integer(s_j6)) <= std_logic_vector(s_p);
            end if;
            s_puq <= r_pu(to_integer(s_j4));
        end if;
    end process;

    p_rq : process(clk)
    begin
        if rising_edge(clk) then
            if s_qwe = '1' then
                r_q(to_integer(s_qa)) <= s_qb;
            end if;
            s_qo <= r_q(to_integer(s_dja));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells: sums, tone, and the diffusion loop
    ---------------------------------------------------------------------------
    p_cell : process(clk)
        variable v_ls  : std_logic;
        variable v_sum : unsigned(12 downto 0);
        variable v_hs  : unsigned(12 downto 0);
        variable v_m   : unsigned(12 downto 0);
        variable v_q   : signed(19 downto 0);
        variable v_r   : signed(14 downto 0);
        variable v_x3, v_y3, v_d3 : unsigned(2 downto 0);
        variable v_pt  : std_logic_vector(5 downto 0);
        variable v_th  : signed(10 downto 0);
        variable v_pl, v_pu : unsigned(7 downto 0);
        variable v_a   : signed(11 downto 0);
        variable v_b   : signed(11 downto 0);
        variable v_sh  : signed(11 downto 0);
        variable v_ps  : signed(10 downto 0);
        variable v_s   : std_logic;
        variable v_0, v_1, v_t : signed(10 downto 0);
        variable v_pd  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            v_ls := g_avid and not s_av(1);

            -- lines and cell rows
            if s_ln = s_chm1 then s_cmp <= '1'; else s_cmp <= '0'; end if;
            if s_ln = 0 then s_l0 <= '1'; else s_l0 <= '0'; end if;
            if v_ls = '1' then
                s_px <= (others => '0');
                s_cj <= (others => '0');
                s_kv <= '0';
                s_iv <= '0';
                if s_nav(10) = '1' then
                    -- the field's first line: a row of one line, so that the screen has bits from line 2 on
                    s_ln    <= s_chm1;
                    s_first <= '1';
                    s_cr    <= (others => '0');
                elsif s_ln = s_chm1 then
                    s_ln    <= (others => '0');
                    s_first <= '0';
                    s_cr    <= s_cr + 1;
                else
                    s_ln <= s_ln + 1;
                end if;
            end if;

            -- c0: the cell's sum along this line, as a mean (the cell's width rounded up to a power of two)
            s_cs <= '0' & s_cs(0 to 6);
            if s_av(1) = '1' then
                if s_px = 0 then
                    v_sum := resize(s5_l, 13);
                else
                    v_sum := s_hacc + resize(s5_l, 13);
                end if;
                s_hacc <= v_sum;
                if s_px = s_cwm1 then
                    s_px    <= (others => '0');
                    s_cs(0) <= '1';
                    s_j0    <= s_cj;
                    s_cj    <= s_cj + 1;
                    case to_integer(s_shx) is
                        when 1      => v_hs := shift_right(v_sum, 1);
                        when 2      => v_hs := shift_right(v_sum, 2);
                        when 3      => v_hs := shift_right(v_sum, 3);
                        when 4      => v_hs := shift_right(v_sum, 4);
                        when others => v_hs := shift_right(v_sum, 5);
                    end case;
                    s_hs <= v_hs(7 downto 0);
                else
                    s_px <= s_px + 1;
                end if;
            end if;

            -- c1 .. c3: the column sum (memory out at c1, re-registered at c2, added at c3, written back at c4)
            s_j1 <= s_j0; s_j2 <= s_j1; s_j3 <= s_j2; s_j4 <= s_j3; s_j5 <= s_j4; s_j6 <= s_j5;
            s_hs1 <= s_hs; s_hs2 <= s_hs1;
            s_vq2 <= unsigned(s_vq(12 downto 0));
            if s_l0 = '1' or s_first = '1' then
                s_vn <= resize(s_hs2, 13);
            else
                s_vn <= s_vq2 + resize(s_hs2, 13);
            end if;

            -- c4: the mean; the threshold pattern at this cell
            if s_first = '1' then s_gfs <= s_gf1; else s_gfs <= s_gf; end if;
            case to_integer(s_shy) is
                when 0      => v_m := s_vn;
                when 1      => v_m := shift_right(s_vn, 1);
                when 2      => v_m := shift_right(s_vn, 2);
                when 3      => v_m := shift_right(s_vn, 3);
                when 4      => v_m := shift_right(s_vn, 4);
                when others => v_m := shift_right(s_vn, 5);
            end case;
            if s_first = '1' then
                s_m <= s_vn(7 downto 0);
            else
                s_m <= v_m(7 downto 0);
            end if;
            v_x3 := s_j3(2 downto 0);
            v_y3 := s_cr;
            v_d3 := v_x3 + v_y3;
            if s_sw(0) = '0' then
                v_pt := (v_x3(0) xor v_y3(0)) & v_y3(0) & (v_x3(1) xor v_y3(1)) & v_y3(1) & (v_x3(2) xor v_y3(2)) & v_y3(2);
            else
                v_pt := v_d3(0) & v_d3(1) & v_d3(2) & "100";
            end if;
            s_pat <= signed((not v_pt(5)) & v_pt(4 downto 0));          -- pattern - 32

            -- c5: mean x gain; pattern x Steady
            s_ml <= f_mul(signed('0' & s_m), s_gfs(4 downto 0));
            s_mh <= f_mul(signed('0' & s_m), s_gfs(9 downto 5));
            s_tp <= f_mul(s_pat, s_ta);

            -- c6: tone 0 .. 255; threshold; the errors handed down to this cell (none on the first row)
            if s_cs(5) = '1' then
                v_q := resize(s_ml, 20) + shift_left(resize(s_mh, 20), 5);
                v_r := resize(shift_right(v_q, 5), 15) + resize(s_cf, 15);
                if v_r < 0 then
                    s_p <= (others => '0');
                elsif v_r > 255 then
                    s_p <= (others => '1');
                else
                    s_p <= unsigned(v_r(7 downto 0));
                end if;
                s_pl <= s_p;
                if s_j5 = 0 then s_isj0 <= '1'; else s_isj0 <= '0'; end if;
                v_th  := to_signed(128, 11) + resize(shift_right(s_tp, 3), 11);
                s_thr <= v_th(9 downto 0);
                if s_first = '1' then
                    s_ea <= (others => '0');
                    s_eb <= (others => '0');
                else
                    s_ea <= signed(s_eq(15 downto 7));
                    s_eb <= signed(s_eq(6 downto 0));
                end if;
                s_pu <= unsigned(s_puq);
            end if;

            -- c7: Edges (the tone pushed away from the cell to the left and the cell above); error - threshold
            if s_cs(6) = '1' then
                if s_isj0 = '1' then v_pl := s_p; else v_pl := s_pl; end if;
                if s_first = '1' then v_pu := s_p; else v_pu := s_pu; end if;
                v_a  := signed(resize(s_p & '0', 12)) + signed(resize(s_p, 12));
                v_b  := signed(resize(v_pl, 12)) + signed(resize(v_pu, 12));
                v_sh := v_a - v_b;
                if s_sw(3) = '0' then
                    s_ps <= s_p;
                elsif v_sh < 0 then
                    s_ps <= (others => '0');
                elsif v_sh > 255 then
                    s_ps <= (others => '1');
                else
                    s_ps <= unsigned(v_sh(7 downto 0));
                end if;
                s_a7 <= resize(s_ea, 11);
                s_at <= resize(s_ea, 11) - resize(s_thr, 11);
                s_am <= resize(s_ea, 11) - 255;
                s_b7 <= s_eb;
            end if;

            -- two more steps after the line's last cell (the last cell's decision, and its column's write)
            s_fs  <= '0';
            s_fs2 <= '0';
            if s_av(1) = '0' and s_av(2) = '1' then
                s_fc   <= to_unsigned(1, 5);
                s_nc   <= s_cj;
                s_ncm1 <= s_cj - 1;
            elsif s_fc /= 0 then
                s_fc <= s_fc + 1;
                if s_cmp = '1' and s_fc = 14 then
                    s_fs <= '1';
                end if;
                if s_cmp = '1' and s_fc = 18 then
                    s_fs  <= '1';
                    s_fs2 <= '1';
                end if;
            end if;

            -- the loop, step 1 (c8): take in the next cell's tone + error; decide the cell before it
            v_s := (s_cs(7) and s_cmp) or s_fs;
            s_qwe  <= '0';
            if v_s = '1' then
                v_ps := signed(resize(s_ps, 11));
                s_pa <= v_ps + s_a7;
                s_pt <= v_ps + s_at;
                s_pm <= v_ps + s_am;
                s_b0 <= s_b7; s_b1 <= s_b0; s_b2 <= s_b1;
                v_0 := s_base  + resize(s_d, 11);
                v_1 := s_basem + resize(s_d, 11);
                v_t := s_baset + resize(s_d, 11);
                if s_kv = '0' then
                    -- the row's first step: nothing to decide yet
                    s_kv  <= '1';
                    s_k   <= (others => '0');
                    s_err <= (others => '0');
                    s_iv  <= '0';
                    s_pv  <= '0';
                else
                    if s_fs2 = '1' then
                        s_err <= (others => '0');
                    elsif v_t(10) = '0' then
                        s_err  <= v_1(8 downto 0);
                        s_qb   <= "1";
                        s_qwe  <= '1';
                    else
                        s_err  <= v_0(8 downto 0);
                        s_qb   <= "0";
                        s_qwe  <= '1';
                    end if;
                    s_qa <= s_k;
                    s_ki <= s_k;
                    s_kp <= s_ki;
                    s_pv <= s_iv;
                    s_iv <= '1';
                    s_k  <= s_k + 1;
                end if;
            end if;

            -- step 2: the decided cell's error x Spread / 128; the next cell's sums take in the error before it
            s_sb <= v_s;
            if s_sb = '1' then
                v_pd  := f_mul(s_err, s_gg);
                s_d   <= v_pd(13 downto 7);
                s_dp  <= s_d;
                s_dpp <= s_dp;
                s_base  <= s_pa + resize(s_d, 11);
                s_baset <= s_pt + resize(s_d, 11);
                s_basem <= s_pm + resize(s_d, 11);
            end if;

            -- then the column before the decided cell is complete: three errors from this row + the part
            -- the row above left for the row after
            s_sc  <= s_sb;
            s_ewe <= '0';
            if s_sc = '1' then
                s_wa   <= resize(s_d, 9) + resize(s_dp, 9) + resize(s_dpp, 9) + resize(s_b2, 9);
                s_wb   <= s_dp;
                s_wadr <= s_kp;
                s_ewe  <= s_pv;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Screen
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_b  : std_logic;
        variable v_tv : std_logic_vector(8 downto 0);
        variable v_n  : unsigned(3 downto 0);
        variable v_wy : unsigned(2 downto 0);
        variable v_u  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- t6: the cell this pixel is in (a part cell at the line's end shows the last whole cell); gaps
            if s_cj = s_nc then
                s_dja <= s_ncm1;
            else
                s_dja <= s_cj;
            end if;
            s_gap6 <= '0';
            if s_sw(2) = '1' and ((s_gx = '1' and s_px = s_cwm1) or (s_gx2 = '1' and s_px = s_cwm2)
                                  or (s_gy = '1' and s_ln = s_chm1)) then
                s_gap6 <= '1';
            end if;
            s_top6 <= s_first;
            s_gap7 <= s_gap6;
            s_top7 <= s_top6;

            -- t8: the bit (the field's first line and the gaps are unlit)
            v_b := s_qo(0);
            s_bit <= s_bit(7 downto 0) & ((v_b xor s_sw(1)) and not s_gap7 and not s_top7);

            -- t13: weights about the pixel at s_bit(4): [1 2 1] for luma, [1 2 2 2 2 2 2 2 1] for chroma; taps
            -- outside the line take the centre's value
            for k in 0 to 8 loop
                if s_av(4 + k) = '1' then
                    v_tv(k) := s_bit(k);
                else
                    v_tv(k) := s_bit(4);
                end if;
            end loop;
            v_wy := "000";
            if v_tv(3) = '1' then v_wy := v_wy + 1; end if;
            if s_bit(4) = '1' then v_wy := v_wy + 2; end if;
            if v_tv(5) = '1' then v_wy := v_wy + 1; end if;
            s_wy <= v_wy;
            v_n := "0000";
            for k in 1 to 7 loop
                if v_tv(k) = '1' then v_n := v_n + 1; end if;
            end loop;
            s_wc <= resize(v_n & '0', 5) + resize(unsigned(v_tv(0 downto 0)), 5) + resize(unsigned(v_tv(8 downto 8)), 5);

            -- t14: luma from five levels; chroma step x weight
            case to_integer(s_wy) is
                when 0      => s14_y <= s_yoff;
                when 1      => s14_y <= s_yl1;
                when 2      => s14_y <= s_yl2;
                when 3      => s14_y <= s_yl3;
                when others => s14_y <= s_yon;
            end case;
            s14_pu <= f_mul(s_du, s_wc);
            s14_pv <= f_mul(s_dv, s_wc);

            -- t15
            s15_y <= s14_y;
            v_u   := signed(resize(s_uoff, 12)) + resize(shift_right(s14_pu, 4), 12);
            s15_u <= unsigned(v_u(9 downto 0));
            v_u   := signed(resize(s_voff, 12)) + resize(shift_right(s14_pv, 4), 12);
            s15_v <= unsigned(v_u(9 downto 0));

            -- t16: gate (U and V exchanged for the hardware)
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

    ---------------------------------------------------------------------------
    -- Sequencer: once a field, in vertical blanking
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k  : unsigned(9 downto 0);
        variable v_w  : unsigned(14 downto 0);
        variable v_e  : signed(10 downto 0);
        variable v_g  : unsigned(20 downto 0);
        variable v_c  : signed(12 downto 0);
        variable v_zi : integer range 0 to 7;
    begin
        if rising_edge(clk) then
            s_szq  <= to_unsigned(C_SZ(to_integer(s_cls & s_z)), 24);
            s_szq1 <= to_unsigned(C_SZ1(to_integer(s_cls & s_z)), 8);
            v_zi  := to_integer(s_zi);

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
                s_sw  <= registers_in(6)(4 downto 0);
                s_fcq <= s_fcq + resize(s_fstep, 12);
                s_z   <= s_h12(9 downto 6);
                s_st  <= to_unsigned(1, 4);
            else
                case to_integer(s_st) is
                    when 1 =>
                        -- Contrast 8 .. 71 sixteenths; Video 0 .. 32; Spread 0 .. 21; Steady 3 .. 31; Light +-192
                        s_gc  <= to_unsigned(8, 7) + resize(s_h1(9 downto 4), 7);
                        s_stn <= resize(s_h6(9 downto 5), 6) + resize(s_h6(9 downto 9), 6);
                        v_w   := resize(s_h3 & "0000", 15) + resize(s_h3 & "00", 15) + resize(s_h3 & '0', 15);
                        s_gg  <= v_w(14 downto 10);
                        v_w   := resize(s_h4 & "00000", 15) - resize(s_h4 & '0', 15) - resize(s_h4, 15);
                        s_ta  <= v_w(14 downto 10) + 3;
                        v_e   := signed(resize(s_h2, 11)) - 512;
                        s_lt  <= resize(shift_right(v_e, 2), 10) + resize(shift_right(v_e, 3), 10);
                        s_zi  <= s_h5(9 downto 7);
                        s_st  <= to_unsigned(2, 4);
                    when 2 =>
                        s_cwm1 <= s_szq(23 downto 19);
                        s_chm1 <= s_szq(18 downto 14);
                        s_shx  <= s_szq(13 downto 11);
                        s_shy  <= s_szq(10 downto 8);
                        s_rho  <= s_szq(7 downto 0);
                        s_rho1 <= s_szq1;
                        s_g1l  <= f_mul(signed('0' & s_gc), s_stn(2 downto 0));
                        s_g1h  <= f_mul(signed('0' & s_gc), s_stn(5 downto 3));
                        s_yon  <= to_unsigned(C_SCR(v_zi, 0), 10);
                        s_uon  <= to_unsigned(C_SCR(v_zi, 1), 10);
                        s_von  <= to_unsigned(C_SCR(v_zi, 2), 10);
                        s_yoff <= to_unsigned(C_SCR(v_zi, 3), 10);
                        s_uoff <= to_unsigned(C_SCR(v_zi, 4), 10);
                        s_voff <= to_unsigned(C_SCR(v_zi, 5), 10);
                        s_st   <= to_unsigned(3, 4);
                    when 3 =>
                        v_c  := resize(s_g1l, 13) + shift_left(resize(s_g1h, 13), 3);
                        s_g1 <= unsigned(v_c(11 downto 0));
                        s_dy <= signed(resize(s_yon, 11)) - signed(resize(s_yoff, 11));
                        s_du <= signed(resize(s_uon, 11)) - signed(resize(s_uoff, 11));
                        s_dv <= signed(resize(s_von, 11)) - signed(resize(s_voff, 11));
                        -- gaps only where a cell has room for one
                        if s_cwm1 >= 2 then s_gx <= '1'; else s_gx <= '0'; end if;
                        if s_cwm1 >= 5 then s_gx2 <= '1'; else s_gx2 <= '0'; end if;
                        s_cwm2 <= s_cwm1 - 1;
                        if s_chm1 >= 1 then s_gy <= '1'; else s_gy <= '0'; end if;
                        s_st <= to_unsigned(4, 4);
                    when 4 =>
                        s_gfl <= f_mul(signed('0' & s_g1), s_rho(3 downto 0));
                        s_gfh <= f_mul(signed('0' & s_g1), s_rho(7 downto 4));
                        v_c   := to_signed(128, 13) + resize(s_lt, 13) - signed(resize(s_g1(11 downto 2), 13));
                        s_cf  <= v_c(10 downto 0);
                        v_e   := signed(resize(s_yoff, 11)) + shift_right(s_dy, 2);
                        s_yl1 <= unsigned(v_e(9 downto 0));
                        s_st  <= to_unsigned(5, 4);
                    when 5 =>
                        v_g   := unsigned(resize(s_gfl, 21)) + shift_left(unsigned(resize(s_gfh, 21)), 4);
                        s_gf  <= v_g(19 downto 10);
                        v_e   := signed(resize(s_yoff, 11)) + shift_right(s_dy, 1);
                        s_yl2 <= unsigned(v_e(9 downto 0));
                        s_st  <= to_unsigned(6, 4);
                    when 6 =>
                        v_e   := signed(resize(s_yl2, 11)) + shift_right(s_dy, 2);
                        s_yl3 <= unsigned(v_e(9 downto 0));
                        s_gfl <= f_mul(signed('0' & s_g1), s_rho1(3 downto 0));
                        s_gfh <= f_mul(signed('0' & s_g1), s_rho1(7 downto 4));
                        s_st  <= to_unsigned(7, 4);
                    when 7 =>
                        v_g   := unsigned(resize(s_gfl, 21)) + shift_left(unsigned(resize(s_gfh, 21)), 4);
                        s_gf1 <= v_g(19 downto 10);
                        s_st  <= to_unsigned(0, 4);
                    when others =>
                        null;
                end case;
            end if;
        end if;
    end process;

end architecture onebit;
