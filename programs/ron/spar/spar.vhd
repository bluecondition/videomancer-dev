-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Spar
-- Author:              czartroniks
--
-- Quartz's rule with the colour carried. Everything bright in the picture
-- grows a crystal down the screen, and each crystal is cut from the colour of
-- the place it grew from. One stored line holds a height and a colour for
-- every pixel: each scan line takes the best of the three heights above it
-- (up-left, up, up-right) less a decay, and the colour that goes with it; if
-- the camera is higher, the pixel starts a crystal of its own and takes the
-- camera's colour. Which of the three won is the crystal's face. The camera
-- picture stays wherever a pixel is its own tip.
--
-- Engine:
--   seed     luma boxed over 8 pixels (4 at SD), less black (or below white:
--            Seeds Dark), a soft floor, x Camera
--   line     r_h: height 14 bits (10.4) + colour 18 bits (Y 6 above black,
--            U and V 6 each about neutral, in sixteens) for the line above
--   step     best of (left - dl, centre - dc, right - dl) and its colour; dc
--            is the fall per line (Length), dl - dc the fall per pixel
--            sideways (Slope). Interlaced timings take two such steps a line
--   face     the winner: left, centre, right, or the seed itself (the tip)
--   display  carried colour x the face's light x a fade with the height
--            (1/4 at the crystal's end, full from 410 levels up); chroma
--            x Tint, plus Quartz's gold / blue face tint x (1 - Tint); tips
--            show the camera picture (or flat white)
--   output   luma drawn toward black, [1 2 1] on Y, U and V
--
-- Latency: 28 clocks in every mode. processing_delay_clks = 28.
--
-- Register map:
--   registers_in(0)    K1 Slope    wide pyramids .. needles
--   registers_in(1)    K2 Light    lamp from one side .. the other
--   registers_in(2)    K3 Floor    how bright a thing must be to grow a crystal
--   registers_in(3)    K4 Tint     Quartz's gold and blue .. the tip's own colour
--   registers_in(4)    K5 Sweep    the lamp swings by itself (0 = still)
--   registers_in(5)    K6 Camera   camera strength: how tall the crystals grow
--   registers_in(6)(0) S7  Tips    Picture / Flat
--   registers_in(6)(1) S8  Shape   Cone / Extrude
--   registers_in(6)(2) S9  Colour  True / Opposite
--   registers_in(6)(3) S10 Seeds   Bright / Dark
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Length  short bevels .. crystals to the bottom
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture spar of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 28;

    -- "cN" = a register that holds pixel k N clocks after data_in carried it.
    constant C_N_Y  : natural := 18;   -- luma + sync ring   c2 -> c21
    constant C_N_UV : natural := 19;   -- chroma ring        c2 -> c22
    constant C_N_C  : natural := 11;   -- seed colour ring   c2 -> c14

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

    -- height less a decay, never below zero
    function f_sub(h, d : unsigned(13 downto 0)) return unsigned is
        variable v : unsigned(14 downto 0);
    begin
        v := resize(h, 15) - resize(d, 15);
        if v(14) = '1' then
            return to_unsigned(0, 14);
        end if;
        return v(13 downto 0);
    end function;

    -- knob -> decay in sixteenths of a 10-bit step: 4 .. 1008, doubling every 128 counts
    function f_fdec(t : unsigned(9 downto 0)) return unsigned is
        variable v6 : unsigned(5 downto 0);
        variable r  : unsigned(9 downto 0);
    begin
        v6 := '1' & t(6 downto 2);
        case to_integer(t(9 downto 7)) is
            when 0      => r := "0000000" & v6(5 downto 3);
            when 1      => r := "000000" & v6(5 downto 2);
            when 2      => r := "00000" & v6(5 downto 1);
            when 3      => r := "0000" & v6;
            when 4      => r := "000" & v6 & "0";
            when 5      => r := "00" & v6 & "00";
            when 6      => r := "0" & v6 & "000";
            when others => r := v6 & "0000";
        end case;
        return r;
    end function;

    -- the camera's pixel as the stored colour: Y 6 bits above black, U and V 6 bits about neutral (sixteens)
    function f_c6(c : unsigned(9 downto 0)) return std_logic_vector is
        variable w : unsigned(10 downto 0);
        variable q : std_logic_vector(5 downto 0);
    begin
        w := resize(c, 11) + 8;
        if w(10) = '1' then
            q := "111111";
        else
            q := std_logic_vector(w(9 downto 4));
        end if;
        return (not q(5)) & q(4 downto 0);
    end function;

    function f_seed(y, u, v : unsigned(9 downto 0)) return std_logic_vector is
        variable d : signed(11 downto 0);
        variable r : std_logic_vector(17 downto 0);
    begin
        d := signed(resize(y, 12)) - to_signed(56, 12);
        if d(11) = '1' then
            r(17 downto 12) := "000000";
        else
            r(17 downto 12) := std_logic_vector(d(9 downto 4));
        end if;
        r(11 downto 6) := f_c6(u);
        r(5 downto 0)  := f_c6(v);
        return r;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_hline is array (0 to 2047) of std_logic_vector(31 downto 0);
    type t_ry    is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_ruv   is array (0 to 255) of std_logic_vector(31 downto 0);

    signal r_h   : t_hline := (others => (others => '0'));   -- colour & height of the line above
    signal r_ry  : t_ry    := (others => (others => '0'));   -- luma + syncs alignment
    signal r_ruv : t_ruv   := (others => (others => '0'));   -- chroma alignment
    signal r_rc  : t_ruv   := (others => (others => '0'));   -- seed colour alignment

    signal s_q     : std_logic_vector(31 downto 0) := (others => '0');
    signal s_rc_q  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_ry_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_ruv_q : std_logic_vector(31 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_h   : signal is true;
    attribute no_rw_check of r_ry  : signal is true;
    attribute no_rw_check of r_ruv : signal is true;
    attribute no_rw_check of r_rc  : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_sd      : std_logic := '0';
    signal s_two     : std_logic := '0';
    signal s_vc, s_hc : std_logic_vector(1 downto 0) := "00";
    signal s_slow    : std_logic := '0';
    signal s_r50     : std_logic := '0';
    signal s_vstep_x : unsigned(2 downto 0) := (others => '0');
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn : std_logic := '0';
    signal s2_y, s2_u, s2_v : unsigned(9 downto 0) := (others => '0');
    signal s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(27 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(9 downto 0) := (others => '0');

    -- seed
    signal s_yd   : unsigned(9 downto 0) := (others => '0');
    signal s_p1, s_p1a, s_p1b : unsigned(10 downto 0) := (others => '0');
    signal s_p2, s_p2a, s_p2b, s_p2c, s_p2d : unsigned(11 downto 0) := (others => '0');
    signal s_p3   : unsigned(12 downto 0) := (others => '0');
    signal s_lv, s_lv1 : unsigned(9 downto 0) := (others => '0');
    signal s_a    : signed(10 downto 0) := (others => '0');
    signal s_s0   : signed(10 downto 0) := (others => '0');
    signal s_gl   : signed(14 downto 0) := (others => '0');
    signal s_gh   : signed(15 downto 0) := (others => '0');
    signal s_v    : unsigned(9 downto 0) := (others => '0');
    signal s_src  : unsigned(9 downto 0) := (others => '0');
    signal s_vm   : unsigned(10 downto 0) := (others => '0');
    signal s_snz, s_snz16 : std_logic := '0';

    -- the stored line and the two sub-steps
    signal s_first : std_logic := '1';
    signal s_ra, s_wa : unsigned(10 downto 0) := (others => '0');
    signal s_wn, s_wm, s_wo : unsigned(13 downto 0) := (others => '0');
    signal s_al, s_ac, s_ar : unsigned(13 downto 0) := (others => '0');
    signal s_ba, s_bm, s_bo : unsigned(13 downto 0) := (others => '0');
    signal s_ta, s_tam, s_ta14 : std_logic_vector(1 downto 0) := "00";
    signal s_bl, s_bc, s_br : unsigned(13 downto 0) := (others => '0');
    signal s_bb   : unsigned(13 downto 0) := (others => '0');
    signal s_tb   : std_logic_vector(1 downto 0) := "00";
    signal s_hn   : unsigned(13 downto 0) := (others => '0');
    signal s_tg   : std_logic_vector(1 downto 0) := "00";
    signal s_cwn, s_cwm, s_cwo : std_logic_vector(17 downto 0) := (others => '0');
    signal s_cal, s_cac, s_car : std_logic_vector(17 downto 0) := (others => '0');
    signal s_cba, s_cbm, s_cbo : std_logic_vector(17 downto 0) := (others => '0');
    signal s_cbl, s_cbc, s_cbr : std_logic_vector(17 downto 0) := (others => '0');
    signal s_cbb, s_cn, s_sc   : std_logic_vector(17 downto 0) := (others => '0');

    -- display
    signal s_ph   : std_logic := '0';
    signal s_fade : unsigned(7 downto 0) := (others => '0');
    signal s_f    : unsigned(7 downto 0) := (others => '0');
    signal s_kl, s_kh : signed(12 downto 0) := (others => '0');
    signal s_k    : unsigned(7 downto 0) := (others => '0');
    signal s_y6a, s_y6b, s_y6c : unsigned(5 downto 0) := (others => '0');
    signal s_csa, s_csb, s_csc, s_csd : signed(5 downto 0) := (others => '0');
    signal s_cs7  : signed(6 downto 0) := (others => '0');
    signal s_yp   : signed(14 downto 0) := (others => '0');
    signal s_ktp  : signed(13 downto 0) := (others => '0');
    signal s_kt   : unsigned(7 downto 0) := (others => '0');
    signal s_cab  : unsigned(4 downto 0) := (others => '0');
    signal s_cp   : signed(14 downto 0) := (others => '0');
    signal s_qp   : signed(15 downto 0) := (others => '0');
    signal s_df, s_df1, s_df2 : unsigned(9 downto 0) := (others => '0');
    signal s_own, s_snzd, s_phd : std_logic_vector(23 downto 17) := (others => '0');
    signal s_tq, s_tn : std_logic_vector(22 downto 17) := (others => '0');
    signal s_cx   : unsigned(9 downto 0) := (others => '0');
    signal s_yr, s_cd, s_cu, s_cw : unsigned(9 downto 0) := (others => '0');
    signal s_d    : unsigned(9 downto 0) := (others => '0');
    signal s_iu, s_iv, s_iu1, s_iv1 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_yo, s_w1, s_w2, s_fy : unsigned(9 downto 0) := (others => '0');
    signal s_u1, s_u2, s_fu : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_x1, s_x2, s_fv : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_sy is array (22 to 27) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- Controls, once a field
    ---------------------------------------------------------------------------
    signal s_sq   : std_logic_vector(4 downto 1) := (others => '0');
    signal s_h12, s_h1, s_h4 : unsigned(9 downto 0) := (others => '0');
    signal s_k2, s_k3, s_k5, s_k6 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_dd, s_ss : unsigned(9 downto 0) := (others => '0');
    signal s_dm, s_sm : unsigned(13 downto 0) := (others => '0');
    signal s_dc, s_dl : unsigned(13 downto 0) := (others => '0');
    signal s_gain : unsigned(8 downto 0) := (others => '0');
    signal s_floor : unsigned(9 downto 0) := (others => '0');
    signal s_cua, s_cva : unsigned(4 downto 0) := (others => '0');
    signal s_t5   : unsigned(4 downto 0) := (others => '0');
    signal s_stp  : unsigned(12 downto 0) := (others => '0');
    signal s_phs, s_th : unsigned(15 downto 0) := (others => '0');
    signal s_fl, s_fr : unsigned(7 downto 0) := to_unsigned(96, 8);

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
                when 0 | 4      => s_sd <= '1'; s_vc <= "10"; s_hc <= "10"; s_vstep_x <= "100";   -- 480
                when 8 | 12     => s_sd <= '1'; s_vc <= "11"; s_hc <= "10"; s_vstep_x <= "100";   -- 576
                when 5 | 6 | 14 => s_sd <= '0'; s_vc <= "01"; s_hc <= "01"; s_vstep_x <= "011";   -- 720p
                when others     => s_sd <= '0'; s_vc <= "00"; s_hc <= "00"; s_vstep_x <= "010";   -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_two <= '1';   -- interlaced: two steps a line
                when others             => s_two <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_slow <= '0'; s_r50 <= '0';   -- 60 fields
                when 1 | 5 | 8 | 12          => s_slow <= '0'; s_r50 <= '1';   -- 50
                when 11 | 3 | 9              => s_slow <= '1'; s_r50 <= '1';   -- 25, 24
                when others                  => s_slow <= '1'; s_r50 <= '0';   -- 30
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Input side: latch, vertical blanking, Osc source, alignment rings
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_ls : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- c1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s_av(1) <= data_in.avid;
            for i in 2 to 27 loop
                s_av(i) <= s_av(i - 1);
            end loop;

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
            v_ls := data_in.avid and not s_av(1);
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
            s_o1 <= v_yi + resize(s_fc, 12);
            s_o2 <= v_yi - resize(s_fc & '0', 12);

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
            s2_hs <= s1_hs;
            s2_vs <= s1_vs;
            s2_fn <= s1_fn;

            s_wp <= s_wp + 1;
        end if;
    end process;

    p_rry : process(clk)
    begin
        if rising_edge(clk) then
            r_ry(to_integer(s_wp)) <= "000" & s2_fn & s2_vs & s2_hs & std_logic_vector(s2_y);
            s_ry_q <= r_ry(to_integer(s_wp - C_N_Y));
        end if;
    end process;

    p_rruv : process(clk)
    begin
        if rising_edge(clk) then
            r_ruv(to_integer(s_wp)) <= "000000" & std_logic_vector(s2_v) & "000000" & std_logic_vector(s2_u);
            s_ruv_q <= r_ruv(to_integer(s_wp - C_N_UV));
        end if;
    end process;

    -- the camera's colour as the stored word, for the pixel that starts a crystal
    p_rrc : process(clk)
    begin
        if rising_edge(clk) then
            r_rc(to_integer(s_wp)) <= "00000000000000" & f_seed(s2_y, s2_u, s2_v);
            s_rc_q <= r_rc(to_integer(s_wp - C_N_C));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Seed level
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_yb  : unsigned(9 downto 0);
        variable v_p10 : unsigned(9 downto 0);
        variable v_d   : signed(11 downto 0);
        variable v_a4  : unsigned(9 downto 0);
        variable v_pr  : signed(19 downto 0);
    begin
        if rising_edge(clk) then
            -- c3..c5: box of 8 (two, four, eight); black outside the line
            if s_av(2) = '1' then
                v_yb := s2_y;
            else
                v_yb := to_unsigned(64, 10);
            end if;
            s_yd  <= v_yb;
            s_p1  <= resize(v_yb, 11) + resize(s_yd, 11);
            s_p1a <= s_p1;
            s_p1b <= s_p1a;
            s_p2  <= resize(s_p1, 12) + resize(s_p1b, 12);
            s_p2a <= s_p2;
            s_p2b <= s_p2a;
            s_p2c <= s_p2b;
            s_p2d <= s_p2c;
            if s_sd = '1' then
                s_p3 <= s_p2b & '0';                               -- SD: the middle four
            else
                s_p3 <= resize(s_p2, 13) + resize(s_p2d, 13);
            end if;

            -- the box is centred 3.5 pixels back: it is the level of the pixel that is at c9 now
            -- c10: above black, or below white
            v_p10 := s_p3(12 downto 3);
            if s_sw(3) = '1' then
                v_d := to_signed(940, 12) - signed(resize(v_p10, 12));
            else
                v_d := signed(resize(v_p10, 12)) - to_signed(64, 12);
            end if;
            if v_d(11) = '1' then
                s_lv <= (others => '0');
            else
                s_lv <= unsigned(v_d(9 downto 0));
            end if;

            -- c11, c12: soft floor (nothing at the floor, the level itself a third above it)
            s_a   <= signed(resize(s_lv, 11)) - signed(resize(s_floor, 11));
            s_lv1 <= s_lv;
            v_a4  := unsigned(s_a(7 downto 0)) & "00";
            if s_a(10) = '1' or s_a = 0 then
                s_s0 <= (others => '0');
            elsif s_a(9 downto 8) /= "00" or v_a4 >= s_lv1 then
                s_s0 <= signed(resize(s_lv1, 11));
            else
                s_s0 <= signed(resize(v_a4, 11));
            end if;

            -- c13, c14: x Camera
            s_gl <= f_mul(s_s0, s_gain(3 downto 0));
            s_gh <= f_mul(s_s0, s_gain(8 downto 4));
            v_pr := resize(s_gl, 20) + shift_left(resize(s_gh, 20), 4);
            s_v  <= unsigned(v_pr(17 downto 8));

            -- c15: the seed, and the seed with the margin that lets it win a near tie
            s_src <= s_v;
            s_vm  <= resize(s_v, 11) + 16;
            if s_v = 0 then
                s_snz <= '0';
            else
                s_snz <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The stored line: one write, one read, the read 9 pixels ahead
    ---------------------------------------------------------------------------
    p_ram : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(16) = '1' then
                r_h(to_integer(s_wa)) <= s_cn & std_logic_vector(s_hn);
            end if;
            s_q <= r_h(to_integer(s_ra));
        end if;
    end process;

    p_eng : process(clk)
        variable v_t   : std_logic_vector(1 downto 0);
        variable v_s14 : unsigned(13 downto 0);
        variable v_m15 : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then
            -- the first line of a field starts from nothing
            if s_fld = '1' then
                s_first <= '1';
            elsif s_av(10) = '1' and s_av(9) = '0' then
                s_first <= '0';
            end if;

            -- c7: read address = the pixel's column
            if s_av(7) = '1' then
                s_ra <= s_ra + 1;
            else
                s_ra <= (others => '0');
            end if;

            -- c9: the line above, three wide (nothing beyond the ends of the line)
            if s_av(8) = '1' and s_first = '0' then
                s_wn  <= unsigned(s_q(13 downto 0));
                s_cwn <= s_q(31 downto 14);
            else
                s_wn  <= (others => '0');
                s_cwn <= (others => '0');
            end if;
            s_wm  <= s_wn;
            s_wo  <= s_wm;
            s_cwm <= s_cwn;
            s_cwo <= s_cwm;

            -- c11: first step (interlaced timings only; otherwise the line passes straight through)
            if s_two = '1' then
                s_al <= f_sub(s_wo, s_dl);
                s_ac <= f_sub(s_wm, s_dc);
                if s_sw(1) = '1' then
                    s_ar <= (others => '0');
                else
                    s_ar <= f_sub(s_wn, s_dl);
                end if;
            else
                s_al <= (others => '0');
                s_ac <= s_wm;
                s_ar <= (others => '0');
            end if;
            s_cal <= s_cwo;
            s_cac <= s_cwm;
            s_car <= s_cwn;

            -- c12: best of three and its colour; a tie goes to the left, then to the centre
            if s_al >= s_ac and s_al >= s_ar then
                s_ba <= s_al;
                v_t  := "00";
            elsif s_ar > s_ac then
                s_ba <= s_ar;
                v_t  := "10";
            else
                s_ba <= s_ac;
                v_t  := "01";
            end if;
            if s_two = '0' then
                v_t := "01";
            end if;
            case v_t is
                when "00"   => s_cba <= s_cal;
                when "10"   => s_cba <= s_car;
                when others => s_cba <= s_cac;
            end case;
            s_ta  <= v_t;
            s_bm  <= s_ba;
            s_bo  <= s_bm;
            s_tam <= s_ta;
            s_cbm <= s_cba;
            s_cbo <= s_cbm;

            -- c14: second step
            s_bl <= f_sub(s_bo, s_dl);
            s_bc <= f_sub(s_bm, s_dc);
            if s_sw(1) = '1' then
                s_br <= (others => '0');
            else
                s_br <= f_sub(s_ba, s_dl);
            end if;
            s_ta14 <= s_tam;
            s_cbl  <= s_cbo;
            s_cbc  <= s_cbm;
            s_cbr  <= s_cba;

            -- c15: best of three and its colour; straight down keeps the first step's face
            if s_bl >= s_bc and s_bl >= s_br then
                s_bb  <= s_bl;
                s_tb  <= "00";
                s_cbb <= s_cbl;
            elsif s_br > s_bc then
                s_bb  <= s_br;
                s_tb  <= "10";
                s_cbb <= s_cbr;
            else
                s_bb  <= s_bc;
                s_tb  <= s_ta14;
                s_cbb <= s_cbc;
            end if;
            s_sc <= s_rc_q(17 downto 0);

            -- c16: against the seed; a pixel that is its own tip takes the camera's colour
            v_s14 := s_src & "0000";
            v_m15 := s_vm & "0000";
            if v_m15 >= resize(s_bb, 15) then
                s_tg <= "11";
                s_cn <= s_sc;
            else
                s_tg <= s_tb;
                s_cn <= s_cbb;
            end if;
            if v_s14 >= s_bb then
                s_hn <= v_s14;
            else
                s_hn <= s_bb;
            end if;
            s_snz16 <= s_snz;

            if s_av(16) = '1' then
                s_wa <= s_wa + 1;
            else
                s_wa <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Display and output
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_fd : unsigned(9 downto 0);
        variable v_k  : signed(16 downto 0);
        variable v_y  : unsigned(9 downto 0);
        variable v_a  : signed(15 downto 0);
        variable v_b  : signed(12 downto 0);
        variable v_q  : signed(12 downto 0);
        variable v_c  : signed(10 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_face : boolean;
    begin
        if rising_edge(clk) then
            -- U on even pixels, V on odd (phase of the pixel at c16)
            if s_av(16) = '1' then
                s_ph <= not s_ph;
            else
                s_ph <= '0';
            end if;

            -- c17: the fade with the height (1/4 at nothing, full from 410 levels up), the face's light, the colour
            v_fd := resize(s_hn(13 downto 6), 10) + 32 - resize(s_hn(13 downto 10), 10);
            if v_fd(9 downto 7) /= "000" then
                s_fade <= to_unsigned(128, 8);
            else
                s_fade <= v_fd(7 downto 0);
            end if;
            case s_tg is
                when "00"   => s_f <= s_fl;
                when "01"   => s_f <= to_unsigned(96, 8);
                when "10"   => s_f <= s_fr;
                when others => s_f <= (others => '0');
            end case;
            s_y6a <= unsigned(s_cn(17 downto 12));
            if s_ph = '0' then
                s_csa <= signed(s_cn(11 downto 6));
            else
                s_csa <= signed(s_cn(5 downto 0));
            end if;
            if s_tg = "00" or s_tg = "10" then
                s_tq(17) <= '1';
            else
                s_tq(17) <= '0';
            end if;
            if s_tg = "10" then
                s_tn(17) <= s_ph;
            else
                s_tn(17) <= not s_ph;
            end if;
            if s_tg = "11" then
                s_own(17) <= '1';
            else
                s_own(17) <= '0';
            end if;
            s_snzd(17) <= s_snz16;
            s_phd(17)  <= s_ph;
            for i in 18 to 23 loop
                s_own(i)  <= s_own(i - 1);
                s_snzd(i) <= s_snzd(i - 1);
                s_phd(i)  <= s_phd(i - 1);
            end loop;
            for i in 18 to 22 loop
                s_tq(i) <= s_tq(i - 1);
                s_tn(i) <= s_tn(i - 1);
            end loop;

            -- c18, c19: fade x light = the crystal's brightness, 0 .. 128
            s_kl  <= f_mul(signed('0' & s_fade), s_f(3 downto 0));
            s_kh  <= f_mul(signed('0' & s_fade), s_f(7 downto 4));
            s_y6b <= s_y6a;
            s_csb <= s_csa;
            v_k   := resize(s_kl, 17) + shift_left(resize(s_kh, 17), 4);
            s_k   <= unsigned(v_k(14 downto 7));
            s_y6c <= s_y6b;
            s_csc <= s_csb;

            -- c20: x the carried luma; x Tint
            s_yp  <= f_mul(signed('0' & s_k), s_y6c);
            s_ktp <= f_mul(signed('0' & s_k), s_t5);
            s_csd <= s_csc;

            -- c21: the face's luma above black; the chroma gain; True / Opposite; the gold / blue share
            v_y := unsigned(s_yp(12 downto 3));
            if v_y > 876 then
                s_df <= to_unsigned(876, 10);
            else
                s_df <= v_y;
            end if;
            s_kt <= unsigned(s_ktp(11 downto 4));
            if s_sw(2) = '1' then
                s_cs7 <= -resize(s_csd, 7);
            else
                s_cs7 <= resize(s_csd, 7);
            end if;
            if s_tq(20) = '0' then
                s_cab <= (others => '0');
            elsif s_phd(20) = '0' then
                s_cab <= s_cua;
            else
                s_cab <= s_cva;
            end if;

            -- c22: products
            s_cp  <= f_mul(s_cs7, s_kt);
            s_qp  <= f_mul(signed('0' & s_df), s_cab);
            s_df1 <= s_df;

            -- c23: one chroma value: neutral + the carried colour + the face tint
            v_a := resize(s_cp, 16) + to_signed(4100, 16);
            v_b := resize(v_a(15 downto 3), 13);
            v_q := signed(resize(unsigned(s_qp(13 downto 6)), 13));
            if s_tn(22) = '1' then
                v_b := v_b - v_q;
            else
                v_b := v_b + v_q;
            end if;
            if v_b(12) = '1' then
                s_cx <= (others => '0');
            elsif v_b(11 downto 10) /= "00" then
                s_cx <= to_unsigned(1023, 10);
            else
                s_cx <= unsigned(v_b(9 downto 0));
            end if;
            s_df2 <= s_df1;

            -- the camera's own pixel: rings out c21 / c22, in fabric c22 / c23, luma above black c23
            s_yr <= unsigned(s_ry_q(9 downto 0));
            v_c  := signed(resize(s_yr, 11)) - to_signed(64, 11);
            if v_c(10) = '1' then
                s_cd <= (others => '0');
            elsif v_c > 876 then
                s_cd <= to_unsigned(876, 10);
            else
                s_cd <= unsigned(v_c(9 downto 0));
            end if;
            s_cu <= unsigned(s_ruv_q(9 downto 0));
            s_cw <= unsigned(s_ruv_q(25 downto 16));

            -- c24: compose. A pixel that is its own tip shows the camera (or flat white); the rest is crystal
            v_face := false;
            if s_av(23) = '0' then
                s_d  <= (others => '0');
                s_iu <= to_unsigned(512, 10);
                s_iv <= to_unsigned(512, 10);
            elsif s_own(23) = '0' then
                v_face := true;
            elsif s_sw(0) = '1' then
                if s_snzd(23) = '1' then
                    s_d <= to_unsigned(876, 10);
                else
                    s_d <= (others => '0');
                end if;
                s_iu <= to_unsigned(512, 10);
                s_iv <= to_unsigned(512, 10);
            else
                s_d  <= s_cd;
                s_iu <= s_cu;
                s_iv <= s_cw;
            end if;
            if v_face then
                s_d <= s_df2;
                if s_phd(23) = '0' then
                    s_iu <= s_cx;
                else
                    s_iv <= s_cx;
                end if;
            end if;

            -- c25: luma drawn toward black (x 13/16); chroma waits
            s_yo  <= to_unsigned(64, 10) + resize(s_d(9 downto 1), 10) + resize(s_d(9 downto 2), 10)
                     + resize(s_d(9 downto 4), 10);
            s_iu1 <= s_iu;
            s_iv1 <= s_iv;

            -- c27: [1 2 1] / 4 on Y, U, V
            s_w1 <= s_yo;
            s_w2 <= s_w1;
            v_s  := resize(s_yo, 12) + resize(s_w1 & '0', 12) + resize(s_w2, 12) + 2;
            s_fy <= v_s(11 downto 2);
            s_u1 <= s_iu1;
            s_u2 <= s_u1;
            v_s  := resize(s_iu1, 12) + resize(s_u1 & '0', 12) + resize(s_u2, 12) + 2;
            s_fu <= v_s(11 downto 2);
            s_x1 <= s_iv1;
            s_x2 <= s_x1;
            v_s  := resize(s_iv1, 12) + resize(s_x1 & '0', 12) + resize(s_x2, 12) + 2;
            s_fv <= v_s(11 downto 2);

            -- syncs: ring out c21
            s_sy(22) <= s_ry_q(12 downto 10);
            for i in 23 to 27 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;

            -- c28: gate
            if s_av(27) = '1' then
                s_out.y <= std_logic_vector(s_fy);
                s_out.u <= std_logic_vector(s_fv);
                s_out.v <= std_logic_vector(s_fu);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(27);
            s_out.field_n <= s_sy(27)(2);
            s_out.vsync_n <= s_sy(27)(1);
            s_out.hsync_n <= s_sy(27)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Controls: taken once a field in vertical blanking, one small step a clock
    ---------------------------------------------------------------------------
    p_fld : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_a, v_b : unsigned(13 downto 0);
        variable v_st  : unsigned(12 downto 0);
        variable v_t   : unsigned(10 downto 0);
        variable v_n   : unsigned(4 downto 0);
        variable v_m   : unsigned(8 downto 0);
        variable v_tr  : unsigned(14 downto 0);
        variable v_lv  : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            s_sq <= s_sq(3 downto 1) & s_fld;

            -- step 0: the controls
            if s_fld = '1' then
                v_k := unsigned(registers_in(7));
                if f_move(v_k, s_h12) then
                    s_h12 <= v_k;
                end if;
                v_k := unsigned(registers_in(0));
                if f_move(v_k, s_h1) then
                    s_h1 <= v_k;
                end if;
                v_k := unsigned(registers_in(3));
                if f_move(v_k, s_h4) then
                    s_h4 <= v_k;
                end if;
                s_k2 <= unsigned(registers_in(1));
                s_k3 <= unsigned(registers_in(2));
                s_k5 <= unsigned(registers_in(4));
                s_k6 <= unsigned(registers_in(5));
                s_sw <= registers_in(6)(4 downto 0);
                if s_slow = '1' then
                    s_fc <= s_fc + 2;
                else
                    s_fc <= s_fc + 1;
                end if;
            end if;

            -- step 1: decays, gain, floor, Tint (0 .. 16) and what is left of the gold / blue, the lamp's step
            if s_sq(1) = '1' then
                s_dd    <= f_fdec(not s_h12);
                s_ss    <= f_fdec(s_h1);
                s_gain  <= resize(s_k6(9 downto 2), 9) + resize(s_k6(9 downto 9), 9);
                s_floor <= s_k3 - resize(s_k3(9 downto 2), 10);
                v_t     := resize(s_h4, 11) + 32;
                s_t5    <= v_t(10 downto 6);
                v_n     := to_unsigned(16, 5) - v_t(10 downto 6);
                v_m     := resize(v_n & "0000", 9) - resize(v_n, 9);                 -- x 15
                s_cua   <= v_m(8 downto 4);
                v_m     := resize(v_n & "000", 9) + resize(v_n & '0', 9);            -- x 10
                s_cva   <= v_m(8 downto 4);
                -- per field: x 1 at 60, x 1.25 at 50, x 2 at 30, x 2.5 at 25 / 24
                if s_k5(9 downto 3) = "0000000" then
                    v_st := (others => '0');
                elsif s_slow = '1' then
                    v_st := resize(s_k5 & '0', 13);
                else
                    v_st := resize(s_k5, 13);
                end if;
                if s_r50 = '1' then
                    s_stp <= v_st + resize(v_st(12 downto 2), 13);
                else
                    s_stp <= v_st;
                end if;
            end if;

            -- step 2: the decays in this timing's lines and pixels; the lamp moves on
            if s_sq(2) = '1' then
                if s_vc(1) = '1' then
                    v_a := resize(s_dd & '0', 14);
                else
                    v_a := resize(s_dd, 14);
                end if;
                case s_vc is
                    when "01"   => v_b := resize(s_dd(9 downto 1), 14);
                    when "10"   => v_b := resize(s_dd(9 downto 2), 14);
                    when "11"   => v_b := resize(s_dd(9 downto 3), 14);
                    when others => v_b := (others => '0');
                end case;
                if s_vc = "11" then
                    s_dm <= v_a - v_b;
                else
                    s_dm <= v_a + v_b;
                end if;
                case s_hc is
                    when "01"   => s_sm <= resize(s_ss, 14) + resize(s_ss(9 downto 1), 14);
                    when "10"   => s_sm <= resize(s_ss & '0', 14);
                    when others => s_sm <= resize(s_ss, 14);
                end case;
                s_phs <= s_phs + resize(s_stp, 16);
            end if;

            -- step 3
            if s_sq(3) = '1' then
                s_dc <= s_dm;
                s_dl <= s_dm + s_sm;
                s_th <= resize(s_k2 & "00000", 16) + s_phs;
            end if;

            -- step 4: the lamp, a triangle: left face 1 .. 1/2, right face 1/2 .. 1
            if s_sq(4) = '1' then
                if s_th(15) = '1' then
                    v_tr := not s_th(14 downto 0);
                else
                    v_tr := s_th(14 downto 0);
                end if;
                v_lv := v_tr(14 downto 8);
                s_fl <= to_unsigned(128, 8) - resize(v_lv(6 downto 1), 8);
                s_fr <= to_unsigned(64, 8) + resize(v_lv(6 downto 1), 8);
            end if;
        end if;
    end process;

end architecture;
