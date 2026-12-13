-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Ghost
-- Author:              czartroniks
--
-- The bright part of the picture is cut out and repeated to one side again
-- and again, each copy in the next colour of the wheel, stacked behind the
-- one before. The slider fans the copies out across the screen.
--
-- Engine:
--   key      luma averaged over four pixels against a threshold, with a
--            little hold along the line; with it, three bits of shading
--   echoes   the key and shading go into six delay lines (2048 pixels, 4
--            bits each); copy k is read k gaps back along the same line
--   colour   the nearest copy wins (Stack), or overlapping copies add their
--            places on the wheel (Blend); the hue comes from a table, its
--            brightness from the copy's shading and how far back it is
--   output   live subject over copies over the dimmed camera; [1 2 1] on Y,
--            U and V (edges replicated), blanked outside a generated avid
--
-- Latency: 20 clocks in every mode. processing_delay_clks = 20.
--
-- Register map:
--   registers_in(0)    K1 Echoes   2 .. 6 copies
--   registers_in(1)    K2 Cut      how bright a thing must be to be cut out
--   registers_in(2)    K3 Hue      turns the whole wheel of colours
--   registers_in(3)    K4 Fade     how much each copy dims behind the last
--   registers_in(4)    K5 Spin     the colours run along the copies, still at centre
--   registers_in(5)    K6 Video    camera strength: the room behind the copies
--   registers_in(6)(0) S7  Mix     Stack / Blend
--   registers_in(6)(1) S8  Key     Bright / Dark
--   registers_in(6)(2) S9  Front   Camera / Colour
--   registers_in(6)(3) S10 Fill    Shaded / Flat
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Spread  the gap between copies
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture ghost of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 20;
    constant C_N_P : natural := 10;    -- picture ring: written at c2, out at c14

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
    -- Tables: C_TINT = 64 hues: Y gain (0 .. 220) & U & V (signed, per unit
    -- of light), BT.601
    ---------------------------------------------------------------------------
    type t_tint is array (0 to 63) of natural range 0 to 16777215;
    constant C_TINT : t_tint := (
        5168741, 5888093, 6607189, 7392077, 8111429, 8830525, 9549878, 10269230,
        10988582, 11707678, 12492566, 12819469, 12427012, 12100346, 11708145, 11315687,
        10988766, 10596308, 10203851, 9877185, 9484728, 9092270, 9094058, 9227689,
        9361063, 9494694, 9693604, 9827235, 9960609, 10028703, 10162078, 10295708,
        10429083, 9709731, 8990635, 8271283, 7551931, 6832835, 6113482, 5394130,
        4609242, 3890146, 3170794, 2843891, 3170812, 3563014, 3955215, 4282137,
        4674594, 5067052, 5393973, 5786175, 6178632, 6505554, 6569302, 6435671,
        6236761, 6103130, 5969756, 5836125, 5702751, 5634657, 5435746, 5302116);

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_px is array (0 to 255) of std_logic_vector(31 downto 0);
    type t_dl is array (0 to 2047) of std_logic_vector(3 downto 0);
    signal r_px : t_px := (others => (others => '0'));    -- the picture, to c14
    signal r_d1, r_d2, r_d3, r_d4, r_d5, r_d6 : t_dl := (others => (others => '0'));   -- key & shading, one per copy
    signal s_pxq : std_logic_vector(31 downto 0) := (others => '0');
    signal s_q1, s_q2, s_q3, s_q4, s_q5, s_q6 : std_logic_vector(3 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_px : signal is true;
    attribute no_rw_check of r_d1 : signal is true;
    attribute no_rw_check of r_d2 : signal is true;
    attribute no_rw_check of r_d3 : signal is true;
    attribute no_rw_check of r_d4 : signal is true;
    attribute no_rw_check of r_d5 : signal is true;
    attribute no_rw_check of r_d6 : signal is true;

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
    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 19) := (others => (others => '0'));
    signal s_av   : std_logic_vector(15 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_dp   : unsigned(10 downto 0) := (others => '0');

    signal s3r_y  : unsigned(9 downto 0) := (others => '0');
    signal s3_y2, s4_y2, s5_y2 : unsigned(10 downto 0) := (others => '0');
    signal s4_b   : unsigned(11 downto 0) := (others => '0');
    signal s5_l   : unsigned(7 downto 0) := (others => '0');
    signal s6_w   : std_logic_vector(3 downto 0) := (others => '0');     -- key & shading
    signal s7_w   : std_logic_vector(3 downto 0) := (others => '0');
    signal s_a1, s_a2, s_a3, s_a4, s_a5, s_a6 : unsigned(10 downto 0) := (others => '0');
    signal s_x7   : unsigned(10 downto 0) := (others => '0');
    signal s8_v   : std_logic_vector(6 downto 0) := (others => '0');     -- valid: the subject (0) and copies 1 .. 6
    type t_l3 is array (0 to 6) of unsigned(2 downto 0);
    signal s8_l   : t_l3 := (others => (others => '0'));
    signal s8_own : std_logic := '0';
    signal s9_any : std_logic := '0';
    signal s9_sel : unsigned(2 downto 0) := (others => '0');
    signal s9_l3  : unsigned(2 downto 0) := (others => '0');
    signal s9_hs  : unsigned(5 downto 0) := (others => '0');
    signal s9_cnt : unsigned(2 downto 0) := (others => '0');
    signal s_ownp : std_logic_vector(16 downto 9) := (others => '0');
    signal s_anyp : std_logic_vector(16 downto 10) := (others => '0');
    signal s10_hi : unsigned(5 downto 0) := (others => '0');
    signal s10_lv : unsigned(7 downto 0) := (others => '0');
    signal s10_sc : unsigned(5 downto 0) := (others => '0');
    signal s11_tq : unsigned(23 downto 0) := (others => '0');
    signal s11_m  : signed(14 downto 0) := (others => '0');
    signal s12_ty : unsigned(7 downto 0) := (others => '0');
    signal s12_tu, s12_tv : signed(7 downto 0) := (others => '0');
    signal s12_lv : unsigned(7 downto 0) := (others => '0');
    signal s13_yl, s13_yh : signed(12 downto 0) := (others => '0');
    signal s13_ul, s13_uh, s13_vl, s13_vh : signed(11 downto 0) := (others => '0');
    signal s14_gy, s14_gu, s14_gv : signed(11 downto 0) := (others => '0');
    signal s14_y, s14_u, s14_v : unsigned(9 downto 0) := (others => '0');
    signal s15_yl, s15_yh, s15_ul, s15_uh, s15_vl, s15_vh : signed(13 downto 0) := (others => '0');
    signal s15_gy, s15_gu, s15_gv : signed(11 downto 0) := (others => '0');
    signal s15_y, s15_u, s15_v : unsigned(9 downto 0) := (others => '0');
    signal s16_dy, s16_du, s16_dv : unsigned(9 downto 0) := (others => '0');
    signal s16_gy, s16_gu, s16_gv : unsigned(9 downto 0) := (others => '0');
    signal s16_y, s16_u, s16_v : unsigned(9 downto 0) := (others => '0');
    signal s17_y, s17_u, s17_v : unsigned(9 downto 0) := (others => '0');
    signal s18_y, s18_u, s18_v : unsigned(9 downto 0) := (others => '0');
    signal s19_y, s19_u, s19_v : unsigned(9 downto 0) := (others => '0');
    signal s19_py, s19_pu, s19_pv : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls and the field sequencer
    ---------------------------------------------------------------------------
    signal s_cv   : std_logic := '0';
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h6 : unsigned(9 downto 0) := (others => '0');
    signal s_g12  : unsigned(12 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_gg   : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_thr  : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal s_n    : unsigned(2 downto 0) := "110";
    signal s_hstp : unsigned(5 downto 0) := (others => '0');
    signal s_turn : unsigned(5 downto 0) := (others => '0');
    signal s_spin : unsigned(15 downto 0) := (others => '0');
    signal s_spd  : signed(9 downto 0) := (others => '0');
    signal s_fcq  : unsigned(11 downto 0) := (others => '0');
    signal s_gap  : unsigned(8 downto 0) := (others => '0');
    signal s_gv   : unsigned(8 downto 0) := (others => '0');
    type t_g11 is array (1 to 6) of unsigned(10 downto 0);
    signal s_gk   : t_g11 := (others => (others => '0'));               -- k gaps
    type t_h6 is array (0 to 6) of unsigned(5 downto 0);
    signal s_hk   : t_h6 := (others => (others => '0'));                -- each copy's place on the wheel
    signal s_dk   : t_h6 := (others => (others => '1'));                -- each copy's brightness (63 = 1)
    signal s_f    : unsigned(5 downto 0) := (others => '1');
    signal s_pm   : signed(12 downto 0) := (others => '0');
    signal s_st   : unsigned(4 downto 0) := (others => '0');
    signal s_i    : integer range 0 to 7 := 0;
    signal s_acc  : unsigned(10 downto 0) := (others => '0');
    signal s_hacc : unsigned(5 downto 0) := (others => '0');
    signal s_dacc : unsigned(5 downto 0) := (others => '1');
    signal s_cn   : unsigned(3 downto 0) := (others => '0');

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
                    s_xc <= "10"; s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11);
                when 5 | 6 | 14 =>
                    s_xc <= "01"; s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11);
                when others =>
                    s_xc <= "00"; s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11);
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
        variable v_e9 : unsigned(9 downto 0);
        variable v_l  : unsigned(8 downto 0);
        variable v_lk : unsigned(7 downto 0);
        variable v_hi, v_lo : unsigned(8 downto 0);
        variable v_key : std_logic;
        variable v_w  : std_logic_vector(3 downto 0);
        variable v_hs : unsigned(5 downto 0);
        variable v_cn : unsigned(2 downto 0);
        variable v_sel : integer range 0 to 6;
        variable v_any : std_logic;
        variable v_l3 : unsigned(3 downto 0);
        variable v_e  : signed(10 downto 0);
        variable v_q  : signed(17 downto 0);
        variable v_r  : signed(12 downto 0);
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
            for i in 2 to 19 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(14 downto 1) & g_avid;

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
            s_wp <= s_wp + 1;
            s_dp <= s_dp + 1;

            -- c3 .. c5: luma over four pixels, above black, 0 .. 255 (Dark turns it over)
            s3r_y <= s2_y;
            s3_y2 <= resize(s2_y, 11) + resize(s3r_y, 11);
            s4_y2 <= s3_y2; s5_y2 <= s4_y2;
            s4_b  <= resize(s3_y2, 12) + resize(s5_y2, 12);
            if s4_b(11 downto 2) > 64 then v_e9 := s4_b(11 downto 2) - 64; else v_e9 := (others => '0'); end if;
            v_l := resize(v_e9(9 downto 2), 9) + resize(v_e9(9 downto 5), 9) + resize(v_e9(9 downto 7), 9);
            if v_l(8) = '1' then
                s5_l <= to_unsigned(255, 8);
            else
                s5_l <= v_l(7 downto 0);
            end if;

            -- c6: the key, with a hold of +-6 along the line; three bits of shading
            if s_sw(1) = '1' then v_lk := not s5_l; else v_lk := s5_l; end if;
            v_hi := resize(s_thr, 9) + 6;
            v_lo := resize(s_thr, 9);
            v_key := s6_w(3);
            if s_av(1) = '0' then
                v_key := '0';
            elsif resize(v_lk, 9) > v_hi then
                v_key := '1';
            elsif resize(v_lk, 9) + 6 < v_lo then
                v_key := '0';
            end if;
            s6_w <= v_key & std_logic_vector(s5_l(7 downto 5));
            -- c7: the subject's own word beside the copies'; delay-line addresses; the pixel number
            s7_w <= s6_w;
            s_a1 <= s_dp - s_gk(1); s_a2 <= s_dp - s_gk(2); s_a3 <= s_dp - s_gk(3);
            s_a4 <= s_dp - s_gk(4); s_a5 <= s_dp - s_gk(5); s_a6 <= s_dp - s_gk(6);
            if s_av(3) = '1' then
                s_x7 <= s_x7 + 1;
            else
                s_x7 <= (others => '0');
            end if;

            -- c8: which copies are here (keyed, switched on, and not from before the line's start)
            s8_v <= (others => '0');
            if s7_w(3) = '1' and s_sw(2) = '1' then s8_v(0) <= '1'; end if;
            if s_q1(3) = '1' and s_x7 > s_gk(1) then s8_v(1) <= '1'; end if;
            if s_q2(3) = '1' and s_x7 > s_gk(2) then s8_v(2) <= '1'; end if;
            if s_q3(3) = '1' and s_x7 > s_gk(3) and s_n >= 3 then s8_v(3) <= '1'; end if;
            if s_q4(3) = '1' and s_x7 > s_gk(4) and s_n >= 4 then s8_v(4) <= '1'; end if;
            if s_q5(3) = '1' and s_x7 > s_gk(5) and s_n >= 5 then s8_v(5) <= '1'; end if;
            if s_q6(3) = '1' and s_x7 > s_gk(6) and s_n >= 6 then s8_v(6) <= '1'; end if;
            s8_l(0) <= unsigned(s7_w(2 downto 0));
            s8_l(1) <= unsigned(s_q1(2 downto 0)); s8_l(2) <= unsigned(s_q2(2 downto 0));
            s8_l(3) <= unsigned(s_q3(2 downto 0)); s8_l(4) <= unsigned(s_q4(2 downto 0));
            s8_l(5) <= unsigned(s_q5(2 downto 0)); s8_l(6) <= unsigned(s_q6(2 downto 0));
            s8_own  <= s7_w(3);

            -- c9: the nearest copy; Blend: the places on the wheel of all the copies here, added
            v_sel := 0; v_any := '0';
            for k in 6 downto 0 loop
                if s8_v(k) = '1' then
                    v_sel := k; v_any := '1';
                end if;
            end loop;
            v_hs := (others => '0'); v_cn := (others => '0');
            for k in 0 to 6 loop
                if s8_v(k) = '1' then
                    v_hs := v_hs + s_hk(k);
                    v_cn := v_cn + 1;
                end if;
            end loop;
            s9_any <= v_any;
            s9_sel <= to_unsigned(v_sel, 3);
            s9_l3  <= s8_l(v_sel);
            s9_hs  <= v_hs;
            s9_cnt <= v_cn;
            s_ownp <= s_ownp(15 downto 9) & s8_own;
            s_anyp <= s_anyp(15 downto 10) & s9_any;

            -- c10: place on the wheel; light 0.3 .. 1 by the shading (Flat: full; Blend: brighter where more overlap)
            if s_sw(0) = '1' then
                s10_hi <= s_turn + s9_hs;
                v_l3   := resize(s9_l3, 4) + resize(s9_cnt, 4) - 1;
                if v_l3 > 7 then v_l3 := to_unsigned(7, 4); end if;
            else
                s10_hi <= s_turn + s_hk(to_integer(s9_sel));
                v_l3   := resize(s9_l3, 4);
            end if;
            if s_sw(3) = '1' then
                v_l3 := to_unsigned(7, 4);
            end if;
            s10_lv <= to_unsigned(77, 8) + resize(v_l3(2 downto 0) & "000", 8) + resize(v_l3(2 downto 0) & "0000", 8) + resize(v_l3(2 downto 0), 8);
            s10_sc <= s_dk(to_integer(s9_sel));
            -- c11: the hue; light x the copy's brightness
            s11_tq <= to_unsigned(C_TINT(to_integer(s10_hi)), 24);
            s11_m  <= f_mul(signed('0' & s10_lv), s10_sc);
            -- c12
            s12_ty <= s11_tq(23 downto 16);
            s12_tu <= signed(s11_tq(15 downto 8));
            s12_tv <= signed(s11_tq(7 downto 0));
            s12_lv <= unsigned(s11_m(13 downto 6));
            -- c13, c14: the copy's colour
            s13_yl <= f_mul(signed('0' & s12_ty), s12_lv(3 downto 0));
            s13_yh <= f_mul(signed('0' & s12_ty), s12_lv(7 downto 4));
            s13_ul <= f_mul(s12_tu, s12_lv(3 downto 0));
            s13_uh <= f_mul(s12_tu, s12_lv(7 downto 4));
            s13_vl <= f_mul(s12_tv, s12_lv(3 downto 0));
            s13_vh <= f_mul(s12_tv, s12_lv(7 downto 4));
            v_yy   := resize(s13_yl, 17) + shift_left(resize(s13_yh, 17), 4);
            s14_gy <= resize(shift_right(v_yy, 6), 12) + 64;
            v_cc   := resize(s13_ul, 16) + shift_left(resize(s13_uh, 16), 4);
            s14_gu <= resize(shift_right(v_cc, 6), 12) + 512;
            v_cc   := resize(s13_vl, 16) + shift_left(resize(s13_vh, 16), 4);
            s14_gv <= resize(shift_right(v_cc, 6), 12) + 512;

            -- c14: the camera pixel, out of its ring
            s14_y <= unsigned(s_pxq(29 downto 20));
            s14_u <= unsigned(s_pxq(19 downto 10));
            s14_v <= unsigned(s_pxq(9 downto 0));
            -- c15, c16: the room behind: camera x Video / 32 (about black and neutral)
            v_e := signed('0' & s14_y) - 64;
            s15_yl <= f_mul(v_e, s_gg(2 downto 0));
            s15_yh <= f_mul(v_e, s_gg(5 downto 3));
            v_e := signed('0' & s14_u) - 512;
            s15_ul <= f_mul(v_e, s_gg(2 downto 0));
            s15_uh <= f_mul(v_e, s_gg(5 downto 3));
            v_e := signed('0' & s14_v) - 512;
            s15_vl <= f_mul(v_e, s_gg(2 downto 0));
            s15_vh <= f_mul(v_e, s_gg(5 downto 3));
            s15_gy <= s14_gy; s15_gu <= s14_gu; s15_gv <= s14_gv;
            s15_y  <= s14_y;  s15_u  <= s14_u;  s15_v  <= s14_v;
            v_q := resize(s15_yl, 18) + shift_left(resize(s15_yh, 18), 3);
            v_r := resize(shift_right(v_q, 5), 13) + 64;
            s16_dy <= f_clamp10(v_r);
            v_q := resize(s15_ul, 18) + shift_left(resize(s15_uh, 18), 3);
            v_r := resize(shift_right(v_q, 5), 13) + 512;
            s16_du <= f_clamp10(v_r);
            v_q := resize(s15_vl, 18) + shift_left(resize(s15_vh, 18), 3);
            v_r := resize(shift_right(v_q, 5), 13) + 512;
            s16_dv <= f_clamp10(v_r);
            s16_gy <= f_clamp10(s15_gy); s16_gu <= f_clamp10(s15_gu); s16_gv <= f_clamp10(s15_gv);
            s16_y  <= s15_y;  s16_u  <= s15_u;  s16_v  <= s15_v;

            -- c17: live subject over copies over the room
            if s_ownp(16) = '1' and s_sw(2) = '0' then
                s17_y <= s16_y;  s17_u <= s16_u;  s17_v <= s16_v;
            elsif s_anyp(16) = '1' then
                s17_y <= s16_gy; s17_u <= s16_gu; s17_v <= s16_gv;
            else
                s17_y <= s16_dy; s17_u <= s16_du; s17_v <= s16_dv;
            end if;

            -- c19: [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
            s18_y <= s17_y; s18_u <= s17_u; s18_v <= s17_v;
            s19_py <= s18_y; s19_pu <= s18_u; s19_pv <= s18_v;
            if s_av(13) = '1' then v_nx := s17_y; else v_nx := s18_y; end if;
            if s_av(15) = '1' then v_pv := s19_py; else v_pv := s18_y; end if;
            v_f := resize(v_nx, 12) + resize(s18_y & '0', 12) + resize(v_pv, 12) + 2;
            s19_y <= v_f(11 downto 2);
            if s_av(13) = '1' then v_nx := s17_u; else v_nx := s18_u; end if;
            if s_av(15) = '1' then v_pv := s19_pu; else v_pv := s18_u; end if;
            v_f := resize(v_nx, 12) + resize(s18_u & '0', 12) + resize(v_pv, 12) + 2;
            s19_u <= v_f(11 downto 2);
            if s_av(13) = '1' then v_nx := s17_v; else v_nx := s18_v; end if;
            if s_av(15) = '1' then v_pv := s19_pv; else v_pv := s18_v; end if;
            v_f := resize(v_nx, 12) + resize(s18_v & '0', 12) + resize(v_pv, 12) + 2;
            s19_v <= v_f(11 downto 2);

            -- c20: gate
            if s_av(15) = '1' then
                if s19_y > 940 then
                    s_out.y <= std_logic_vector(to_unsigned(940, 10));
                else
                    s_out.y <= std_logic_vector(s19_y);
                end if;
                s_out.u <= std_logic_vector(s19_v);
                s_out.v <= std_logic_vector(s19_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(15);
            s_out.field_n <= s_sy(19)(2);
            s_out.vsync_n <= s_sy(19)(1);
            s_out.hsync_n <= s_sy(19)(0);
        end if;
    end process;

    data_out <= s_out;

    p_rpx : process(clk)
    begin
        if rising_edge(clk) then
            r_px(to_integer(s_wp)) <= "00" & std_logic_vector(s2_y) & std_logic_vector(s2_u) & std_logic_vector(s2_v);
            s_pxq <= r_px(to_integer(s_wp - C_N_P));
        end if;
    end process;

    -- six copies of one delay line, each with its own read place
    p_rd1 : process(clk) begin if rising_edge(clk) then r_d1(to_integer(s_dp)) <= s6_w; s_q1 <= r_d1(to_integer(s_a1)); end if; end process;
    p_rd2 : process(clk) begin if rising_edge(clk) then r_d2(to_integer(s_dp)) <= s6_w; s_q2 <= r_d2(to_integer(s_a2)); end if; end process;
    p_rd3 : process(clk) begin if rising_edge(clk) then r_d3(to_integer(s_dp)) <= s6_w; s_q3 <= r_d3(to_integer(s_a3)); end if; end process;
    p_rd4 : process(clk) begin if rising_edge(clk) then r_d4(to_integer(s_dp)) <= s6_w; s_q4 <= r_d4(to_integer(s_a4)); end if; end process;
    p_rd5 : process(clk) begin if rising_edge(clk) then r_d5(to_integer(s_dp)) <= s6_w; s_q5 <= r_d5(to_integer(s_a5)); end if; end process;
    p_rd6 : process(clk) begin if rising_edge(clk) then r_d6(to_integer(s_dp)) <= s6_w; s_q6 <= r_d6(to_integer(s_a6)); end if; end process;

    ---------------------------------------------------------------------------
    -- Field sequencer: knobs; then for each copy its distance (k gaps), its
    -- place on the wheel and its brightness (one fade multiply a copy)
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_z5  : unsigned(12 downto 0);
        variable v_mag : unsigned(8 downto 0);
        variable v_m9  : unsigned(8 downto 0);
        variable v_g   : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                -- knobs. Echoes, Cut, Hue, Fade and Video hold inside +-3 counts (they follow freely for the
                -- first 15 fields); Spread glides an eighth of the way a field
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
                s_cv  <= '1';
                s_sw  <= registers_in(6)(4 downto 0);
                s_fcq <= s_fcq + resize(s_fstep, 12);
                -- Spin: still inside +-20 of centre
                v_k := unsigned(registers_in(4));
                if v_k(9) = '1' then v_mag := v_k(8 downto 0); else v_mag := not v_k(8 downto 0); end if;
                if v_mag < 20 then
                    s_spd <= (others => '0');
                else
                    v_m9 := v_mag - 20;
                    if v_k(9) = '1' then
                        s_spd <= signed('0' & v_m9);
                    else
                        s_spd <= -signed('0' & v_m9);
                    end if;
                end if;
                s_cn <= s_fstep;
                s_st <= to_unsigned(1, 5);
            else
                case to_integer(s_st) is
                    when 1 =>
                        -- Spin runs the wheel (up to about 1.8 turns a second)
                        if s_cn = 0 then
                            s_st <= to_unsigned(2, 5);
                        else
                            s_spin <= unsigned(signed(s_spin) + resize(s_spd, 16));
                            s_cn   <= s_cn - 1;
                        end if;
                    when 2 =>
                        -- 2 .. 6 copies and the step round the wheel between them; Cut; the room's gain
                        v_z5 := resize(s_h1 & "00", 13) + resize(s_h1, 13);
                        case to_integer(v_z5(12 downto 10)) is
                            when 0      => s_n <= "010"; s_hstp <= to_unsigned(21, 6);
                            when 1      => s_n <= "011"; s_hstp <= to_unsigned(16, 6);
                            when 2      => s_n <= "100"; s_hstp <= to_unsigned(13, 6);
                            when 3      => s_n <= "101"; s_hstp <= to_unsigned(11, 6);
                            when others => s_n <= "110"; s_hstp <= to_unsigned(9, 6);
                        end case;
                        s_thr  <= s_h2(9 downto 2);
                        s_gg   <= resize(s_h6(9 downto 5), 6) + resize(s_h6(9 downto 9), 6);
                        s_turn <= s_h3(9 downto 4) + s_spin(15 downto 10);
                        s_f    <= to_unsigned(63, 6) - resize(s_h4(9 downto 5), 6);
                        -- the gap: 0 .. 320 virtual pixels, in real pixels (/ 1, / 1.5, / 2)
                        v_g  := resize(s_g12(12 downto 4), 13) + resize(s_g12(12 downto 6), 13);
                        s_gv <= v_g(9 downto 1);
                        s_st <= to_unsigned(3, 5);
                    when 3 =>
                        case s_xc is
                            when "00"   => s_gap <= s_gv;
                            when "01"   => s_gap <= resize(s_gv(8 downto 1), 9) + resize(s_gv(8 downto 3), 9) + resize(s_gv(8 downto 5), 9);
                            when others => s_gap <= resize(s_gv(8 downto 1), 9);
                        end case;
                        s_i    <= 1;
                        s_acc  <= (others => '0');
                        s_hacc <= (others => '0');
                        s_dacc <= to_unsigned(63, 6);
                        s_hk(0) <= (others => '0');
                        s_dk(0) <= to_unsigned(63, 6);
                        s_st   <= to_unsigned(4, 5);
                    when 4 =>
                        s_acc  <= s_acc + resize(s_gap, 11);
                        s_hacc <= s_hacc + s_hstp;
                        s_pm   <= f_mul(signed('0' & s_dacc), s_f);
                        s_st   <= to_unsigned(5, 5);
                    when 5 =>
                        s_gk(s_i) <= s_acc;
                        s_hk(s_i) <= s_hacc;
                        s_dk(s_i) <= unsigned(s_pm(11 downto 6));
                        s_dacc    <= unsigned(s_pm(11 downto 6));
                        if s_i = 6 then
                            s_st <= to_unsigned(0, 5);
                        else
                            s_i  <= s_i + 1;
                            s_st <= to_unsigned(4, 5);
                        end if;
                    when others => null;
                end case;
            end if;
        end if;
    end process;

end architecture ghost;
