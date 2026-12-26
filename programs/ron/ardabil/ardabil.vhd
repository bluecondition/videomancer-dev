-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program: Ardabil
-- Author:  czartroniks
--
-- A knotted carpet that fills the screen, worked out by one rule that calls itself: a rectangle with four border colours gets a cross through its middle; the
-- cross's colour is the sum of the four borders and a number, round a ring of M colours; its four quarters are rectangles again, down to single knots of silk.
--   colour of a cross = (above + right + below + left + k + depth x drift + the camera's number of the block, from some depth on) mod M
-- K1 k, K2 M, K3 the drift, K4 the size of a knot, K5 the palette, K6 the camera; S7 four border colours instead of one, S8 the frame, S9 silk or flat knots,
-- S10 how fast the ring of colours turns, S11 video or the built-in picture; P12 how many depths deep, with the last one faded in.
--
--   p_tid     timing class from the timing ID: s_cls 0 1080p, 1 1080i, 2 720p, 3 480p, 4 480i, 5 576p, 6 576i; s_wm1 = width - 1; s_slow = 24 .. 30 fields
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch, source, field start s_fld (1,024 clocks without a picture), s_x = the pixel's number at t5, s_le = a line has ended, switches s_sw
--   p_osc     the built-in picture for S11 = Osc: dark, with one or two soft lights that wander
--   p_smo     the camera made smooth: a running mean along the line, then against the line above; m_s at t10, 0 .. 3503
--   p_rlv     a ring for avid and syncs; p_syn takes them on
--   p_ver     down the picture: the line's row of knots y_r and its place in it y_p; q_t makes the next line ready
--   p_frm     THE ROW MACHINE: works out one row of knots while another is shown. The frame and the middle lines first ..
--   p_tree    .. then every rectangle this row goes through, depth by depth, from a list (r_nd). Each leaves marks: here a colour begins (r_ix)
--   p_blk     the camera's number for every block of 8 x 8 knots, with a hold (r_kc)
--   p_pass    fills the marks up to a row of colours, through the colour table, behind the beam (r_l*)
--   p_acr     across the picture: the pixel's place in its knot d_ph, the knot d_col
--   p_slow    the slow light: camera and sheen, every 8 pixels and straight between
--   p_light   all that dims the light, added as logarithms: bump, gap, sheen, camera, row -> e_v2; the highlight
--   p_col     light x colour, the curve, Y Cb Cr -> s_ey, s_eu, s_ev
--   p_cpu     a tiny processor for everything that happens once a field: sizes, the rule's numbers, the ring of colours, the colour table. Its program is in
--             this file, in the lines that start with "--|"; the table r_pm below them is made from those lines
--   p_reg     what it hands out, all in one go at the field start: worked out in the field before
--   p_out     luma x 11/16 of the range, [1 2 1] on Y, U and V, blanking gate, U / V swapped for the hardware
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.   t5  s5_y, s_av5, s_x   t10 m_s   t47 = P  d_ph   P + 13 d_col   P + 15 e_v2, d_k
-- P + 25 = C_E  s_ey, s_eu, s_ev   C_E + 4 = data_out.   Units: pixels of the 1080-line picture.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture ardabil of program_top is

    constant C_E   : natural := 72;            -- the picture's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)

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

    -- the same for two unsigned numbers
    function f_mulu(a : unsigned; g : unsigned) return unsigned is
        constant n : natural := a'length;
        constant m : natural := g'length;
        variable aa  : unsigned(n downto 0);
        variable gg  : unsigned(m - 1 downto 0);
        variable acc : unsigned(n downto 0);
        variable sh  : unsigned(n downto 0);
        variable p   : unsigned(n + m - 1 downto 0);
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

    -- an unsigned number with a zero in front, as a signed one
    function f_s(u : unsigned) return signed is
        variable v : unsigned(u'length downto 0);
    begin
        v := '0' & u;
        return signed(v);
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

    -- a word of bits taken as a signed number
    function f_sg(v : unsigned) return signed is
        variable r : unsigned(v'length - 1 downto 0);
    begin
        r := v;
        return signed(r);
    end function;

    -- a + b on a ring of m
    function f_madd(a, b : unsigned(3 downto 0); m : unsigned(4 downto 0)) return unsigned is
        variable s : unsigned(4 downto 0);
        variable d : unsigned(5 downto 0);
    begin
        s := ('0' & a) + ('0' & b);
        d := ('0' & s) - ('0' & m);
        if d(5) = '1' then
            return s(3 downto 0);
        end if;
        return d(3 downto 0);
    end function;

    -- half of a, rounded up if u
    function f_half(a : unsigned(7 downto 0); u : std_logic) return unsigned is
        variable s : unsigned(8 downto 0);
    begin
        s := ('0' & a) + unsigned'("" & u);
        return s(8 downto 1);
    end function;

    -- what is still left out at a quarter's end: t less the width w that lies between, or all of a new thick line's tt
    function f_cut(t : unsigned(1 downto 0); w : unsigned(7 downto 0); tt : unsigned(1 downto 0)) return unsigned is
        variable r : unsigned(1 downto 0);
    begin
        r := "00";
        if tt /= 0 then
            r := tt;
        elsif w(7 downto 2) = 0 then
            if t = 3 and w(1 downto 0) = 1 then
                r := "10";
            elsif (t = 3 and w(1 downto 0) = 2) or (t = 2 and w(1 downto 0) = 1) then
                r := "01";
            end if;
        end if;
        return r;
    end function;

    -- a knot's fall from its middle to its rim, 1/64 octave
    function f_bump(i : unsigned(4 downto 0)) return unsigned is
        variable r : unsigned(4 downto 0);
    begin
        case to_integer(i) is
            when 0  => r := to_unsigned(0, 5); when 1  => r := to_unsigned(0, 5); when 2  => r := to_unsigned(0, 5); when 3  => r := to_unsigned(0, 5);
            when 4  => r := to_unsigned(0, 5); when 5  => r := to_unsigned(0, 5); when 6  => r := to_unsigned(1, 5); when 7  => r := to_unsigned(1, 5);
            when 8  => r := to_unsigned(1, 5); when 9  => r := to_unsigned(1, 5); when 10 => r := to_unsigned(2, 5); when 11 => r := to_unsigned(2, 5);
            when 12 => r := to_unsigned(3, 5); when 13 => r := to_unsigned(3, 5); when 14 => r := to_unsigned(3, 5); when 15 => r := to_unsigned(4, 5);
            when 16 => r := to_unsigned(4, 5); when 17 => r := to_unsigned(5, 5); when 18 => r := to_unsigned(6, 5); when 19 => r := to_unsigned(6, 5);
            when 20 => r := to_unsigned(7, 5); when 21 => r := to_unsigned(8, 5); when 22 => r := to_unsigned(9, 5); when 23 => r := to_unsigned(9, 5);
            when 24 => r := to_unsigned(10, 5); when 25 => r := to_unsigned(11, 5); when 26 => r := to_unsigned(12, 5); when 27 => r := to_unsigned(13, 5);
            when 28 => r := to_unsigned(14, 5); when 29 => r := to_unsigned(15, 5); when 30 => r := to_unsigned(16, 5); when others => r := to_unsigned(18, 5);
        end case;
        return r;
    end function;

    -- the highlight across a knot, 1/4 octave down
    function f_hx(i : unsigned(4 downto 0)) return unsigned is
        variable r : unsigned(5 downto 0);
    begin
        case to_integer(i) is
            when 0  => r := to_unsigned(0, 6); when 1  => r := to_unsigned(0, 6); when 2  => r := to_unsigned(1, 6); when 3  => r := to_unsigned(1, 6);
            when 4  => r := to_unsigned(1, 6); when 5  => r := to_unsigned(1, 6); when 6  => r := to_unsigned(1, 6); when 7  => r := to_unsigned(2, 6);
            when 8  => r := to_unsigned(2, 6); when 9  => r := to_unsigned(2, 6); when 10 => r := to_unsigned(3, 6); when 11 => r := to_unsigned(3, 6);
            when 12 => r := to_unsigned(3, 6); when 13 => r := to_unsigned(4, 6); when 14 => r := to_unsigned(4, 6); when 15 => r := to_unsigned(4, 6);
            when 16 => r := to_unsigned(5, 6); when 17 => r := to_unsigned(5, 6); when 18 => r := to_unsigned(6, 6); when 19 => r := to_unsigned(6, 6);
            when 20 => r := to_unsigned(7, 6); when 21 => r := to_unsigned(8, 6); when 22 => r := to_unsigned(9, 6); when 23 => r := to_unsigned(10, 6);
            when 24 => r := to_unsigned(11, 6); when 25 => r := to_unsigned(12, 6); when 26 => r := to_unsigned(14, 6); when 27 => r := to_unsigned(17, 6);
            when 28 => r := to_unsigned(22, 6); when 29 => r := to_unsigned(40, 6); when 30 => r := to_unsigned(40, 6); when others => r := to_unsigned(40, 6);
        end case;
        return r;
    end function;

    -- the highlight down a knot
    function f_hy(i : unsigned(5 downto 0)) return unsigned is
        variable r : unsigned(5 downto 0);
    begin
        case to_integer(i) is
            when 0  => r := to_unsigned(29, 6); when 1  => r := to_unsigned(26, 6); when 2  => r := to_unsigned(23, 6); when 3  => r := to_unsigned(20, 6);
            when 4  => r := to_unsigned(18, 6); when 5  => r := to_unsigned(16, 6); when 6  => r := to_unsigned(15, 6); when 7  => r := to_unsigned(13, 6);
            when 8  => r := to_unsigned(12, 6); when 9  => r := to_unsigned(10, 6); when 10 => r := to_unsigned(9, 6); when 11 => r := to_unsigned(8, 6);
            when 12 => r := to_unsigned(7, 6); when 13 => r := to_unsigned(6, 6); when 14 => r := to_unsigned(5, 6); when 15 => r := to_unsigned(4, 6);
            when 16 => r := to_unsigned(3, 6); when 17 => r := to_unsigned(2, 6); when 18 => r := to_unsigned(1, 6); when 19 => r := to_unsigned(1, 6);
            when 20 => r := to_unsigned(0, 6); when 21 => r := to_unsigned(1, 6); when 22 => r := to_unsigned(1, 6); when 23 => r := to_unsigned(2, 6);
            when 24 => r := to_unsigned(3, 6); when 25 => r := to_unsigned(4, 6); when 26 => r := to_unsigned(5, 6); when 27 => r := to_unsigned(6, 6);
            when 28 => r := to_unsigned(7, 6); when 29 => r := to_unsigned(8, 6); when 30 => r := to_unsigned(9, 6); when 31 => r := to_unsigned(10, 6);
            when 32 => r := to_unsigned(12, 6); when 33 => r := to_unsigned(13, 6); when 34 => r := to_unsigned(15, 6); when 35 => r := to_unsigned(16, 6);
            when 36 => r := to_unsigned(18, 6); when 37 => r := to_unsigned(20, 6); when 38 => r := to_unsigned(23, 6); when 39 => r := to_unsigned(26, 6);
            when 40 => r := to_unsigned(29, 6); when 41 => r := to_unsigned(33, 6); when 42 => r := to_unsigned(39, 6); when 43 => r := to_unsigned(40, 6);
            when 44 => r := to_unsigned(40, 6); when 45 => r := to_unsigned(40, 6); when 46 => r := to_unsigned(40, 6); when 47 => r := to_unsigned(40, 6);
            when 48 => r := to_unsigned(40, 6); when 49 => r := to_unsigned(40, 6); when 50 => r := to_unsigned(40, 6); when 51 => r := to_unsigned(40, 6);
            when 52 => r := to_unsigned(40, 6); when 53 => r := to_unsigned(40, 6); when 54 => r := to_unsigned(40, 6); when 55 => r := to_unsigned(40, 6);
            when 56 => r := to_unsigned(40, 6); when 57 => r := to_unsigned(40, 6); when 58 => r := to_unsigned(40, 6); when 59 => r := to_unsigned(40, 6);
            when 60 => r := to_unsigned(40, 6); when 61 => r := to_unsigned(40, 6); when 62 => r := to_unsigned(40, 6); when others => r := to_unsigned(40, 6);
        end case;
        return r;
    end function;

    -- the gap between two knots, from its edge (0) to the rim (31)
    function f_gap(i : unsigned(4 downto 0)) return unsigned is
        variable r : unsigned(4 downto 0);
    begin
        case to_integer(i) is
            when 0  => r := to_unsigned(0, 5); when 1  => r := to_unsigned(0, 5); when 2  => r := to_unsigned(0, 5); when 3  => r := to_unsigned(0, 5);
            when 4  => r := to_unsigned(1, 5); when 5  => r := to_unsigned(1, 5); when 6  => r := to_unsigned(2, 5); when 7  => r := to_unsigned(2, 5);
            when 8  => r := to_unsigned(3, 5); when 9  => r := to_unsigned(4, 5); when 10 => r := to_unsigned(5, 5); when 11 => r := to_unsigned(6, 5);
            when 12 => r := to_unsigned(7, 5); when 13 => r := to_unsigned(8, 5); when 14 => r := to_unsigned(9, 5); when 15 => r := to_unsigned(10, 5);
            when 16 => r := to_unsigned(12, 5); when 17 => r := to_unsigned(13, 5); when 18 => r := to_unsigned(14, 5); when 19 => r := to_unsigned(16, 5);
            when 20 => r := to_unsigned(18, 5); when 21 => r := to_unsigned(19, 5); when 22 => r := to_unsigned(21, 5); when 23 => r := to_unsigned(23, 5);
            when 24 => r := to_unsigned(24, 5); when 25 => r := to_unsigned(26, 5); when 26 => r := to_unsigned(28, 5); when 27 => r := to_unsigned(29, 5);
            when 28 => r := to_unsigned(30, 5); when 29 => r := to_unsigned(31, 5); when 30 => r := to_unsigned(31, 5); when others => r := to_unsigned(31, 5);
        end case;
        return r;
    end function;

    -- what 512 x 2 ** (-f / 64) is below 512 - 4 f
    function f_c2(i : unsigned(5 downto 0)) return unsigned is
        variable r : unsigned(4 downto 0);
    begin
        case to_integer(i) is
            when 0  => r := to_unsigned(0, 5); when 1  => r := to_unsigned(2, 5); when 2  => r := to_unsigned(3, 5); when 3  => r := to_unsigned(4, 5);
            when 4  => r := to_unsigned(6, 5); when 5  => r := to_unsigned(7, 5); when 6  => r := to_unsigned(8, 5); when 7  => r := to_unsigned(9, 5);
            when 8  => r := to_unsigned(10, 5); when 9  => r := to_unsigned(12, 5); when 10 => r := to_unsigned(13, 5); when 11 => r := to_unsigned(14, 5);
            when 12 => r := to_unsigned(14, 5); when 13 => r := to_unsigned(15, 5); when 14 => r := to_unsigned(16, 5); when 15 => r := to_unsigned(17, 5);
            when 16 => r := to_unsigned(17, 5); when 17 => r := to_unsigned(18, 5); when 18 => r := to_unsigned(19, 5); when 19 => r := to_unsigned(19, 5);
            when 20 => r := to_unsigned(20, 5); when 21 => r := to_unsigned(20, 5); when 22 => r := to_unsigned(21, 5); when 23 => r := to_unsigned(21, 5);
            when 24 => r := to_unsigned(21, 5); when 25 => r := to_unsigned(21, 5); when 26 => r := to_unsigned(22, 5); when 27 => r := to_unsigned(22, 5);
            when 28 => r := to_unsigned(22, 5); when 29 => r := to_unsigned(22, 5); when 30 => r := to_unsigned(22, 5); when 31 => r := to_unsigned(22, 5);
            when 32 => r := to_unsigned(22, 5); when 33 => r := to_unsigned(22, 5); when 34 => r := to_unsigned(22, 5); when 35 => r := to_unsigned(22, 5);
            when 36 => r := to_unsigned(21, 5); when 37 => r := to_unsigned(21, 5); when 38 => r := to_unsigned(21, 5); when 39 => r := to_unsigned(20, 5);
            when 40 => r := to_unsigned(20, 5); when 41 => r := to_unsigned(20, 5); when 42 => r := to_unsigned(19, 5); when 43 => r := to_unsigned(19, 5);
            when 44 => r := to_unsigned(18, 5); when 45 => r := to_unsigned(18, 5); when 46 => r := to_unsigned(17, 5); when 47 => r := to_unsigned(16, 5);
            when 48 => r := to_unsigned(16, 5); when 49 => r := to_unsigned(15, 5); when 50 => r := to_unsigned(14, 5); when 51 => r := to_unsigned(13, 5);
            when 52 => r := to_unsigned(12, 5); when 53 => r := to_unsigned(12, 5); when 54 => r := to_unsigned(11, 5); when 55 => r := to_unsigned(10, 5);
            when 56 => r := to_unsigned(9, 5); when 57 => r := to_unsigned(8, 5); when 58 => r := to_unsigned(7, 5); when 59 => r := to_unsigned(6, 5);
            when 60 => r := to_unsigned(5, 5); when 61 => r := to_unsigned(4, 5); when 62 => r := to_unsigned(2, 5); when others => r := to_unsigned(1, 5);
        end case;
        return r;
    end function;

    -- 512 x 2 ** (-e / 4)
    function f_mant(i : unsigned(3 downto 0)) return unsigned is
        variable r : unsigned(8 downto 0);
    begin
        case to_integer(i) is
            when 0  => r := to_unsigned(511, 9); when 1  => r := to_unsigned(431, 9); when 2  => r := to_unsigned(362, 9); when 3  => r := to_unsigned(304, 9);
            when 4  => r := to_unsigned(256, 9); when 5  => r := to_unsigned(215, 9); when 6  => r := to_unsigned(181, 9); when 7  => r := to_unsigned(152, 9);
            when 8  => r := to_unsigned(128, 9); when 9  => r := to_unsigned(108, 9); when 10 => r := to_unsigned(91, 9); when 11 => r := to_unsigned(76, 9);
            when 12 => r := to_unsigned(64, 9); when 13 => r := to_unsigned(54, 9); when 14 => r := to_unsigned(45, 9); when others => r := to_unsigned(38, 9);
        end case;
        return r;
    end function;

    -- what 1024 (1 - 2 ** (-f / 32)) is above 64 f / 4
    function f_corr(i : unsigned(4 downto 0)) return unsigned is
        variable r : unsigned(5 downto 0);
    begin
        case to_integer(i) is
            when 0  => r := to_unsigned(0, 6); when 1  => r := to_unsigned(9, 6); when 2  => r := to_unsigned(14, 6); when 3  => r := to_unsigned(19, 6);
            when 4  => r := to_unsigned(23, 6); when 5  => r := to_unsigned(27, 6); when 6  => r := to_unsigned(30, 6); when 7  => r := to_unsigned(34, 6);
            when 8  => r := to_unsigned(36, 6); when 9  => r := to_unsigned(38, 6); when 10 => r := to_unsigned(40, 6); when 11 => r := to_unsigned(42, 6);
            when 12 => r := to_unsigned(43, 6); when 13 => r := to_unsigned(44, 6); when 14 => r := to_unsigned(44, 6); when 15 => r := to_unsigned(44, 6);
            when 16 => r := to_unsigned(44, 6); when 17 => r := to_unsigned(43, 6); when 18 => r := to_unsigned(42, 6); when 19 => r := to_unsigned(41, 6);
            when 20 => r := to_unsigned(39, 6); when 21 => r := to_unsigned(37, 6); when 22 => r := to_unsigned(35, 6); when 23 => r := to_unsigned(32, 6);
            when 24 => r := to_unsigned(30, 6); when 25 => r := to_unsigned(27, 6); when 26 => r := to_unsigned(23, 6); when 27 => r := to_unsigned(20, 6);
            when 28 => r := to_unsigned(16, 6); when 29 => r := to_unsigned(12, 6); when 30 => r := to_unsigned(7, 6); when others => r := to_unsigned(2, 6);
        end case;
        return r;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16 is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_lv  : t_r16 := (others => (others => '0'));                   -- the live picture: light, avid, syncs
    signal r_sm  : t_r16 := (others => (others => '0'));                   -- the smooth camera, one line, every 8th pixel
    type t_r64 is array (0 to 255) of std_logic_vector(63 downto 0);
    type t_i16 is array (0 to 1023) of std_logic_vector(15 downto 0);
    type t_r8  is array (0 to 511) of std_logic_vector(7 downto 0);
    type t_r4  is array (0 to 2047) of std_logic_vector(3 downto 0);
    signal r_nd  : t_r64 := (others => (others => '0'));                   -- rectangles that wait for the next depth
    signal r_ix  : t_i16 := (others => (others => '0'));                   -- two rows of knots: '1' and what a knot is, where a colour begins
    signal r_tr, r_tg, r_tb : t_r8 := (others => (others => '0'));         -- the colour table, red, green, blue, twice
    signal r_lr, r_lg, r_lb : t_r8 := (others => (others => '0'));         -- the row of knots that is shown
    signal r_kc  : t_r4 := (others => (others => '0'));                    -- the camera's number of every block of 8 x 8 knots
    -- the sheen: what it takes from the light (bits 5 .. 0, 1/64 octave) and from the highlight (9 .. 6, 1/4 octave), for 256 places of its wave
    signal r_sh  : t_r16 := (
        x"0215", x"0214", x"01D4", x"01D3", x"01D3", x"01D2", x"0191", x"0191", x"0190", x"0190", x"014F", x"014F", x"014E", x"014E", x"014D", x"010D",
        x"010C", x"010C", x"010B", x"010B", x"00CA", x"00CA", x"00C9", x"00C9", x"00C9", x"00C8", x"00C8", x"0087", x"0087", x"0087", x"0086", x"0086",
        x"0086", x"0085", x"0085", x"0045", x"0044", x"0044", x"0044", x"0043", x"0043", x"0043", x"0043", x"0042", x"0042", x"0042", x"0042", x"0002",
        x"0001", x"0001", x"0001", x"0001", x"0001", x"0001", x"0001", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0001", x"0001", x"0001", x"0001", x"0001", x"0001", x"0001",
        x"0002", x"0042", x"0042", x"0042", x"0042", x"0043", x"0043", x"0043", x"0043", x"0044", x"0044", x"0044", x"0045", x"0085", x"0085", x"0086",
        x"0086", x"0086", x"0087", x"0087", x"0087", x"00C8", x"00C8", x"00C9", x"00C9", x"00C9", x"00CA", x"00CA", x"010B", x"010B", x"010C", x"010C",
        x"010D", x"014D", x"014E", x"014E", x"014F", x"014F", x"0190", x"0190", x"0191", x"0191", x"01D2", x"01D3", x"01D3", x"01D4", x"0214", x"0215",
        x"0215", x"0216", x"0257", x"0257", x"0258", x"0298", x"0299", x"029A", x"02DA", x"02DB", x"02DB", x"031C", x"031D", x"035D", x"035E", x"035E",
        x"039F", x"03A0", x"03E0", x"03E1", x"03E1", x"03E2", x"03E3", x"03E3", x"03E4", x"03E4", x"03E5", x"03E5", x"03E6", x"03E6", x"03E7", x"03E7",
        x"03E8", x"03E8", x"03E9", x"03E9", x"03EA", x"03EA", x"03EB", x"03EB", x"03EC", x"03EC", x"03EC", x"03ED", x"03ED", x"03ED", x"03EE", x"03EE",
        x"03EE", x"03EF", x"03EF", x"03EF", x"03EF", x"03F0", x"03F0", x"03F0", x"03F0", x"03F0", x"03F0", x"03F0", x"03F1", x"03F1", x"03F1", x"03F1",
        x"03F1", x"03F1", x"03F1", x"03F1", x"03F0", x"03F0", x"03F0", x"03F0", x"03F0", x"03F0", x"03F0", x"03EF", x"03EF", x"03EF", x"03EF", x"03EE",
        x"03EE", x"03EE", x"03ED", x"03ED", x"03ED", x"03EC", x"03EC", x"03EC", x"03EB", x"03EB", x"03EA", x"03EA", x"03E9", x"03E9", x"03E8", x"03E8",
        x"03E7", x"03E7", x"03E6", x"03E6", x"03E5", x"03E5", x"03E4", x"03E4", x"03E3", x"03E3", x"03E2", x"03E1", x"03E1", x"03E0", x"03A0", x"039F",
        x"035E", x"035E", x"035D", x"031D", x"031C", x"02DB", x"02DB", x"02DA", x"029A", x"0299", x"0298", x"0258", x"0257", x"0257", x"0216", x"0215"
    );
    -- the camera as light, 1/64 octave below 1.6: .5 + 1.125 cs for the video, 1 + .625 cs for the Osc
    signal r_ca  : t_r8 := (
        x"6B", x"6A", x"69", x"69", x"68", x"67", x"66", x"65", x"65", x"64", x"63", x"62", x"62", x"61", x"60", x"60",
        x"5F", x"5E", x"5D", x"5D", x"5C", x"5B", x"5B", x"5A", x"59", x"59", x"58", x"57", x"57", x"56", x"55", x"55",
        x"54", x"53", x"53", x"52", x"52", x"51", x"50", x"50", x"4F", x"4F", x"4E", x"4D", x"4D", x"4C", x"4C", x"4B",
        x"4B", x"4A", x"49", x"49", x"48", x"48", x"47", x"47", x"46", x"46", x"45", x"44", x"44", x"43", x"43", x"42",
        x"42", x"41", x"41", x"40", x"40", x"3F", x"3F", x"3E", x"3E", x"3D", x"3D", x"3C", x"3C", x"3B", x"3B", x"3A",
        x"3A", x"39", x"39", x"38", x"38", x"37", x"37", x"37", x"36", x"36", x"35", x"35", x"34", x"34", x"33", x"33",
        x"33", x"32", x"32", x"31", x"31", x"30", x"30", x"2F", x"2F", x"2F", x"2E", x"2E", x"2D", x"2D", x"2D", x"2C",
        x"2C", x"2B", x"2B", x"2B", x"2A", x"2A", x"29", x"29", x"29", x"28", x"28", x"27", x"27", x"27", x"26", x"26",
        x"25", x"25", x"25", x"24", x"24", x"24", x"23", x"23", x"22", x"22", x"22", x"21", x"21", x"21", x"20", x"20",
        x"20", x"1F", x"1F", x"1E", x"1E", x"1E", x"1D", x"1D", x"1D", x"1C", x"1C", x"1C", x"1B", x"1B", x"1B", x"1A",
        x"1A", x"1A", x"19", x"19", x"19", x"18", x"18", x"18", x"17", x"17", x"17", x"16", x"16", x"16", x"15", x"15",
        x"15", x"14", x"14", x"14", x"13", x"13", x"13", x"12", x"12", x"12", x"12", x"11", x"11", x"11", x"10", x"10",
        x"10", x"0F", x"0F", x"0F", x"0F", x"0E", x"0E", x"0E", x"0D", x"0D", x"0D", x"0C", x"0C", x"0C", x"0C", x"0B",
        x"0B", x"0B", x"0A", x"0A", x"0A", x"0A", x"09", x"09", x"09", x"08", x"08", x"08", x"08", x"07", x"07", x"07",
        x"07", x"06", x"06", x"06", x"05", x"05", x"05", x"05", x"04", x"04", x"04", x"04", x"03", x"03", x"03", x"03",
        x"02", x"02", x"02", x"01", x"01", x"01", x"01", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"2B", x"2B", x"2B", x"2B", x"2A", x"2A", x"2A", x"2A", x"29", x"29", x"29", x"29", x"29", x"28", x"28", x"28",
        x"28", x"28", x"27", x"27", x"27", x"27", x"26", x"26", x"26", x"26", x"26", x"25", x"25", x"25", x"25", x"25",
        x"24", x"24", x"24", x"24", x"23", x"23", x"23", x"23", x"23", x"22", x"22", x"22", x"22", x"22", x"21", x"21",
        x"21", x"21", x"21", x"20", x"20", x"20", x"20", x"20", x"1F", x"1F", x"1F", x"1F", x"1F", x"1E", x"1E", x"1E",
        x"1E", x"1E", x"1D", x"1D", x"1D", x"1D", x"1D", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1B", x"1B", x"1B",
        x"1B", x"1B", x"1A", x"1A", x"1A", x"1A", x"1A", x"19", x"19", x"19", x"19", x"19", x"19", x"18", x"18", x"18",
        x"18", x"18", x"17", x"17", x"17", x"17", x"17", x"17", x"16", x"16", x"16", x"16", x"16", x"15", x"15", x"15",
        x"15", x"15", x"15", x"14", x"14", x"14", x"14", x"14", x"14", x"13", x"13", x"13", x"13", x"13", x"12", x"12",
        x"12", x"12", x"12", x"12", x"11", x"11", x"11", x"11", x"11", x"11", x"10", x"10", x"10", x"10", x"10", x"10",
        x"0F", x"0F", x"0F", x"0F", x"0F", x"0F", x"0E", x"0E", x"0E", x"0E", x"0E", x"0E", x"0D", x"0D", x"0D", x"0D",
        x"0D", x"0D", x"0C", x"0C", x"0C", x"0C", x"0C", x"0C", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0A",
        x"0A", x"0A", x"0A", x"0A", x"0A", x"09", x"09", x"09", x"09", x"09", x"09", x"08", x"08", x"08", x"08", x"08",
        x"08", x"08", x"07", x"07", x"07", x"07", x"07", x"07", x"06", x"06", x"06", x"06", x"06", x"06", x"06", x"05",
        x"05", x"05", x"05", x"05", x"05", x"05", x"04", x"04", x"04", x"04", x"04", x"04", x"04", x"03", x"03", x"03",
        x"03", x"03", x"03", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"01", x"01", x"01", x"01", x"01", x"01",
        x"01", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00"
    );

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536 (the low 16 bits of the product: <ql);  mulq m: a = a x m / 32768 (a >= 0);
    --   shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output;  m[x]: the index register's eight bits are or-ed into the
    --   address, [b] only bit 0.  The program is in the lower half of the memory, the numbers in the upper half.
    --
    constant C_PMA : natural := 10;
    type t_pm is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);
    --| .in  k 0                 ; K1 .. K6, -, P12, 32 a count
    --| .in  k5 4                ; K5 again
    --| .in  ql 6                ; the low half of the last mul's product
    --| .in  cls 8               ; the timing: 0 1080p, 1 1080i, 2 720p, 3 480p, 4 480i, 5 576p, 6 576i
    --| .in  ft 9                ; sixtieths of a second in a field: 1 or 2
    --| .in  sw 10               ; S7 S8 S9 in bits 15 .. 13 (S7 = below 0)
    --| .in  s8 11               ; S8 = below 0
    --| .in  mm 12               ; the darkest [b = 0] and the brightest [b = 1] place of the last field, 128 a step of 256
    --| .in  gq 14               ; how deep the gaps are: silk 1024, flat 336
    --| .in  spd 15              ; the ring's speed: 218 with S10, else 55
    --| .in  s11 16              ; S11 = below 0
    --| .out x 8 4               ; the index register
    --| .out o 8 3               ; a number for the picture (which one: the index)
    --| .out ch 8 2              ; the colour table's channel, 8 a channel
    --| .out done 8 1            ; the colour table is ready
    --| .out a0 7 0              ; the colour table (place: the index): the knot's colour at depth 2, 3, 4 and where the fade goes
    --| .out a1 7 1
    --| .out a2 7 2
    --| .out a3 7 3
    --| .out b3 5 3              ; the colour the fade goes to
    --| .out g1 6 1              ; what is left for the colour of the big block
    --| .out g2 6 2
    --| .out g3 6 3
    --| .out gd 5 4              ; the guard stripe's places
    --|
    --| ; the camera's darkest [0] and brightest [1] place, followed slowly
    --| start:  ld   one
    --| cf1:    st   >x
    --|         st   xv
    --|         ld   <mm[b]
    --|         sub  otab+22[b]
    --|         shr  5
    --|         add  otab+22[b]
    --|         st   otab+22[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   cf1
    --| ; hand out what the last field worked out; number 0, the last one, starts the carpet
    --|         ld   c31
    --| ou1:    st   >x
    --|         st   xv
    --|         ld   otab[x]
    --|         st   >o
    --|         ld   xv
    --|         sub  one
    --|         jp   ou1
    --|         ld   otab+29             ; time in sixtieths of a second
    --|         add  <ft
    --|         st   otab+29
    --|
    --| ; knobs: a held one (h) follows once it is 4 or more counts away; what is used (e) glides after it
    --|         ld   c7
    --| hold:   st   xv
    --|         st   >x
    --|         ld   <k[x]
    --|         sub  h[x]
    --|         sub  c128
    --|         jp   ho1
    --|         add  c256
    --|         jp   ho2
    --| ho1:    ld   <k[x]
    --|         st   h[x]
    --| ho2:    ld   h[x]
    --|         sub  e[x]
    --|         shr  3
    --|         add  e[x]
    --|         st   e[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   hold
    --| ; K5's palette. At power-up the register of a knob with value labels holds the label's number and not a position: a register that is
    --| ; below 6 counts and has not changed since the first 16 fields is taken as that number
    --|         ld   bt
    --|         sub  c16
    --|         jp   z1
    --|         add  c17
    --|         st   bt
    --|         ld   <k5
    --|         st   g0
    --| z1:     ld   g0
    --|         jn   z3
    --|         sub  <k5
    --|         jn   z2
    --|         sub  one
    --|         jp   z2
    --|         ld   <k5
    --|         shr  5
    --|         sub  c6
    --|         jp   z3
    --|         add  c6
    --|         jmp  z4
    --| z2:     ld   mone
    --|         st   g0
    --| z3:     ld   h+4
    --|         mulq c6
    --| z4:     st   set
    --|
    --| ; a knot's size c in units, 2048 = 1: 3.76 + 10.24 K4, not below what this timing can knot
    --|         ld   <cls
    --|         st   >x
    --|         ld   e+3
    --|         mulq c20971
    --|         add  c7700
    --|         st   c
    --|         sub  csm[x]
    --|         jp   sz1
    --|         ld   csm[x]
    --|         st   c
    --| sz1:    ld   c
    --|         st   dd
    --|         st   dd+1
    --|         st   dd+2
    --| ; the camera's range (128 a step of 256), at least a fifth of all; its gain by K6
    --|         ld   otab+23
    --|         sub  otab+22
    --|         sub  c5964
    --|         jp   cr1
    --|         ld   zero
    --| cr1:    add  c5964
    --|         mulq c15401
    --|         st   dd+3
    --|         ld   e+5
    --|         mulq c2040
    --|         st   dn+3
    --| ; four divisions, dn x 65536 / dd: half a step across, half a step down, 32768 / c, the camera's gain
    --|         ld   c3
    --| dv0:    st   >x
    --|         st   xv
    --|         ld   dn[x]
    --|         st   rm
    --|         ld   c15
    --| dv1:    st   n
    --|         ld   otab+4[x]
    --|         add  otab+4[x]
    --|         st   otab+4[x]
    --|         ld   rm
    --|         add  rm
    --|         sub  dd[x]
    --|         jn   dv2
    --|         st   rm
    --|         ld   otab+4[x]
    --|         add  one
    --|         st   otab+4[x]
    --|         jmp  dv3
    --| dv2:    add  dd[x]
    --|         st   rm
    --| dv3:    ld   n
    --|         sub  one
    --|         jp   dv1
    --|         ld   xv
    --|         sub  one
    --|         jp   dv0
    --| ; what goes by the size in steps: the frame's squares, guard stripes, thick lines
    --|         ld   c5
    --| iv1:    st   >x
    --|         st   xv
    --|         ld   c
    --|         sub  thr[x]
    --|         jp   iv2
    --|         ld   xv
    --|         sub  one
    --|         jmp  iv1
    --| iv2:    ld   tcf[x]
    --|         add  <sw
    --|         st   otab+1
    --|         ld   twb[x]
    --|         st   wb
    --|         ld   tff[x]
    --|         st   ff
    --|         ld   <s8
    --|         jn   iv3
    --|         ld   zero
    --|         st   ff
    --| iv3:
    --|
    --| ; the two axes: index = 2 x timing + axis (0 across, 1 down)
    --|         ld   otab+29             ; the sheen slides
    --|         mul  c37
    --|         ld   <ql
    --|         add  cphi
    --|         st   otab+21
    --|         ld   <cls
    --|         add  <cls
    --|         add  cm512
    --| ax1:    st   xv
    --|         st   >x
    --|         ld   otab+6              ; knots to each side; the same without the frame
    --|         mul  hn[b]
    --|         st   otab+12[b]
    --|         sub  ff
    --|         st   otab+14[b]
    --|         ld   otab+4[b]           ; the first pixel's place in the knots: from the middle, 256.5, W - 1 times half a pixel back
    --|         mul  hvt[x]
    --|         st   t
    --|         ld   <ql
    --|         shr  16
    --|         sub  t
    --|         add  c256
    --|         st   otab+2[b]
    --|         ld   c7fff
    --|         sub  <ql
    --|         st   otab+8[b]
    --|         ld   cl1[b]              ; the depths there are [0], the depth from which the camera counts [1]; 2048 a depth
    --|         sub  otab+14
    --|         shr  16
    --|         st   t
    --|         ld   cl2[b]
    --|         sub  otab+14
    --|         shr  16
    --|         add  t
    --|         mul  c2048
    --|         ld   cl3[b]
    --|         sub  <ql
    --|         st   otab+10[b]
    --|         ld   n12[x]              ; for the divisions of the next field
    --|         st   dn[b]
    --|         ld   otab+29             ; the sheen's direction turns: cosine [0] and sine [1], a parabola
    --|         mul  c19
    --|         ld   <ql
    --|         add  can[b]
    --|         st   an
    --|         ld   an
    --|         jn   si2
    --|         ld   c7fff
    --|         sub  an
    --|         jmp  si3
    --| si2:    sub  cmin
    --| si3:    mulq an
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   kpt[x]              ; its phase in 8 pixels or a line, and at the first pixel
    --|         mul  t
    --|         st   otab+18[b]
    --|         ld   nht[x]
    --|         mul  otab+18[b]
    --|         ld   otab+21
    --|         sub  <ql
    --|         st   otab+21
    --|         ld   c                   ; how fast the gap between knots closes
    --|         mulq kxy[x]
    --|         st   otab+26[b]
    --|         ld   xv
    --|         add  c257
    --|         jn   ax1
    --|
    --| ; the rule: M colours, k, the drift, the middle's number
    --|         ld   h+1
    --|         mulq c14
    --|         add  c3
    --|         st   otab+16
    --|         sub  one
    --|         st   mm1
    --|         ld   h+2
    --|         mulq otab+16
    --|         st   otab+20
    --|         ld   h
    --|         mulq mm1
    --|         add  one
    --|         st   otab+17
    --|         st   otab+24
    --|         ld   <sw
    --|         jp   ru3
    --|         ld   c3
    --|         sub  otab+16
    --|         shr  16
    --|         st   t
    --|         ld   c4
    --|         sub  t
    --|         sub  t
    --|         add  otab+17
    --| ru2:    st   otab+24
    --|         sub  otab+16
    --|         jp   ru2
    --| ru3:
    --| ; the guard stripe: the same rule along a line of wb knots
    --|         ld   zero
    --|         st   gt+8
    --|         st   gt+16
    --|         ld   otab+17
    --|         st   kk
    --|         ld   wb
    --| gu1:    st   s
    --|         shr  1
    --|         st   hs
    --|         ld   kk
    --|         add  otab+20
    --|         sub  otab+16
    --|         jp   gu2
    --|         add  otab+16
    --| gu2:    st   kk
    --|         ld   wb
    --|         sub  hs
    --| gu3:    st   u
    --|         sub  hs
    --|         st   >x
    --|         ld   gt[x]
    --|         st   t
    --|         ld   u
    --|         add  hs
    --|         st   >x
    --|         ld   gt[x]
    --|         add  t
    --|         add  kk
    --| gu4:    sub  otab+16
    --|         jp   gu4
    --|         add  otab+16
    --|         st   t
    --|         ld   u
    --|         st   >x
    --|         ld   t
    --|         st   gt[x]
    --|         ld   u
    --|         sub  s
    --|         jp   gu3
    --|         ld   hs
    --|         sub  two
    --|         jn   gu5
    --|         add  two
    --|         jmp  gu1
    --| gu5:
    --| ; how deep: whole depths in otab+25 (2048 a depth), the fade between two of them in the weights wa and wb3
    --|         ld   e+7
    --|         mulq otab+10
    --|         add  c4096
    --|         st   otab+25
    --|         shr  11
    --|         st   >x
    --|         st   t3
    --|         ld   otab+25
    --|         mul  c32
    --|         ld   <ql
    --|         st   df
    --|         mul  tl[x]
    --|         st   t
    --|         ld   tl[x]
    --|         sub  t
    --|         st   wa
    --|         ld   t3
    --|         add  one
    --|         st   >x
    --|         ld   df
    --|         mul  tl[x]
    --|         st   wb3
    --|
    --| ; the ring of colours turns: s = whole places (0 .. M - 1), rf = the way to the next, f = the fade, from .15 to .85 of it
    --|         ld   <spd
    --|         mul  <ft
    --|         ld   <ql
    --|         add  rf
    --|         add  cmin
    --|         jn   ri1
    --|         st   rf
    --|         ld   rs
    --|         add  one
    --|         st   rs
    --|         sub  otab+16
    --|         jn   ri2
    --|         st   rs
    --|         jmp  ri2
    --| ri1:    sub  cmin
    --|         st   rf
    --| ri2:    ld   rf
    --|         sub  c4915
    --|         jp   ri3
    --|         ld   zero
    --| ri3:    mulq c23406
    --|         st   t
    --|         add  t
    --|         sub  c7fff
    --|         jn   ri4
    --|         ld   zero
    --| ri4:    add  c7fff
    --|         st   t
    --|         mulq t
    --|         st   t2
    --|         ld   c7fff
    --|         sub  t
    --|         mulq t2
    --|         st   t
    --|         add  t
    --|         add  t2
    --|         st   t
    --|         add  t
    --|         st   f
    --|
    --| ; the colour table, a channel after the other. The ring has 16 places, 8 anchors and the mixes between neighbours; colour c sits on place
    --| ; (c + s) 16 / M, walked by adding (i = the place, ac = the rest)
    --|         ld   set
    --|         mul  c32
    --|         ld   <ql
    --|         st   s32
    --|         ld   c16
    --| tc1:    st   ch8
    --|         st   >ch
    --|         add  s32
    --|         st   pi
    --|         ld   zero
    --|         st   i
    --|         st   ac
    --|         ld   mone
    --|         sub  rs
    --| tc2:    st   cn
    --|         ld   i
    --|         shr  1
    --|         add  pi
    --|         st   >x
    --|         ld   pal[x]
    --|         st   v
    --|         ld   i
    --|         add  one
    --|         shr  1
    --|         sub  c8
    --|         jp   tc3
    --|         add  c8
    --| tc3:    add  pi
    --|         st   >x
    --|         ld   pal[x]
    --|         add  v
    --|         shr  1
    --|         st   pn
    --|         ld   cn
    --|         jn   tc5
    --|         st   >x
    --|         ld   pn
    --|         sub  po
    --|         st   t
    --|         ld   f
    --|         mul  t
    --|         add  po
    --|         st   p
    --|         st   pb[x]
    --|         st   >a0
    --|         mulq c27197
    --|         st   >a1
    --|         ld   p
    --|         mulq c5570
    --|         st   >g1
    --|         ld   p
    --|         mulq c21627
    --|         st   >a2
    --|         ld   p
    --|         mulq c11141
    --|         st   >g2
    --|         ld   p
    --|         mulq wa
    --|         st   >a3
    --|         st   t
    --|         ld   p
    --|         mulq wb3
    --|         st   >b3
    --|         add  t
    --|         st   t
    --|         ld   p
    --|         sub  t
    --|         st   >g3
    --| tc5:    ld   pn
    --|         st   po
    --|         ld   ac
    --|         add  c16
    --| tc6:    sub  otab+16
    --|         jn   tc7
    --|         st   ac
    --|         ld   i
    --|         add  one
    --|         st   i
    --|         ld   ac
    --|         jmp  tc6
    --| tc7:    add  otab+16
    --|         st   ac
    --|         ld   i
    --|         sub  c16
    --|         jn   tc8
    --|         st   i
    --| tc8:    ld   cn
    --|         sub  mm1
    --|         jp   tc9
    --|         add  otab+16
    --|         jmp  tc2
    --| tc9:    ld   c31                 ; the guard stripe's 32 places, and the dark edge (63)
    --| tg1:    st   u
    --|         st   >x
    --|         ld   gt[x]
    --|         st   >x
    --|         ld   pb[x]
    --|         st   t
    --|         ld   u
    --|         st   >x
    --|         ld   t
    --|         st   >gd
    --|         ld   u
    --|         sub  one
    --|         jp   tg1
    --|         ld   c63
    --|         st   >x
    --|         ld   pb
    --|         mulq c11469
    --|         st   >gd
    --|         ld   ch8
    --|         sub  c8
    --|         jp   tc1
    --|
    --| ; the light: what K6 takes away in the dark of a camera is given back below 100 %; gaps and highlights grow with the knot
    --|         ld   c7fff
    --|         sub  e+5
    --|         shr  9
    --|         st   t
    --|         ld   <s11
    --|         jp   li1
    --|         ld   zero
    --|         st   t
    --| li1:    ld   cac
    --|         sub  t
    --|         st   otab+28
    --|         ld   c
    --|         sub  c16896
    --|         jn   li2
    --|         ld   zero
    --| li2:    add  c8605
    --|         jp   li3
    --|         ld   zero
    --| li3:    st   t
    --|         mulq t
    --|         add  c16
    --|         mulq <gq
    --|         st   otab+30
    --|         ld   t
    --|         mulq c23
    --|         st   t
    --|         ld   c9
    --|         sub  t
    --|         st   otab+31
    --|         st   >done
    --| halt:   jmp  halt
    --|
    --| .data
    --| zero:   0
    --| one:    1
    --| two:    2
    --| mone:   -1
    --| c3:     3
    --| c4:     4
    --| c5:     5
    --| c6:     6
    --| c7:     7
    --| c8:     8
    --| c9:     9
    --| c14:    14
    --| c15:    15
    --| c16:    16
    --| c17:    17
    --| c19:    19
    --| c23:    23
    --| c31:    31
    --| c32:    32
    --| c37:    37
    --| c63:    63
    --| c128:   128
    --| c256:   256
    --| c257:   257
    --| cm512:  -512
    --| c2040:  2040
    --| c2048:  2048
    --| c4096:  4096
    --| c4915:  4915
    --| c5570:  5570
    --| c5964:  5964
    --| c7700:  7700
    --| c8605:  8605
    --| c11141: 11141
    --| c11469: 11469
    --| c15401: 15401
    --| c16896: 16896
    --| c20971: 20971
    --| c21627: 21627
    --| c23406: 23406
    --| c27197: 27197
    --| c7fff:  32767
    --| cmin:   -32768
    --| cphi:   24268
    --| cac:    20
    --| bt:     0
    --| g0:     0
    --| set:    0
    --| c:      0
    --| rm:     0
    --| n:      0
    --| wb:     0
    --| ff:     0
    --| xv:     0
    --| t:      0
    --| t2:     0
    --| t3:     0
    --| an:     0
    --| mm1:    0
    --| kk:     0
    --| s:      0
    --| hs:     0
    --| u:      0
    --| df:     0
    --| wa:     0
    --| wb3:    0
    --| rs:     0
    --| rf:     0
    --| f:      0
    --| s32:    0
    --| ch8:    0
    --| pi:     0
    --| i:      0
    --| ac:     0
    --| cn:     0
    --| v:      0
    --| pn:     0
    --| po:     0
    --| p:      0
    --| .align 2
    --| hn:     1920, 1080
    --| cl1:    64, 80
    --| cl2:    128, 160
    --| cl3:    8172, 8192
    --| can:    8322, 57474
    --| .align 8
    --| h:      9824, 9824, 6560, 3584, 0, 32736, 0, 32736
    --| e:      9824, 9824, 6560, 3584, 0, 32736, 0, 32736
    --| dn:     1024, 1024, 1024, 0
    --| dd:     0, 0, 0, 0
    --| .align 16
    --| tl:     32767, 32767, 32767, 27197, 21627, 21627, 21627, 21627, 21627
    --| .align 16
    --| pb:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| .align 32
    --| otab:   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --|         0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
    --| .org 192
    --| gt:     0
    --| .org 232
    --| csm:    7700, 7700, 7700, 9216, 11674, 7700, 10650, 7700   ; the smallest knot, by timing
    --| .org 240
    --| n12:    1024, 1024, 1024, 2048, 1536, 1536, 2048, 2304   ; by timing, across and down: 1024 x a pixel in units
    --|         2048, 4608, 2048, 1920, 2048, 3840, 1024, 1024
    --| .org 256
    --| ; the palettes, 32 words each: 8 anchors of red, of green, of blue, 32767 = 1 (the last 8 words of each belong to other tables)
    --| pal:    655, 1966, 1638, 31129, 29490, 28835, 20316, 7864   ; Ardabil
    --|         983, 5243, 16384, 28835, 20316, 11141, 983, 655
    --|         5243, 17039, 19005, 22937, 3932, 9830, 2621, 3277
    --| thr:    0, 9216, 10240, 16384, 18432, 22528, 32767, 32767   ; steps of the size: from this c on
    --|         328, 1311, 3932, 7209, 31456, 21626, 11796, 3277   ; Indigo
    --|         655, 3277, 10485, 21626, 31784, 26214, 17039, 5243
    --|         4587, 13762, 25558, 28835, 31129, 31129, 28180, 16384
    --| tcf:    91, 59, 54, 33, 1, 0, 0, 0   ; thick lines (bits 0 to 3), guard stripe 2 wide (4), squares 8, 16, 32 (5, 6)
    --|         0, 655, 9830, 31129, 30146, 31456, 24248, 9830   ; Garden
    --|         2949, 11141, 25558, 29490, 22937, 14417, 1311, 983
    --|         1966, 5570, 16384, 24248, 4587, 9175, 4587, 6553
    --| twb:    32, 16, 16, 16, 8, 8, 0, 0   ; a square of the border
    --|         197, 1638, 3277, 19005, 30801, 17039, 11796, 4587   ; Night
    --|         262, 2621, 12451, 28180, 31456, 18350, 6553, 2621
    --|         983, 9830, 32767, 32112, 32767, 22937, 24903, 11796
    --| tff:    37, 21, 21, 19, 11, 11, 0, 0   ; the whole frame
    --|         328, 1638, 0, 11796, 32767, 32767, 32767, 14745   ; Neon
    --|         0, 3277, 28835, 32767, 30146, 13107, 1311, 1638
    --|         1638, 22937, 32767, 5898, 3277, 0, 19005, 31129
    --|         0, 0, 0, 0, 0, 0, 0, 0
    --|         0, 0, 3277, 29490, 31129, 22937, 9175, 655   ; Peacock
    --|         1311, 11796, 21626, 22937, 29490, 2621, 1638, 4587
    --|         1966, 13762, 11141, 5243, 24903, 16384, 16384, 18350
    --|         0, 0, 0, 0, 0, 0, 0, 0
    --| .org 448
    --| hvt:    1919, 1079, 1919, 539, 1279, 719, 719, 479   ; pixels and lines, less one
    --|         719, 239, 719, 575, 719, 287, 1919, 1079
    --| kxy:    74, 74, 74, 52, 62, 62, 52, 48   ; how fast a gap closes
    --|         52, 27, 52, 55, 52, 32, 74, 74
    --| kpt:    701, 88, 701, 175, 1051, 131, 1402, 197   ; the sheen's steps
    --|         1402, 394, 1402, 164, 1402, 329, 701, 88
    --| nht:    120, 540, 120, 270, 80, 360, 45, 240   ; from the middle to the first pixel in 8 pixels / lines
    --|         45, 120, 45, 288, 45, 144, 120, 540
    --
    signal r_pm : t_pm := (
        -- <<<
        x"0001",  -- 000 start  ld   one
        x"8310",  -- 001 cf1    st   >x
        x"8035",  -- 002        st   xv
        x"060C",  -- 003        ld   <mm[b]
        x"34B6",  -- 004        sub  otab+22[b]
        x"500A",  -- 005        shr  5
        x"14B6",  -- 006        add  otab+22[b]
        x"84B6",  -- 007        st   otab+22[b]
        x"0035",  -- 008        ld   xv
        x"3001",  -- 009        sub  one
        x"E001",  -- 010        jp   cf1
        x"0011",  -- 011        ld   c31
        x"8310",  -- 012 ou1    st   >x
        x"8035",  -- 013        st   xv
        x"0CA0",  -- 014        ld   otab[x]
        x"8308",  -- 015        st   >o
        x"0035",  -- 016        ld   xv
        x"3001",  -- 017        sub  one
        x"E00C",  -- 018        jp   ou1
        x"00BD",  -- 019        ld   otab+29             ; time in sixtieths of a second
        x"1209",  -- 020        add  <ft
        x"80BD",  -- 021        st   otab+29
        x"0008",  -- 022        ld   c7
        x"8035",  -- 023 hold   st   xv
        x"8310",  -- 024        st   >x
        x"0E00",  -- 025        ld   <k[x]
        x"3C60",  -- 026        sub  h[x]
        x"3015",  -- 027        sub  c128
        x"E01F",  -- 028        jp   ho1
        x"1016",  -- 029        add  c256
        x"E021",  -- 030        jp   ho2
        x"0E00",  -- 031 ho1    ld   <k[x]
        x"8C60",  -- 032        st   h[x]
        x"0C60",  -- 033 ho2    ld   h[x]
        x"3C68",  -- 034        sub  e[x]
        x"5006",  -- 035        shr  3
        x"1C68",  -- 036        add  e[x]
        x"8C68",  -- 037        st   e[x]
        x"0035",  -- 038        ld   xv
        x"3001",  -- 039        sub  one
        x"E017",  -- 040        jp   hold
        x"002D",  -- 041        ld   bt
        x"300D",  -- 042        sub  c16
        x"E030",  -- 043        jp   z1
        x"100E",  -- 044        add  c17
        x"802D",  -- 045        st   bt
        x"0204",  -- 046        ld   <k5
        x"802E",  -- 047        st   g0
        x"002E",  -- 048 z1     ld   g0
        x"D03E",  -- 049        jn   z3
        x"3204",  -- 050        sub  <k5
        x"D03C",  -- 051        jn   z2
        x"3001",  -- 052        sub  one
        x"E03C",  -- 053        jp   z2
        x"0204",  -- 054        ld   <k5
        x"500A",  -- 055        shr  5
        x"3007",  -- 056        sub  c6
        x"E03E",  -- 057        jp   z3
        x"1007",  -- 058        add  c6
        x"C040",  -- 059        jmp  z4
        x"0003",  -- 060 z2     ld   mone
        x"802E",  -- 061        st   g0
        x"0064",  -- 062 z3     ld   h+4
        x"6007",  -- 063        mulq c6
        x"802F",  -- 064 z4     st   set
        x"0208",  -- 065        ld   <cls
        x"8310",  -- 066        st   >x
        x"006B",  -- 067        ld   e+3
        x"6025",  -- 068        mulq c20971
        x"101F",  -- 069        add  c7700
        x"8030",  -- 070        st   c
        x"3CE8",  -- 071        sub  csm[x]
        x"E04B",  -- 072        jp   sz1
        x"0CE8",  -- 073        ld   csm[x]
        x"8030",  -- 074        st   c
        x"0030",  -- 075 sz1    ld   c
        x"8074",  -- 076        st   dd
        x"8075",  -- 077        st   dd+1
        x"8076",  -- 078        st   dd+2
        x"00B7",  -- 079        ld   otab+23
        x"30B6",  -- 080        sub  otab+22
        x"301E",  -- 081        sub  c5964
        x"E054",  -- 082        jp   cr1
        x"0000",  -- 083        ld   zero
        x"101E",  -- 084 cr1    add  c5964
        x"6023",  -- 085        mulq c15401
        x"8077",  -- 086        st   dd+3
        x"006D",  -- 087        ld   e+5
        x"6019",  -- 088        mulq c2040
        x"8073",  -- 089        st   dn+3
        x"0004",  -- 090        ld   c3
        x"8310",  -- 091 dv0    st   >x
        x"8035",  -- 092        st   xv
        x"0C70",  -- 093        ld   dn[x]
        x"8031",  -- 094        st   rm
        x"000C",  -- 095        ld   c15
        x"8032",  -- 096 dv1    st   n
        x"0CA4",  -- 097        ld   otab+4[x]
        x"1CA4",  -- 098        add  otab+4[x]
        x"8CA4",  -- 099        st   otab+4[x]
        x"0031",  -- 100        ld   rm
        x"1031",  -- 101        add  rm
        x"3C74",  -- 102        sub  dd[x]
        x"D06D",  -- 103        jn   dv2
        x"8031",  -- 104        st   rm
        x"0CA4",  -- 105        ld   otab+4[x]
        x"1001",  -- 106        add  one
        x"8CA4",  -- 107        st   otab+4[x]
        x"C06F",  -- 108        jmp  dv3
        x"1C74",  -- 109 dv2    add  dd[x]
        x"8031",  -- 110        st   rm
        x"0032",  -- 111 dv3    ld   n
        x"3001",  -- 112        sub  one
        x"E060",  -- 113        jp   dv1
        x"0035",  -- 114        ld   xv
        x"3001",  -- 115        sub  one
        x"E05B",  -- 116        jp   dv0
        x"0006",  -- 117        ld   c5
        x"8310",  -- 118 iv1    st   >x
        x"8035",  -- 119        st   xv
        x"0030",  -- 120        ld   c
        x"3D18",  -- 121        sub  thr[x]
        x"E07E",  -- 122        jp   iv2
        x"0035",  -- 123        ld   xv
        x"3001",  -- 124        sub  one
        x"C076",  -- 125        jmp  iv1
        x"0D38",  -- 126 iv2    ld   tcf[x]
        x"120A",  -- 127        add  <sw
        x"80A1",  -- 128        st   otab+1
        x"0D58",  -- 129        ld   twb[x]
        x"8033",  -- 130        st   wb
        x"0D78",  -- 131        ld   tff[x]
        x"8034",  -- 132        st   ff
        x"020B",  -- 133        ld   <s8
        x"D089",  -- 134        jn   iv3
        x"0000",  -- 135        ld   zero
        x"8034",  -- 136        st   ff
        x"00BD",  -- 137 iv3    ld   otab+29             ; the sheen slides
        x"4013",  -- 138        mul  c37
        x"0206",  -- 139        ld   <ql
        x"102B",  -- 140        add  cphi
        x"80B5",  -- 141        st   otab+21
        x"0208",  -- 142        ld   <cls
        x"1208",  -- 143        add  <cls
        x"1018",  -- 144        add  cm512
        x"8035",  -- 145 ax1    st   xv
        x"8310",  -- 146        st   >x
        x"00A6",  -- 147        ld   otab+6              ; knots to each side; the same without the frame
        x"4450",  -- 148        mul  hn[b]
        x"84AC",  -- 149        st   otab+12[b]
        x"3034",  -- 150        sub  ff
        x"84AE",  -- 151        st   otab+14[b]
        x"04A4",  -- 152        ld   otab+4[b]           ; the first pixel's place in the knots: from the middle, 256.5, W - 1 times half a pixel back
        x"4DC0",  -- 153        mul  hvt[x]
        x"8036",  -- 154        st   t
        x"0206",  -- 155        ld   <ql
        x"5020",  -- 156        shr  16
        x"3036",  -- 157        sub  t
        x"1016",  -- 158        add  c256
        x"84A2",  -- 159        st   otab+2[b]
        x"0029",  -- 160        ld   c7fff
        x"3206",  -- 161        sub  <ql
        x"84A8",  -- 162        st   otab+8[b]
        x"0452",  -- 163        ld   cl1[b]              ; the depths there are [0], the depth from which the camera counts [1]; 2048 a depth
        x"30AE",  -- 164        sub  otab+14
        x"5020",  -- 165        shr  16
        x"8036",  -- 166        st   t
        x"0454",  -- 167        ld   cl2[b]
        x"30AE",  -- 168        sub  otab+14
        x"5020",  -- 169        shr  16
        x"1036",  -- 170        add  t
        x"401A",  -- 171        mul  c2048
        x"0456",  -- 172        ld   cl3[b]
        x"3206",  -- 173        sub  <ql
        x"84AA",  -- 174        st   otab+10[b]
        x"0CF0",  -- 175        ld   n12[x]              ; for the divisions of the next field
        x"8470",  -- 176        st   dn[b]
        x"00BD",  -- 177        ld   otab+29             ; the sheen's direction turns: cosine [0] and sine [1], a parabola
        x"400F",  -- 178        mul  c19
        x"0206",  -- 179        ld   <ql
        x"1458",  -- 180        add  can[b]
        x"8039",  -- 181        st   an
        x"0039",  -- 182        ld   an
        x"D0BB",  -- 183        jn   si2
        x"0029",  -- 184        ld   c7fff
        x"3039",  -- 185        sub  an
        x"C0BC",  -- 186        jmp  si3
        x"302A",  -- 187 si2    sub  cmin
        x"6039",  -- 188 si3    mulq an
        x"8036",  -- 189        st   t
        x"1036",  -- 190        add  t
        x"8036",  -- 191        st   t
        x"1036",  -- 192        add  t
        x"8036",  -- 193        st   t
        x"0DE0",  -- 194        ld   kpt[x]              ; its phase in 8 pixels or a line, and at the first pixel
        x"4036",  -- 195        mul  t
        x"84B2",  -- 196        st   otab+18[b]
        x"0DF0",  -- 197        ld   nht[x]
        x"44B2",  -- 198        mul  otab+18[b]
        x"00B5",  -- 199        ld   otab+21
        x"3206",  -- 200        sub  <ql
        x"80B5",  -- 201        st   otab+21
        x"0030",  -- 202        ld   c                   ; how fast the gap between knots closes
        x"6DD0",  -- 203        mulq kxy[x]
        x"84BA",  -- 204        st   otab+26[b]
        x"0035",  -- 205        ld   xv
        x"1017",  -- 206        add  c257
        x"D091",  -- 207        jn   ax1
        x"0061",  -- 208        ld   h+1
        x"600B",  -- 209        mulq c14
        x"1004",  -- 210        add  c3
        x"80B0",  -- 211        st   otab+16
        x"3001",  -- 212        sub  one
        x"803A",  -- 213        st   mm1
        x"0062",  -- 214        ld   h+2
        x"60B0",  -- 215        mulq otab+16
        x"80B4",  -- 216        st   otab+20
        x"0060",  -- 217        ld   h
        x"603A",  -- 218        mulq mm1
        x"1001",  -- 219        add  one
        x"80B1",  -- 220        st   otab+17
        x"80B8",  -- 221        st   otab+24
        x"020A",  -- 222        ld   <sw
        x"E0EB",  -- 223        jp   ru3
        x"0004",  -- 224        ld   c3
        x"30B0",  -- 225        sub  otab+16
        x"5020",  -- 226        shr  16
        x"8036",  -- 227        st   t
        x"0005",  -- 228        ld   c4
        x"3036",  -- 229        sub  t
        x"3036",  -- 230        sub  t
        x"10B1",  -- 231        add  otab+17
        x"80B8",  -- 232 ru2    st   otab+24
        x"30B0",  -- 233        sub  otab+16
        x"E0E8",  -- 234        jp   ru2
        x"0000",  -- 235 ru3    ld   zero
        x"80C8",  -- 236        st   gt+8
        x"80D0",  -- 237        st   gt+16
        x"00B1",  -- 238        ld   otab+17
        x"803B",  -- 239        st   kk
        x"0033",  -- 240        ld   wb
        x"803C",  -- 241 gu1    st   s
        x"5002",  -- 242        shr  1
        x"803D",  -- 243        st   hs
        x"003B",  -- 244        ld   kk
        x"10B4",  -- 245        add  otab+20
        x"30B0",  -- 246        sub  otab+16
        x"E0F9",  -- 247        jp   gu2
        x"10B0",  -- 248        add  otab+16
        x"803B",  -- 249 gu2    st   kk
        x"0033",  -- 250        ld   wb
        x"303D",  -- 251        sub  hs
        x"803E",  -- 252 gu3    st   u
        x"303D",  -- 253        sub  hs
        x"8310",  -- 254        st   >x
        x"0CC0",  -- 255        ld   gt[x]
        x"8036",  -- 256        st   t
        x"003E",  -- 257        ld   u
        x"103D",  -- 258        add  hs
        x"8310",  -- 259        st   >x
        x"0CC0",  -- 260        ld   gt[x]
        x"1036",  -- 261        add  t
        x"103B",  -- 262        add  kk
        x"30B0",  -- 263 gu4    sub  otab+16
        x"E107",  -- 264        jp   gu4
        x"10B0",  -- 265        add  otab+16
        x"8036",  -- 266        st   t
        x"003E",  -- 267        ld   u
        x"8310",  -- 268        st   >x
        x"0036",  -- 269        ld   t
        x"8CC0",  -- 270        st   gt[x]
        x"003E",  -- 271        ld   u
        x"303C",  -- 272        sub  s
        x"E0FC",  -- 273        jp   gu3
        x"003D",  -- 274        ld   hs
        x"3002",  -- 275        sub  two
        x"D117",  -- 276        jn   gu5
        x"1002",  -- 277        add  two
        x"C0F1",  -- 278        jmp  gu1
        x"006F",  -- 279 gu5    ld   e+7
        x"60AA",  -- 280        mulq otab+10
        x"101B",  -- 281        add  c4096
        x"80B9",  -- 282        st   otab+25
        x"5016",  -- 283        shr  11
        x"8310",  -- 284        st   >x
        x"8038",  -- 285        st   t3
        x"00B9",  -- 286        ld   otab+25
        x"4012",  -- 287        mul  c32
        x"0206",  -- 288        ld   <ql
        x"803F",  -- 289        st   df
        x"4C80",  -- 290        mul  tl[x]
        x"8036",  -- 291        st   t
        x"0C80",  -- 292        ld   tl[x]
        x"3036",  -- 293        sub  t
        x"8040",  -- 294        st   wa
        x"0038",  -- 295        ld   t3
        x"1001",  -- 296        add  one
        x"8310",  -- 297        st   >x
        x"003F",  -- 298        ld   df
        x"4C80",  -- 299        mul  tl[x]
        x"8041",  -- 300        st   wb3
        x"020F",  -- 301        ld   <spd
        x"4209",  -- 302        mul  <ft
        x"0206",  -- 303        ld   <ql
        x"1043",  -- 304        add  rf
        x"102A",  -- 305        add  cmin
        x"D13B",  -- 306        jn   ri1
        x"8043",  -- 307        st   rf
        x"0042",  -- 308        ld   rs
        x"1001",  -- 309        add  one
        x"8042",  -- 310        st   rs
        x"30B0",  -- 311        sub  otab+16
        x"D13D",  -- 312        jn   ri2
        x"8042",  -- 313        st   rs
        x"C13D",  -- 314        jmp  ri2
        x"302A",  -- 315 ri1    sub  cmin
        x"8043",  -- 316        st   rf
        x"0043",  -- 317 ri2    ld   rf
        x"301C",  -- 318        sub  c4915
        x"E141",  -- 319        jp   ri3
        x"0000",  -- 320        ld   zero
        x"6027",  -- 321 ri3    mulq c23406
        x"8036",  -- 322        st   t
        x"1036",  -- 323        add  t
        x"3029",  -- 324        sub  c7fff
        x"D147",  -- 325        jn   ri4
        x"0000",  -- 326        ld   zero
        x"1029",  -- 327 ri4    add  c7fff
        x"8036",  -- 328        st   t
        x"6036",  -- 329        mulq t
        x"8037",  -- 330        st   t2
        x"0029",  -- 331        ld   c7fff
        x"3036",  -- 332        sub  t
        x"6037",  -- 333        mulq t2
        x"8036",  -- 334        st   t
        x"1036",  -- 335        add  t
        x"1037",  -- 336        add  t2
        x"8036",  -- 337        st   t
        x"1036",  -- 338        add  t
        x"8044",  -- 339        st   f
        x"002F",  -- 340        ld   set
        x"4012",  -- 341        mul  c32
        x"0206",  -- 342        ld   <ql
        x"8045",  -- 343        st   s32
        x"000D",  -- 344        ld   c16
        x"8046",  -- 345 tc1    st   ch8
        x"8304",  -- 346        st   >ch
        x"1045",  -- 347        add  s32
        x"8047",  -- 348        st   pi
        x"0000",  -- 349        ld   zero
        x"8048",  -- 350        st   i
        x"8049",  -- 351        st   ac
        x"0003",  -- 352        ld   mone
        x"3042",  -- 353        sub  rs
        x"804A",  -- 354 tc2    st   cn
        x"0048",  -- 355        ld   i
        x"5002",  -- 356        shr  1
        x"1047",  -- 357        add  pi
        x"8310",  -- 358        st   >x
        x"0D00",  -- 359        ld   pal[x]
        x"804B",  -- 360        st   v
        x"0048",  -- 361        ld   i
        x"1001",  -- 362        add  one
        x"5002",  -- 363        shr  1
        x"3009",  -- 364        sub  c8
        x"E16F",  -- 365        jp   tc3
        x"1009",  -- 366        add  c8
        x"1047",  -- 367 tc3    add  pi
        x"8310",  -- 368        st   >x
        x"0D00",  -- 369        ld   pal[x]
        x"104B",  -- 370        add  v
        x"5002",  -- 371        shr  1
        x"804C",  -- 372        st   pn
        x"004A",  -- 373        ld   cn
        x"D198",  -- 374        jn   tc5
        x"8310",  -- 375        st   >x
        x"004C",  -- 376        ld   pn
        x"304D",  -- 377        sub  po
        x"8036",  -- 378        st   t
        x"0044",  -- 379        ld   f
        x"4036",  -- 380        mul  t
        x"104D",  -- 381        add  po
        x"804E",  -- 382        st   p
        x"8C90",  -- 383        st   pb[x]
        x"8281",  -- 384        st   >a0
        x"6028",  -- 385        mulq c27197
        x"8282",  -- 386        st   >a1
        x"004E",  -- 387        ld   p
        x"601D",  -- 388        mulq c5570
        x"8242",  -- 389        st   >g1
        x"004E",  -- 390        ld   p
        x"6026",  -- 391        mulq c21627
        x"8284",  -- 392        st   >a2
        x"004E",  -- 393        ld   p
        x"6021",  -- 394        mulq c11141
        x"8244",  -- 395        st   >g2
        x"004E",  -- 396        ld   p
        x"6040",  -- 397        mulq wa
        x"8288",  -- 398        st   >a3
        x"8036",  -- 399        st   t
        x"004E",  -- 400        ld   p
        x"6041",  -- 401        mulq wb3
        x"8228",  -- 402        st   >b3
        x"1036",  -- 403        add  t
        x"8036",  -- 404        st   t
        x"004E",  -- 405        ld   p
        x"3036",  -- 406        sub  t
        x"8248",  -- 407        st   >g3
        x"004C",  -- 408 tc5    ld   pn
        x"804D",  -- 409        st   po
        x"0049",  -- 410        ld   ac
        x"100D",  -- 411        add  c16
        x"30B0",  -- 412 tc6    sub  otab+16
        x"D1A4",  -- 413        jn   tc7
        x"8049",  -- 414        st   ac
        x"0048",  -- 415        ld   i
        x"1001",  -- 416        add  one
        x"8048",  -- 417        st   i
        x"0049",  -- 418        ld   ac
        x"C19C",  -- 419        jmp  tc6
        x"10B0",  -- 420 tc7    add  otab+16
        x"8049",  -- 421        st   ac
        x"0048",  -- 422        ld   i
        x"300D",  -- 423        sub  c16
        x"D1AA",  -- 424        jn   tc8
        x"8048",  -- 425        st   i
        x"004A",  -- 426 tc8    ld   cn
        x"303A",  -- 427        sub  mm1
        x"E1AF",  -- 428        jp   tc9
        x"10B0",  -- 429        add  otab+16
        x"C162",  -- 430        jmp  tc2
        x"0011",  -- 431 tc9    ld   c31                 ; the guard stripe's 32 places, and the dark edge (63)
        x"803E",  -- 432 tg1    st   u
        x"8310",  -- 433        st   >x
        x"0CC0",  -- 434        ld   gt[x]
        x"8310",  -- 435        st   >x
        x"0C90",  -- 436        ld   pb[x]
        x"8036",  -- 437        st   t
        x"003E",  -- 438        ld   u
        x"8310",  -- 439        st   >x
        x"0036",  -- 440        ld   t
        x"8230",  -- 441        st   >gd
        x"003E",  -- 442        ld   u
        x"3001",  -- 443        sub  one
        x"E1B0",  -- 444        jp   tg1
        x"0014",  -- 445        ld   c63
        x"8310",  -- 446        st   >x
        x"0090",  -- 447        ld   pb
        x"6022",  -- 448        mulq c11469
        x"8230",  -- 449        st   >gd
        x"0046",  -- 450        ld   ch8
        x"3009",  -- 451        sub  c8
        x"E159",  -- 452        jp   tc1
        x"0029",  -- 453        ld   c7fff
        x"306D",  -- 454        sub  e+5
        x"5012",  -- 455        shr  9
        x"8036",  -- 456        st   t
        x"0210",  -- 457        ld   <s11
        x"E1CD",  -- 458        jp   li1
        x"0000",  -- 459        ld   zero
        x"8036",  -- 460        st   t
        x"002C",  -- 461 li1    ld   cac
        x"3036",  -- 462        sub  t
        x"80BC",  -- 463        st   otab+28
        x"0030",  -- 464        ld   c
        x"3024",  -- 465        sub  c16896
        x"D1D4",  -- 466        jn   li2
        x"0000",  -- 467        ld   zero
        x"1020",  -- 468 li2    add  c8605
        x"E1D7",  -- 469        jp   li3
        x"0000",  -- 470        ld   zero
        x"8036",  -- 471 li3    st   t
        x"6036",  -- 472        mulq t
        x"100D",  -- 473        add  c16
        x"620E",  -- 474        mulq <gq
        x"80BE",  -- 475        st   otab+30
        x"0036",  -- 476        ld   t
        x"6010",  -- 477        mulq c23
        x"8036",  -- 478        st   t
        x"000A",  -- 479        ld   c9
        x"3036",  -- 480        sub  t
        x"80BF",  -- 481        st   otab+31
        x"8302",  -- 482        st   >done
        x"C1E3",  -- 483 halt   jmp  halt
        x"0000",  -- 484
        x"0000",  -- 485
        x"0000",  -- 486
        x"0000",  -- 487
        x"0000",  -- 488
        x"0000",  -- 489
        x"0000",  -- 490
        x"0000",  -- 491
        x"0000",  -- 492
        x"0000",  -- 493
        x"0000",  -- 494
        x"0000",  -- 495
        x"0000",  -- 496
        x"0000",  -- 497
        x"0000",  -- 498
        x"0000",  -- 499
        x"0000",  -- 500
        x"0000",  -- 501
        x"0000",  -- 502
        x"0000",  -- 503
        x"0000",  -- 504
        x"0000",  -- 505
        x"0000",  -- 506
        x"0000",  -- 507
        x"0000",  -- 508
        x"0000",  -- 509
        x"0000",  -- 510
        x"0000",  -- 511
        x"0000",  -- 512 zero   0
        x"0001",  -- 513 one    1
        x"0002",  -- 514 two    2
        x"FFFF",  -- 515 mone   -1
        x"0003",  -- 516 c3     3
        x"0004",  -- 517 c4     4
        x"0005",  -- 518 c5     5
        x"0006",  -- 519 c6     6
        x"0007",  -- 520 c7     7
        x"0008",  -- 521 c8     8
        x"0009",  -- 522 c9     9
        x"000E",  -- 523 c14    14
        x"000F",  -- 524 c15    15
        x"0010",  -- 525 c16    16
        x"0011",  -- 526 c17    17
        x"0013",  -- 527 c19    19
        x"0017",  -- 528 c23    23
        x"001F",  -- 529 c31    31
        x"0020",  -- 530 c32    32
        x"0025",  -- 531 c37    37
        x"003F",  -- 532 c63    63
        x"0080",  -- 533 c128   128
        x"0100",  -- 534 c256   256
        x"0101",  -- 535 c257   257
        x"FE00",  -- 536 cm512  -512
        x"07F8",  -- 537 c2040  2040
        x"0800",  -- 538 c2048  2048
        x"1000",  -- 539 c4096  4096
        x"1333",  -- 540 c4915  4915
        x"15C2",  -- 541 c5570  5570
        x"174C",  -- 542 c5964  5964
        x"1E14",  -- 543 c7700  7700
        x"219D",  -- 544 c8605  8605
        x"2B85",  -- 545 c11141 11141
        x"2CCD",  -- 546 c11469 11469
        x"3C29",  -- 547 c15401 15401
        x"4200",  -- 548 c16896 16896
        x"51EB",  -- 549 c20971 20971
        x"547B",  -- 550 c21627 21627
        x"5B6E",  -- 551 c23406 23406
        x"6A3D",  -- 552 c27197 27197
        x"7FFF",  -- 553 c7fff  32767
        x"8000",  -- 554 cmin   -32768
        x"5ECC",  -- 555 cphi   24268
        x"0014",  -- 556 cac    20
        x"0000",  -- 557 bt     0
        x"0000",  -- 558 g0     0
        x"0000",  -- 559 set    0
        x"0000",  -- 560 c      0
        x"0000",  -- 561 rm     0
        x"0000",  -- 562 n      0
        x"0000",  -- 563 wb     0
        x"0000",  -- 564 ff     0
        x"0000",  -- 565 xv     0
        x"0000",  -- 566 t      0
        x"0000",  -- 567 t2     0
        x"0000",  -- 568 t3     0
        x"0000",  -- 569 an     0
        x"0000",  -- 570 mm1    0
        x"0000",  -- 571 kk     0
        x"0000",  -- 572 s      0
        x"0000",  -- 573 hs     0
        x"0000",  -- 574 u      0
        x"0000",  -- 575 df     0
        x"0000",  -- 576 wa     0
        x"0000",  -- 577 wb3    0
        x"0000",  -- 578 rs     0
        x"0000",  -- 579 rf     0
        x"0000",  -- 580 f      0
        x"0000",  -- 581 s32    0
        x"0000",  -- 582 ch8    0
        x"0000",  -- 583 pi     0
        x"0000",  -- 584 i      0
        x"0000",  -- 585 ac     0
        x"0000",  -- 586 cn     0
        x"0000",  -- 587 v      0
        x"0000",  -- 588 pn     0
        x"0000",  -- 589 po     0
        x"0000",  -- 590 p      0
        x"0000",  -- 591
        x"0780",  -- 592 hn     1920, 1080
        x"0438",  -- 593        1920, 1080
        x"0040",  -- 594 cl1    64, 80
        x"0050",  -- 595        64, 80
        x"0080",  -- 596 cl2    128, 160
        x"00A0",  -- 597        128, 160
        x"1FEC",  -- 598 cl3    8172, 8192
        x"2000",  -- 599        8172, 8192
        x"2082",  -- 600 can    8322, 57474
        x"E082",  -- 601        8322, 57474
        x"0000",  -- 602
        x"0000",  -- 603
        x"0000",  -- 604
        x"0000",  -- 605
        x"0000",  -- 606
        x"0000",  -- 607
        x"2660",  -- 608 h      9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"2660",  -- 609        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"19A0",  -- 610        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"0E00",  -- 611        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"0000",  -- 612        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"7FE0",  -- 613        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"0000",  -- 614        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"7FE0",  -- 615        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"2660",  -- 616 e      9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"2660",  -- 617        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"19A0",  -- 618        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"0E00",  -- 619        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"0000",  -- 620        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"7FE0",  -- 621        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"0000",  -- 622        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"7FE0",  -- 623        9824, 9824, 6560, 3584, 0, 32736, 0, 32736
        x"0400",  -- 624 dn     1024, 1024, 1024, 0
        x"0400",  -- 625        1024, 1024, 1024, 0
        x"0400",  -- 626        1024, 1024, 1024, 0
        x"0000",  -- 627        1024, 1024, 1024, 0
        x"0000",  -- 628 dd     0, 0, 0, 0
        x"0000",  -- 629        0, 0, 0, 0
        x"0000",  -- 630        0, 0, 0, 0
        x"0000",  -- 631        0, 0, 0, 0
        x"0000",  -- 632
        x"0000",  -- 633
        x"0000",  -- 634
        x"0000",  -- 635
        x"0000",  -- 636
        x"0000",  -- 637
        x"0000",  -- 638
        x"0000",  -- 639
        x"7FFF",  -- 640 tl     32767, 32767, 32767, 27197, 21627, 21627, 21627, 21627, 21627
        x"7FFF",  -- 641        32767, 32767, 32767, 27197, 21627, 21627, 21627, 21627, 21627
        x"7FFF",  -- 642        32767, 32767, 32767, 27197, 21627, 21627, 21627, 21627, 21627
        x"6A3D",  -- 643        32767, 32767, 32767, 27197, 21627, 21627, 21627, 21627, 21627
        x"547B",  -- 644        32767, 32767, 32767, 27197, 21627, 21627, 21627, 21627, 21627
        x"547B",  -- 645        32767, 32767, 32767, 27197, 21627, 21627, 21627, 21627, 21627
        x"547B",  -- 646        32767, 32767, 32767, 27197, 21627, 21627, 21627, 21627, 21627
        x"547B",  -- 647        32767, 32767, 32767, 27197, 21627, 21627, 21627, 21627, 21627
        x"547B",  -- 648        32767, 32767, 32767, 27197, 21627, 21627, 21627, 21627, 21627
        x"0000",  -- 649
        x"0000",  -- 650
        x"0000",  -- 651
        x"0000",  -- 652
        x"0000",  -- 653
        x"0000",  -- 654
        x"0000",  -- 655
        x"0000",  -- 656 pb     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 657        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 658        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 659        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 660        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 661        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 662        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 663        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 664        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 665        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 666        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 667        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 668        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 669        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 670        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 671        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 672 otab   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 673        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 674        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 675        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 676        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 677        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 678        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 679        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 680        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 681        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 682        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 683        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 684        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 685        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 686        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 687        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 688        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 689        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 690        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 691        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 692        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 693        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 694        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"6D00",  -- 695        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 696        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 697        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 698        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 699        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 700        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 701        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 702        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 703        0, 0, 0, 0, 0, 0, 0, 27904, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 704 gt     0
        x"0000",  -- 705
        x"0000",  -- 706
        x"0000",  -- 707
        x"0000",  -- 708
        x"0000",  -- 709
        x"0000",  -- 710
        x"0000",  -- 711
        x"0000",  -- 712
        x"0000",  -- 713
        x"0000",  -- 714
        x"0000",  -- 715
        x"0000",  -- 716
        x"0000",  -- 717
        x"0000",  -- 718
        x"0000",  -- 719
        x"0000",  -- 720
        x"0000",  -- 721
        x"0000",  -- 722
        x"0000",  -- 723
        x"0000",  -- 724
        x"0000",  -- 725
        x"0000",  -- 726
        x"0000",  -- 727
        x"0000",  -- 728
        x"0000",  -- 729
        x"0000",  -- 730
        x"0000",  -- 731
        x"0000",  -- 732
        x"0000",  -- 733
        x"0000",  -- 734
        x"0000",  -- 735
        x"0000",  -- 736
        x"0000",  -- 737
        x"0000",  -- 738
        x"0000",  -- 739
        x"0000",  -- 740
        x"0000",  -- 741
        x"0000",  -- 742
        x"0000",  -- 743
        x"1E14",  -- 744 csm    7700, 7700, 7700, 9216, 11674, 7700, 10650, 7700
        x"1E14",  -- 745        7700, 7700, 7700, 9216, 11674, 7700, 10650, 7700
        x"1E14",  -- 746        7700, 7700, 7700, 9216, 11674, 7700, 10650, 7700
        x"2400",  -- 747        7700, 7700, 7700, 9216, 11674, 7700, 10650, 7700
        x"2D9A",  -- 748        7700, 7700, 7700, 9216, 11674, 7700, 10650, 7700
        x"1E14",  -- 749        7700, 7700, 7700, 9216, 11674, 7700, 10650, 7700
        x"299A",  -- 750        7700, 7700, 7700, 9216, 11674, 7700, 10650, 7700
        x"1E14",  -- 751        7700, 7700, 7700, 9216, 11674, 7700, 10650, 7700
        x"0400",  -- 752 n12    1024, 1024, 1024, 2048, 1536, 1536, 2048, 2304
        x"0400",  -- 753        1024, 1024, 1024, 2048, 1536, 1536, 2048, 2304
        x"0400",  -- 754        1024, 1024, 1024, 2048, 1536, 1536, 2048, 2304
        x"0800",  -- 755        1024, 1024, 1024, 2048, 1536, 1536, 2048, 2304
        x"0600",  -- 756        1024, 1024, 1024, 2048, 1536, 1536, 2048, 2304
        x"0600",  -- 757        1024, 1024, 1024, 2048, 1536, 1536, 2048, 2304
        x"0800",  -- 758        1024, 1024, 1024, 2048, 1536, 1536, 2048, 2304
        x"0900",  -- 759        1024, 1024, 1024, 2048, 1536, 1536, 2048, 2304
        x"0800",  -- 760        2048, 4608, 2048, 1920, 2048, 3840, 1024, 1024
        x"1200",  -- 761        2048, 4608, 2048, 1920, 2048, 3840, 1024, 1024
        x"0800",  -- 762        2048, 4608, 2048, 1920, 2048, 3840, 1024, 1024
        x"0780",  -- 763        2048, 4608, 2048, 1920, 2048, 3840, 1024, 1024
        x"0800",  -- 764        2048, 4608, 2048, 1920, 2048, 3840, 1024, 1024
        x"0F00",  -- 765        2048, 4608, 2048, 1920, 2048, 3840, 1024, 1024
        x"0400",  -- 766        2048, 4608, 2048, 1920, 2048, 3840, 1024, 1024
        x"0400",  -- 767        2048, 4608, 2048, 1920, 2048, 3840, 1024, 1024
        x"028F",  -- 768 pal    655, 1966, 1638, 31129, 29490, 28835, 20316, 7864
        x"07AE",  -- 769        655, 1966, 1638, 31129, 29490, 28835, 20316, 7864
        x"0666",  -- 770        655, 1966, 1638, 31129, 29490, 28835, 20316, 7864
        x"7999",  -- 771        655, 1966, 1638, 31129, 29490, 28835, 20316, 7864
        x"7332",  -- 772        655, 1966, 1638, 31129, 29490, 28835, 20316, 7864
        x"70A3",  -- 773        655, 1966, 1638, 31129, 29490, 28835, 20316, 7864
        x"4F5C",  -- 774        655, 1966, 1638, 31129, 29490, 28835, 20316, 7864
        x"1EB8",  -- 775        655, 1966, 1638, 31129, 29490, 28835, 20316, 7864
        x"03D7",  -- 776        983, 5243, 16384, 28835, 20316, 11141, 983, 655
        x"147B",  -- 777        983, 5243, 16384, 28835, 20316, 11141, 983, 655
        x"4000",  -- 778        983, 5243, 16384, 28835, 20316, 11141, 983, 655
        x"70A3",  -- 779        983, 5243, 16384, 28835, 20316, 11141, 983, 655
        x"4F5C",  -- 780        983, 5243, 16384, 28835, 20316, 11141, 983, 655
        x"2B85",  -- 781        983, 5243, 16384, 28835, 20316, 11141, 983, 655
        x"03D7",  -- 782        983, 5243, 16384, 28835, 20316, 11141, 983, 655
        x"028F",  -- 783        983, 5243, 16384, 28835, 20316, 11141, 983, 655
        x"147B",  -- 784        5243, 17039, 19005, 22937, 3932, 9830, 2621, 3277
        x"428F",  -- 785        5243, 17039, 19005, 22937, 3932, 9830, 2621, 3277
        x"4A3D",  -- 786        5243, 17039, 19005, 22937, 3932, 9830, 2621, 3277
        x"5999",  -- 787        5243, 17039, 19005, 22937, 3932, 9830, 2621, 3277
        x"0F5C",  -- 788        5243, 17039, 19005, 22937, 3932, 9830, 2621, 3277
        x"2666",  -- 789        5243, 17039, 19005, 22937, 3932, 9830, 2621, 3277
        x"0A3D",  -- 790        5243, 17039, 19005, 22937, 3932, 9830, 2621, 3277
        x"0CCD",  -- 791        5243, 17039, 19005, 22937, 3932, 9830, 2621, 3277
        x"0000",  -- 792 thr    0, 9216, 10240, 16384, 18432, 22528, 32767, 32767
        x"2400",  -- 793        0, 9216, 10240, 16384, 18432, 22528, 32767, 32767
        x"2800",  -- 794        0, 9216, 10240, 16384, 18432, 22528, 32767, 32767
        x"4000",  -- 795        0, 9216, 10240, 16384, 18432, 22528, 32767, 32767
        x"4800",  -- 796        0, 9216, 10240, 16384, 18432, 22528, 32767, 32767
        x"5800",  -- 797        0, 9216, 10240, 16384, 18432, 22528, 32767, 32767
        x"7FFF",  -- 798        0, 9216, 10240, 16384, 18432, 22528, 32767, 32767
        x"7FFF",  -- 799        0, 9216, 10240, 16384, 18432, 22528, 32767, 32767
        x"0148",  -- 800        328, 1311, 3932, 7209, 31456, 21626, 11796, 3277
        x"051F",  -- 801        328, 1311, 3932, 7209, 31456, 21626, 11796, 3277
        x"0F5C",  -- 802        328, 1311, 3932, 7209, 31456, 21626, 11796, 3277
        x"1C29",  -- 803        328, 1311, 3932, 7209, 31456, 21626, 11796, 3277
        x"7AE0",  -- 804        328, 1311, 3932, 7209, 31456, 21626, 11796, 3277
        x"547A",  -- 805        328, 1311, 3932, 7209, 31456, 21626, 11796, 3277
        x"2E14",  -- 806        328, 1311, 3932, 7209, 31456, 21626, 11796, 3277
        x"0CCD",  -- 807        328, 1311, 3932, 7209, 31456, 21626, 11796, 3277
        x"028F",  -- 808        655, 3277, 10485, 21626, 31784, 26214, 17039, 5243
        x"0CCD",  -- 809        655, 3277, 10485, 21626, 31784, 26214, 17039, 5243
        x"28F5",  -- 810        655, 3277, 10485, 21626, 31784, 26214, 17039, 5243
        x"547A",  -- 811        655, 3277, 10485, 21626, 31784, 26214, 17039, 5243
        x"7C28",  -- 812        655, 3277, 10485, 21626, 31784, 26214, 17039, 5243
        x"6666",  -- 813        655, 3277, 10485, 21626, 31784, 26214, 17039, 5243
        x"428F",  -- 814        655, 3277, 10485, 21626, 31784, 26214, 17039, 5243
        x"147B",  -- 815        655, 3277, 10485, 21626, 31784, 26214, 17039, 5243
        x"11EB",  -- 816        4587, 13762, 25558, 28835, 31129, 31129, 28180, 16384
        x"35C2",  -- 817        4587, 13762, 25558, 28835, 31129, 31129, 28180, 16384
        x"63D6",  -- 818        4587, 13762, 25558, 28835, 31129, 31129, 28180, 16384
        x"70A3",  -- 819        4587, 13762, 25558, 28835, 31129, 31129, 28180, 16384
        x"7999",  -- 820        4587, 13762, 25558, 28835, 31129, 31129, 28180, 16384
        x"7999",  -- 821        4587, 13762, 25558, 28835, 31129, 31129, 28180, 16384
        x"6E14",  -- 822        4587, 13762, 25558, 28835, 31129, 31129, 28180, 16384
        x"4000",  -- 823        4587, 13762, 25558, 28835, 31129, 31129, 28180, 16384
        x"005B",  -- 824 tcf    91, 59, 54, 33, 1, 0, 0, 0
        x"003B",  -- 825        91, 59, 54, 33, 1, 0, 0, 0
        x"0036",  -- 826        91, 59, 54, 33, 1, 0, 0, 0
        x"0021",  -- 827        91, 59, 54, 33, 1, 0, 0, 0
        x"0001",  -- 828        91, 59, 54, 33, 1, 0, 0, 0
        x"0000",  -- 829        91, 59, 54, 33, 1, 0, 0, 0
        x"0000",  -- 830        91, 59, 54, 33, 1, 0, 0, 0
        x"0000",  -- 831        91, 59, 54, 33, 1, 0, 0, 0
        x"0000",  -- 832        0, 655, 9830, 31129, 30146, 31456, 24248, 9830
        x"028F",  -- 833        0, 655, 9830, 31129, 30146, 31456, 24248, 9830
        x"2666",  -- 834        0, 655, 9830, 31129, 30146, 31456, 24248, 9830
        x"7999",  -- 835        0, 655, 9830, 31129, 30146, 31456, 24248, 9830
        x"75C2",  -- 836        0, 655, 9830, 31129, 30146, 31456, 24248, 9830
        x"7AE0",  -- 837        0, 655, 9830, 31129, 30146, 31456, 24248, 9830
        x"5EB8",  -- 838        0, 655, 9830, 31129, 30146, 31456, 24248, 9830
        x"2666",  -- 839        0, 655, 9830, 31129, 30146, 31456, 24248, 9830
        x"0B85",  -- 840        2949, 11141, 25558, 29490, 22937, 14417, 1311, 983
        x"2B85",  -- 841        2949, 11141, 25558, 29490, 22937, 14417, 1311, 983
        x"63D6",  -- 842        2949, 11141, 25558, 29490, 22937, 14417, 1311, 983
        x"7332",  -- 843        2949, 11141, 25558, 29490, 22937, 14417, 1311, 983
        x"5999",  -- 844        2949, 11141, 25558, 29490, 22937, 14417, 1311, 983
        x"3851",  -- 845        2949, 11141, 25558, 29490, 22937, 14417, 1311, 983
        x"051F",  -- 846        2949, 11141, 25558, 29490, 22937, 14417, 1311, 983
        x"03D7",  -- 847        2949, 11141, 25558, 29490, 22937, 14417, 1311, 983
        x"07AE",  -- 848        1966, 5570, 16384, 24248, 4587, 9175, 4587, 6553
        x"15C2",  -- 849        1966, 5570, 16384, 24248, 4587, 9175, 4587, 6553
        x"4000",  -- 850        1966, 5570, 16384, 24248, 4587, 9175, 4587, 6553
        x"5EB8",  -- 851        1966, 5570, 16384, 24248, 4587, 9175, 4587, 6553
        x"11EB",  -- 852        1966, 5570, 16384, 24248, 4587, 9175, 4587, 6553
        x"23D7",  -- 853        1966, 5570, 16384, 24248, 4587, 9175, 4587, 6553
        x"11EB",  -- 854        1966, 5570, 16384, 24248, 4587, 9175, 4587, 6553
        x"1999",  -- 855        1966, 5570, 16384, 24248, 4587, 9175, 4587, 6553
        x"0020",  -- 856 twb    32, 16, 16, 16, 8, 8, 0, 0
        x"0010",  -- 857        32, 16, 16, 16, 8, 8, 0, 0
        x"0010",  -- 858        32, 16, 16, 16, 8, 8, 0, 0
        x"0010",  -- 859        32, 16, 16, 16, 8, 8, 0, 0
        x"0008",  -- 860        32, 16, 16, 16, 8, 8, 0, 0
        x"0008",  -- 861        32, 16, 16, 16, 8, 8, 0, 0
        x"0000",  -- 862        32, 16, 16, 16, 8, 8, 0, 0
        x"0000",  -- 863        32, 16, 16, 16, 8, 8, 0, 0
        x"00C5",  -- 864        197, 1638, 3277, 19005, 30801, 17039, 11796, 4587
        x"0666",  -- 865        197, 1638, 3277, 19005, 30801, 17039, 11796, 4587
        x"0CCD",  -- 866        197, 1638, 3277, 19005, 30801, 17039, 11796, 4587
        x"4A3D",  -- 867        197, 1638, 3277, 19005, 30801, 17039, 11796, 4587
        x"7851",  -- 868        197, 1638, 3277, 19005, 30801, 17039, 11796, 4587
        x"428F",  -- 869        197, 1638, 3277, 19005, 30801, 17039, 11796, 4587
        x"2E14",  -- 870        197, 1638, 3277, 19005, 30801, 17039, 11796, 4587
        x"11EB",  -- 871        197, 1638, 3277, 19005, 30801, 17039, 11796, 4587
        x"0106",  -- 872        262, 2621, 12451, 28180, 31456, 18350, 6553, 2621
        x"0A3D",  -- 873        262, 2621, 12451, 28180, 31456, 18350, 6553, 2621
        x"30A3",  -- 874        262, 2621, 12451, 28180, 31456, 18350, 6553, 2621
        x"6E14",  -- 875        262, 2621, 12451, 28180, 31456, 18350, 6553, 2621
        x"7AE0",  -- 876        262, 2621, 12451, 28180, 31456, 18350, 6553, 2621
        x"47AE",  -- 877        262, 2621, 12451, 28180, 31456, 18350, 6553, 2621
        x"1999",  -- 878        262, 2621, 12451, 28180, 31456, 18350, 6553, 2621
        x"0A3D",  -- 879        262, 2621, 12451, 28180, 31456, 18350, 6553, 2621
        x"03D7",  -- 880        983, 9830, 32767, 32112, 32767, 22937, 24903, 11796
        x"2666",  -- 881        983, 9830, 32767, 32112, 32767, 22937, 24903, 11796
        x"7FFF",  -- 882        983, 9830, 32767, 32112, 32767, 22937, 24903, 11796
        x"7D70",  -- 883        983, 9830, 32767, 32112, 32767, 22937, 24903, 11796
        x"7FFF",  -- 884        983, 9830, 32767, 32112, 32767, 22937, 24903, 11796
        x"5999",  -- 885        983, 9830, 32767, 32112, 32767, 22937, 24903, 11796
        x"6147",  -- 886        983, 9830, 32767, 32112, 32767, 22937, 24903, 11796
        x"2E14",  -- 887        983, 9830, 32767, 32112, 32767, 22937, 24903, 11796
        x"0025",  -- 888 tff    37, 21, 21, 19, 11, 11, 0, 0
        x"0015",  -- 889        37, 21, 21, 19, 11, 11, 0, 0
        x"0015",  -- 890        37, 21, 21, 19, 11, 11, 0, 0
        x"0013",  -- 891        37, 21, 21, 19, 11, 11, 0, 0
        x"000B",  -- 892        37, 21, 21, 19, 11, 11, 0, 0
        x"000B",  -- 893        37, 21, 21, 19, 11, 11, 0, 0
        x"0000",  -- 894        37, 21, 21, 19, 11, 11, 0, 0
        x"0000",  -- 895        37, 21, 21, 19, 11, 11, 0, 0
        x"0148",  -- 896        328, 1638, 0, 11796, 32767, 32767, 32767, 14745
        x"0666",  -- 897        328, 1638, 0, 11796, 32767, 32767, 32767, 14745
        x"0000",  -- 898        328, 1638, 0, 11796, 32767, 32767, 32767, 14745
        x"2E14",  -- 899        328, 1638, 0, 11796, 32767, 32767, 32767, 14745
        x"7FFF",  -- 900        328, 1638, 0, 11796, 32767, 32767, 32767, 14745
        x"7FFF",  -- 901        328, 1638, 0, 11796, 32767, 32767, 32767, 14745
        x"7FFF",  -- 902        328, 1638, 0, 11796, 32767, 32767, 32767, 14745
        x"3999",  -- 903        328, 1638, 0, 11796, 32767, 32767, 32767, 14745
        x"0000",  -- 904        0, 3277, 28835, 32767, 30146, 13107, 1311, 1638
        x"0CCD",  -- 905        0, 3277, 28835, 32767, 30146, 13107, 1311, 1638
        x"70A3",  -- 906        0, 3277, 28835, 32767, 30146, 13107, 1311, 1638
        x"7FFF",  -- 907        0, 3277, 28835, 32767, 30146, 13107, 1311, 1638
        x"75C2",  -- 908        0, 3277, 28835, 32767, 30146, 13107, 1311, 1638
        x"3333",  -- 909        0, 3277, 28835, 32767, 30146, 13107, 1311, 1638
        x"051F",  -- 910        0, 3277, 28835, 32767, 30146, 13107, 1311, 1638
        x"0666",  -- 911        0, 3277, 28835, 32767, 30146, 13107, 1311, 1638
        x"0666",  -- 912        1638, 22937, 32767, 5898, 3277, 0, 19005, 31129
        x"5999",  -- 913        1638, 22937, 32767, 5898, 3277, 0, 19005, 31129
        x"7FFF",  -- 914        1638, 22937, 32767, 5898, 3277, 0, 19005, 31129
        x"170A",  -- 915        1638, 22937, 32767, 5898, 3277, 0, 19005, 31129
        x"0CCD",  -- 916        1638, 22937, 32767, 5898, 3277, 0, 19005, 31129
        x"0000",  -- 917        1638, 22937, 32767, 5898, 3277, 0, 19005, 31129
        x"4A3D",  -- 918        1638, 22937, 32767, 5898, 3277, 0, 19005, 31129
        x"7999",  -- 919        1638, 22937, 32767, 5898, 3277, 0, 19005, 31129
        x"0000",  -- 920        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 921        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 922        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 923        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 924        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 925        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 926        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 927        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 928        0, 0, 3277, 29490, 31129, 22937, 9175, 655
        x"0000",  -- 929        0, 0, 3277, 29490, 31129, 22937, 9175, 655
        x"0CCD",  -- 930        0, 0, 3277, 29490, 31129, 22937, 9175, 655
        x"7332",  -- 931        0, 0, 3277, 29490, 31129, 22937, 9175, 655
        x"7999",  -- 932        0, 0, 3277, 29490, 31129, 22937, 9175, 655
        x"5999",  -- 933        0, 0, 3277, 29490, 31129, 22937, 9175, 655
        x"23D7",  -- 934        0, 0, 3277, 29490, 31129, 22937, 9175, 655
        x"028F",  -- 935        0, 0, 3277, 29490, 31129, 22937, 9175, 655
        x"051F",  -- 936        1311, 11796, 21626, 22937, 29490, 2621, 1638, 4587
        x"2E14",  -- 937        1311, 11796, 21626, 22937, 29490, 2621, 1638, 4587
        x"547A",  -- 938        1311, 11796, 21626, 22937, 29490, 2621, 1638, 4587
        x"5999",  -- 939        1311, 11796, 21626, 22937, 29490, 2621, 1638, 4587
        x"7332",  -- 940        1311, 11796, 21626, 22937, 29490, 2621, 1638, 4587
        x"0A3D",  -- 941        1311, 11796, 21626, 22937, 29490, 2621, 1638, 4587
        x"0666",  -- 942        1311, 11796, 21626, 22937, 29490, 2621, 1638, 4587
        x"11EB",  -- 943        1311, 11796, 21626, 22937, 29490, 2621, 1638, 4587
        x"07AE",  -- 944        1966, 13762, 11141, 5243, 24903, 16384, 16384, 18350
        x"35C2",  -- 945        1966, 13762, 11141, 5243, 24903, 16384, 16384, 18350
        x"2B85",  -- 946        1966, 13762, 11141, 5243, 24903, 16384, 16384, 18350
        x"147B",  -- 947        1966, 13762, 11141, 5243, 24903, 16384, 16384, 18350
        x"6147",  -- 948        1966, 13762, 11141, 5243, 24903, 16384, 16384, 18350
        x"4000",  -- 949        1966, 13762, 11141, 5243, 24903, 16384, 16384, 18350
        x"4000",  -- 950        1966, 13762, 11141, 5243, 24903, 16384, 16384, 18350
        x"47AE",  -- 951        1966, 13762, 11141, 5243, 24903, 16384, 16384, 18350
        x"0000",  -- 952        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 953        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 954        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 955        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 956        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 957        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 958        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 959        0, 0, 0, 0, 0, 0, 0, 0
        x"077F",  -- 960 hvt    1919, 1079, 1919, 539, 1279, 719, 719, 479
        x"0437",  -- 961        1919, 1079, 1919, 539, 1279, 719, 719, 479
        x"077F",  -- 962        1919, 1079, 1919, 539, 1279, 719, 719, 479
        x"021B",  -- 963        1919, 1079, 1919, 539, 1279, 719, 719, 479
        x"04FF",  -- 964        1919, 1079, 1919, 539, 1279, 719, 719, 479
        x"02CF",  -- 965        1919, 1079, 1919, 539, 1279, 719, 719, 479
        x"02CF",  -- 966        1919, 1079, 1919, 539, 1279, 719, 719, 479
        x"01DF",  -- 967        1919, 1079, 1919, 539, 1279, 719, 719, 479
        x"02CF",  -- 968        719, 239, 719, 575, 719, 287, 1919, 1079
        x"00EF",  -- 969        719, 239, 719, 575, 719, 287, 1919, 1079
        x"02CF",  -- 970        719, 239, 719, 575, 719, 287, 1919, 1079
        x"023F",  -- 971        719, 239, 719, 575, 719, 287, 1919, 1079
        x"02CF",  -- 972        719, 239, 719, 575, 719, 287, 1919, 1079
        x"011F",  -- 973        719, 239, 719, 575, 719, 287, 1919, 1079
        x"077F",  -- 974        719, 239, 719, 575, 719, 287, 1919, 1079
        x"0437",  -- 975        719, 239, 719, 575, 719, 287, 1919, 1079
        x"004A",  -- 976 kxy    74, 74, 74, 52, 62, 62, 52, 48
        x"004A",  -- 977        74, 74, 74, 52, 62, 62, 52, 48
        x"004A",  -- 978        74, 74, 74, 52, 62, 62, 52, 48
        x"0034",  -- 979        74, 74, 74, 52, 62, 62, 52, 48
        x"003E",  -- 980        74, 74, 74, 52, 62, 62, 52, 48
        x"003E",  -- 981        74, 74, 74, 52, 62, 62, 52, 48
        x"0034",  -- 982        74, 74, 74, 52, 62, 62, 52, 48
        x"0030",  -- 983        74, 74, 74, 52, 62, 62, 52, 48
        x"0034",  -- 984        52, 27, 52, 55, 52, 32, 74, 74
        x"001B",  -- 985        52, 27, 52, 55, 52, 32, 74, 74
        x"0034",  -- 986        52, 27, 52, 55, 52, 32, 74, 74
        x"0037",  -- 987        52, 27, 52, 55, 52, 32, 74, 74
        x"0034",  -- 988        52, 27, 52, 55, 52, 32, 74, 74
        x"0020",  -- 989        52, 27, 52, 55, 52, 32, 74, 74
        x"004A",  -- 990        52, 27, 52, 55, 52, 32, 74, 74
        x"004A",  -- 991        52, 27, 52, 55, 52, 32, 74, 74
        x"02BD",  -- 992 kpt    701, 88, 701, 175, 1051, 131, 1402, 197
        x"0058",  -- 993        701, 88, 701, 175, 1051, 131, 1402, 197
        x"02BD",  -- 994        701, 88, 701, 175, 1051, 131, 1402, 197
        x"00AF",  -- 995        701, 88, 701, 175, 1051, 131, 1402, 197
        x"041B",  -- 996        701, 88, 701, 175, 1051, 131, 1402, 197
        x"0083",  -- 997        701, 88, 701, 175, 1051, 131, 1402, 197
        x"057A",  -- 998        701, 88, 701, 175, 1051, 131, 1402, 197
        x"00C5",  -- 999        701, 88, 701, 175, 1051, 131, 1402, 197
        x"057A",  -- 1000        1402, 394, 1402, 164, 1402, 329, 701, 88
        x"018A",  -- 1001        1402, 394, 1402, 164, 1402, 329, 701, 88
        x"057A",  -- 1002        1402, 394, 1402, 164, 1402, 329, 701, 88
        x"00A4",  -- 1003        1402, 394, 1402, 164, 1402, 329, 701, 88
        x"057A",  -- 1004        1402, 394, 1402, 164, 1402, 329, 701, 88
        x"0149",  -- 1005        1402, 394, 1402, 164, 1402, 329, 701, 88
        x"02BD",  -- 1006        1402, 394, 1402, 164, 1402, 329, 701, 88
        x"0058",  -- 1007        1402, 394, 1402, 164, 1402, 329, 701, 88
        x"0078",  -- 1008 nht    120, 540, 120, 270, 80, 360, 45, 240
        x"021C",  -- 1009        120, 540, 120, 270, 80, 360, 45, 240
        x"0078",  -- 1010        120, 540, 120, 270, 80, 360, 45, 240
        x"010E",  -- 1011        120, 540, 120, 270, 80, 360, 45, 240
        x"0050",  -- 1012        120, 540, 120, 270, 80, 360, 45, 240
        x"0168",  -- 1013        120, 540, 120, 270, 80, 360, 45, 240
        x"002D",  -- 1014        120, 540, 120, 270, 80, 360, 45, 240
        x"00F0",  -- 1015        120, 540, 120, 270, 80, 360, 45, 240
        x"002D",  -- 1016        45, 120, 45, 288, 45, 144, 120, 540
        x"0078",  -- 1017        45, 120, 45, 288, 45, 144, 120, 540
        x"002D",  -- 1018        45, 120, 45, 288, 45, 144, 120, 540
        x"0120",  -- 1019        45, 120, 45, 288, 45, 144, 120, 540
        x"002D",  -- 1020        45, 120, 45, 288, 45, 144, 120, 540
        x"0090",  -- 1021        45, 120, 45, 288, 45, 144, 120, 540
        x"0078",  -- 1022        45, 120, 45, 288, 45, 144, 120, 540
        x"021C"   -- 1023        45, 120, 45, 288, 45, 144, 120, 540
        -- >>>
    );

    signal s_lvq, s_smq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv  : signal is true;
    attribute no_rw_check of r_sm  : signal is true;
    attribute no_rw_check of r_pm  : signal is true;
    attribute no_rw_check of r_nd  : signal is true;
    attribute no_rw_check of r_ix  : signal is true;
    attribute no_rw_check of r_tr  : signal is true;
    attribute no_rw_check of r_tg  : signal is true;
    attribute no_rw_check of r_tb  : signal is true;
    attribute no_rw_check of r_lr  : signal is true;
    attribute no_rw_check of r_lg  : signal is true;
    attribute no_rw_check of r_lb  : signal is true;
    attribute no_rw_check of r_kc  : signal is true;
    attribute no_rw_check of r_sh  : signal is true;
    attribute no_rw_check of r_ca  : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : std_logic_vector(2 downto 0) := "000";
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);       -- 8 x lines of the 1080 in a line
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);  -- width - 1

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    -- input
    signal s1_y, s2_y, s3_y, s4_y, s5_y : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av5  : std_logic := '0';
    signal s_le   : std_logic := '0';
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_ky   : unsigned(13 downto 0) := (others => '0');
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_ra, o_rb, o_rc, o_op : unsigned(11 downto 0) := (others => '0');
    signal o_t    : unsigned(5 downto 0) := (others => '0');
    signal o_n    : std_logic := '0';
    signal o_s    : signed(7 downto 0) := (others => '0');
    signal o_acc  : signed(10 downto 0) := (others => '0');
    signal o_r    : unsigned(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);

    -- the smooth camera
    signal m_y    : unsigned(9 downto 0) := (others => '0');         -- light, 0 = black
    signal m_d    : signed(16 downto 0) := (others => '0');
    signal m_h    : unsigned(15 downto 0) := (others => '0');        -- the mean along the line, 64 a step of light
    signal m_v    : std_logic_vector(10 downto 6) := (others => '0');
    signal m_c, m_c1, m_c2 : unsigned(2 downto 0) := "000";
    signal m_x    : unsigned(7 downto 0) := (others => '0');
    signal m_ra   : unsigned(7 downto 0) := (others => '0');
    signal m_q, m_a0, m_a1 : unsigned(15 downto 0) := (others => '0');
    signal m_sl   : signed(16 downto 0) := (others => '0');
    signal m_i    : unsigned(18 downto 0) := (others => '0');        -- the line above here, 8 x
    signal m_e    : signed(16 downto 0) := (others => '0');
    signal m_b    : unsigned(15 downto 0) := (others => '0');
    signal m_o    : unsigned(15 downto 0) := (others => '0');
    signal m_s    : unsigned(11 downto 0);
    signal m_top  : std_logic := '1';                                -- the first line has nothing above it
    signal m_we   : std_logic := '0';
    signal m_wa   : unsigned(7 downto 0) := (others => '0');

    -- syncs and avid on their way out
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_E - 3) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_E - 6) := (others => '1');

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(7 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng   : std_logic;
    signal w_x, w_o, w_ch, w_dn : std_logic;
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

    -- numbers of a field, from the processor
    signal n_go   : std_logic := '0';                                -- they are all there
    signal n_ok   : std_logic_vector(1 downto 0) := "00";            -- the second set of them is the first that is right
    signal n_xc   : unsigned(8 downto 0)  := (others => '0');        -- the first pixel's knot (256 = the middle one) and its place in it
    signal n_xp   : unsigned(15 downto 0) := (others => '0');
    signal n_xs, n_ys : unsigned(14 downto 0) := (others => '0');    -- half a pixel, half a line in knots
    signal n_wb   : unsigned(1 downto 0) := "00";                    -- a square of the border: 8, 16, 32 knots
    signal n_g2   : std_logic := '0';                                -- guard stripes 2 wide
    signal n_w0, n_t0 : unsigned(1 downto 0) := "00";                -- how far the first lines and the middle lines are thick
    signal n_s7, n_s8, n_s9 : std_logic := '0';
    signal n_nx, n_ny, n_fx, n_fy : unsigned(7 downto 0) := (others => '0');
    signal n_m    : unsigned(4 downto 0) := to_unsigned(3, 5);
    signal n_k, n_dr, n_m0 : unsigned(3 downto 0) := (others => '0');
    signal n_di, n_l0 : unsigned(2 downto 0) := "111";
    signal n_px   : signed(10 downto 0) := (others => '0');
    signal n_py   : signed(8 downto 0) := (others => '0');
    signal n_lo   : unsigned(9 downto 0) := (others => '0');
    signal n_gn   : unsigned(7 downto 0) := (others => '0');
    signal n_ac   : signed(7 downto 0) := (others => '0');
    signal n_gg   : unsigned(6 downto 0) := (others => '0');
    signal n_se   : unsigned(3 downto 0) := (others => '1');
    signal n_kx, n_ky : unsigned(6 downto 0) := (others => '0');
    signal w_yr, w_yp, w_ph : std_logic;

    -- the colour table
    signal t_ch   : std_logic_vector(1 downto 0) := "00";
    signal t_dn   : std_logic := '0';
    signal t_bk   : std_logic := '0';                                -- the half that is read
    signal t_we   : std_logic_vector(2 downto 0);
    signal t_wa, t_ra : unsigned(8 downto 0);
    signal t_q, t_r : std_logic_vector(23 downto 0) := (others => '0');

    -- down the picture
    signal y_r    : unsigned(8 downto 0) := (others => '0');         -- this line's row of knots, 256 = the middle one
    signal y_p    : unsigned(15 downto 0) := (others => '0');        -- and its place in it
    signal y_n    : unsigned(24 downto 0);
    signal y_l    : std_logic := '0';                                -- the row's last line
    signal q_t    : unsigned(5 downto 0) := (others => '1');         -- clocks since the last line was over: the next one is made ready
    signal y_1, y_2, y_3 : unsigned(7 downto 0) := (others => '0');  -- every row a little different

    -- the row of knots that is worked out: the marks of the frame and the middle
    type t_f is (f_idle, f_a0, f_a1, f_a2, f_edge, f_ga, f_l0, f_sq, f_gb, f_fr, f_ln, f_bh, f_mr, f_mid, f_rr, f_tr, f_lv);
    signal f_st   : t_f := f_idle;
    attribute fsm_encoding : string;
    attribute fsm_encoding of f_st : signal is "none";
    signal ph     : std_logic := '0';                                -- the half of a slot
    signal f_sd   : std_logic := '0';                                -- 0 the left half, 1 the right one
    signal f_1    : std_logic := '0';
    signal f_n    : std_logic := '0';
    signal f_q    : unsigned(1 downto 0) := "00";
    signal f_cl, f_cr : unsigned(8 downto 0) := (others => '0');
    signal f_ex   : unsigned(4 downto 0) := (others => '0');
    signal f_on   : std_logic := '0';
    signal f_bk   : std_logic := '0';                                -- the half of the store it goes to
    signal f_fl   : std_logic_vector(1 downto 0) := "00";            -- the halves that are full
    signal f_rw   : unsigned(8 downto 0) := (others => '0');         -- the row
    signal f_ng   : std_logic := '0';
    signal f_qy   : unsigned(7 downto 0) := (others => '0');         -- rows from the middle
    signal f_ey, f_dy, f_e1, f_e2 : signed(8 downto 0) := (others => '0');   -- rows from the rim, from the frame's inside, from the border's lines
    signal f_z1, f_z2 : std_logic := '0';
    signal f_ry   : unsigned(4 downto 0) := (others => '0');
    signal f_mk   : unsigned(4 downto 0);                            -- a square less one
    signal f_rt   : std_logic := '0';                                -- the row lies in the field, off the middle lines
    signal i_mk, i_rt, i_gd : std_logic;                             -- what goes into the loop: a mark, a rectangle, a guard stripe's place
    signal i_c    : unsigned(3 downto 0);
    signal i_e    : unsigned(1 downto 0);
    signal i_bd   : std_logic;

    -- the list of rectangles
    signal l_rp, l_wp, l_end : unsigned(7 downto 0) := (others => '0');
    signal l_q    : std_logic_vector(63 downto 0) := (others => '0');
    signal l_d    : std_logic_vector(63 downto 0);
    signal l_we   : std_logic;
    signal l_iw   : unsigned(2 downto 0) := "000";
    signal l_mt   : std_logic;
    -- a depth
    signal p_l    : unsigned(3 downto 0) := (others => '1');
    signal p_t    : unsigned(1 downto 0) := "00";                    -- how far its lines are thick
    signal p_kb, p_kf : unsigned(3 downto 0) := (others => '0');     -- the rule's number, for the border and for the field
    signal p_di, p_la, p_g : std_logic := '0';                       -- the last whole depth, the one after it, the two first ones
    signal p_cf, p_cb : std_logic := '0';                            -- the camera counts
    signal p_sf, p_sb : unsigned(1 downto 0) := "00";                -- how much it leans to its big block

    -- a rectangle on its way: x from the left, width, row in it, height, what is left out at its ends, its four borders, the big block, the last colour
    type t_rect is record
        x  : unsigned(8 downto 0);
        w, ry, h : unsigned(7 downto 0);
        tl, tr : unsigned(1 downto 0);
        a, b, c, d, gr, ca : unsigned(3 downto 0);
        l, bd : std_logic;
    end record;
    constant C_RECT : t_rect := (x => (others => '0'), w => (others => '0'), ry => (others => '0'), h => (others => '0'), tl => "00", tr => "00",
                                 a => x"0", b => x"0", c => x"0", d => x"0", gr => x"0", ca => x"0", l => '0', bd => '0');
    signal r1, r2, r3 : t_rect := C_RECT;
    signal v1, v2, v3 : std_logic := '0';
    signal g_d1, g_d2 : signed(8 downto 0) := (others => '0');
    signal g_s1, g_s2, g_s3, g_kc, g_kq, g_m : unsigned(3 downto 0) := (others => '0');
    signal g_sx, g_sy : std_logic := '0';
    signal g_wl, g_wr : unsigned(7 downto 0) := (others => '0');
    signal g_dy   : signed(8 downto 0) := (others => '0');
    signal h_xm   : unsigned(8 downto 0) := (others => '0');         -- the cross
    signal h_wr   : unsigned(7 downto 0) := (others => '0');
    signal h_tl, h_tr : unsigned(1 downto 0) := "00";
    signal h_sx, h_a, h_c, h_pl, h_pr, h_run, h_rk, h_ck, h_th : std_logic := '0';
    signal h_ad   : unsigned(1 downto 0) := "00";
    signal h_mk, h_gd : std_logic := '0';
    signal h_la, h_di : std_logic := '0';
    signal h_s    : unsigned(1 downto 0) := "00";
    -- marks
    signal k_v, k_gd, k_l, k_la, k_di, k_th : std_logic := '0';
    signal k_x    : unsigned(8 downto 0) := (others => '0');
    signal k_m, k_gr, k_ca, k_me : unsigned(3 downto 0) := (others => '0');
    signal k_e, k_s : unsigned(1 downto 0) := "00";
    signal k_n    : unsigned(2 downto 0) := "000";

    -- marks -> the row's colours
    signal x_we   : std_logic;
    signal x_wa   : unsigned(9 downto 0);
    signal x_wd, x_q : std_logic_vector(15 downto 0) := (others => '0');
    signal a_wi   : std_logic := '0';                                -- the store is wiped
    signal a_on, a_rq, a_bk, a_l, a_p : std_logic := '0';
    signal a_n, a_w : unsigned(8 downto 0) := (others => '0');
    signal a_c    : unsigned(1 downto 0) := "00";
    signal a_s    : std_logic_vector(6 downto 1) := (others => '0');
    signal a_u    : std_logic_vector(14 downto 0) := (others => '0');
    signal a_r, a_g, a_b : unsigned(7 downto 0) := (others => '0');
    signal a_or, a_og, a_ob : unsigned(7 downto 0);

    -- the picture's place in the knots; P = t47: the pixel whose phase is in d_ph
    signal d_e    : std_logic := '0';
    signal d_c    : unsigned(5 downto 0) := (others => '0');
    signal d_on   : std_logic_vector(13 downto 0) := (others => '0');
    signal d_cy   : std_logic_vector(13 downto 1) := (others => '0');
    signal d_ph   : unsigned(15 downto 0) := (others => '0');
    signal d_col  : unsigned(8 downto 0) := (others => '0');
    signal d_bz   : std_logic := '0';
    signal d_q, d_k : std_logic_vector(23 downto 0) := (others => '0');

    -- the camera's numbers of the blocks
    signal u_ra, u_wa : unsigned(10 downto 0) := (others => '0');
    signal u_q    : std_logic_vector(3 downto 0) := (others => '0');
    signal u_ok   : std_logic := '0';
    signal u_j    : unsigned(3 downto 0) := (others => '0');
    signal u_st   : unsigned(2 downto 0) := "000";
    signal u_o    : unsigned(3 downto 0) := (others => '0');
    signal u_h    : signed(4 downto 0) := (others => '0');
    signal u_ov, u_we : std_logic := '0';
    signal u_v8   : unsigned(7 downto 0) := (others => '0');

    -- the slow light: camera and sheen, one value every 8 pixels
    signal b_v    : std_logic_vector(2 downto 0) := "000";
    signal b_d    : signed(10 downto 0) := (others => '0');
    signal b_a    : unsigned(11 downto 0) := (others => '0');
    signal b_cs, b_q1, b_p8, b_y : unsigned(7 downto 0) := (others => '0');
    signal b_pr, b_pl : unsigned(15 downto 0) := (others => '0');
    signal b_m    : unsigned(8 downto 0) := (others => '0');
    signal b_cq, b_cr : std_logic_vector(7 downto 0) := (others => '0');
    signal b_sq, b_sr : std_logic_vector(15 downto 0) := (others => '0');
    signal b_z    : unsigned(1 downto 0) := "00";
    signal b_n, b_o : unsigned(7 downto 0) := (others => '0');
    signal b_i    : signed(8 downto 0) := (others => '0');
    signal b_sl   : unsigned(10 downto 0) := (others => '0');
    signal b_1    : std_logic := '0';
    signal b_e, b_h : unsigned(6 downto 0) := (others => '0');
    signal b_hy   : unsigned(5 downto 0) := (others => '0');
    signal b_s, b_mn, b_mx : unsigned(7 downto 0) := (others => '0');
    signal b_sv   : std_logic := '0';

    -- the light
    type t_x5 is array (1 to 9) of unsigned(4 downto 0);
    signal e_x    : t_x5 := (others => (others => '0'));
    signal e_y    : std_logic := '0';                                -- the line's own part is worked out
    signal e_pa   : unsigned(9 downto 0) := (others => '0');
    signal e_pb   : unsigned(8 downto 0) := (others => '0');
    signal e_ps   : unsigned(11 downto 0) := (others => '0');
    signal e_u, e_uy, e_um, e_sh : unsigned(4 downto 0) := (others => '0');
    signal e_ga   : unsigned(8 downto 0) := (others => '0');
    signal e_gb   : unsigned(7 downto 0) := (others => '0');
    signal e_g    : unsigned(7 downto 0) := (others => '0');
    signal e_bx   : unsigned(4 downto 0) := (others => '0');
    signal e_l    : signed(8 downto 0) := (others => '0');           -- the line's constant
    signal e_a1   : signed(9 downto 0) := (others => '0');
    signal e_a2   : unsigned(8 downto 0) := (others => '0');
    signal e_a    : unsigned(9 downto 0) := (others => '0');
    signal e_n    : unsigned(3 downto 0) := (others => '0');
    signal e_n2   : unsigned(1 downto 0) := "00";
    signal e_f    : unsigned(5 downto 0) := (others => '0');
    signal e_c2   : unsigned(4 downto 0) := (others => '0');
    signal e_n1   : unsigned(3 downto 0) := (others => '0');
    signal e_mt, e_m1, e_v, e_v2 : unsigned(8 downto 0) := (others => '0');
    signal e_hx   : unsigned(5 downto 0) := (others => '0');
    signal e_h    : unsigned(6 downto 0) := (others => '0');
    signal e_s1, e_s2, e_s3, e_s4, e_s5, e_s6 : unsigned(8 downto 0) := (others => '0');
    signal e_h2   : unsigned(2 downto 0) := "000";
    -- light x colour, the curve, Y Cb Cr
    type t_u13 is array (0 to 2) of unsigned(12 downto 0);
    type t_u11 is array (0 to 2) of unsigned(10 downto 0);
    type t_u12 is array (0 to 2) of unsigned(11 downto 0);
    type t_u10 is array (0 to 2) of unsigned(9 downto 0);
    type t_u3  is array (0 to 2) of unsigned(2 downto 0);
    signal z_l, z_h : t_u13 := (others => (others => '0'));
    signal z_0    : t_u11 := (others => (others => '0'));
    signal z_z    : t_u12 := (others => (others => '0'));
    signal z_t, z_u, z_o : t_u10 := (others => (others => '0'));
    signal z_n    : t_u3 := (others => (others => '0'));
    signal z_n2   : std_logic_vector(2 downto 0) := "000";
    signal j_a, j_b : signed(10 downto 0) := (others => '0');
    signal j_g1, j_g2, j_g3 : unsigned(9 downto 0) := (others => '0');
    signal j_a9, j_b9, j_a9d, j_b9d : signed(14 downto 0) := (others => '0');
    signal j_y1   : signed(14 downto 0) := (others => '0');
    signal j_y2, j_u1, j_v1 : signed(16 downto 0) := (others => '0');
begin
    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 =>                                                          -- 480i
                    s_cls <= "100"; s_wm1 <= to_unsigned(719, 11);
                    k_dl  <= to_unsigned(36, 6); s_vstep <= "100";
                when 4 =>                                                          -- 480p
                    s_cls <= "011"; s_wm1 <= to_unsigned(719, 11);
                    k_dl  <= to_unsigned(18, 6); s_vstep <= "100";
                when 8 =>                                                          -- 576i
                    s_cls <= "110"; s_wm1 <= to_unsigned(719, 11);
                    k_dl  <= to_unsigned(30, 6); s_vstep <= "100";
                when 12 =>                                                         -- 576p
                    s_cls <= "101"; s_wm1 <= to_unsigned(719, 11);
                    k_dl  <= to_unsigned(15, 6); s_vstep <= "100";
                when 5 | 6 | 14 =>                                                 -- 720p
                    s_cls <= "010"; s_wm1 <= to_unsigned(1279, 11);
                    k_dl  <= to_unsigned(12, 6); s_vstep <= "011";
                when 1 | 2 | 10 =>                                                 -- 1080i
                    s_cls <= "001"; s_wm1 <= to_unsigned(1919, 11);
                    k_dl  <= to_unsigned(16, 6); s_vstep <= "010";
                when others =>                                                     -- 1080p
                    s_cls <= "000"; s_wm1 <= to_unsigned(1919, 11);
                    k_dl  <= to_unsigned(8, 6);  s_vstep <= "010";
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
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
    -- Input latch, source, field start, counters
    ---------------------------------------------------------------------------
    p_in : process(clk)
    begin
        if rising_edge(clk) then
            s1_y  <= unsigned(data_in.y);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            if s_sw(4) = '1' then                      -- S11
                s5_y <= s4_oy & "00";
            else
                s5_y <= s4_y;
            end if;
            s_av5 <= g_avid;

            s_fld <= '0';
            if g_avid = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;
            if s_fld = '1' then
                s_sw <= registers_in(6)(4 downto 0);
            end if;

            if g_avid = '1' and s_av5 = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;
            end if;
            s_wp <= s_wp + 1;
            s_le <= s_av5 and not g_avid;              -- one clock after the line's last pixel is at t5
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: three travelling waves on a 4-pixel grid, one square table shared, summed; only the crests rise out of the dark: one or two soft lights.
    -- The value of the group of four that began 8 pixels ago; before that the value at the line's start.
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_y, v_x, v_r : unsigned(11 downto 0);
        variable v_q  : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- the line's place down the picture, and from it the three phases at the line's start (1024 a period)
            if s_fld = '1' then
                o_ky <= (others => '0');
            elsif s_le = '1' then
                o_ky <= o_ky + k_dl;
            end if;
            v_y  := shift_right(o_ky, 2)(11 downto 0) + shift_right(o_ky, 4)(11 downto 0);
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
                if s_cls(2) = '1' or s_cls(1 downto 0) = "11" then           -- SD shows the 4:3 middle: 240 units on
                    o_vx <= to_unsigned(480, 13);
                end if;
            else
                o_vx <= o_vx + resize(s_vstep, 13);
            end if;
            -- the group in the pipe when the line starts is dropped
            if g_go = '1' then
                o_ok <= '0';
            elsif o_ph = 1 and g_avid = '1' and s_av5 = '1' and s_x(2) = '1' then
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
                o_s <= f_sg('1' & f_sq6(o_t)) + 4;                      -- -(124 - sq)
            else
                o_s <= to_signed(124, 8) - f_sg('0' & f_sq6(o_t));
            end if;

            if o_ph = 2 then
                o_acc <= to_signed(-130, 11);
            else
                o_acc <= o_acc + resize(o_s, 11);
            end if;
            -- what stands out of the dark: 0 .. 219
            if o_ph = 2 then
                if o_acc(10) = '1' then
                    o_r <= (others => '0');
                elsif o_acc(9 downto 8) /= 0 or unsigned(o_acc(7 downto 0)) > 219 then
                    o_r <= to_unsigned(219, 8);
                else
                    o_r <= unsigned(o_acc(7 downto 0));
                end if;
            end if;

            if o_ok = '1' and o_ph = 3 then
                s4_oy <= o_r + 16;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The camera made smooth. m_h follows the line with 1/32 (1080) or 1/16 of the difference; the line above, kept at every 8th pixel and read straight
    -- between those points (m_i), follows m_h with 1/16, 1/8 or 1/4: as smooth at every size. The first line of a field takes m_h as it is.
    --   t5 s5_y   t6 m_y   t7 m_d   t8 m_h, m_i   t9 m_e, m_b   t10 m_o
    ---------------------------------------------------------------------------
    p_rsm : process(clk)
    begin
        if rising_edge(clk) then
            if m_we = '1' then
                r_sm(to_integer(m_wa)) <= std_logic_vector(m_o);
            end if;
            s_smq <= r_sm(to_integer(m_ra));
        end if;
    end process;

    p_smo : process(clk)
        variable v_y : unsigned(9 downto 0);
        variable v_s : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            -- t6: light from black
            v_y := s5_y - 64;
            if s5_y(9 downto 6) = "0000" then
                v_y := (others => '0');
            end if;
            m_y  <= v_y;
            m_c  <= s_x(2 downto 0);
            m_x  <= s_x(10 downto 3);
            m_c1 <= m_c;
            m_c2 <= m_c1;
            m_v  <= m_v(9 downto 6) & s_av5;                                 -- m_v(k) = the pixel at tk is one
            -- t7, t8: along the line; the first pixel is its own past. The 31 is there because the step comes a clock late: without it the mean
            -- would run below 0, and so to the top, wherever the picture is quite black for a while
            m_d <= f_sg('0' & m_y & "011111") - f_sg('0' & m_h);
            if m_v(6) = '1' and m_v(7) = '0' then
                m_h <= m_y & "000000";
                m_d <= (others => '0');
            else
                if s_cls(2 downto 1) = "00" then
                    v_s := shift_right(m_d, 5);
                else
                    v_s := shift_right(m_d, 4);
                end if;
                m_h <= m_h + unsigned(v_s(15 downto 0));
            end if;
            -- the line above: this cell's word and the next one's, straight between them. After a line the first two are fetched for the next one
            m_q <= unsigned(s_smq);
            if s_nav = 16 then
                m_ra  <= (others => '0');
                m_top <= '0';
            elsif s_nav = 24 then
                m_ra <= to_unsigned(1, 8);
                m_a1 <= m_q;
            elsif m_v(6) = '1' then
                if m_c = 0 then
                    m_a0 <= m_a1;
                    m_a1 <= m_q;
                elsif m_c = 1 then
                    m_ra <= m_x + 2;
                end if;
            end if;
            if s_fld = '1' then
                m_top <= '1';
            end if;
            m_sl <= f_sg('0' & m_a1) - f_sg('0' & m_a0);
            if m_c1 = 0 then
                m_i <= m_a0 & "000";
            else
                m_i <= m_i + unsigned(resize(m_sl, 19));
            end if;
            -- t9, t10
            m_e <= f_sg('0' & m_h) - f_sg('0' & m_i(18 downto 3));
            m_b <= m_i(18 downto 3);
            if m_top = '1' then
                v_s := m_e;
            else
                case s_cls is
                    when "000"         => v_s := shift_right(m_e, 4);
                    when "100" | "110" => v_s := shift_right(m_e, 2);
                    when others        => v_s := shift_right(m_e, 3);
                end case;
            end if;
            m_o <= m_b + unsigned(v_s(15 downto 0));
            -- a word at every 8th pixel, and one after the last
            m_we <= '0';
            if m_v(6) = '1' and m_v(7) = '0' then
                m_wa <= (others => '1');
            elsif m_c2 = 1 and (m_v(9) = '1' or m_v(10) = '1') then
                m_we <= '1';
                m_wa <= m_wa + 1;
            end if;
        end if;
    end process;
    m_s <= m_o(15 downto 4);

    ---------------------------------------------------------------------------
    -- The ring: written with light and avid at t5, syncs at t2; light and avid come out at t(C_E - 3), syncs at t(C_E - 6).
    -- From there on flip-flops.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
    begin
        if rising_edge(clk) then
            r_lv(to_integer(s_wp)) <= "000" & std_logic_vector(s5_y) & s_av5 & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_E - 9)));
        end if;
    end process;

    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_hs(C_LAT - 1 downto C_E - 5) <= p_hs(C_LAT - 2 downto C_E - 6);
            p_vs(C_LAT - 1 downto C_E - 5) <= p_vs(C_LAT - 2 downto C_E - 6);
            p_av(C_LAT - 1 downto C_E - 2) <= p_av(C_LAT - 2 downto C_E - 3);
        end if;
    end process;
    p_hs(C_E - 6) <= s_lvq(0);
    p_vs(C_E - 6) <= s_lvq(1);
    p_av(C_E - 3) <= s_lvq(2);

    ---------------------------------------------------------------------------
    -- Down the picture: the row of knots of the line that comes next, 96 clocks after a line, or at the field's start (n_go). q_t then counts the
    -- steps that make the line ready: the light's own pipe works out what depends on the line only, with the place down the knot in d_ph.
    ---------------------------------------------------------------------------
    y_n <= (y_r & y_p) + (n_ys & '0');

    p_ver : process(clk)
    begin
        if rising_edge(clk) then
            y_l <= y_n(16) xor y_r(0);
            if s_nav = 96 or n_go = '1' then
                q_t <= (others => '0');
            elsif q_t /= 63 then
                q_t <= q_t + 1;
            end if;
            if w_yr = '1' then
                y_r <= unsigned(c_a(8 downto 0));
            elsif s_nav = 96 then
                y_r <= y_n(24 downto 16);
            end if;
            if w_yp = '1' then
                y_p <= unsigned(c_a(15 downto 0));
            elsif s_nav = 96 then
                y_p <= y_n(15 downto 0);
            end if;
            -- rows differ a little in brightness (two slow waves) and in how their pile leans
            if n_go = '1' then
                y_1 <= to_unsigned(40, 8);
                y_2 <= to_unsigned(90, 8);
                y_3 <= (others => '0');
            elsif s_nav = 96 and y_l = '1' then
                y_1 <= y_1 + 11;
                y_2 <= y_2 + 5;
                y_3 <= y_3 + 37;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- THE ROW MACHINE. It works out one row of knots while others are shown. A slot is two clocks (ph).
    -- First the frame and the middle lines, from the rim inward, the left and the right column in turns: a mark says where a colour begins, the
    -- pass fills what lies between. What is a rectangle to be divided goes into a list. Then the list is worked off depth by depth: a rectangle
    -- gets the colour of its cross, marks it, and puts the one or two of its quarters that this row goes through at the list's end.
    --   slot 1  r1: the rectangle            the sum of its borders, two by two; the camera's number of its block is read
    --   slot 2  r2: which way it divides     the sum of the four; the rule's number + the camera's
    --   slot 3  r3: its cross and colour g_m  the quarters go into the list, one a clock
    --   slot 4  k_: a mark
    -- Rectangles that touch the first thick lines stay in slot 3 while the lines' marks are made, one a slot.
    ---------------------------------------------------------------------------
    p_rnd : process(clk)
    begin
        if rising_edge(clk) then
            if l_we = '1' then
                r_nd(to_integer(l_wp)) <= l_d;
            end if;
            l_q <= r_nd(to_integer(l_rp));
        end if;
    end process;

    with n_wb select f_mk <= "11111" when "10", "01111" when "01", "00111" when others;

    l_mt <= '1' when l_rp = l_end and l_iw = 0 and v1 = '0' and v2 = '0' and v3 = '0' and h_mk = '0' and k_n = 0 else '0';

    -- what the frame hands to the loop in this slot
    p_inj : process(all)
        variable v_u  : unsigned(4 downto 0);
        variable v_ex : std_logic;
    begin
        i_mk <= '0'; i_rt <= '0'; i_gd <= '0'; i_bd <= '0';
        i_c  <= x"0"; i_e <= "00";
        -- the guard stripe's place: along the stripe
        if f_st = f_ga then
            v_ex := f_e1(8) and not (f_1 and f_ey(0));
        else
            v_ex := f_dy(8) and not (f_1 and n_g2 and f_dy(0));
        end if;
        if v_ex = '1' then
            v_u := f_ex;
        else
            v_u := unsigned(f_ey(4 downto 0));
        end if;
        if f_st = f_gb then
            v_u := v_u xor (n_wb(1) & n_wb(0) & (not n_wb(1) and not n_wb(0)) & "00");
        end if;
        v_u := v_u and f_mk;
        case f_st is
            when f_edge =>
                i_mk <= '1'; i_gd <= '1'; i_c <= x"F"; i_e <= "11";
            when f_ga | f_gb =>
                i_mk <= '1'; i_gd <= '1'; i_c <= v_u(3 downto 0); i_e <= '0' & v_u(4);
            when f_l0 =>
                i_mk <= '1';
            when f_sq =>
                i_bd <= '1';
                if f_ry /= 0 then
                    i_rt <= '1';
                end if;
            when f_fr | f_rr =>
                i_rt <= f_rt;
            when f_ln =>
                i_mk <= '1';
                if f_sd = '0' then                                          -- the frame's four colours: 0 above, 1 right, 2 below, 3 (of three: 1) left
                    i_c(1) <= n_s7 and not (not n_m(4) and not n_m(3) and not n_m(2));
                end if;
                i_c(0) <= n_s7;
            when f_bh =>
                i_mk <= '1';
                i_c(1) <= n_s7 and not f_ng;
            when f_mr =>
                i_mk <= '0';
                if f_rt = '0' then
                    i_mk <= '1';
                end if;
                i_c  <= n_m0; i_e <= f_qy(1 downto 0);
            when f_mid =>
                i_mk <= '1';
                i_c  <= n_m0;
                if f_qy(7 downto 2) = 0 and f_qy(1 downto 0) < f_q then
                    i_e <= f_qy(1 downto 0);
                else
                    i_e <= f_q;
                end if;
            when others => null;
        end case;
    end process;

    p_frm : process(clk)
        variable v_i : unsigned(8 downto 0);
        variable v_s : std_logic;
    begin
        if rising_edge(clk) then
            ph <= not ph;
            -- the row's numbers
            f_ng <= not f_rw(8);
            if f_rw(8) = '1' then
                f_qy <= f_rw(7 downto 0);
            else
                f_qy <= not f_rw(7 downto 0) + 1;
            end if;
            f_cr <= not f_cl + 1;
            if f_e1 = 0 then f_z1 <= '1'; else f_z1 <= '0'; end if;
            if f_e2 = 0 then f_z2 <= '1'; else f_z2 <= '0'; end if;
            f_ry <= (not unsigned(f_e1(4 downto 0)) + 1) and f_mk;
            if f_dy(8) = '0' and f_dy /= 0 and (f_qy(7 downto 2) /= 0 or f_qy(1 downto 0) > n_t0) then
                f_rt <= '1';
            else
                f_rt <= '0';
            end if;

            if ph = '1' then
                v_i := to_unsigned(1, 9);                                    -- a column inward
                v_s := '0';
                case f_st is
                    when f_idle =>
                        f_sd <= '0';
                        if f_on = '1' and a_wi = '0' and f_fl(to_integer(unsigned'("" & f_bk))) = '0' then
                            f_st <= f_a0;
                        end if;
                    when f_a0 =>
                        f_ey <= f_sg('0' & n_ny) - f_sg('0' & f_qy);
                        f_dy <= f_sg('0' & n_fy) - f_sg('0' & f_qy);
                        f_cl <= '0' & not n_nx;
                        f_ex <= (others => '1');
                        f_st <= f_a1;
                    when f_a1 =>
                        f_e1 <= f_ey - signed'("0000000" & n_g2 & not n_g2);
                        f_st <= f_a2;
                    when f_a2 =>
                        f_e2 <= f_e1 - signed(resize(f_mk, 9)) - 1;
                        f_1  <= '1';
                        f_n  <= '0';
                        f_st <= f_edge;
                    when f_edge =>
                        f_sd <= not f_sd;
                        if f_sd = '1' then
                            v_s := '1';
                            if f_ey(8) = '1' then
                                f_st <= f_tr;
                            elsif n_s8 = '0' then
                                f_st <= f_fr;
                            else
                                f_st <= f_ga;
                            end if;
                        end if;
                    when f_ga =>
                        f_sd <= not f_sd;
                        if f_sd = '1' then
                            v_s := '1';
                            f_1 <= '0';
                            if f_e1(8) = '1' then
                                if f_cl(8) = '1' then
                                    f_st <= f_tr;
                                end if;
                            elsif (f_1 xor n_g2) = '1' then
                                f_st <= f_l0;
                            end if;
                        end if;
                    when f_l0 =>
                        f_sd <= not f_sd;
                        if f_sd = '1' then
                            if f_cl(8) = '1' or f_z1 = '1' or f_z2 = '1' then
                                f_st <= f_tr;
                            elsif f_n = '1' and f_e2(8) = '0' then
                                v_s  := '1';
                                f_1  <= '1';
                                f_st <= f_gb;
                            else
                                f_st <= f_sq;
                            end if;
                        end if;
                    when f_sq =>                                              -- a square's left corner, then a square on, then the other's
                        f_sd <= not f_sd;
                        if f_sd = '0' then
                            v_i := "000" & n_wb(1) & n_wb(0) & (not n_wb(1) and not n_wb(0)) & "000";
                            v_s := '1';
                        else
                            f_n  <= '1';
                            f_st <= f_l0;
                        end if;
                    when f_gb =>
                        f_sd <= not f_sd;
                        if f_sd = '1' then
                            v_s := '1';
                            f_1 <= '0';
                            if f_dy(8) = '1' then
                                if f_cl(8) = '1' then
                                    f_st <= f_tr;
                                end if;
                            elsif (f_1 xor n_g2) = '1' then
                                f_st <= f_fr;
                            end if;
                        end if;
                    when f_fr =>
                        f_st <= f_ln;
                    when f_ln =>
                        f_sd <= not f_sd;
                        if f_sd = '1' then
                            v_s := '1';
                            if f_dy = 0 then
                                f_st <= f_bh;
                            else
                                f_st <= f_mr;
                            end if;
                        end if;
                    when f_bh =>
                        f_st <= f_tr;
                    when f_mr =>
                        f_cl <= '0' & "111111" & (not n_t0 + 1);              -- 256 - t0 (t0 = 0: below)
                        if n_t0 = 0 then
                            f_cl <= to_unsigned(256, 9);
                        end if;
                        f_q  <= n_t0;
                        f_st <= f_mid;
                    when f_mid =>
                        f_sd <= not f_sd;
                        if f_sd = '1' then
                            f_q <= f_q - 1;
                            if f_q = 0 then
                                f_sd <= '1';
                                f_st <= f_rr;
                            else
                                v_s := '1';
                            end if;
                        end if;
                    when f_rr =>
                        f_sd <= '0';
                        f_st <= f_tr;
                    when f_tr =>
                        if l_mt = '1' then
                            if l_rp /= l_wp then
                                f_st <= f_lv;
                            elsif k_v = '0' then                              -- the row is done
                                f_fl(to_integer(unsigned'("" & f_bk))) <= '1';
                                f_bk <= not f_bk;
                                f_rw <= f_rw + 1;
                                f_st <= f_idle;
                            end if;
                        end if;
                    when others =>                                            -- f_lv: a depth further
                        f_st <= f_tr;
                end case;
                if v_s = '1' then
                    f_cl <= f_cl + v_i;
                    f_ex <= f_ex + v_i(4 downto 0);
                end if;
            end if;
            if a_c = 2 and a_l = '1' then                                     -- a pass is over: its half is free again
                f_fl(to_integer(unsigned'("" & a_bk))) <= '0';
            end if;
            if s_fld = '1' then
                f_on <= '0';
            elsif n_go = '1' and t_dn = '1' and n_ok(0) = '1' then
                f_on <= '1';
            end if;
            if f_on = '0' then
                f_st <= f_idle;
                f_bk <= '0';
                f_fl <= "00";
                f_rw <= y_r;
            end if;
        end if;
    end process;

    -- the depth
    p_dep : process(clk)
        variable v_l : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            if f_st = f_a2 then
                p_l  <= (others => '1');
                p_kf <= n_k;
            elsif f_st = f_lv and ph = '1' then
                p_l  <= p_l + 1;
                p_kb <= p_kf;
                p_kf <= f_madd(p_kf, n_dr, n_m);
                if p_l = 15 then
                    p_t <= n_w0;
                elsif p_t /= 0 then
                    p_t <= p_t - 1;
                end if;
            end if;
            v_l := p_l + 1;
            p_di <= '0'; p_la <= '0'; p_g <= '0';
            if v_l = resize(n_di, 4) then p_di <= '1'; end if;
            if p_l = resize(n_di, 4) then p_la <= '1'; end if;
            if p_l < 2 then p_g <= '1'; end if;
            if v_l >= resize(n_l0, 4) then p_cf <= '1'; else p_cf <= '0'; end if;
            p_cb <= p_l(3) or p_l(2) or (p_l(1) and p_l(0));
            if p_l < 2 then p_sf <= "00"; elsif p_l = 2 then p_sf <= "01"; else p_sf <= "10"; end if;
            if p_l < 3 then p_sb <= "00"; elsif p_l = 3 then p_sb <= "01"; else p_sb <= "10"; end if;
        end if;
    end process;

    p_tree : process(clk)
        variable v_iss : std_logic;
        variable v_t   : unsigned(1 downto 0);
        variable v_ti  : unsigned(2 downto 0);
        variable v_sm, v_dn, v_on, v_la, v_run : std_logic;
        variable v_s10 : signed(9 downto 0);
        variable v_h   : unsigned(7 downto 0);
        variable v_ab  : unsigned(1 downto 0);
        variable v_x   : unsigned(8 downto 0);
        variable v_o   : signed(3 downto 0);
    begin
        if rising_edge(clk) then
            ---- slot 0: the next one of the list
            v_iss := '0';
            if f_st = f_tr and l_rp /= l_end and l_iw = 0 then
                v_iss := '1';
            end if;
            if ph = '1' then
                v1 <= v_iss;
                if v_iss = '1' then
                    l_rp <= l_rp + 1;
                    if p_t /= 0 and l_q(0) = '0' then
                        l_iw <= p_t & '1';                                    -- 2 t + 1 more slots for the thick lines
                    end if;
                elsif l_iw /= 0 then
                    l_iw <= l_iw - 1;
                end if;
                if f_st = f_a2 then
                    l_end <= l_wp;
                elsif f_st = f_lv then
                    l_end <= l_wp;
                end if;
                r1.x  <= unsigned(l_q(63 downto 55)); r1.w  <= unsigned(l_q(54 downto 47));
                r1.ry <= unsigned(l_q(46 downto 39)); r1.h  <= unsigned(l_q(38 downto 31));
                r1.tl <= unsigned(l_q(30 downto 29)); r1.tr <= unsigned(l_q(28 downto 27));
                r1.a  <= unsigned(l_q(26 downto 23)); r1.b  <= unsigned(l_q(22 downto 19));
                r1.c  <= unsigned(l_q(18 downto 15)); r1.d  <= unsigned(l_q(14 downto 11));
                r1.gr <= unsigned(l_q(10 downto 7));  r1.ca <= unsigned(l_q(6 downto 3));
                r1.l  <= l_q(1); r1.bd <= l_q(0);
            end if;
            if l_we = '1' then
                l_wp <= l_wp + 1;
            end if;

            ---- slot 1
            g_d1 <= f_sg('0' & r1.w) + f_sg('1' & not r1.h);               -- w - h - 1
            g_d2 <= f_sg('0' & r1.h) + f_sg('1' & not r1.w);
            g_s1 <= f_madd(r1.a, r1.b, n_m);
            g_s2 <= f_madd(r1.c, r1.d, n_m);
            if ph = '1' then
                v2 <= v1;
                r2 <= r1;
                v_s10 := (g_d1 & '1') + f_sg("00" & r1.w);                  -- 3 w > 2 h
                g_sx  <= not v_s10(9);
                v_s10 := (g_d2 & '1') + f_sg("00" & r1.h);
                g_sy  <= not v_s10(9);
                g_wl  <= f_half(r1.w, r1.l);                                  -- halves rounded down toward the middle of the screen
                g_wr  <= f_half(r1.w, not r1.l);
                g_dy  <= f_sg('0' & r1.ry) - f_sg("00" & r1.h(7 downto 1));
                if (r1.bd = '1' and p_cb = '1') or (r1.bd = '0' and p_cf = '1') then
                    g_kc <= unsigned(u_q);
                else
                    g_kc <= x"0";
                end if;
            end if;

            ---- slot 2
            g_s3 <= f_madd(g_s1, g_s2, n_m);
            if r2.bd = '1' then
                g_kq <= f_madd(p_kb, g_kc, n_m);
            else
                g_kq <= f_madd(p_kf, g_kc, n_m);
            end if;
            if r2.bd = '1' then v_t := "00"; else v_t := p_t; end if;
            -- |dy|, up to 3
            v_ab := unsigned(g_dy(1 downto 0));
            if g_dy(8) = '1' then
                v_ab(1) := g_dy(1) xor g_dy(0);
            end if;
            v_sm := '0';
            if g_dy(8 downto 2) = 0 or (g_dy(8 downto 2) = -1 and g_dy(1 downto 0) /= 0) then
                v_sm := '1';
            end if;
            v_dn := not g_dy(8);
            v_on := '0';
            if g_sy = '1' and v_sm = '1' and v_ab <= v_t then
                v_on := '1';
            end if;
            v_la  := p_la and not r2.bd;
            v_run := v_on or v_la;
            if ph = '1' then
                v3   <= v2 or i_rt;
                h_mk <= i_mk;
                if v2 = '1' or i_mk = '1' or i_rt = '1' then
                    r3   <= r2;
                    h_xm <= r2.x + g_wl;
                    h_wr <= g_wr;
                    h_sx <= g_sx;
                    h_a  <= g_sy and v_dn;
                    h_c  <= g_sy and not v_dn;
                    if g_sx = '1' then r3.w <= g_wl; end if;
                    if g_sy = '1' then
                        if v_dn = '1' then
                            r3.ry <= unsigned(g_dy(7 downto 0));
                            r3.h  <= f_half(r2.h, '1');
                        else
                            r3.h  <= '0' & r2.h(7 downto 1);
                        end if;
                    end if;
                    h_run <= v_run;
                    h_la  <= v_la;
                    h_di  <= p_di and not r2.bd;
                    if v_t /= 0 then h_th <= '1'; else h_th <= '0'; end if;
                    if r2.bd = '1' then h_s <= p_sb; else h_s <= p_sf; end if;
                    if v_la = '1' then
                        h_ad <= "00";
                    elsif g_sy = '0' or v_sm = '0' then
                        h_ad <= "11";
                    else
                        h_ad <= v_ab;
                    end if;
                    h_tl <= f_cut(r2.tl, g_wl, v_t);
                    h_tr <= f_cut(r2.tr, g_wr, v_t);
                    h_pl <= not v_run;
                    if g_sx = '1' and g_wl(7 downto 1) = 0 then h_pl <= '0'; end if;
                    h_pr <= g_sx and not v_run;
                    if g_wr(7 downto 1) = 0 then h_pr <= '0'; end if;
                    -- anything left of a line between what the thick ones cover; is the cross clear of them
                    v_ti := ('0' & r2.tl) + ('0' & r2.tr) + 1;
                    h_rk <= '0';
                    if r2.w(7 downto 3) /= 0 or r2.w(2 downto 0) > v_ti then h_rk <= '1'; end if;
                    h_ck <= '0';
                    if g_sx = '1' and v_la = '0' and (g_wl(7 downto 2) /= 0 or g_wl(1 downto 0) > r2.tl) and (g_wr(7 downto 2) /= 0 or g_wr(1 downto 0) > r2.tr) then
                        h_ck <= '1';
                    end if;
                    h_gd <= '0';
                    g_m  <= f_madd(g_s3, g_kq, n_m);
                    -- from the frame: a mark or a rectangle
                    if i_mk = '1' or i_rt = '1' then
                        if f_sd = '0' then r3.x <= f_cl; else r3.x <= f_cr; end if;
                        r3.l  <= not f_sd;
                        r3.bd <= i_bd;
                        if i_bd = '1' then
                            r3.w  <= resize(f_mk, 8) + 1; r3.h <= resize(f_mk, 8) + 1; r3.ry <= "000" & f_ry;
                            r3.a  <= x"0"; r3.b <= x"0"; r3.c <= x"0"; r3.d <= x"0";
                            r3.tl <= "00"; r3.tr <= "00";
                        else
                            r3.w  <= n_fx; r3.h <= n_fy; r3.ry <= f_qy;
                            r3.a  <= n_m0;
                            r3.c  <= "00" & (n_s7 and not f_ng) & '0';
                            if f_sd = '0' then
                                r3.b  <= n_m0;
                                r3.d  <= "00" & (n_s7 and not (not n_m(4) and not n_m(3) and not n_m(2))) & n_s7;
                                r3.tl <= "00"; r3.tr <= n_t0;
                            else
                                r3.b  <= "000" & n_s7;
                                r3.d  <= n_m0;
                                r3.tl <= n_t0; r3.tr <= "00";
                            end if;
                        end if;
                        h_sx <= '0'; h_a <= '0'; h_c <= '0'; h_run <= '0'; h_pl <= '1'; h_pr <= '0'; h_ck <= '0'; h_th <= '0'; h_la <= '0'; h_di <= '0'; h_s <= "00";
                        h_gd <= i_gd;
                        g_m  <= i_c;
                        h_ad <= i_e;
                    end if;
                end if;
            end if;

            ---- slot 3: the quarters go into the list (l_d), the first mark; then the thick lines' marks from left to right
            k_me <= f_madd(k_m, "00" & k_e, n_m);
            if ph = '1' then
                k_v  <= '0';
                k_m  <= g_m;
                k_gd <= h_gd;
                k_l  <= r3.l;
                k_la <= h_la;
                k_di <= h_di;
                k_th <= h_th;
                k_s  <= h_s;
                k_ca <= r3.ca;
                if p_g = '1' then k_gr <= g_m; else k_gr <= r3.gr; end if;
                k_e  <= "00";
                v_x  := h_xm;
                v_o  := "0000";
                if v3 = '1' or h_mk = '1' then
                    if v3 = '1' and h_th = '1' then
                        k_n <= p_t & '1';
                    end if;
                    if h_mk = '1' then
                        k_v <= '1';
                        k_e <= h_ad;
                        v_x := r3.x;
                    elsif h_run = '1' then
                        k_v <= h_rk;
                        k_e <= h_ad;
                        v_x := r3.x;
                        v_o := f_sg("00" & r3.tl) + 1;
                    else
                        k_v <= h_ck and not h_th;
                    end if;
                elsif k_n /= 0 then
                    k_n <= k_n - 1;
                    k_v <= h_ck;
                    v_o := f_sg("00" & p_t) - f_sg('0' & k_n) + 1;         -- -t .. t
                    if v_o(3) = '1' then
                        v_ab := unsigned(not v_o(1 downto 0)) + 1;
                    else
                        v_ab := unsigned(v_o(1 downto 0));
                    end if;
                    if v_ab < h_ad then k_e <= v_ab; else k_e <= h_ad; end if;
                end if;
                k_x <= v_x + unsigned(resize(v_o, 9));
            end if;

            if f_on = '0' then
                l_rp <= (others => '0');
                l_wp <= (others => '0');
                l_end <= (others => '0');
                l_iw <= "000";
                k_n  <= "000";
                v1 <= '0'; v2 <= '0'; v3 <= '0'; k_v <= '0'; h_mk <= '0';
            end if;
        end if;
    end process;

    -- the two quarters: the left one or, where it isn't divided across, all of it (ph = 0); the right one (ph = 1)
    l_we <= v3 and h_pl when ph = '0' else v3 and h_pr and not (r3.l and h_xm(8));
    p_quart : process(all)
        variable v_n : t_rect;
    begin
        v_n := r3;
        v_n.ca := g_m;
        if p_g = '1' then v_n.gr := g_m; end if;
        if h_a = '1' then v_n.a := g_m; end if;
        if h_c = '1' then v_n.c := g_m; end if;
        if ph = '0' then
            if h_sx = '1' then
                v_n.b  := g_m;
                v_n.tr := h_tr;
            end if;
        else
            v_n.x  := h_xm;
            v_n.w  := h_wr;
            v_n.d  := g_m;
            v_n.tl := h_tl;
        end if;
        l_d <= std_logic_vector(unsigned'(v_n.x & v_n.w & v_n.ry & v_n.h & v_n.tl & v_n.tr & v_n.a & v_n.b & v_n.c & v_n.d & v_n.gr & v_n.ca)) & '0' & v_n.l & v_n.bd;
    end process;

    ---------------------------------------------------------------------------
    -- The camera's numbers of the blocks of 8 x 8 knots, 0 .. M - 1. The number of a block below the middle is taken three rows above it, that of one
    -- above the middle in the row after it: never while the row machine is at work on it. It stays until the light is a quarter of a step beyond.
    -- Taken once, in that row's last line: taken in every line, a steep change of light inside the row would lead it over the hold and back again.
    ---------------------------------------------------------------------------
    p_rkc : process(clk)
    begin
        if rising_edge(clk) then
            if u_we = '1' then
                r_kc(to_integer(u_wa)) <= std_logic_vector(u_v8(7 downto 4));
            end if;
            u_q <= r_kc(to_integer(u_ra));
        end if;
    end process;

    p_ura : process(all)
        variable v_y : signed(8 downto 0);
    begin
        v_y := f_sg('0' & f_qy) - f_sg('0' & r1.ry);
        if ph = '1' then
            u_ra <= u_wa;
        else
            u_ra(10) <= f_ng;
            for i in 0 to 3 loop
                u_ra(6 + i) <= (v_y(3 + i) or v_y(7)) and not v_y(8);
            end loop;
            u_ra(5 downto 0) <= r1.x(8 downto 3);
        end if;
    end process;

    p_blk : process(clk)
        variable v_j : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            -- the row: 5 of 8 for the block below, 7 of 8 for the one above
            if y_r(1) = '1' then
                v_j  := not y_r(7 downto 3);
                u_ok <= y_r(2) and y_r(0) and not y_r(8) and y_r(7) and y_l;
            else
                v_j  := y_r(7 downto 3) + 1;
                u_ok <= y_r(2) and y_r(0) and (y_r(8) or y_r(7)) and not v_j(4) and y_l;
            end if;
            u_j  <= v_j(3 downto 0);
            u_we <= '0';
            case to_integer(u_st) is
                when 0 =>                                                       -- the block's middle
                    if d_cy(13) = '1' and d_on(13) = '1' and d_col(2 downto 0) = 3 and u_ok = '1' then
                        u_st <= "001";
                        u_wa <= y_r(1) & u_j & d_col(8 downto 3);
                    end if;
                when 1 =>
                    if ph = '1' then u_st <= "010"; end if;
                when 2 =>
                    u_o  <= unsigned(u_q);
                    u_st <= "011";
                when 3 =>
                    u_h <= f_sg('0' & u_v8(7 downto 4)) - f_sg('0' & u_o);
                    if ('0' & u_o) >= n_m then u_ov <= '1'; else u_ov <= '0'; end if;
                    u_st <= "100";
                when others =>
                    u_st <= "000";
                    if u_ov = '1' or not (u_h = 0 or (u_h = 1 and u_v8(3 downto 2) = "00") or (u_h = -1 and u_v8(3 downto 2) = "11")) then
                        u_we <= '1';
                    end if;
            end case;
            if u_st = 0 and b_sv = '1' then
                u_v8 <= b_m(7 downto 0);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Marks, and the pass that turns them into the next row's colours while the beam shows the last line of the old one: a column every 3 clocks,
    -- always behind the beam. A knot's light = its own colour (A), the one it fades to (B), its big block's (G), from the colour table.
    ---------------------------------------------------------------------------
    p_rix : process(clk)
    begin
        if rising_edge(clk) then
            if x_we = '1' then
                r_ix(to_integer(x_wa)) <= x_wd;
            end if;
            x_q <= r_ix(to_integer(a_bk & a_n));
        end if;
    end process;

    p_mrk : process(all)
        variable v_f : unsigned(5 downto 0);
        variable v_o : std_logic;
    begin
        if k_gd = '1' then
            v_f := k_e & k_m;
        elsif k_la = '1' then
            v_f := "11" & k_ca;
        elsif k_di = '1' and k_th = '1' then
            v_f := "11" & k_m;
        elsif k_di = '1' then
            v_f := k_s & k_m;
        else
            v_f := k_s & k_me;
        end if;
        -- a mark of the left half does not count right of the middle, nor the other way round
        v_o := '0';
        if k_l = '1' then
            if k_x(8) = '1' and k_x(7 downto 0) /= 0 then v_o := '1'; end if;
        elsif k_x(8) = '0' then
            v_o := '1';
        end if;
        if a_wi = '1' or ph = '0' then
            x_we <= a_wi or (a_on and (a_c(0) or a_c(1)));                    -- wiped behind the pass
            x_wa <= a_bk & a_n;
            x_wd <= (others => '0');
        else
            x_we <= k_v and not v_o;
            x_wa <= f_bk & k_x;
            x_wd <= '1' & k_gd & std_logic_vector(unsigned'(v_f & k_me & k_gr));
        end if;
    end process;

    p_pass : process(clk)
    begin
        if rising_edge(clk) then
            a_s <= a_s(5 downto 1) & '0';
            if y_l = '1' and g_go = '1' then
                a_rq <= '1';
            end if;
            d_bz <= g_avid or d_on(0) or d_on(13);
            if a_wi = '1' then
                a_n <= a_n + 1;
                if a_n = 511 then
                    a_bk <= not a_bk;
                    if a_bk = '1' then
                        a_wi <= '0';
                    end if;
                end if;
            elsif a_on = '0' then
                a_c <= "00";
                a_l <= '0';
                a_p <= '0';
                a_n <= '0' & not n_nx;
                if a_rq = '1' and f_fl(to_integer(unsigned'("" & a_bk))) = '1' and a_s = "000000" then
                    a_on <= '1';
                    a_rq <= '0';
                    a_w  <= '0' & not n_nx;
                end if;
            else
                case a_c is
                    when "00" =>
                        if d_bz = '0' or a_n /= d_col then
                            a_s(1) <= '1';
                            a_c    <= "01";
                        end if;
                    when "01" =>
                        a_c <= "10";
                        a_l <= a_p;                                             -- one column more than the last knot: the dark edge
                        a_p <= '0';
                        if a_n = '1' & n_nx then
                            a_p <= '1';
                        end if;
                    when others =>
                        a_c <= "00";
                        a_n <= a_n + 1;
                        if a_l = '1' then
                            a_on <= '0';
                            a_bk <= not a_bk;
                        end if;
                end case;
            end if;
            -- fill: a column without a mark goes on with the last one
            if a_s(1) = '1' and x_q(15) = '1' then
                a_u <= x_q(14 downto 0);
            end if;
            -- t_ra: A, B, G in turns
            t_r <= t_q;
            if a_s(3) = '1' then
                a_r <= (others => '0'); a_g <= (others => '0'); a_b <= (others => '0');
            else
                a_r <= a_or; a_g <= a_og; a_b <= a_ob;
            end if;
            if a_s(6) = '1' then
                a_w <= a_w + 1;
            end if;
            if s_fld = '1' then
                a_wi <= '1';
                a_on <= '0';
                a_rq <= '0';
                a_bk <= '0';
                a_n  <= (others => '0');
            elsif n_go = '1' then
                a_rq <= '1';
            end if;
        end if;
    end process;
    a_or <= a_r + unsigned(t_r(23 downto 16));
    a_og <= a_g + unsigned(t_r(15 downto 8));
    a_ob <= a_b + unsigned(t_r(7 downto 0));

    t_ra(8) <= t_bk;
    t_ra(7) <= a_u(14) when a_s(2) = '1' else not a_s(3);
    t_ra(6) <= a_u(14) when a_s(2) = '1' else a_s(3);
    t_ra(5 downto 4) <= unsigned(a_u(13 downto 12)) when a_s(2) = '1' or a_u(14) = '0' else "00";
    t_ra(3 downto 0) <= unsigned(a_u(11 downto 8)) when a_s(2) = '1' else unsigned(a_u(7 downto 4)) when a_s(3) = '1' else unsigned(a_u(3 downto 0));

    p_rlr : process(clk)
    begin
        if rising_edge(clk) then
            if a_s(6) = '1' then
                r_lr(to_integer(a_w)) <= std_logic_vector(a_or);
                r_lg(to_integer(a_w)) <= std_logic_vector(a_og);
                r_lb(to_integer(a_w)) <= std_logic_vector(a_ob);
            end if;
            d_q <= r_lr(to_integer(d_col)) & r_lg(to_integer(d_col)) & r_lb(to_integer(d_col));
        end if;
    end process;

    -- the colour table: the processor writes one half while the other is read; its strobe says which part (A, B, G, guard) and which weight
    t_we(0) <= c_ow and (c_ir(7) or c_ir(6) or c_ir(5)) when t_ch = "00" else '0';
    t_we(1) <= c_ow and (c_ir(7) or c_ir(6) or c_ir(5)) when t_ch = "01" else '0';
    t_we(2) <= c_ow and (c_ir(7) or c_ir(6) or c_ir(5)) when t_ch = "10" else '0';
    t_wa(8) <= not t_bk;
    t_wa(7) <= c_ir(6) or c_ir(4);
    t_wa(6) <= c_ir(5);
    t_wa(5) <= c_ir(2) or c_ir(3) or (c_ir(4) and c_xr(5));
    t_wa(4) <= c_ir(1) or c_ir(3) or (c_ir(4) and c_xr(4));
    t_wa(3 downto 0) <= unsigned(c_xr(3 downto 0));

    p_rtr : process(clk)
    begin
        if rising_edge(clk) then
            if t_we(0) = '1' then r_tr(to_integer(t_wa)) <= std_logic_vector(c_a(14 downto 7)); end if;
            if t_we(1) = '1' then r_tg(to_integer(t_wa)) <= std_logic_vector(c_a(14 downto 7)); end if;
            if t_we(2) = '1' then r_tb(to_integer(t_wa)) <= std_logic_vector(c_a(14 downto 7)); end if;
            t_q <= r_tr(to_integer(t_ra)) & r_tg(to_integer(t_ra)) & r_tb(to_integer(t_ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Across the picture. P = t47: d_ph = the pixel's place in its knot; the knot's number d_col is needed 13 stages later only, so it counts there.
    ---------------------------------------------------------------------------
    p_acr : process(clk)
        variable v_s : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            d_e <= s_av5;
            if d_e /= s_av5 then
                d_c <= (others => '0');
            elsif d_c /= 63 then
                d_c <= d_c + 1;
            end if;
            if d_c = 40 then
                d_on(0) <= d_e;
            end if;
            d_on(13 downto 1) <= d_on(12 downto 0);
            v_s := ('0' & d_ph) + ('0' & n_xs & '0');
            d_cy(1) <= v_s(16) and d_on(0);
            d_cy(13 downto 2) <= d_cy(12 downto 1);
            if d_on(0) = '1' then
                d_ph <= v_s(15 downto 0);
            elsif q_t = 2 then
                d_ph <= y_p(15 downto 10) & "0000000000";
            elsif q_t = 24 then
                d_ph <= n_xp;
            end if;
            if q_t = 2 then
                e_y <= '1';
            elsif q_t = 24 then
                e_y <= '0';
            end if;
            if d_on(13) = '0' then
                d_col <= n_xc;
            elsif d_cy(13) = '1' then
                d_col <= d_col + 1;
            end if;
            d_k <= d_q;                                                        -- P + 15
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The slow light, a value every 8 pixels and straight between them. b = the smooth camera, levelled (cs, 0 .. 255 at K6); from a table what it
    -- takes away (1/64 octave); the sheen: a wave that lies across the carpet, pushed by the camera, and its highlight.
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            b_cq <= r_ca(to_integer(unsigned(s_sw(4) & std_logic_vector(b_cs))));
            b_sq <= r_sh(to_integer(b_p8));
        end if;
    end process;

    p_slow : process(clk)
        variable v_b : std_logic;
        variable v_z : unsigned(6 downto 0);
        variable v_s : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- the camera's extremes in the picture (for the Osc: the whole range)
            b_sv <= '0';
            if s_sw(4) = '1' then
                b_s <= (others => s_x(3));
            else
                b_s <= m_s(11 downto 4);
            end if;
            if s_x(2 downto 0) = 5 and m_v(10) = '1' then
                b_sv <= '1';
            end if;
            if n_go = '1' then
                b_mn <= (others => '1');
                b_mx <= (others => '0');
            elsif b_sv = '1' then
                if b_s < b_mn then b_mn <= b_s; end if;
                if b_s > b_mx then b_mx <= b_s; end if;
            end if;

            -- light - darkest, x gain: eight adds, one a clock, the low bit first
            v_b := n_gn(to_integer(s_x(2 downto 0) + 2)) and not b_d(10);
            if v_b = '1' then
                b_a <= resize(b_a(11 downto 1), 12) + resize(unsigned(b_d(9 downto 0)), 12);
            else
                b_a <= resize(b_a(11 downto 1), 12);
            end if;
            -- cs x M / 16: five adds
            case to_integer(s_x(2 downto 0)) is
                when 7      => v_b := n_m(0);
                when 0      => v_b := n_m(1);
                when 1      => v_b := n_m(2);
                when 2      => v_b := n_m(3);
                when others => v_b := n_m(4);
            end case;
            if s_x(2 downto 0) = 6 then
                b_m <= (others => '0');
            elsif s_x(2) = '0' or s_x(2 downto 0) = 7 then
                if v_b = '1' then
                    b_m <= ('0' & b_m(8 downto 1)) + ('0' & b_cs);
                else
                    b_m <= '0' & b_m(8 downto 1);
                end if;
            end if;

            b_q1 <= b_cs - ("00" & b_cs(7 downto 2));
            b_cr <= b_cq;
            b_sr <= b_sq;
            v_s  := y_3 + (b_p8(5 downto 0) & "00");
            b_y  <= v_s;
            if b_y(7) = '1' then b_z <= not b_y(6 downto 5); else b_z <= b_y(6 downto 5); end if;
            case to_integer(s_x(2 downto 0)) is
                when 5 =>
                    b_d <= f_sg('0' & m_s(11 downto 2)) - f_sg('0' & n_lo);
                    b_v <= b_v(1 downto 0) & m_v(10);
                when 6 =>
                    if b_a(11 downto 8) /= 0 then b_cs <= (others => '1'); else b_cs <= b_a(7 downto 0); end if;
                when 0 =>
                    b_p8 <= b_pr(15 downto 8) + b_q1;
                when 1 =>
                    if b_v(1) = '1' then
                        b_pr <= b_pr + unsigned(resize(n_px, 16));
                    end if;
                when others => null;
            end case;
            -- b_sr, b_cr, b_z are there from beat 4 on (b_p8 since beat 1)
            if s_x(2 downto 0) = 4 then
                if n_s9 = '1' then
                    b_n <= resize(unsigned(b_cr(6 downto 0)), 8) + resize(unsigned(b_sr(5 downto 0)), 8);
                else
                    b_n <= resize(unsigned(b_cr(6 downto 0)), 8);
                end if;
                b_e <= resize(b_hy, 7) + resize(n_se, 7);
            elsif s_x(2 downto 0) = 5 then
                b_e <= b_e + resize(unsigned(b_sr(9 downto 6)), 7);
            elsif s_x(2 downto 0) = 6 then
                b_e <= b_e + resize(unsigned(b_cr(6 downto 4)), 7);
            elsif s_x(2 downto 0) = 7 then
                b_e <= b_e + resize(b_z, 7);
            end if;
            -- every 8 clocks a new way to go
            b_sl <= b_sl + unsigned(resize(b_i, 11));
            if s_x(2 downto 0) = 5 then
                b_i <= (others => '0');
                if b_v(1) = '1' then
                    b_o <= b_n;
                    if b_1 = '1' then
                        b_1  <= '0';
                        b_sl <= b_n & "000";
                    else
                        b_i <= f_sg('0' & b_n) - f_sg('0' & b_o);
                    end if;
                end if;
            end if;
            if s_x(2 downto 0) = 0 then
                b_h <= b_e;
                if n_s9 = '0' or f_on = '0' then
                    b_h(6) <= '1';
                end if;
            end if;
            -- before a line
            b_hy <= f_hy(y_p(15 downto 10));
            if q_t = 24 then
                b_1  <= '1';
                b_pr <= b_pl;
            end if;
            if w_ph = '1' then
                b_pl <= unsigned(c_a(15 downto 0));
            elsif s_nav = 96 then
                b_pl <= b_pl + unsigned(resize(n_py, 16));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The light of a pixel. Everything that multiplies is added as attenuation, 64 = an octave: the line's constant (row, bump down the knot), the bump
    -- across it, the gap between knots, the slow light; one table and a shifter make it a factor. The highlight is worked out beside it.
    ---------------------------------------------------------------------------
    p_light : process(clk)
        variable v_e : unsigned(4 downto 0);
        variable v_k : unsigned(6 downto 0);
        variable v_b : signed(8 downto 0);
        variable v_r : unsigned(4 downto 0);
        variable v_a : signed(10 downto 0);
        variable v_t1, v_t2 : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            -- P + 1: distance from the knot's middle, 0 .. 31
            if d_ph(15) = '1' then e_x(1) <= d_ph(14 downto 10); else e_x(1) <= not d_ph(14 downto 10); end if;
            e_x(2 to 9) <= e_x(1 to 8);
            -- P + 2 .. 8: the gap: how far to the rim, x K, then the larger one of across and down, a rounded step, x its depth
            v_e := not e_x(1);
            if e_y = '1' then v_k := n_ky; else v_k := n_kx; end if;
            e_pa <= f_mulu(v_k, v_e(2 downto 0));
            e_pb <= f_mulu(v_k, v_e(4 downto 3));
            e_ps <= resize(e_pa, 12) + (e_pb & "000");
            if e_ps(11 downto 9) /= 0 then e_u <= (others => '0'); else e_u <= not e_ps(8 downto 4); end if;
            if q_t = 14 then e_uy <= e_u; end if;
            if e_u > e_uy then e_um <= e_u; else e_um <= e_uy; end if;
            e_sh <= f_gap(e_um);
            e_ga <= f_mulu(e_sh, n_gg(3 downto 0));
            e_gb <= f_mulu(e_sh, n_gg(6 downto 4));
            e_g  <= resize(e_ga(8 downto 4), 8) + e_gb;
            -- P + 8: the bump across
            if n_s9 = '1' then e_bx <= f_bump(e_x(7)); else e_bx <= "00" & f_bump(e_x(7))(4 downto 2); end if;
            -- P + 9, 10
            e_a1 <= resize(e_l, 10) + signed(resize(e_bx, 10));
            e_a2 <= resize(e_g, 9) + resize(b_sl(10 downto 3), 9);
            v_a  := resize(e_a1, 11) + signed(resize(e_a2, 11));
            e_a  <= unsigned(v_a(9 downto 0));
            -- P + 11 .. 14: 512 x 2 ** (-a / 64)
            e_n  <= e_a(9 downto 6);
            e_f  <= e_a(5 downto 0);
            e_c2 <= f_c2(e_a(5 downto 0));
            e_mt <= not (resize(e_f & "00", 9) + resize(e_c2, 9));
            e_n1 <= e_n;
            case e_n1(1 downto 0) is
                when "00"   => e_m1 <= e_mt;
                when "01"   => e_m1 <= '0' & e_mt(8 downto 1);
                when "10"   => e_m1 <= "00" & e_mt(8 downto 2);
                when others => e_m1 <= "000" & e_mt(8 downto 3);
            end case;
            e_n2 <= e_n1(3 downto 2);
            case e_n2 is
                when "00"   => e_v <= e_m1;
                when "01"   => e_v <= "0000" & e_m1(8 downto 4);
                when others => e_v <= (others => '0');
            end case;
            -- the highlight: P + 10 across, 11 + the line's and the sheen's, 12 .. 14 its light, on to P + 17
            e_hx <= f_hx(e_x(9));
            e_h  <= b_h + resize(e_hx, 7);
            if b_h(6) = '1' then e_h(6) <= '1'; end if;
            e_h2 <= e_h(6 downto 4);
            e_s1 <= f_mant(e_h(3 downto 0));
            case e_h2 is
                when "000"  => e_s2 <= e_s1;
                when "001"  => e_s2 <= "0000" & e_s1(8 downto 4);
                when others => e_s2 <= (others => '0');
            end case;
            e_s3 <= e_s2;
            -- P + 15
            e_v2 <= e_v + e_s3(8 downto 2);
            e_s4 <= e_s3;
            e_s5 <= e_s4;
            e_s6 <= e_s5;

            -- the line's constant, from the same pipe while it holds the place down the knot
            if n_s9 = '1' then
                case to_integer(q_t(1 downto 0)) is
                    when 1      => v_r := e_bx;
                    when 2      => v_r := '0' & e_bx(4 downto 1);
                    when others => v_r := "00" & e_bx(4 downto 2);
                end case;
            else
                case to_integer(q_t(1 downto 0)) is
                    when 1      => v_r := e_bx;
                    when 2      => v_r := '0' & e_bx(4 downto 1);
                    when others => v_r := (others => '0');
                end case;
            end if;
            v_t1 := unsigned(y_1(6 downto 3)) xor (3 downto 0 => y_1(7));
            v_t2 := unsigned(y_2(6 downto 3)) xor (3 downto 0 => y_2(7));
            case to_integer(q_t) is
                when 16           => e_l <= resize(n_ac, 9);
                when 17 | 18 | 19 => e_l <= e_l + signed(resize(v_r, 9));
                when 20           =>
                    if n_s9 = '1' then
                        v_r := ('0' & v_t1) + ('0' & v_t2);
                        e_l <= e_l + signed(resize(v_r(4 downto 2), 9));
                    else
                        e_l <= e_l + 30;
                    end if;
                when others => null;
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Light x colour + highlight, on each of red, green, blue; the curve 1 - 2 ** (-z), which bends strong light instead of cutting it off; Y Cb Cr
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_c : unsigned(7 downto 0);
        variable v_p : unsigned(16 downto 0);
        variable v_z : unsigned(11 downto 0);
        variable v_t : unsigned(9 downto 0);
        variable v_3 : unsigned(14 downto 0);
        variable v_9 : unsigned(13 downto 0);
        variable v_s : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            for i in 0 to 2 loop
                v_c := unsigned(d_k(23 - 8 * i downto 16 - 8 * i));
                -- P + 16, 17
                z_l(i) <= f_mulu(e_v2, v_c(3 downto 0));
                z_h(i) <= f_mulu(e_v2, v_c(7 downto 4));
                v_p := resize(z_l(i), 17) + resize(z_h(i) & "0000", 17);
                z_0(i) <= v_p(16 downto 6);
                -- P + 18: 256 = a half of the curve's way
                z_z(i) <= resize(z_0(i), 12) + resize(e_s6, 12);
                -- P + 19 .. 21
                v_z := z_z(i);
                z_t(i) <= resize(v_z(7 downto 0) & '0', 10) + resize(f_corr(v_z(7 downto 3)), 10);
                if v_z(11) = '1' then z_n(i) <= "111"; else z_n(i) <= v_z(10 downto 8); end if;
                v_t := z_t(i);
                case z_n(i)(1 downto 0) is
                    when "00"   => z_u(i) <= v_t;
                    when "01"   => z_u(i) <= '1' & v_t(9 downto 1);
                    when "10"   => z_u(i) <= "11" & v_t(9 downto 2);
                    when others => z_u(i) <= "111" & v_t(9 downto 3);
                end case;
                z_n2(i) <= z_n(i)(2);
                if z_n2(i) = '1' then z_o(i) <= "1111" & z_u(i)(9 downto 4); else z_o(i) <= z_u(i); end if;
            end loop;
            -- P + 22: a = R - G, b = B - G
            j_a  <= f_sg('0' & z_o(0)) - f_sg('0' & z_o(1));
            j_b  <= f_sg('0' & z_o(2)) - f_sg('0' & z_o(1));
            j_g1 <= z_o(1);
            -- P + 23
            v_9  := ('0' & unsigned(resize(j_a, 13))) + ('0' & unsigned(j_a(9 downto 0)) & "000");     -- x 9; the sign apart: the router can't
            j_a9 <= f_sg(j_a(10) & v_9);                                                              -- add a bit to itself
            v_9  := ('0' & unsigned(resize(j_b, 13))) + ('0' & unsigned(j_b(9 downto 0)) & "000");
            j_b9 <= f_sg(j_b(10) & v_9);
            j_y1 <= resize(j_a, 15) + shift_left(resize(j_b, 15), 3);
            j_g2 <= j_g1;
            -- P + 24
            j_y2 <= shift_left(resize(j_a9, 17), 1) + resize(j_y1, 17);          -- .297 a + .125 b
            v_3  := unsigned(j_b9) + (unsigned(j_b9(13 downto 0)) & '0');         -- x 3, in the same way
            j_u1 <= f_sg(j_b9(14) & j_b9(14) & v_3);
            v_3  := unsigned(j_a9) + (unsigned(j_a9(13 downto 0)) & '0');
            j_v1 <= f_sg(j_a9(14) & j_a9(14) & v_3);
            j_a9d <= j_a9;
            j_b9d <= j_b9;
            j_g3 <= j_g2;
            -- P + 25 = C_E
            v_s  := f_s(j_g3 & "000000") + j_y2;
            s_ey <= unsigned(v_s(15 downto 6));
            v_s  := j_u1 - resize(j_a9d, 17);                                    -- (54 b - 18 a) / 128
            s_eu <= v_s(15 downto 6);
            v_s  := shift_left(j_v1, 1) - resize(j_b9d, 17);                     -- (54 a - 9 b) / 128
            s_ev <= v_s(16 downto 7);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32 or 30) or a shift (2 a place) runs. Starts over at every field start:
    -- it hands out what it worked out in the last field (about 1,000 clocks), then works out the next.
    ---------------------------------------------------------------------------
    p_rpm : process(clk)
    begin
        if rising_edge(clk) then
            if c_we = '1' then
                r_pm(to_integer(c_ad)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_pmq <= r_pm(to_integer(c_ra));
        end if;
    end process;

    c_ad(9) <= '1';
    c_ad(8) <= c_ir(8);
    c_ad(7 downto 2) <= unsigned(c_ir(7 downto 2) or (c_xr(7 downto 2) and (7 downto 2 => c_ir(11) and c_ir(10))));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
    c_ra    <= c_ad when c_ph(1) = '1' else c_pc;

    p_cpu : process(clk)
        variable v_m : std_logic_vector(15 downto 0);
        variable v_s : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- numbers from outside (.in)
            case to_integer(c_ad(4 downto 0)) is
                when 0      => c_in <= '0' & registers_in(0) & "00000";
                when 1      => c_in <= '0' & registers_in(1) & "00000";
                when 2      => c_in <= '0' & registers_in(2) & "00000";
                when 3      => c_in <= '0' & registers_in(3) & "00000";
                when 4      => c_in <= '0' & registers_in(4) & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 6      => c_in <= std_logic_vector(c_qq);
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= x"000" & '0' & s_cls;
                when 9      => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 10     => c_in <= s_sw(0) & s_sw(1) & s_sw(2) & '0' & x"000";       -- S7 S8 S9
                when 11     => c_in <= s_sw(1) & "000" & x"000";
                when 12     => c_in <= '0' & std_logic_vector(b_mn) & "0000000";
                when 13     => c_in <= '0' & std_logic_vector(b_mx) & "0000000";
                when 14     => c_in <= "00000" & s_sw(2) & '0' & not s_sw(2) & '0' & not s_sw(2) & '0' & not s_sw(2) & "0000";          -- S9: 1024, else 336
                when 15     => c_in <= x"00" & s_sw(3) & s_sw(3) & not s_sw(3) & '1' & s_sw(3) & not s_sw(3) & '1' & not s_sw(3);  -- S10: 218, else 55
                when 16     => c_in <= s_sw(4) & "000" & x"000";
                when others => c_in <= (others => '-');
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if s_fld = '1' then
                c_on  <= '1';
                c_ph  <= "00";
                c_pc  <= (others => '0');
                c_cnt <= (others => '0');
                c_mu  <= '0';
            elsif c_on = '1' then
                case to_integer(c_ph) is
                    when 0 =>
                        if c_cnt = 0 then
                            c_ph <= "01";
                        else
                            c_cnt <= c_cnt - 1;
                        end if;
                    when 1 =>
                        c_ph <= "10";
                        c_ir <= s_pmq;
                        c_pc <= c_pc + 1;
                    when 2 =>
                        c_ph <= "11";
                        c_we <= c_ir(15) and not c_ir(14) and not c_ir(9);
                        c_ow <= c_ir(15) and not c_ir(14) and c_ir(9);
                    when others =>
                        c_ph <= "00";
                        c_ex <= not c_ir(15) and not c_ir(14);
                        c_mu <= not c_ir(15) and c_ir(14) and not c_ir(12);
                        if c_ir(15 downto 14) = "01" then                         -- mul, shr
                            if c_ir(12) = '0' then
                                c_cnt <= (not c_ir(13)) & (4 downto 1 => c_ir(13)) & '0';   -- mul 32, mulq 30
                            else
                                c_cnt <= unsigned(c_ir(5 downto 0));
                            end if;
                        end if;
                        if c_ir(15 downto 14) = "11" and (c_ir(13 downto 12) = "00" or (c_ir(12) and c_a(16)) = '1' or (c_ir(13) and not c_a(16)) = '1') then
                            c_pc <= unsigned(c_ir(C_PMA - 1 downto 0));           -- jmp, jn, jp
                        end if;
                end case;
            end if;

            -- the number, upside down for sub
            if c_ir(9) = '1' then
                v_m := c_in;
            else
                v_m := s_pmq;
            end if;
            if c_ph = 3 then
                c_m <= v_m xor (15 downto 0 => c_ng);
            end if;

            -- the accumulator (add / sub / ld, a multiplication's adds; its shifts and shr's)
            v_s := (c_a & '1') + (resize(signed(c_m), 17) & c_ng);
            if c_ph = 3 and c_ir(15 downto 14) = "01" and c_ir(12) = '0' then
                c_a <= (others => '0');
            elsif c_cnt(0) = '1' then
                c_a <= shift_right(c_a, 1);
            elsif c_ex = '1' or (c_mu = '1' and c_qq(0) = '1' and c_cnt(5 downto 1) /= 0) then
                if c_ir(12) = '0' and c_mu = '0' then
                    c_a <= resize(signed(c_m), 17);
                else
                    c_a <= v_s(17 downto 1);
                end if;
            end if;
            -- a multiplication's other number; after "mul" the product's low half is left in it
            if c_ph = 3 and c_ir(15 downto 14) = "01" and c_ir(12) = '0' then
                c_qq <= unsigned(c_a(15 downto 0));
            elsif c_cnt(0) = '1' and c_mu = '1' then
                c_qq <= c_a(0) & c_qq(15 downto 1);
            end if;
        end if;
    end process;

    -- what it hands out (.out name i j: c_ow and c_ir(i) and c_ir(j), i in 8 .. 5, j in 4 .. 0)
    w_x   <= c_ow and c_ir(8) and c_ir(4);
    w_o   <= c_ow and c_ir(8) and c_ir(3);
    w_ch  <= c_ow and c_ir(8) and c_ir(2);
    w_dn  <= c_ow and c_ir(8) and c_ir(1);
    w_yr  <= '1' when w_o = '1' and c_xr(4 downto 0) = "00011" else '0';
    w_yp  <= '1' when w_o = '1' and c_xr(4 downto 0) = "01001" else '0';
    w_ph  <= '1' when w_o = '1' and c_xr(4 downto 0) = "10101" else '0';

    p_reg : process(clk)
        variable v_a : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            v_a := unsigned(c_a(15 downto 0));
            if w_x  = '1' then c_xr <= std_logic_vector(v_a(7 downto 0)); end if;
            if w_ch = '1' then t_ch <= std_logic_vector(v_a(4 downto 3)); end if;
            n_go <= '0';
            if w_o = '1' then
                case to_integer(unsigned(c_xr(4 downto 0))) is
                    when 0  => n_go <= '1';
                    when 1  =>
                        n_t0 <= v_a(1 downto 0); n_w0 <= v_a(3 downto 2); n_g2 <= v_a(4); n_wb <= v_a(6 downto 5);
                        n_s7 <= v_a(15); n_s8 <= v_a(14); n_s9 <= v_a(13);
                    when 2  => n_xc <= v_a(8 downto 0);
                    when 4  => n_xs <= v_a(14 downto 0);
                    when 5  => n_ys <= v_a(14 downto 0);
                    when 7  => n_gn <= v_a(15 downto 8);
                    when 8  => n_xp <= v_a;
                    when 11 => n_l0 <= v_a(13 downto 11);
                    when 12 => n_nx <= v_a(7 downto 0);
                    when 13 => n_ny <= v_a(7 downto 0);
                    when 14 => n_fx <= v_a(7 downto 0);
                    when 15 => n_fy <= v_a(7 downto 0);
                    when 16 => n_m  <= v_a(4 downto 0);
                    when 17 => n_k  <= v_a(3 downto 0);
                    when 18 => n_px <= signed(v_a(10 downto 0));
                    when 19 => n_py <= signed(v_a(8 downto 0));
                    when 20 => n_dr <= v_a(3 downto 0);
                    when 22 => n_lo <= v_a(14 downto 5);
                    when 24 => n_m0 <= v_a(3 downto 0);
                    when 25 => n_di <= v_a(13 downto 11);
                    when 26 => n_kx <= v_a(6 downto 0);
                    when 27 => n_ky <= v_a(6 downto 0);
                    when 28 => n_ac <= signed(v_a(7 downto 0));
                    when 29 => s_fc <= v_a(12 downto 0);
                    when 30 => n_gg <= v_a(6 downto 0);
                    when 31 => n_se <= v_a(3 downto 0);
                    when others => null;
                end case;
            end if;
            -- the colour table's other half comes with the numbers it belongs to
            if w_dn = '1' then
                t_dn <= '1';
            elsif n_go = '1' then
                t_dn <= '0';
                if t_dn = '1' then
                    t_bk <= not t_bk;
                    n_ok <= n_ok(0) & '1';
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), [1 2 1] / 4, black / neutral outside the line
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if p_av(C_E) = '1' then                                       -- (outside the line the last pixel stays)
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
            if p_av(C_E + 2) = '0' then                                   -- the first pixel is its own neighbour on the left, as the last is on the right
                s_oy2 <= s_oy0;
                s_ou2 <= s_ou0;
                s_ov2 <= s_ov0;
            else
                s_oy2 <= s_oy1;
                s_ou2 <= s_ou1;
                s_ov2 <= s_ov1;
            end if;

            -- C_E + 4 (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if p_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                s_out.u <= (not s_ovf(9)) & std_logic_vector(s_ovf(8 downto 0));
                s_out.v <= (not s_ouf(9)) & std_logic_vector(s_ouf(8 downto 0));
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= p_av(C_LAT - 1);
            s_out.field_n <= s2_fn;
            s_out.vsync_n <= p_vs(C_LAT - 1);
            s_out.hsync_n <= p_hs(C_LAT - 1);
        end if;
    end process;

    data_out <= s_out;

end architecture;
