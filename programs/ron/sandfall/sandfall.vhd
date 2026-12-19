-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Sandfall
-- Author:              czartroniks
--
-- Coloured sand pours down the screen and piles up on everything bright in
-- the picture. The picture is drawn under it as three flat tones of dark
-- card. Move, and the pile you were holding falls.
--
-- Engine:
--   grid     240 x 135 cells at 1080 lines (213 x 120 at 720, 180 x 120 /
--            144 at SD), two bits a cell: empty or a grain of one of three
--            colours; 32768 x 2 in block RAM
--   solid    a cell is solid where the live picture's mean over the cell is
--            6 codes of 255 or more past the level (Rests on: brighter /
--            darker; Camera widens the 6). The level is a
--            share of the picture, not a brightness: once a field it moves
--            so that the Level share of the cells is solid
--   rule     once a field, top row first: a grain inside a solid cell is
--            removed; else it falls one cell (two at 30 / 25 / 24 frames a
--            second), else slides to a free diagonal (random side first),
--            else rests. Arrivals do not move again in that field
--   raster   the rule runs with the raster: one tick a cell, one cell ahead
--            of the pixel, reads a line memory word holding five grid rows
--            of that column (the rows around the line for the display, the
--            three rows the rule needs). On a cell row's last line every
--            tick also reads the grid two rows below, shifts the word and
--            decides the cell three rows above from a three-column window.
--            The solid bits of the last three rows ride in the column-sum
--            word of the cell means. The last three rows and the next
--            field's first two words are done in vertical blanking
--   display  the picture's luma boxed over 4 pixels (2 at SD) against three
--            thresholds: ground + three card tones with a little of its
--            chroma; sand = the four nearest cells mixed by 3-bit weights
--            into a 1024 x 4 edge table, grain texture from a small LFSR,
--            colours from a palette table; [1 2 1] on Y, U and V, blanked
--            outside a generated avid (parity-locked start)
--
-- Latency: 20 clocks in every mode. processing_delay_clks = 20.
--
-- Register map:
--   registers_in(0)    K1 Flow    the spout: a trickle .. a wide sheet
--   registers_in(1)    K2 Drizzle grains falling everywhere along the top
--   registers_in(2)    K3 Level   how much of the picture holds sand
--   registers_in(3)    K4 Melt    how long resting sand lasts (never at the top)
--   registers_in(4)    K5 Palette sand / snow / desert / neon / mono / ember / moss / orchid
--   registers_in(5)    K6 Camera  100 % = the Level share; lower = only the far end holds sand
--   registers_in(6)(0) S7  Rests on  Bright / Dark
--   registers_in(6)(1) S8  Grain     Slides / Sticks
--   registers_in(6)(2) S9  Floor     Open / Closed
--   registers_in(6)(4) S11 Source    Video / Osc
--   registers_in(7)    P12 Spout  where along the top the spout pours
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture sandfall of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 20;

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

    -- a neighbour's weight in sixteenths (2 downto 0) and which neighbour (3: the right / lower one), by the
    -- cell's size (00 = 4, 01 = 6, 10 = 8, 11 = 2 pixels or lines) and the place in the cell
    function f_wt(c : std_logic_vector(1 downto 0); p : unsigned(2 downto 0)) return std_logic_vector is
        variable r : std_logic_vector(3 downto 0);
    begin
        r := "0000";
        case c is
            when "10" =>
                case to_integer(p) is
                    when 0      => r := "0111";
                    when 1      => r := "0101";
                    when 2      => r := "0011";
                    when 3      => r := "0001";
                    when 4      => r := "1001";
                    when 5      => r := "1011";
                    when 6      => r := "1101";
                    when others => r := "1111";
                end case;
            when "01" =>
                case to_integer(p) is
                    when 0      => r := "0111";
                    when 1      => r := "0100";
                    when 2      => r := "0001";
                    when 3      => r := "1001";
                    when 4      => r := "1100";
                    when others => r := "1111";
                end case;
            when "00" =>
                case to_integer(p(1 downto 0)) is
                    when 0      => r := "0110";
                    when 1      => r := "0010";
                    when 2      => r := "1010";
                    when others => r := "1110";
                end case;
            when others =>
                if p(0) = '0' then
                    r := "0100";
                else
                    r := "1100";
                end if;
        end case;
        return r;
    end function;

    -- a threshold as "value < th": th = t (darker than) or t + 1 (not brighter than), held to 0 .. 256
    function f_th(t : signed(10 downto 0); dark : std_logic) return unsigned is
        variable v : signed(10 downto 0);
    begin
        v := t;
        if dark = '0' then
            v := t + 1;
        end if;
        if v < 0 then
            return to_unsigned(0, 9);
        elsif v > 256 then
            return to_unsigned(256, 9);
        else
            return unsigned(v(8 downto 0));
        end if;
    end function;

    ---------------------------------------------------------------------------
    -- Tables
    --   C_AROM  the sand's edge: weight x (3) & weight y (3) & own cell,
    --           the neighbour along the line, the neighbour above / below,
    --           the diagonal one occupied -> cover 0 .. 15
    --   C_PROM  0 & palette (3) & colour (2) & texture (2): sand Y (10) &
    --           U (10) & V (10); 1 & palette (3) & item (2) & 00: ground
    --           Y U V / card Y x 3 / card U V
    ---------------------------------------------------------------------------
    type t_arom is array (0 to 1023) of natural range 0 to 15;
    constant C_AROM : t_arom := (
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 1, 1, 0, 0, 1, 1, 14, 14, 15, 15, 14, 14, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 1, 0, 0, 2, 5, 10, 13, 15, 15, 14, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 3, 12, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 1, 0, 0, 3, 8, 7, 12, 15, 15, 14, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 2, 13, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 7, 8, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 1, 0, 0, 3, 12, 3, 12, 15, 15, 14, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 1, 14, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 6, 9, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 1, 11, 4, 14, 15, 15, 15, 15, 15, 15, 0, 0, 0, 1, 0, 0, 4, 15, 0, 11, 15, 15, 14, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 2, 13, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 6, 9, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 1, 10, 5, 14, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 3, 14, 1, 12, 15, 15, 15, 15, 15, 15, 0, 0, 0, 1, 0, 0, 5, 15, 0, 10, 15, 15, 14, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 0, 15, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 0, 3, 12, 15, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 0, 7, 8, 15, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 1, 11, 4, 14, 15, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 0, 3, 14, 1, 12, 15, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 0, 4, 15, 0, 11, 15, 15, 15, 15, 15, 15, 0, 0, 0, 1, 0, 0, 6, 15, 0, 9, 15, 15, 14, 15, 15, 15,
        0, 0, 0, 0, 1, 1, 1, 1, 14, 14, 14, 14, 15, 15, 15, 15, 0, 0, 0, 0, 0, 1, 2, 5, 10, 13, 14, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 1, 3, 8, 7, 12, 14, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 1, 3, 12, 3, 12, 14, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 1, 4, 15, 0, 11, 14, 15, 15, 15, 15, 15, 0, 0, 0, 0, 0, 1, 5, 15, 0, 10, 14, 15, 15, 15, 15, 15,
        0, 0, 0, 0, 0, 1, 6, 15, 0, 9, 14, 15, 15, 15, 15, 15, 0, 0, 0, 1, 0, 1, 7, 15, 0, 8, 14, 15, 14, 15, 15, 15
    );
    type t_prom is array (0 to 255) of natural;
    constant C_PROM : t_prom := (
        0, 0, 0, 0, 669234826, 711177866,
        754169482, 796112522, 474374927, 502686479, 532046607, 560358159,
        552167718, 585722150, 620325158, 653879590, 0, 0,
        0, 0, 669537780, 711480820, 754472436, 796415476,
        654903763, 695798227, 737741267, 778635731, 669568487, 711511527,
        754503143, 796446183, 0, 0, 0, 0,
        599074431, 636823167, 674571903, 712320639, 438694565, 464908965,
        491123365, 517337765, 669421105, 711364145, 754355761, 796298801,
        0, 0, 0, 0, 439005017, 465219417,
        491433817, 517648217, 608868498, 646617234, 685414546, 723163282,
        669165120, 711108160, 754099776, 796042816, 0, 0,
        0, 0, 669516288, 711459328, 754450944, 796393984,
        566755840, 601358848, 637010432, 671613440, 647496192, 688390656,
        729285120, 770179584, 0, 0, 0, 0,
        562294518, 596897526, 632549110, 667152118, 377864008, 399884104,
        421904200, 443924296, 669262444, 711205484, 754197100, 796140140,
        0, 0, 0, 0, 638885318, 678731206,
        719625670, 759471558, 451351913, 478614889, 505877865, 533140841,
        637795975, 677641863, 718536327, 758382215, 0, 0,
        0, 0, 654955040, 696898080, 738841120, 780784160,
        596148942, 632849102, 670597838, 707297998, 669635975, 711579015,
        754570631, 796513671, 82328062, 0, 0, 0,
        185872744, 0, 0, 0, 551428, 0,
        0, 0, 0, 0, 0, 0,
        80272878, 0, 0, 0, 212108667, 0,
        0, 0, 608712, 0, 0, 0,
        0, 0, 0, 0, 82303501, 0,
        0, 0, 202649952, 0, 0, 0,
        481841, 0, 0, 0, 0, 0,
        0, 0, 69744126, 0, 0, 0,
        122841288, 0, 0, 0, 549368, 0,
        0, 0, 0, 0, 0, 0,
        78119424, 0, 0, 0, 196364650, 0,
        0, 0, 524800, 0, 0, 0,
        0, 0, 0, 0, 80201243, 0,
        0, 0, 178492713, 0, 0, 0,
        504353, 0, 0, 0, 0, 0,
        0, 0, 80209389, 0, 0, 0,
        186898755, 0, 0, 0, 505301, 0,
        0, 0, 0, 0, 0, 0,
        80265731, 0, 0, 0, 197397843, 0,
        0, 0, 615947, 0, 0, 0,
        0, 0, 0, 0
    );

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_g is array (0 to 32767) of std_logic_vector(1 downto 0);
    signal r_g : t_g := (others => (others => '0'));                     -- the grid
    type t_m16 is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_w  : t_m16 := (others => (others => '0'));                  -- five grid rows a column
    signal r_a  : t_m16 := (others => (others => '0'));                  -- arrivals and claims a column
    signal r_cy : t_m16 := (others => (others => '0'));                  -- column sums + three solid bits
    attribute no_rw_check : boolean;
    attribute no_rw_check of r_g  : signal is true;
    attribute no_rw_check of r_w  : signal is true;
    attribute no_rw_check of r_a  : signal is true;
    attribute no_rw_check of r_cy : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vstep_y : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_nc      : unsigned(7 downto 0) := to_unsigned(240, 8);      -- cells along the line
    signal s_cwm1, s_chm1, s_wwm1, s_whm1 : unsigned(2 downto 0) := "111";
    signal s_wsx3    : std_logic := '1';
    signal s_wsy     : std_logic_vector(1 downto 0) := "11";
    signal s_box4, s_tsx, s_tsy, s_fast : std_logic := '1';
    signal s_cwc, s_chc : std_logic_vector(1 downto 0) := "10";
    signal s_fstep   : unsigned(3 downto 0) := "1000";

    ---------------------------------------------------------------------------
    -- Generated avid
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_sel, g_par, g_avid : std_logic := '0';
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_cnt : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v : unsigned(9 downto 0) := (others => '0');
    type t_sy is array (1 to 19) of std_logic_vector(2 downto 0);
    signal s_sy  : t_sy := (others => (others => '1'));
    signal s_av  : std_logic_vector(15 downto 1) := (others => '0');
    signal s_fld : std_logic := '0';
    signal s_nav : unsigned(10 downto 0) := (others => '0');
    signal s_vx  : unsigned(12 downto 0) := (others => '0');
    signal s_vy  : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s2_y  : unsigned(9 downto 0) := (others => '0');
    signal s2_u, s2_v, s3_u, s3_v, s4_u, s4_v : unsigned(7 downto 0) := (others => '0');
    signal s3_e  : unsigned(9 downto 0) := (others => '0');
    signal s4_l  : unsigned(8 downto 0) := (others => '0');
    signal s5_y, s5_u, s5_v : unsigned(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Lines, cells, cell means
    ---------------------------------------------------------------------------
    signal s_px   : unsigned(2 downto 0) := (others => '0');             -- pixel in the cell (of s5)
    signal s_c    : unsigned(7 downto 0) := (others => '0');             -- its column
    signal s_ln   : unsigned(2 downto 0) := (others => '0');             -- line in the cell row
    signal s_row  : unsigned(7 downto 0) := (others => '0');             -- whole rows so far
    signal s_lastl, s_l0, s_inh : std_logic := '0';
    signal s_wtl  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cscan, s_cl0, s_cinh, s_cvs : std_logic := '0';             -- the same, of the line being drawn
    signal s_cwy  : std_logic_vector(2 downto 0) := (others => '0');
    signal s_yacc : unsigned(10 downto 0) := (others => '0');
    signal s_ys   : std_logic_vector(0 to 5) := (others => '0');
    type t_c6 is array (0 to 5) of unsigned(7 downto 0);
    signal s_gc   : t_c6 := (others => (others => '0'));
    signal s_hy, s_hy1, s_hy2 : unsigned(7 downto 0) := (others => '0');
    signal s_cyn, s_cyn4 : unsigned(10 downto 0) := (others => '0');
    signal s_cso, s_cso4 : std_logic_vector(2 downto 0) := (others => '0');
    signal s_sol, s_cn0, s_cn1, s_cn8 : std_logic := '0';
    signal s_cnt0, s_cnt1, s_cnt8 : unsigned(15 downto 0) := (others => '0');
    signal s_tot  : unsigned(22 downto 0) := (others => '0');
    signal s_cwe  : std_logic := '0';
    signal s_cwa, s_cra : unsigned(7 downto 0) := (others => '0');
    signal s_cwd, s_cyq, s_cq2 : std_logic_vector(15 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Ticks ("n" = the clock a tick is issued at)
    ---------------------------------------------------------------------------
    signal s_t0c  : unsigned(2 downto 0) := (others => '0');
    signal s_vrun, s_vend : std_logic := '0';
    signal s_vxc  : unsigned(8 downto 0) := (others => '0');
    signal s_vph  : unsigned(1 downto 0) := (others => '0');
    signal s_vw   : unsigned(3 downto 0) := (others => '0');
    signal s_tk   : std_logic_vector(3 downto 0) := (others => '0');
    signal s_tx   : unsigned(8 downto 0) := (others => '0');             -- the tick's column (the cells' count = wall)
    signal s_tsc  : std_logic := '0';                                    -- it belongs to a scan
    signal s_wra  : unsigned(7 downto 0) := (others => '0');
    signal s_gra  : unsigned(14 downto 0) := (others => '0');
    signal s_lf   : unsigned(30 downto 0) := to_unsigned(16#2A6D365B#, 31);
    signal s_rv   : unsigned(23 downto 0) := (others => '0');
    signal s_rr   : signed(8 downto 0) := to_signed(-5, 9);              -- the row the scan decides
    signal s_rdr  : unsigned(7 downto 0) := (others => '0');             -- the row it reads from the grid
    signal s_rdb, s_wrb : unsigned(14 downto 0) := (others => '0');
    signal s_injr, s_clrr, s_gwen, s_first, s_gz : std_logic := '0';
    signal s_fdec, s_fgw, s_faw, s_fzc, s_fcw : std_logic := '0';
    signal s_xm1, s_xm2 : unsigned(7 downto 0) := (others => '0');
    signal s_gwa, s_gwa2 : unsigned(14 downto 0) := (others => '0');
    signal s_melt, s_cdz, s_csp, s_cin, s_inj : std_logic := '0';
    signal s_wq, s_aq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_wq2  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_aq2  : std_logic_vector(5 downto 0) := (others => '0');
    signal s_gq, s_gq2 : std_logic_vector(1 downto 0) := (others => '0');
    -- the window: left, middle, right column
    signal s_lw   : std_logic_vector(5 downto 0) := (others => '0');
    signal s_mw, s_rw : std_logic_vector(9 downto 0) := (others => '0');
    signal s_mg2, s_rg2 : std_logic_vector(1 downto 0) := (others => '0');
    signal s_mg, s_rg, s_lc2, s_mc2, s_rc2, s_mp1, s_rp1, s_mp2, s_rp2 : std_logic_vector(1 downto 0) := (others => '0');
    signal s_lfree, s_mfree, s_rfree, s_mdn, s_rdn, s_mtwo, s_rtwo, s_mfirm, s_rfirm : std_logic := '0';
    signal s_p, s_q, s_n2 : std_logic_vector(1 downto 0) := (others => '0');
    signal s_gwe, s_awe, s_wwe : std_logic := '0';
    signal s_gwd  : std_logic_vector(1 downto 0) := (others => '0');
    signal s_awa, s_wwa : unsigned(7 downto 0) := (others => '0');
    signal s_awd  : std_logic_vector(5 downto 0) := (others => '0');
    signal s_wwd  : std_logic_vector(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Sequencer (vertical blanking)
    ---------------------------------------------------------------------------
    signal s_st   : unsigned(4 downto 0) := (others => '0');
    attribute fsm_encoding : string;
    attribute fsm_encoding of s_st : signal is "none";
    signal s_rf   : unsigned(7 downto 0) := (others => '0');             -- whole rows of the field just ended
    signal s_scn  : unsigned(1 downto 0) := (others => '0');
    signal s_vb, s_vpre, s_vgo, s_scinit, s_prime, s_svclr : std_logic := '0';
    signal s_ready, s_live, s_cv : std_logic := '0';
    signal s_sa   : unsigned(15 downto 0) := (others => '0');
    signal s_e0, s_e8, s_e1 : signed(8 downto 0) := (others => '0');
    signal s_stp  : signed(5 downto 0) := (others => '0');
    signal s_lv   : unsigned(7 downto 0) := to_unsigned(128, 8);         -- the level
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6 : unsigned(9 downto 0) := (others => '0');
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_g12  : unsigned(12 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_fcq  : unsigned(11 downto 0) := (others => '0');
    signal s_tacc : unsigned(8 downto 0) := (others => '0');
    signal s_col  : std_logic_vector(1 downto 0) := "01";
    signal s_nrows : unsigned(7 downto 0) := (others => '0');
    signal s_m    : unsigned(8 downto 0) := (others => '0');
    signal s_share : unsigned(6 downto 0) := to_unsigned(38, 7);
    signal s_mt   : unsigned(9 downto 0) := (others => '0');
    signal s_dz   : unsigned(8 downto 0) := (others => '0');
    signal s_spch : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal s_pal  : std_logic_vector(2 downto 0) := (others => '0');
    signal s_ma   : unsigned(9 downto 0) := (others => '0');
    signal s_t, s_t1, s_t2 : signed(10 downto 0) := (others => '0');
    signal s_ml, s_mh : signed(14 downto 0) := (others => '0');
    signal s_xs   : unsigned(7 downto 0) := (others => '0');
    signal s_qv   : unsigned(8 downto 0) := (others => '0');
    signal s_qa, s_qb : unsigned(15 downto 0) := (others => '0');
    signal s_qq   : unsigned(7 downto 0) := (others => '0');
    signal s_hw   : unsigned(4 downto 0) := (others => '0');
    signal s_xlo, s_xhi : unsigned(8 downto 0) := (others => '0');
    signal s_th0, s_th1, s_th2, s_tk0, s_tk1, s_tk8 : unsigned(8 downto 0) := to_unsigned(256, 9);
    signal s_pld  : std_logic := '0';
    signal s_pli  : unsigned(1 downto 0) := (others => '0');
    signal s_wt   : unsigned(2 downto 0) := (others => '0');
    signal s_gy, s_c1y, s_c2y, s_c3y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_gu, s_gv, s_cu, s_cv2 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_dark, s_slide, s_closed : std_logic;

    ---------------------------------------------------------------------------
    -- Display ("sN" = N clocks after the input pin)
    ---------------------------------------------------------------------------
    signal s_b1, s_b2, s_b3 : unsigned(7 downto 0) := (others => '0');
    signal s6_yb, s6_u, s6_v : unsigned(7 downto 0) := (others => '0');
    signal s_w6, s_w7, s_w8, s_w9 : std_logic_vector(3 downto 0) := (others => '0');
    signal s7_cls : unsigned(1 downto 0) := (others => '0');
    signal s7_yq  : unsigned(5 downto 0) := (others => '0');
    signal s7_us, s7_vs : signed(11 downto 0) := (others => '0');
    type t_ud is array (8 to 16) of std_logic_vector(29 downto 0);
    signal s_ud   : t_ud := (others => (others => '0'));                 -- the picture under the sand, Y & U & V
    signal s10_own, s10_side : std_logic_vector(5 downto 0) := (others => '0');
    signal s10_wx : std_logic_vector(2 downto 0) := (others => '0');
    signal s_ara  : unsigned(9 downto 0) := (others => '0');
    signal s_pra  : unsigned(7 downto 0) := (others => '0');
    signal s_arq  : unsigned(3 downto 0) := (others => '0');
    signal s_prq  : unsigned(29 downto 0) := (others => '0');
    signal s13_a, s14_a : unsigned(4 downto 0) := (others => '0');
    signal s13_sy, s13_su, s13_sv : unsigned(9 downto 0) := (others => '0');
    signal s14_dy, s14_du, s14_dv : signed(10 downto 0) := (others => '0');
    signal s15_yl, s15_ul, s15_vl : signed(13 downto 0) := (others => '0');
    signal s15_yh, s15_uh, s15_vh : signed(12 downto 0) := (others => '0');
    signal s16_py, s16_pu, s16_pv : signed(15 downto 0) := (others => '0');
    signal s17_y, s17_u, s17_v : unsigned(9 downto 0) := (others => '0');
    signal s18_y, s18_u, s18_v : unsigned(9 downto 0) := (others => '0');
    signal s19_py, s19_pu, s19_pv : unsigned(9 downto 0) := (others => '0');
    signal s19_y, s19_u, s19_v : unsigned(9 downto 0) := (others => '0');
    signal s_tl, s_tseed : unsigned(15 downto 0) := x"5A31";
    signal s_tph, s_tlp : std_logic := '0';

    signal s_out : t_video_stream_yuv444_30b;

begin

    s_dark   <= s_sw(0);
    s_slide  <= not s_sw(1);
    s_closed <= s_sw(2);

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_vstep_y <= f_vstep_y(s_tid);
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 =>                                            -- 480i / 576i: cells of 4 pixels x 2 lines
                    s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11); s_nc <= to_unsigned(180, 8);
                    s_cwm1 <= "011"; s_chm1 <= "001"; s_wwm1 <= "011"; s_whm1 <= "001";
                    s_wsx3 <= '0'; s_wsy <= "01"; s_box4 <= '0'; s_tsx <= '0'; s_tsy <= '0';
                    s_cwc <= "00"; s_chc <= "11";
                when 4 | 12 =>                                           -- 480p / 576p: 4 x 4
                    s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11); s_nc <= to_unsigned(180, 8);
                    s_cwm1 <= "011"; s_chm1 <= "011"; s_wwm1 <= "011"; s_whm1 <= "011";
                    s_wsx3 <= '0'; s_wsy <= "10"; s_box4 <= '0'; s_tsx <= '0'; s_tsy <= '0';
                    s_cwc <= "00"; s_chc <= "00";
                when 5 | 6 | 14 =>                                       -- 720p: 6 x 6
                    s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11); s_nc <= to_unsigned(213, 8);
                    s_cwm1 <= "101"; s_chm1 <= "101"; s_wwm1 <= "011"; s_whm1 <= "011";
                    s_wsx3 <= '0'; s_wsy <= "10"; s_box4 <= '1'; s_tsx <= '1'; s_tsy <= '1';
                    s_cwc <= "01"; s_chc <= "01";
                when 1 | 2 | 10 =>                                       -- 1080i: 8 x 4
                    s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11); s_nc <= to_unsigned(240, 8);
                    s_cwm1 <= "111"; s_chm1 <= "011"; s_wwm1 <= "111"; s_whm1 <= "011";
                    s_wsx3 <= '1'; s_wsy <= "10"; s_box4 <= '1'; s_tsx <= '1'; s_tsy <= '0';
                    s_cwc <= "10"; s_chc <= "00";
                when others =>                                           -- 1080p: 8 x 8
                    s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11); s_nc <= to_unsigned(240, 8);
                    s_cwm1 <= "111"; s_chm1 <= "111"; s_wwm1 <= "111"; s_whm1 <= "111";
                    s_wsx3 <= '1'; s_wsy <= "11"; s_box4 <= '1'; s_tsx <= '1'; s_tsy <= '1';
                    s_cwc <= "10"; s_chc <= "10";
            end case;
            -- frames a second: at 30 / 25 / 24 a grain falls two cells a field
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_fstep <= "0100"; s_fast <= '0';   -- 60 fields
                when 1 | 5 | 8 | 12          => s_fstep <= "0101"; s_fast <= '0';   -- 50
                when 11                      => s_fstep <= "1010"; s_fast <= '1';   -- 25
                when 3 | 9                   => s_fstep <= "1010"; s_fast <= '1';   -- 24
                when others                  => s_fstep <= "1000"; s_fast <= '1';   -- 30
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

            -- virtual coordinates (1080-line units) for the Osc source, one clock ahead of g_avid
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
    p_rg : process(clk)
    begin
        if rising_edge(clk) then
            if s_gwe = '1' then
                r_g(to_integer(s_gwa2)) <= s_gwd;
            end if;
            s_gq <= r_g(to_integer(s_gra));
        end if;
    end process;

    p_rw : process(clk)
    begin
        if rising_edge(clk) then
            if s_wwe = '1' then
                r_w(to_integer(s_wwa)) <= "000000" & s_wwd;
            end if;
            s_wq <= r_w(to_integer(s_wra));
        end if;
    end process;

    p_ra : process(clk)
    begin
        if rising_edge(clk) then
            if s_awe = '1' then
                r_a(to_integer(s_awa)) <= "0000000000" & s_awd;
            end if;
            s_aq <= r_a(to_integer(s_wra));
        end if;
    end process;

    p_rcy : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_cy(to_integer(s_cwa)) <= s_cwd;
            end if;
            s_cyq <= r_cy(to_integer(s_cra));
        end if;
    end process;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            s_arq <= to_unsigned(C_AROM(to_integer(s_ara)), 4);
            s_prq <= to_unsigned(C_PROM(to_integer(s_pra)), 30);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Engine: lines and cells, cell means and solid bits, the ticks, the rule
    ---------------------------------------------------------------------------
    p_eng : process(clk)
        variable v_ls, v_le : std_logic;
        variable v_ya, v_s : unsigned(10 downto 0);
        variable v_m  : unsigned(8 downto 0);
        variable v_tk, v_sc, v_step, v_last : std_logic;
        variable v_tx, v_nc1 : unsigned(8 downto 0);
        variable v_n  : unsigned(23 downto 0);
        variable v_w  : std_logic_vector(9 downto 0);
        variable v_g, v_o1, v_o2, v_c2, v_p1, v_p2, v_st, v_fin : std_logic_vector(1 downto 0);
        variable v_s0, v_s1, v_s2, v_e2, v_open, v_o1z, v_c2z, v_gz : std_logic;
        variable v_has, v_okr, v_okl, v_side, v_mr, v_ml, v_md : std_logic;
    begin
        if rising_edge(clk) then
            v_ls  := g_avid and not s_av(1);           -- the clock before the line's first pixel is in s5
            v_le  := s_av(2) and not s_av(1);          -- the clock after its last
            v_nc1 := resize(s_nc, 9) + 1;

            -- the line to come: its place in the cell row
            if s_ln = s_chm1 then s_lastl <= '1'; else s_lastl <= '0'; end if;
            if s_ln = 0 then s_l0 <= '1'; else s_l0 <= '0'; end if;
            if s_ln <= s_whm1 then s_inh <= '1'; else s_inh <= '0'; end if;
            s_wtl <= f_wt(s_chc, s_ln);
            if v_ls = '1' then
                s_px    <= (others => '0');
                s_c     <= (others => '0');
                s_cscan <= s_lastl;
                s_cl0   <= s_l0;
                s_cinh  <= s_inh;
                s_cwy   <= s_wtl(2 downto 0);
                s_cvs   <= s_wtl(3);
            end if;
            if v_le = '1' then
                if s_cscan = '1' then
                    s_ln <= (others => '0');
                    if s_row /= 255 then
                        s_row <= s_row + 1;
                    end if;
                else
                    s_ln <= s_ln + 1;
                end if;
            end if;
            if s_prime = '1' then
                s_ln  <= (others => '0');
                s_row <= (others => '0');
            end if;

            -- c0: the sum along the line over the cell's window
            s_ys <= '0' & s_ys(0 to 4);
            for i in 1 to 5 loop
                s_gc(i) <= s_gc(i - 1);
            end loop;
            if s_av(1) = '1' then
                if s_px = 0 then
                    v_ya := resize(s5_y, 11);
                else
                    v_ya := s_yacc + resize(s5_y, 11);
                end if;
                if s_px <= s_wwm1 then
                    s_yacc <= v_ya;
                end if;
                if s_px = s_wwm1 and s_c < s_nc then
                    s_ys(0) <= '1';
                    s_gc(0) <= s_c;
                    if s_wsx3 = '1' then
                        s_hy <= v_ya(10 downto 3);
                    else
                        s_hy <= v_ya(9 downto 2);
                    end if;
                end if;
                if s_px = s_cwm1 then
                    s_px <= (others => '0');
                    s_c  <= s_c + 1;
                else
                    s_px <= s_px + 1;
                end if;
            end if;

            -- c1 .. c3: the column sum over the window's lines (memory out c1, re-registered c2, added c3)
            s_hy1 <= s_hy; s_hy2 <= s_hy1;
            if s_cl0 = '1' then
                v_s := (others => '0');
            else
                v_s := unsigned(s_cq2(10 downto 0));
            end if;
            if s_cinh = '1' then
                v_s := v_s + resize(s_hy2, 11);
            end if;
            s_cyn <= v_s;
            s_cso <= s_cq2(15 downto 13);

            -- c4: the cell's mean against the level: solid, and the three counts for the level
            case s_wsy is
                when "01"   => v_m := '0' & s_cyn(8 downto 1);
                when "10"   => v_m := '0' & s_cyn(9 downto 2);
                when others => v_m := '0' & s_cyn(10 downto 3);
            end case;
            s_sol <= s_dark; s_cn0 <= s_dark; s_cn1 <= s_dark; s_cn8 <= s_dark;
            if v_m >= s_th0 then s_sol <= not s_dark; end if;
            if v_m >= s_tk0 then s_cn0 <= not s_dark; end if;
            if v_m >= s_tk1 then s_cn1 <= not s_dark; end if;
            if v_m >= s_tk8 then s_cn8 <= not s_dark; end if;
            s_cyn4 <= s_cyn;
            s_cso4 <= s_cso;

            -- c5: back into the memory; on the row's last line the solid bits move up one row. In vertical
            -- blanking the ticks write it: the floor moves in (after the field) or the bits are cleared (before)
            s_cwe <= '0';
            if s_ys(4) = '1' then
                s_cwe <= '1';
                s_cwa <= s_gc(4);
                if s_cscan = '1' then
                    s_cwd <= s_sol & s_cso4(2 downto 1) & "00" & std_logic_vector(s_cyn4);
                    if s_cn0 = '1' then s_cnt0 <= s_cnt0 + 1; end if;
                    if s_cn1 = '1' then s_cnt1 <= s_cnt1 + 1; end if;
                    if s_cn8 = '1' then s_cnt8 <= s_cnt8 + 1; end if;
                    s_tot <= s_tot + resize(s_share, 23);
                else
                    s_cwd <= s_cso4 & "00" & std_logic_vector(s_cyn4);
                end if;
            elsif s_tk(2) = '1' and s_vb = '1' and s_fcw = '1' then
                s_cwe <= '1';
                s_cwa <= s_tx(7 downto 0);
                if s_vpre = '1' then
                    s_cwd <= (others => '0');
                else
                    s_cwd <= s_closed & s_cq2(15 downto 14) & "0000000000000";
                end if;
            end if;
            if s_svclr = '1' then
                s_cnt0 <= (others => '0');
                s_cnt1 <= (others => '0');
                s_cnt8 <= (others => '0');
                s_tot  <= (others => '0');
            end if;

            -------------------------------------------------------------------
            -- Ticks. In the picture: one a cell, issued as the cell before it
            -- starts (the first at the end of the line before), then on a
            -- scan line one more at the line's end. In vertical blanking:
            -- whole scans, a tick every 4 clocks.
            -------------------------------------------------------------------
            v_tk := '0'; v_sc := '0'; v_step := '0'; v_last := '0';
            v_tx := (others => '0');
            if s_t0c /= 0 then
                s_t0c <= s_t0c - 1;
                if s_t0c = 1 then
                    v_tk := '1';                       -- column 0 of the line to come
                    v_sc := s_lastl;
                end if;
            end if;
            if v_le = '1' and s_ready = '1' then
                s_t0c <= "100";
                if s_cscan = '1' then
                    v_tk := '1'; v_sc := '1'; v_step := '1'; v_last := '1';
                    v_tx := v_nc1;
                end if;
            end if;
            if s_av(1) = '1' and s_px = 0 and s_c < s_nc and s_ready = '1' then
                v_tk := '1'; v_sc := s_cscan; v_step := s_cscan;
                v_tx := resize(s_c, 9) + 1;
            end if;
            if s_prime = '1' then
                v_tk := '1';
            end if;
            s_vend <= '0';
            if s_vgo = '1' then
                s_vrun <= '1';
                s_vxc  <= (others => '0');
                s_vph  <= "00";
            end if;
            if s_vrun = '1' then
                s_vph <= s_vph + 1;
                if s_vph = 0 then
                    v_tk := '1'; v_sc := '1';
                    v_tx := s_vxc;
                    if s_vxc /= 0 then
                        v_step := '1';
                    end if;
                    s_vxc <= s_vxc + 1;
                    if s_vxc = v_nc1 then
                        v_last := '1';
                        s_vrun <= '0';
                        s_vw   <= "1111";
                    end if;
                end if;
            end if;
            if s_vw /= 0 then
                s_vw <= s_vw - 1;
                if s_vw = 1 then
                    s_vend <= '1';
                end if;
            end if;

            -- n: the tick's column, the memories' addresses, the random number, the scan's rows
            s_tk <= s_tk(2 downto 0) & v_tk;
            if v_tk = '1' then
                s_tx  <= v_tx;
                s_tsc <= v_sc;
                s_wra <= v_tx(7 downto 0);
                s_cra <= v_tx(7 downto 0);
            elsif s_av(1) = '1' and s_px = s_wwm1 then
                s_cra <= s_c;
            end if;
            if v_step = '1' then
                v_n  := s_lf(30 downto 7) xor s_lf(27 downto 4);
                s_lf <= s_lf(6 downto 0) & v_n;
                s_rv <= v_n;
            end if;
            if v_last = '1' then
                s_rr  <= s_rr + 1;
                s_rdr <= s_rdr + 1;
                s_rdb <= s_rdb + resize(s_nc, 15);
                if s_rr = -1 then
                    s_wrb <= (others => '0');
                else
                    s_wrb <= s_wrb + resize(s_nc, 15);
                end if;
            end if;
            if s_scinit = '1' then
                s_rr  <= to_signed(-5, 9);
                s_rdr <= (others => '0');
                s_rdb <= (others => '0');
            end if;
            -- the scan's kind
            if s_rr = -1 then s_injr <= '1'; else s_injr <= '0'; end if;
            if s_rr < -1 or s_live = '0' then s_clrr <= '1'; else s_clrr <= '0'; end if;
            s_gwen <= not s_rr(8);
            if s_rr = -5 then s_first <= '1'; else s_first <= '0'; end if;
            if s_rdr >= s_nrows then s_gz <= '1'; else s_gz <= '0'; end if;

            -- n + 1: what this tick does; the random number against the chances
            if s_tx /= 0 then s_fdec <= '1'; else s_fdec <= '0'; end if;
            if s_tx /= 0 and s_tx <= resize(s_nc, 9) then s_fgw <= '1'; else s_fgw <= '0'; end if;
            if s_tx >= 2 then s_faw <= '1'; else s_faw <= '0'; end if;
            if s_tx >= resize(s_nc, 9) then s_fzc <= '1'; else s_fzc <= '0'; end if;
            if s_tx < resize(s_nc, 9) then s_fcw <= '1'; else s_fcw <= '0'; end if;
            s_xm1 <= s_tx(7 downto 0) - 1;
            s_xm2 <= s_tx(7 downto 0) - 2;
            s_gwa <= s_wrb + resize(s_tx, 15) - 1;
            s_gra <= s_rdb + resize(s_tx, 15);
            if s_rv(13 downto 0) < resize(s_mt, 14) then s_melt <= '1'; else s_melt <= '0'; end if;
            if s_rv(13 downto 4) < resize(s_dz, 10) then s_cdz <= '1'; else s_cdz <= '0'; end if;
            if s_rv(23 downto 16) < s_spch then s_csp <= '1'; else s_csp <= '0'; end if;
            if s_tx >= s_xlo and s_tx <= s_xhi then s_cin <= '1'; else s_cin <= '0'; end if;

            -- n + 2: the memories' words in fabric
            s_inj <= s_cdz or (s_cin and s_csp);
            if s_first = '1' then
                s_wq2 <= (others => '0');
            else
                s_wq2 <= s_wq(9 downto 0);
            end if;
            s_aq2 <= s_aq(5 downto 0);
            s_cq2 <= s_cyq;
            if s_gz = '1' then
                s_gq2 <= "00";
            else
                s_gq2 <= s_gq;
            end if;

            -- n + 3: the window moves on one column. The new column: its grain after melting, what the rule
            -- needs to know of it as the cell itself and as a neighbour
            if s_tk(2) = '1' then
                s_lw    <= s_mw(9 downto 4);
                s_lc2   <= s_mc2;
                s_lfree <= s_mfree;
                s_mw    <= s_rw;   s_mg2 <= s_rg2; s_mg <= s_rg; s_mc2 <= s_rc2; s_mp1 <= s_rp1; s_mp2 <= s_rp2;
                s_mfree <= s_rfree; s_mdn <= s_rdn; s_mtwo <= s_rtwo; s_mfirm <= s_rfirm;

                v_w  := s_wq2;
                v_s0 := s_cq2(13); v_s1 := s_cq2(14); v_s2 := s_cq2(15);
                v_o1 := v_w(3 downto 2);
                v_o2 := v_w(5 downto 4);
                if s_injr = '1' then
                    if s_inj = '1' then v_g := s_col; else v_g := "00"; end if;
                elsif v_s0 = '1' or s_melt = '1' then
                    v_g := "00";
                else
                    v_g := v_w(1 downto 0);
                end if;
                v_c2 := s_aq2(3 downto 2);
                v_p1 := s_aq2(5 downto 4);
                v_p2 := s_aq2(1 downto 0);
                if s_clrr = '1' or s_fzc = '1' then
                    v_g := "00"; v_c2 := "00"; v_p1 := "00"; v_p2 := "00";
                end if;
                if s_fzc = '1' then
                    v_w := (others => '0');
                end if;
                if v_o1 = "00" then v_o1z := '1'; else v_o1z := '0'; end if;
                if v_c2 = "00" then v_c2z := '1'; else v_c2z := '0'; end if;
                if v_g = "00" then v_gz := '1'; else v_gz := '0'; end if;
                v_e2 := '0';
                if v_s2 = '0' and v_o2 = "00" then v_e2 := '1'; end if;
                v_open := v_o1z or (s_fast and v_e2);
                s_rw    <= v_w;
                s_rg    <= v_g;
                s_rc2   <= v_c2;
                s_rp1   <= v_p1;
                s_rp2   <= v_p2;
                s_rfree <= not s_fzc and not v_s1 and v_c2z and not v_s0 and v_gz and v_open;
                s_rdn   <= not v_s1 and v_c2z and v_open;
                s_rtwo  <= s_fast and v_o1z and v_e2;
                s_rfirm <= v_s1 or (not v_o1z and not v_e2);
            end if;

            -- n + 4: the grid's word for the new column; the rule for the middle column
            s_gwe <= '0'; s_awe <= '0'; s_wwe <= '0';
            if s_tk(3) = '1' then
                s_rg2 <= s_gq2;
                if s_tsc = '1' and s_fdec = '1' then
                    v_has := '0';
                    if s_mg /= "00" then v_has := '1'; end if;
                    v_okr := s_rfree;
                    v_okl := '0';
                    if s_lfree = '1' and s_p = "00" then v_okl := '1'; end if;
                    v_md   := v_has and s_mdn;
                    v_side := v_has and not s_mdn and s_slide and not s_injr and s_mfirm;
                    v_mr   := v_side and v_okr and (s_rv(15) or not v_okl);
                    v_ml   := v_side and v_okl and not v_mr;
                    v_st   := "00";
                    if v_has = '1' and v_md = '0' and v_mr = '0' and v_ml = '0' then
                        v_st := s_mg;
                    end if;
                    if s_mp1 /= "00" then
                        v_fin := s_mp1;
                    elsif s_mp2 /= "00" then
                        v_fin := s_mp2;
                    else
                        v_fin := v_st;
                    end if;
                    -- the decided row into the grid
                    s_gwe  <= s_fgw and s_gwen;
                    s_gwa2 <= s_gwa;
                    s_gwd  <= v_fin;
                    -- the column before: what arrives in it a row below, two rows below, what was claimed
                    s_awe  <= s_faw;
                    s_awa  <= s_xm2;
                    if v_ml = '1' then
                        s_awd <= s_mg & s_n2 & s_lc2;
                    else
                        s_awd <= s_p & s_n2 & s_lc2;
                    end if;
                    -- the line word moves down a row
                    s_wwe  <= s_fgw;
                    s_wwa  <= s_xm1;
                    s_wwd  <= s_mg2 & s_mw(9 downto 2);
                    if v_md = '1' and s_mtwo = '0' then
                        s_p <= s_mg;
                    else
                        s_p <= s_q;
                    end if;
                    if v_mr = '1' then
                        s_q <= s_mg;
                    else
                        s_q <= "00";
                    end if;
                    if v_md = '1' and s_mtwo = '1' then
                        s_n2 <= s_mg;
                    else
                        s_n2 <= "00";
                    end if;
                elsif s_fdec = '0' then
                    s_p <= "00"; s_q <= "00"; s_n2 <= "00";
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Screen
    ---------------------------------------------------------------------------
    p_disp : process(clk)
        variable v_first : std_logic;
        variable v_h1, v_h2, v_h3 : unsigned(7 downto 0);
        variable v_sum : unsigned(9 downto 0);
        variable v_y9 : unsigned(8 downto 0);
        variable v_c0, v_c1, v_c2 : unsigned(1 downto 0);
        variable v_e : signed(11 downto 0);
        variable v_o, v_oh, v_ov, v_od, v_col, v_tex : std_logic_vector(1 downto 0);
        variable v_fo, v_foh, v_fov, v_fod : std_logic;
        variable v_n0, v_n1 : std_logic;
        variable v_sd : unsigned(15 downto 0);
        variable v_uy, v_uu, v_uv : unsigned(9 downto 0);
        variable v_r : signed(11 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_f : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- t6: luma boxed along the line (4 pixels, 2 at SD), the line's first pixel repeated to the left
            v_first := s_av(1) and not s_av(2);
            if v_first = '1' then
                v_h1 := s5_y; v_h2 := s5_y; v_h3 := s5_y;
            else
                v_h1 := s_b1; v_h2 := s_b2; v_h3 := s_b3;
            end if;
            if s_box4 = '1' then
                v_sum := (resize(s5_y, 10) + resize(v_h1, 10)) + (resize(v_h2, 10) + resize(v_h3, 10)) + 2;
                s6_yb <= v_sum(9 downto 2);
            else
                v_sum := resize(s5_y, 10) + resize(v_h1, 10) + 1;
                s6_yb <= v_sum(8 downto 1);
            end if;
            if s_av(1) = '1' then
                s_b1 <= s5_y; s_b2 <= v_h1; s_b3 <= v_h2;
            end if;
            s6_u <= s5_u; s6_v <= s5_v;
            -- the pixel's weight along the line (a part cell at the line's end shows the last whole one)
            if s_c >= s_nc then
                s_w6 <= "0000";
            else
                s_w6 <= f_wt(s_cwc, s_px);
            end if;
            s_w7 <= s_w6; s_w8 <= s_w7; s_w9 <= s_w8;

            -- t7: ground or one of three tones; the picture's chroma about the card's
            v_y9 := '0' & s6_yb;
            v_c0 := "0" & s_dark; v_c1 := "0" & s_dark; v_c2 := "0" & s_dark;
            if v_y9 >= s_th0 then v_c0 := "0" & not s_dark; end if;
            if v_y9 >= s_th1 then v_c1 := "0" & not s_dark; end if;
            if v_y9 >= s_th2 then v_c2 := "0" & not s_dark; end if;
            s7_cls <= v_c0 + v_c1 + v_c2;
            s7_yq  <= s6_yb(7 downto 2);
            v_e   := shift_left(resize(signed('0' & s6_u), 12) - 128, 1);
            s7_us <= signed(resize(s_cu, 12)) + v_e;
            v_e   := shift_left(resize(signed('0' & s6_v), 12) - 128, 1);
            s7_vs <= signed(resize(s_cv2, 12)) + v_e;

            -- t8: the picture under the sand
            case to_integer(s7_cls) is
                when 0 =>
                    v_uy := s_gy + resize(s7_yq, 10);
                    v_uu := s_gu;
                    v_uv := s_gv;
                when 1 =>
                    v_uy := s_c1y; v_uu := f_clamp10(s7_us); v_uv := f_clamp10(s7_vs);
                when 2 =>
                    v_uy := s_c2y; v_uu := f_clamp10(s7_us); v_uv := f_clamp10(s7_vs);
                when others =>
                    v_uy := s_c3y; v_uu := f_clamp10(s7_us); v_uv := f_clamp10(s7_vs);
            end case;
            s_ud(8) <= std_logic_vector(v_uy) & std_logic_vector(v_uu) & std_logic_vector(v_uv);
            for i in 9 to 16 loop
                s_ud(i) <= s_ud(i - 1);
            end loop;

            -- grain texture for the pixel in s10: a 16-bit LFSR, two steps a texture cell, seeded per texture row
            v_n0  := s_tl(15) xor s_tl(13) xor s_tl(12) xor s_tl(10);
            v_n1  := s_tl(14) xor s_tl(12) xor s_tl(11) xor s_tl(9);
            v_tex := v_n0 & v_n1;
            if s_av(5) = '1' and s_av(6) = '0' then
                s_tl  <= s_tseed(15 downto 1) & '1';
                s_tph <= '0';
            elsif s_av(6) = '1' then
                if s_tsx = '0' or s_tph = '1' then
                    s_tl <= s_tl(13 downto 0) & v_n0 & v_n1;
                end if;
                s_tph <= not s_tph;
            end if;
            if s_av(7) = '1' and s_av(6) = '0' then
                if s_tsy = '0' or s_tlp = '1' then
                    v_sd    := shift_left(s_tseed, 2) + s_tseed;
                    s_tseed <= v_sd + to_unsigned(27459, 16);
                end if;
                s_tlp <= not s_tlp;
            end if;
            if s_prime = '1' then
                s_tseed <= x"5A31";
                s_tlp   <= '0';
            end if;

            -- t10: the cell's column of the window and the neighbour's
            s10_own <= s_mw(9 downto 4);
            if s_w9(3) = '1' then
                s10_side <= s_rw(9 downto 4);
            else
                s10_side <= s_lw;
            end if;
            s10_wx <= s_w9(2 downto 0);

            -- t11: the four cells around the pixel -> the edge table's address, the colour table's address
            v_o  := s10_own(3 downto 2);
            v_oh := s10_side(3 downto 2);
            if s_cvs = '1' then
                v_ov := s10_own(5 downto 4);
                v_od := s10_side(5 downto 4);
            else
                v_ov := s10_own(1 downto 0);
                v_od := s10_side(1 downto 0);
            end if;
            v_fo := '0'; v_foh := '0'; v_fov := '0'; v_fod := '0';
            if v_o /= "00" then v_fo := '1'; end if;
            if v_oh /= "00" then v_foh := '1'; end if;
            if v_ov /= "00" then v_fov := '1'; end if;
            if v_od /= "00" then v_fod := '1'; end if;
            if v_fo = '1' then
                v_col := v_o;
            elsif v_foh = '1' then
                v_col := v_oh;
            elsif v_fov = '1' then
                v_col := v_ov;
            else
                v_col := v_od;
            end if;
            s_ara <= unsigned(s10_wx & s_cwy & v_fo & v_foh & v_fov & v_fod);
            if s_pld = '1' then
                s_pra <= unsigned(std_logic_vector'('1' & s_pal & std_logic_vector(s_pli) & "00"));
            else
                s_pra <= unsigned(std_logic_vector'('0' & s_pal & v_col & v_tex));
            end if;

            -- t13: cover in sixteenths (0 .. 16), the sand's colour
            if s_ready = '1' then
                s13_a <= resize(s_arq, 5) + resize(s_arq(3 downto 3), 5);
            else
                s13_a <= (others => '0');
            end if;
            s13_sy <= s_prq(29 downto 20);
            s13_su <= s_prq(19 downto 10);
            s13_sv <= s_prq(9 downto 0);

            -- t14 .. t17: picture + (sand - picture) x cover
            s14_dy <= signed('0' & s13_sy) - signed('0' & unsigned(s_ud(13)(29 downto 20)));
            s14_du <= signed('0' & s13_su) - signed('0' & unsigned(s_ud(13)(19 downto 10)));
            s14_dv <= signed('0' & s13_sv) - signed('0' & unsigned(s_ud(13)(9 downto 0)));
            s14_a  <= s13_a;
            s15_yl <= f_mul(s14_dy, s14_a(2 downto 0));
            s15_yh <= f_mul(s14_dy, s14_a(4 downto 3));
            s15_ul <= f_mul(s14_du, s14_a(2 downto 0));
            s15_uh <= f_mul(s14_du, s14_a(4 downto 3));
            s15_vl <= f_mul(s14_dv, s14_a(2 downto 0));
            s15_vh <= f_mul(s14_dv, s14_a(4 downto 3));
            s16_py <= resize(s15_yl, 16) + shift_left(resize(s15_yh, 16), 3);
            s16_pu <= resize(s15_ul, 16) + shift_left(resize(s15_uh, 16), 3);
            s16_pv <= resize(s15_vl, 16) + shift_left(resize(s15_vh, 16), 3);
            v_r   := signed(resize(unsigned(s_ud(16)(29 downto 20)), 12)) + resize(shift_right(s16_py, 4), 12);
            s17_y <= unsigned(v_r(9 downto 0));
            v_r   := signed(resize(unsigned(s_ud(16)(19 downto 10)), 12)) + resize(shift_right(s16_pu, 4), 12);
            s17_u <= unsigned(v_r(9 downto 0));
            v_r   := signed(resize(unsigned(s_ud(16)(9 downto 0)), 12)) + resize(shift_right(s16_pv, 4), 12);
            s17_v <= unsigned(v_r(9 downto 0));

            -- t19: [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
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

            -- t20: gate (U and V exchanged for the hardware)
            if s_av(15) = '1' then
                s_out.y <= std_logic_vector(s19_y);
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

    ---------------------------------------------------------------------------
    -- Sequencer: once a field, in vertical blanking. The rule for the last
    -- three rows, the level, the next field's numbers, the line memory's
    -- first two words, then the tick for the first line's first column.
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_err : signed(24 downto 0);
        variable v_e9  : signed(8 downto 0);
        variable v_mag : signed(5 downto 0);
        variable v_l   : signed(9 downto 0);
        variable v_k7  : unsigned(12 downto 0);
        variable v_b   : unsigned(8 downto 0);
        variable v_mt  : unsigned(8 downto 0);
        variable v_ta  : unsigned(8 downto 0);
        variable v_p   : signed(18 downto 0);
        variable v_v   : signed(10 downto 0);
        variable v_q   : unsigned(15 downto 0);
        variable v_x   : signed(9 downto 0);
        variable v_lk  : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            s_vgo <= '0'; s_scinit <= '0'; s_prime <= '0'; s_svclr <= '0';
            v_err := signed(resize(s_sa & "0000000", 25)) - signed(resize(s_tot, 25));
            v_e9  := v_err(23 downto 15);

            if s_fld = '1' then
                if s_ready = '1' then
                    s_rf <= s_row;
                else
                    s_rf <= (others => '0');
                end if;
                s_st <= to_unsigned(1, 5);
            else
                case to_integer(s_st) is
                    when 1 =>
                        s_scn <= "00";
                        if s_rf = 0 then
                            s_st <= to_unsigned(5, 5);
                        else
                            s_vb   <= '1';
                            s_vpre <= '0';
                            s_st   <= to_unsigned(2, 5);
                        end if;
                    when 2 =>
                        s_vgo <= '1';
                        s_st  <= to_unsigned(3, 5);
                    when 3 =>
                        if s_vend = '1' then
                            if s_scn = 2 then
                                s_st <= to_unsigned(5, 5);
                            else
                                s_scn <= s_scn + 1;
                                s_st  <= to_unsigned(2, 5);
                            end if;
                        end if;
                    when 5 =>
                        s_vb <= '0';
                        s_sa <= s_cnt0;
                        s_st <= to_unsigned(7, 5);
                    -- the level: cells past it, x 128, less the share wanted, / 32768
                    when 7 =>
                        s_e0 <= v_e9;
                        s_sa <= s_cnt8;
                        s_st <= to_unsigned(8, 5);
                    when 8 =>
                        s_e8 <= v_e9;
                        s_sa <= s_cnt1;
                        s_st <= to_unsigned(9, 5);
                    when 9 =>
                        s_e1 <= v_e9;
                        s_st <= to_unsigned(10, 5);
                    when 10 =>
                        -- too many: away by 1 .. 16; too few even 8 further back: 8 back; too few 1 back: 1 back
                        v_mag := (others => '0');
                        if s_live = '1' and s_rf /= 0 then
                            if s_e0 >= 1 then
                                if s_e0(8 downto 2) >= 15 then
                                    v_mag := to_signed(16, 6);
                                else
                                    v_mag := signed(resize(unsigned(s_e0(5 downto 2)), 6)) + 1;
                                end if;
                                if s_dark = '1' then
                                    v_mag := -v_mag;
                                end if;
                            elsif s_e8 <= -2 then
                                if s_dark = '1' then v_mag := to_signed(8, 6); else v_mag := to_signed(-8, 6); end if;
                            elsif s_e1 <= -2 then
                                if s_dark = '1' then v_mag := to_signed(1, 6); else v_mag := to_signed(-1, 6); end if;
                            end if;
                        end if;
                        s_stp <= v_mag;
                        s_st  <= to_unsigned(11, 5);
                    when 11 =>
                        v_l := signed(resize(s_lv, 10)) + resize(s_stp, 10);
                        if v_l < 0 then
                            s_lv <= (others => '0');
                        elsif v_l > 255 then
                            s_lv <= (others => '1');
                        else
                            s_lv <= unsigned(v_l(7 downto 0));
                        end if;
                        s_svclr <= '1';
                        s_st    <= to_unsigned(12, 5);
                    when 12 =>
                        -- knobs hold inside +-3 counts (they follow freely for the first 15 fields); Spout glides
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
                        if s_nf /= 0 then s_live <= '1'; end if;
                        if s_cv = '0' then
                            s_g12 <= unsigned(registers_in(7)) & "000";
                        else
                            s_g12 <= f_glide(unsigned(registers_in(7)), s_g12);
                        end if;
                        s_cv  <= '1';
                        s_sw  <= registers_in(6)(4 downto 0);
                        s_fcq <= s_fcq + resize(s_fstep, 12);
                        -- the sand's colour changes every 1.5 s
                        v_ta := s_tacc + resize(s_fstep, 9);
                        if v_ta >= 360 then
                            s_tacc <= v_ta - 360;
                            case s_col is
                                when "01"   => s_col <= "10";
                                when "10"   => s_col <= "11";
                                when others => s_col <= "01";
                            end case;
                        else
                            s_tacc <= v_ta;
                        end if;
                        s_nrows <= s_rf;
                        s_st    <= to_unsigned(13, 5);
                    when 13 =>
                        -- Camera -> margin (never under 6: camera noise in flat areas); Level -> share of 128; Melt -> chance of 16384; Drizzle of 1024;
                        -- the spout's chance of 256
                        s_m   <= resize(not s_h6(9 downto 2), 9) + 6;
                        v_k7  := resize(s_h3 & "000", 13) - resize(s_h3, 13);
                        s_share <= to_unsigned(118, 7) - v_k7(12 downto 6);
                        v_b   := resize(to_unsigned(16, 5) - resize(s_h4(6 downto 4), 5), 5) & "0000";
                        case to_integer(s_h4(9 downto 7)) is
                            when 0      => v_mt := v_b;
                            when 1      => v_mt := '0' & v_b(8 downto 1);
                            when 2      => v_mt := "00" & v_b(8 downto 2);
                            when 3      => v_mt := "000" & v_b(8 downto 3);
                            when 4      => v_mt := "0000" & v_b(8 downto 4);
                            when 5      => v_mt := "00000" & v_b(8 downto 5);
                            when 6      => v_mt := "000000" & v_b(8 downto 6);
                            when others =>
                                if s_h4(6) = '1' then
                                    v_mt := to_unsigned(0, 9);
                                elsif s_h4(5 downto 4) = "00" then
                                    v_mt := to_unsigned(2, 9);
                                else
                                    v_mt := to_unsigned(1, 9);
                                end if;
                        end case;
                        if s_fast = '1' then
                            s_mt   <= v_mt & '0';
                            s_dz   <= s_h2(9 downto 2) & '0';
                            s_spch <= to_unsigned(191, 8);
                        else
                            s_mt   <= '0' & v_mt;
                            s_dz   <= '0' & s_h2(9 downto 2);
                            s_spch <= to_unsigned(128, 8) + resize(s_h1(9 downto 4), 8);
                        end if;
                        s_pal <= std_logic_vector(s_h5(9 downto 7));
                        s_ma  <= s_g12(12 downto 3);
                        s_st  <= to_unsigned(14, 5);
                    when 14 =>
                        if s_dark = '1' then
                            s_t <= signed(resize(s_lv, 11)) - signed(resize(s_m, 11));
                        else
                            s_t <= signed(resize(s_lv, 11)) + signed(resize(s_m, 11));
                        end if;
                        s_ml <= f_mul(signed('0' & s_ma), s_nc(3 downto 0));
                        s_mh <= f_mul(signed('0' & s_ma), s_nc(7 downto 4));
                        s_st <= to_unsigned(15, 5);
                    when 15 =>
                        v_p  := resize(s_ml, 19) + shift_left(resize(s_mh, 19), 4);
                        s_xs <= unsigned(v_p(17 downto 10));
                        if s_dark = '1' then
                            v_v := s_t;
                        else
                            v_v := to_signed(255, 11) - s_t;
                        end if;
                        if v_v > 0 then
                            s_qv <= unsigned(v_v(8 downto 0));
                        else
                            s_qv <= (others => '0');
                        end if;
                        s_ma <= s_h1;
                        s_st <= to_unsigned(16, 5);
                    when 16 =>
                        s_qa <= resize(s_qv & "000000", 16) + resize(s_qv & "0000", 16);
                        s_qb <= resize(s_qv & "00", 16) + resize(s_qv, 16);
                        s_ml <= f_mul(signed('0' & s_ma), s_nc(3 downto 0));
                        s_mh <= f_mul(signed('0' & s_ma), s_nc(7 downto 4));
                        s_st <= to_unsigned(17, 5);
                    when 17 =>
                        v_q  := s_qa + s_qb;
                        s_qq <= v_q(15 downto 8);
                        v_p  := resize(s_ml, 19) + shift_left(resize(s_mh, 19), 4);
                        s_hw <= unsigned(v_p(17 downto 13));
                        s_st <= to_unsigned(18, 5);
                    when 18 =>
                        if s_dark = '1' then
                            s_t1 <= s_t - signed(resize(s_qq, 11));
                            s_t2 <= s_t - signed(resize(s_qq & '0', 11));
                        else
                            s_t1 <= s_t + signed(resize(s_qq, 11));
                            s_t2 <= s_t + signed(resize(s_qq & '0', 11));
                        end if;
                        v_x := signed(resize(s_xs, 10)) - signed(resize(s_hw, 10));
                        if v_x < 0 then
                            s_xlo <= (others => '0');
                        else
                            s_xlo <= unsigned(v_x(8 downto 0));
                        end if;
                        s_xhi <= resize(s_xs, 9) + resize(s_hw, 9);
                        s_st  <= to_unsigned(19, 5);
                    when 19 =>
                        s_th0 <= f_th(s_t, s_dark);
                        s_th1 <= f_th(s_t1, s_dark);
                        s_th2 <= f_th(s_t2, s_dark);
                        v_lk  := signed(resize(s_lv, 11));
                        if s_dark = '1' then
                            s_tk0 <= f_th(v_lk, '1');
                            s_tk1 <= f_th(v_lk + 1, '1');
                            s_tk8 <= f_th(v_lk + 8, '1');
                        else
                            s_tk0 <= f_th(v_lk, '0');
                            s_tk1 <= f_th(v_lk - 1, '0');
                            s_tk8 <= f_th(v_lk - 8, '0');
                        end if;
                        s_pld <= '1';
                        s_pli <= "00";
                        s_wt  <= "101";
                        s_st  <= to_unsigned(20, 5);
                    when 20 =>
                        -- the ground and the card from the colour table
                        if s_wt /= 0 then
                            s_wt <= s_wt - 1;
                        else
                            case to_integer(s_pli) is
                                when 0 =>
                                    s_gy <= s_prq(29 downto 20); s_gu <= s_prq(19 downto 10); s_gv <= s_prq(9 downto 0);
                                when 1 =>
                                    s_c1y <= s_prq(29 downto 20); s_c2y <= s_prq(19 downto 10); s_c3y <= s_prq(9 downto 0);
                                when others =>
                                    s_cu <= s_prq(19 downto 10); s_cv2 <= s_prq(9 downto 0);
                            end case;
                            if s_pli = 2 then
                                s_pld <= '0';
                                s_st  <= to_unsigned(21, 5);
                            else
                                s_pli <= s_pli + 1;
                                s_wt  <= "101";
                            end if;
                        end if;
                    when 21 =>
                        -- the line memory for the next field's first rows: two scans that only load
                        s_scinit <= '1';
                        s_vb   <= '1';
                        s_vpre <= '1';
                        s_scn  <= "00";
                        s_st   <= to_unsigned(22, 5);
                    when 22 =>
                        s_vgo <= '1';
                        s_st  <= to_unsigned(23, 5);
                    when 23 =>
                        if s_vend = '1' then
                            if s_scn = 1 then
                                s_st <= to_unsigned(24, 5);
                            else
                                s_scn <= s_scn + 1;
                                s_st  <= to_unsigned(22, 5);
                            end if;
                        end if;
                    when 24 =>
                        s_vb    <= '0';
                        s_vpre  <= '0';
                        s_prime <= '1';
                        s_ready <= '1';
                        s_st    <= to_unsigned(0, 5);
                    when others =>
                        null;
                end case;
            end if;
        end if;
    end process;

end architecture sandfall;
