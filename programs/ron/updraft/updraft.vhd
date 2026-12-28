-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Updraft
-- Author:              czartroniks
--
-- Coloured smoke rises from everything bright in the live picture and sways as it climbs. It is seen through a curtain of long upright strands
-- that waver and fork: where the curtain folds, the smoke lights up.
--
-- The smoke is kept in cells of 32 x 32 units (a unit = a pixel of the 1080-line picture), 60 x 34 of them (45 x 34 on 4 : 3), three numbers each:
-- how much, and its colour (Cb, Cr). Once a field every cell takes in what its own piece of the picture gives off, and what the cell below it (and
-- a little of that one's neighbour, the sway) held, less what is lost on the way. The curtain is one number for every 32 x 16 units: a slope across
-- (so the folds stand upright), two layers of a fixed tile of noise that slide upwards at different speeds, and one long wave that leans them (the
-- sway); its whole part counts the folds. A pixel reads smoke, colour and curtain as smooth surfaces.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft coloured lights
--   p_rlv     two rings in block RAM carry picture, avid and syncs to the last stages (p_syn: from there on flip-flops)
--   p_row     where the line is in the rows of cells; the weights down for the line to come (p_rwf: the same for the curtain's half rows)
--   p_sum     cells coming in: running sums of 8 x 8 samples
--   p_sch, p_wnd   the unit. It works on one row at a time, 16 clocks a cell, in three kinds of turn:
--                    a row of the picture has come in -> its cells give off smoke, and the row's smoke moves on (three numbers one behind the other
--                                                        through one chain of stages: mix, lose, ease, write)
--                    a row of smoke goes out          -> smoke and its colour, with the palette's colour for that column, into r_sa / r_sb
--                    a half row of curtain goes out   -> the slope, the two layers of the tile x the slider, the sway's wave, into r_sc
--                  rows go out two ahead of the beam
--   p_vgo, p_ver, p_vfo, p_hor    the four surfaces: quadratic B-splines down and across; the curtain's number goes round (2048 = 16 folds)
--   p_pix     a pixel: the picture's light and colour x camera strength; the curtain's seam (table) x depth = the veil; smoke x veil; all of it
--             through one curve that never clips (table: 1 - e^-1.7x, and its slope for the colour). S9 Gel: the same sum on the negative, so the
--             smoke takes light away as ink does
--   p_cpu     a tiny processor for everything that happens once a field. Its program is in this file, in the lines that start
--             with "--|"; the table r_pm below them is made from those lines
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--   t4  s4_y, s4_oy        t5  s5_y; s_x = the pixel's number        t6  f_g0: a cell starts
--   C_P        l_y, z_v(0) the picture's light (black 64, white 940); the curtain
--   C_P + 4    q4_g, v4_v  camera strength, veil        C_P + 6  q6_y, s6_y  picture, smoke        C_P + 8  y8, c8  their sum
--   C_P + 11   y11         through the curve            C_P + 13 q8_u, q8_v  colour of the even / odd pixel
--   C_E        s_ey, s_eu, s_ev        C_E + 4 = data_out

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture updraft of program_top is

    constant C_P   : natural := 30;            -- the stage of l_y
    constant C_E   : natural := C_P + 14;      -- the picture's last stage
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

    -- a cell's place in a plane: 34 rows x 64 columns in 11 bits
    function f_la(r, c : unsigned(5 downto 0)) return unsigned is
    begin
        if r(5) = '1' then
            return c(5 downto 1) & "1111" & r(0) & c(0);
        end if;
        return r(4 downto 0) & c;
    end function;

    -- a sine, 64 steps a turn: -63 .. 63
    function f_sin(p : unsigned(5 downto 0)) return signed is
        type t_sn is array (0 to 31) of natural;
        constant c : t_sn := (0, 6, 12, 18, 24, 30, 35, 40, 45, 49, 52, 56, 58, 60, 62, 63, 63, 63, 62, 60, 58, 56, 52, 49, 45, 40, 35, 30, 24, 18, 12, 6);
        variable m : unsigned(5 downto 0);
    begin
        m := to_unsigned(c(to_integer(p(4 downto 0))), 6);
        return signed(p(5) & (std_logic_vector(m) xor (5 downto 0 => p(5))));
    end function;

    -- a plane's byte as a number: the smoke has no sign, its colours have
    function f_x9(b : std_logic_vector(7 downto 0); u : std_logic) return signed is
        variable v : std_logic_vector(8 downto 0);
    begin
        v := (b(7) and not u) & b;
        return signed(v);
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r8  is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_r16 is array (0 to 255)  of std_logic_vector(15 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm  is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_p0, r_p1, r_p2 : t_r8 := (others => (others => '0'));         -- the smoke: how much (32 = 1), its Cb, its Cr (signed)
    signal r_lv : t_r16 := (others => (others => '0'));                    -- the live picture: light, avid, syncs
    signal r_lc : t_r16 := (others => (others => '0'));                    -- its colour
    signal r_ca : t_r16 := (others => (others => '0'));                    -- a cell row's running sums
    signal r_sa, r_sb : t_r16 := (others => (others => '0'));              -- smoke and colour on their way out: four rows of cells
    signal r_sc : t_r16 := (others => (others => '0'));                    -- the curtain: four half rows

    -- the curtain's tile, 32 rows x 64 columns, the same at both pairs of edges: four sizes of smooth noise pushed sideways by a slow one, which is
    -- also added (the strands wander together)
    signal r_tl : t_r8 := (
        x"7D", x"97", x"93", x"7D", x"8F", x"9B", x"95", x"85", x"69", x"59", x"80", x"99", x"91", x"8F", x"86", x"7C", x"85", x"7A", x"77", x"9A", x"A0", x"B7", x"A7", x"A6", x"91", x"84", x"8E", x"8E", x"8E", x"BD", x"B9", x"B3",
        x"D4", x"C9", x"A8", x"8B", x"9C", x"B7", x"B9", x"B1", x"A8", x"8E", x"7F", x"73", x"73", x"6D", x"6A", x"59", x"57", x"40", x"5D", x"87", x"A6", x"9A", x"B8", x"AF", x"81", x"77", x"7D", x"8A", x"90", x"79", x"83", x"82",
        x"77", x"8E", x"94", x"7F", x"8F", x"9D", x"98", x"86", x"69", x"5A", x"7E", x"98", x"8D", x"8E", x"8A", x"7B", x"87", x"7D", x"7A", x"A0", x"A2", x"B8", x"A6", x"A4", x"90", x"83", x"8C", x"91", x"96", x"BC", x"B9", x"A3",
        x"C9", x"C6", x"A9", x"8A", x"94", x"AF", x"B3", x"B0", x"A7", x"8E", x"81", x"79", x"7A", x"73", x"6B", x"5A", x"5C", x"44", x"66", x"89", x"A5", x"9A", x"B6", x"B1", x"87", x"74", x"7F", x"92", x"91", x"75", x"80", x"84",
        x"6E", x"7E", x"94", x"81", x"8E", x"9C", x"98", x"84", x"6C", x"5D", x"75", x"8A", x"85", x"8C", x"90", x"7D", x"8A", x"81", x"7D", x"AB", x"A6", x"B9", x"A5", x"9B", x"8E", x"81", x"8B", x"98", x"A6", x"B9", x"B3", x"9A",
        x"A5", x"B3", x"AA", x"8D", x"87", x"9C", x"A6", x"A6", x"A1", x"8E", x"86", x"8A", x"85", x"7E", x"6B", x"60", x"65", x"51", x"74", x"8C", x"A0", x"96", x"B0", x"AB", x"91", x"6F", x"7F", x"9E", x"8C", x"71", x"76", x"81",
        x"6A", x"6F", x"94", x"7F", x"8B", x"97", x"91", x"7F", x"6D", x"64", x"69", x"6F", x"7C", x"7F", x"91", x"80", x"8A", x"81", x"82", x"B1", x"AE", x"BE", x"A2", x"8E", x"87", x"7F", x"8C", x"A1", x"B1", x"B6", x"AB", x"9E",
        x"8A", x"9E", x"A2", x"95", x"79", x"8B", x"A1", x"95", x"91", x"8A", x"8C", x"94", x"92", x"84", x"70", x"6A", x"69", x"63", x"7A", x"8B", x"99", x"95", x"A8", x"A1", x"95", x"73", x"7D", x"A8", x"85", x"72", x"6B", x"6C",
        x"64", x"69", x"94", x"7D", x"88", x"93", x"88", x"79", x"6A", x"68", x"66", x"5D", x"71", x"6D", x"8E", x"7E", x"85", x"7E", x"82", x"B1", x"B3", x"C0", x"A0", x"89", x"81", x"80", x"8D", x"A5", x"B6", x"B4", x"A4", x"94",
        x"8A", x"8A", x"96", x"98", x"70", x"81", x"9E", x"8C", x"86", x"86", x"8E", x"98", x"98", x"85", x"73", x"6B", x"6D", x"6C", x"79", x"89", x"90", x"96", x"A0", x"9B", x"8C", x"78", x"7B", x"AA", x"82", x"70", x"63", x"60",
        x"6A", x"6C", x"94", x"81", x"88", x"91", x"81", x"73", x"5F", x"5F", x"64", x"59", x"6C", x"62", x"84", x"7A", x"80", x"78", x"7B", x"AF", x"AC", x"BC", x"9F", x"86", x"8A", x"7B", x"8B", x"A3", x"B3", x"AD", x"9D", x"8D",
        x"81", x"7D", x"8A", x"92", x"6E", x"76", x"96", x"8B", x"88", x"82", x"87", x"98", x"97", x"82", x"6F", x"64", x"64", x"6F", x"78", x"89", x"93", x"95", x"97", x"9D", x"88", x"7C", x"7C", x"A3", x"83", x"6B", x"60", x"62",
        x"77", x"70", x"93", x"84", x"89", x"90", x"7D", x"6C", x"57", x"4D", x"57", x"5B", x"68", x"5B", x"78", x"7B", x"78", x"76", x"71", x"A7", x"A2", x"B7", x"9B", x"8F", x"90", x"7D", x"8B", x"9A", x"AD", x"A7", x"97", x"89",
        x"78", x"72", x"7D", x"86", x"74", x"65", x"8B", x"8A", x"8C", x"80", x"7C", x"92", x"94", x"7E", x"68", x"59", x"4F", x"6C", x"75", x"89", x"9A", x"99", x"95", x"A1", x"89", x"81", x"7F", x"98", x"8C", x"67", x"5C", x"69",
        x"7E", x"75", x"8E", x"82", x"8A", x"91", x"80", x"67", x"56", x"3B", x"46", x"5F", x"65", x"5A", x"74", x"7E", x"6D", x"70", x"69", x"9A", x"98", x"B2", x"9A", x"A2", x"89", x"86", x"8E", x"92", x"99", x"9F", x"95", x"8B",
        x"7D", x"6B", x"6F", x"7A", x"76", x"56", x"82", x"87", x"8D", x"7B", x"79", x"8C", x"90", x"7D", x"66", x"52", x"46", x"62", x"6F", x"85", x"A0", x"9B", x"9C", x"A0", x"8E", x"88", x"86", x"90", x"8E", x"66", x"5A", x"70",
        x"7F", x"76", x"89", x"7E", x"89", x"92", x"83", x"6A", x"56", x"36", x"3E", x"60", x"63", x"59", x"74", x"83", x"69", x"6A", x"66", x"94", x"94", x"AF", x"9D", x"AA", x"8B", x"8A", x"8F", x"8D", x"8D", x"98", x"93", x"8D",
        x"83", x"6A", x"68", x"71", x"70", x"50", x"7D", x"86", x"8F", x"78", x"7B", x"8C", x"8E", x"7D", x"67", x"52", x"45", x"5C", x"6C", x"80", x"A2", x"9B", x"9F", x"9F", x"91", x"8E", x"8D", x"8F", x"85", x"64", x"58", x"74",
        x"7B", x"75", x"8A", x"7C", x"84", x"8C", x"7F", x"68", x"57", x"39", x"43", x"60", x"63", x"55", x"6F", x"84", x"67", x"65", x"68", x"89", x"93", x"AA", x"9F", x"A1", x"89", x"84", x"8B", x"91", x"94", x"9C", x"95", x"8D",
        x"7C", x"69", x"6B", x"6F", x"6E", x"55", x"84", x"87", x"93", x"7C", x"7B", x"86", x"88", x"7D", x"69", x"52", x"45", x"64", x"6C", x"7E", x"9D", x"95", x"94", x"9B", x"8C", x"8D", x"8D", x"8D", x"84", x"65", x"56", x"71",
        x"70", x"72", x"8A", x"78", x"7D", x"84", x"7C", x"6A", x"58", x"41", x"54", x"61", x"63", x"51", x"66", x"80", x"67", x"5D", x"66", x"71", x"95", x"9C", x"9F", x"8E", x"91", x"79", x"81", x"95", x"9E", x"A0", x"97", x"8C",
        x"76", x"70", x"6E", x"6D", x"69", x"60", x"8D", x"8A", x"9D", x"82", x"7B", x"7D", x"7C", x"75", x"6C", x"53", x"4B", x"70", x"6D", x"7B", x"92", x"8D", x"83", x"92", x"84", x"89", x"8A", x"8B", x"83", x"67", x"53", x"69",
        x"63", x"6A", x"80", x"74", x"76", x"82", x"7D", x"72", x"5A", x"51", x"63", x"5E", x"62", x"50", x"60", x"7B", x"6D", x"5D", x"61", x"64", x"92", x"85", x"97", x"8F", x"87", x"7A", x"78", x"93", x"A3", x"A4", x"97", x"8B",
        x"7D", x"77", x"6B", x"69", x"64", x"65", x"90", x"93", x"A6", x"87", x"77", x"75", x"73", x"6A", x"68", x"55", x"5B", x"79", x"6E", x"7B", x"85", x"85", x"78", x"87", x"7B", x"85", x"85", x"8B", x"81", x"69", x"54", x"5A",
        x"56", x"60", x"76", x"71", x"71", x"82", x"80", x"78", x"60", x"5E", x"67", x"5D", x"60", x"4E", x"59", x"75", x"75", x"5B", x"5F", x"5C", x"83", x"7C", x"8E", x"87", x"82", x"7C", x"72", x"8D", x"9D", x"A3", x"95", x"8C",
        x"80", x"77", x"65", x"63", x"62", x"66", x"8D", x"9A", x"AA", x"8C", x"74", x"6E", x"6F", x"65", x"63", x"55", x"68", x"7D", x"70", x"7A", x"81", x"81", x"74", x"80", x"78", x"82", x"80", x"87", x"83", x"6D", x"54", x"4E",
        x"4E", x"57", x"72", x"6E", x"67", x"81", x"86", x"80", x"5F", x"63", x"6A", x"62", x"5E", x"54", x"59", x"6F", x"77", x"54", x"5B", x"5C", x"7B", x"7C", x"7B", x"80", x"7F", x"7D", x"6B", x"83", x"92", x"98", x"91", x"88",
        x"7D", x"73", x"5B", x"5D", x"5E", x"68", x"8A", x"97", x"A9", x"8E", x"77", x"75", x"77", x"6A", x"63", x"53", x"6E", x"80", x"77", x"7A", x"87", x"86", x"78", x"82", x"7A", x"7F", x"7E", x"7A", x"80", x"70", x"53", x"45",
        x"4A", x"52", x"6F", x"69", x"5B", x"80", x"8F", x"85", x"59", x"6B", x"6F", x"69", x"61", x"61", x"60", x"6C", x"76", x"4E", x"56", x"60", x"7E", x"7E", x"71", x"75", x"7A", x"82", x"67", x"74", x"8F", x"8B", x"87", x"82",
        x"78", x"6E", x"55", x"5A", x"5D", x"6C", x"8A", x"94", x"A1", x"8E", x"7A", x"86", x"7E", x"72", x"61", x"4F", x"6D", x"83", x"7E", x"7E", x"95", x"8D", x"82", x"8A", x"86", x"81", x"7E", x"6B", x"6F", x"69", x"56", x"40",
        x"47", x"56", x"69", x"63", x"55", x"7E", x"98", x"87", x"57", x"73", x"76", x"6C", x"69", x"66", x"66", x"6D", x"74", x"4A", x"56", x"65", x"81", x"80", x"71", x"73", x"74", x"86", x"65", x"6E", x"89", x"86", x"7F", x"7B",
        x"78", x"71", x"59", x"54", x"5E", x"71", x"8C", x"93", x"99", x"8D", x"7B", x"8C", x"81", x"74", x"5F", x"49", x"63", x"86", x"7E", x"84", x"A1", x"95", x"8B", x"90", x"8B", x"89", x"7E", x"6D", x"58", x"5F", x"57", x"3C",
        x"45", x"5A", x"66", x"5F", x"52", x"7E", x"9C", x"89", x"57", x"77", x"7A", x"6C", x"6B", x"67", x"6A", x"6F", x"74", x"49", x"57", x"67", x"82", x"81", x"72", x"75", x"70", x"86", x"64", x"6C", x"87", x"85", x"7D", x"78",
        x"78", x"75", x"5D", x"50", x"5E", x"73", x"8D", x"93", x"96", x"8C", x"7B", x"89", x"82", x"75", x"5D", x"47", x"5D", x"88", x"7C", x"85", x"A7", x"98", x"8F", x"8F", x"91", x"8D", x"7E", x"6F", x"56", x"5B", x"55", x"39",
        x"48", x"58", x"68", x"60", x"57", x"85", x"9A", x"87", x"59", x"6E", x"73", x"6B", x"6A", x"68", x"68", x"6F", x"73", x"49", x"57", x"66", x"7B", x"7F", x"73", x"76", x"7A", x"87", x"69", x"73", x"8A", x"86", x"7F", x"7C",
        x"7B", x"73", x"5D", x"53", x"5E", x"73", x"8F", x"99", x"9E", x"88", x"7A", x"8D", x"88", x"79", x"5F", x"4A", x"6B", x"89", x"7C", x"85", x"A5", x"97", x"8F", x"90", x"92", x"8E", x"80", x"6F", x"58", x"5D", x"53", x"3B",
        x"4B", x"5B", x"6B", x"63", x"64", x"8F", x"97", x"85", x"5A", x"5E", x"68", x"65", x"63", x"67", x"65", x"72", x"71", x"4D", x"56", x"63", x"6C", x"7C", x"75", x"80", x"8C", x"84", x"72", x"82", x"91", x"8A", x"88", x"88",
        x"80", x"73", x"5B", x"55", x"5D", x"73", x"95", x"A7", x"AD", x"84", x"7D", x"94", x"92", x"80", x"60", x"60", x"83", x"8A", x"7F", x"84", x"9D", x"96", x"8E", x"90", x"91", x"90", x"84", x"6D", x"66", x"61", x"4E", x"40",
        x"50", x"68", x"70", x"6C", x"75", x"91", x"94", x"83", x"57", x"55", x"64", x"60", x"5B", x"61", x"64", x"78", x"6C", x"4F", x"55", x"5B", x"65", x"79", x"78", x"8D", x"9E", x"80", x"7A", x"91", x"98", x"93", x"96", x"90",
        x"80", x"79", x"5A", x"54", x"5C", x"76", x"9E", x"B3", x"A4", x"81", x"8A", x"9A", x"97", x"89", x"67", x"7F", x"91", x"8C", x"82", x"82", x"91", x"95", x"8D", x"8E", x"8A", x"91", x"8A", x"6F", x"71", x"67", x"4E", x"48",
        x"5C", x"7B", x"79", x"75", x"7F", x"92", x"93", x"80", x"55", x"4A", x"63", x"5F", x"5C", x"61", x"65", x"7B", x"69", x"4F", x"57", x"57", x"69", x"79", x"7B", x"9C", x"9B", x"7E", x"87", x"9E", x"9C", x"9B", x"9C", x"92",
        x"80", x"7A", x"5D", x"58", x"5F", x"7E", x"A8", x"B9", x"9C", x"80", x"9A", x"A0", x"9D", x"8D", x"72", x"8D", x"96", x"8E", x"81", x"80", x"89", x"92", x"8C", x"8F", x"7C", x"8D", x"8F", x"73", x"75", x"69", x"59", x"50",
        x"6B", x"87", x"7F", x"7F", x"88", x"97", x"94", x"7D", x"53", x"49", x"62", x"63", x"62", x"63", x"69", x"81", x"67", x"57", x"61", x"60", x"7D", x"7B", x"83", x"A5", x"97", x"79", x"93", x"A2", x"9B", x"9E", x"9B", x"90",
        x"85", x"7C", x"63", x"69", x"62", x"8F", x"B0", x"B6", x"99", x"86", x"A6", x"AC", x"A4", x"8A", x"79", x"93", x"97", x"8D", x"7F", x"7C", x"82", x"87", x"84", x"88", x"72", x"7D", x"8B", x"7A", x"7D", x"6C", x"5F", x"60",
        x"85", x"90", x"7F", x"89", x"8F", x"9B", x"95", x"78", x"4F", x"53", x"67", x"69", x"6A", x"64", x"6F", x"86", x"6C", x"69", x"69", x"75", x"9E", x"87", x"91", x"A9", x"97", x"74", x"99", x"A1", x"99", x"9B", x"96", x"8C",
        x"90", x"82", x"6B", x"7F", x"6F", x"A4", x"B7", x"AF", x"98", x"8B", x"AD", x"B5", x"A7", x"88", x"7C", x"94", x"95", x"8A", x"7B", x"74", x"79", x"76", x"75", x"73", x"78", x"5D", x"7E", x"83", x"87", x"6E", x"64", x"6F",
        x"9C", x"96", x"84", x"8E", x"92", x"9C", x"92", x"6D", x"4E", x"5F", x"70", x"73", x"72", x"6C", x"76", x"86", x"73", x"7A", x"6A", x"93", x"A1", x"94", x"9A", x"AD", x"95", x"75", x"98", x"A0", x"91", x"92", x"8F", x"86",
        x"95", x"89", x"78", x"89", x"83", x"B4", x"B8", x"AC", x"99", x"8F", x"B2", x"B6", x"A7", x"86", x"78", x"8E", x"93", x"8A", x"7A", x"6D", x"6D", x"6A", x"66", x"63", x"5E", x"63", x"6F", x"85", x"8F", x"72", x"6F", x"77",
        x"A4", x"98", x"89", x"90", x"93", x"9B", x"8E", x"67", x"51", x"65", x"75", x"7A", x"78", x"74", x"78", x"87", x"76", x"82", x"6B", x"A2", x"9F", x"9B", x"9D", x"AF", x"92", x"78", x"95", x"9F", x"8C", x"8C", x"8A", x"83",
        x"94", x"8D", x"83", x"8B", x"89", x"BA", x"B6", x"AA", x"9A", x"91", x"B5", x"B5", x"A7", x"84", x"74", x"87", x"90", x"8A", x"7C", x"6D", x"68", x"64", x"60", x"5F", x"55", x"67", x"67", x"84", x"95", x"75", x"76", x"7D",
        x"A4", x"9A", x"88", x"8B", x"8C", x"96", x"90", x"69", x"50", x"64", x"77", x"7A", x"7B", x"77", x"7D", x"85", x"7C", x"82", x"6D", x"9F", x"A1", x"A0", x"9B", x"AA", x"96", x"75", x"93", x"9F", x"8E", x"8E", x"8C", x"83",
        x"96", x"90", x"88", x"8E", x"89", x"B9", x"B5", x"AB", x"9A", x"8E", x"AC", x"B0", x"A4", x"87", x"6E", x"81", x"8B", x"85", x"7C", x"6E", x"6B", x"6A", x"69", x"67", x"62", x"69", x"6C", x"82", x"98", x"77", x"75", x"7F",
        x"A5", x"9E", x"87", x"80", x"7E", x"87", x"92", x"70", x"51", x"5F", x"76", x"7C", x"81", x"7D", x"85", x"84", x"82", x"80", x"71", x"9B", x"A1", x"A6", x"9A", x"A0", x"9A", x"75", x"8A", x"9F", x"92", x"91", x"90", x"85",
        x"96", x"93", x"8D", x"90", x"89", x"B8", x"B4", x"AC", x"9B", x"8D", x"9D", x"A0", x"9D", x"89", x"66", x"77", x"84", x"7E", x"79", x"6E", x"6E", x"75", x"78", x"77", x"83", x"74", x"77", x"86", x"9B", x"7A", x"77", x"82",
        x"A4", x"A2", x"89", x"77", x"6F", x"7C", x"8A", x"76", x"56", x"5B", x"73", x"7F", x"88", x"85", x"8B", x"86", x"88", x"7C", x"72", x"9C", x"9E", x"A8", x"9C", x"96", x"98", x"77", x"7F", x"9D", x"95", x"95", x"94", x"89",
        x"90", x"99", x"95", x"8E", x"8A", x"B4", x"B2", x"A7", x"9D", x"8C", x"92", x"92", x"88", x"82", x"6A", x"69", x"78", x"76", x"73", x"6F", x"70", x"7F", x"81", x"93", x"8D", x"80", x"7A", x"95", x"9C", x"7F", x"7D", x"80",
        x"9B", x"A2", x"8E", x"76", x"66", x"78", x"87", x"78", x"5D", x"5D", x"71", x"84", x"8E", x"88", x"91", x"8A", x"8E", x"78", x"75", x"A2", x"9C", x"AC", x"A0", x"93", x"95", x"76", x"7C", x"9C", x"98", x"9C", x"9A", x"90",
        x"8D", x"A2", x"9E", x"8B", x"8E", x"B1", x"B2", x"A2", x"9F", x"8A", x"89", x"8B", x"7D", x"75", x"6C", x"61", x"6F", x"6C", x"6E", x"73", x"75", x"87", x"8E", x"A4", x"98", x"7D", x"81", x"A9", x"99", x"82", x"84", x"7B",
        x"8D", x"9D", x"90", x"77", x"65", x"7F", x"8D", x"7F", x"62", x"5E", x"79", x"90", x"90", x"8E", x"94", x"8D", x"90", x"79", x"78", x"A6", x"9C", x"B4", x"A4", x"97", x"94", x"78", x"7E", x"9B", x"98", x"A4", x"A3", x"97",
        x"9B", x"AE", x"AA", x"8A", x"93", x"B6", x"B2", x"A6", x"A3", x"8F", x"86", x"81", x"79", x"6F", x"6B", x"5B", x"6A", x"5F", x"6B", x"7B", x"7E", x"8D", x"9E", x"AE", x"95", x"7C", x"8A", x"AE", x"98", x"83", x"85", x"77",
        x"83", x"98", x"90", x"78", x"6F", x"8D", x"94", x"86", x"67", x"5D", x"81", x"9B", x"92", x"91", x"92", x"8A", x"8F", x"7A", x"78", x"A7", x"9C", x"BB", x"A7", x"9E", x"94", x"79", x"83", x"98", x"96", x"AD", x"AD", x"9F",
        x"B8", x"BE", x"AD", x"8C", x"97", x"BA", x"B4", x"AD", x"A7", x"92", x"86", x"7B", x"76", x"6B", x"69", x"56", x"64", x"50", x"69", x"83", x"91", x"91", x"AE", x"B8", x"8E", x"7B", x"8A", x"A6", x"9A", x"81", x"84", x"79",
        x"7E", x"97", x"92", x"7B", x"85", x"98", x"96", x"86", x"69", x"5B", x"82", x"9C", x"92", x"90", x"8B", x"81", x"8A", x"7A", x"78", x"A0", x"9E", x"BA", x"A7", x"A4", x"93", x"7F", x"8A", x"92", x"91", x"B7", x"B6", x"AA",
        x"CD", x"C8", x"AA", x"8C", x"9A", x"B9", x"B7", x"B1", x"A9", x"90", x"82", x"76", x"74", x"6C", x"6A", x"57", x"5A", x"44", x"62", x"87", x"A2", x"96", x"B6", x"B4", x"85", x"79", x"83", x"95", x"95", x"7B", x"83", x"7F"
    );
    -- a seam across one fold: 127 sin^6, 128 steps
    signal r_vl : t_r16 := (
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0001", x"0001", x"0001", x"0001", x"0002", x"0002", x"0003", x"0004", x"0005", x"0006", x"0007", x"0008", x"000A", x"000C", x"000E",
        x"0010", x"0012", x"0015", x"0018", x"001B", x"001E", x"0022", x"0026", x"002A", x"002E", x"0033", x"0037", x"003C", x"0041", x"0045", x"004A",
        x"004F", x"0054", x"0058", x"005D", x"0062", x"0066", x"006A", x"006E", x"0071", x"0074", x"0077", x"0079", x"007B", x"007D", x"007E", x"007F",
        x"007F", x"007F", x"007E", x"007D", x"007B", x"0079", x"0077", x"0074", x"0071", x"006E", x"006A", x"0066", x"0062", x"005D", x"0058", x"0054",
        x"004F", x"004A", x"0045", x"0041", x"003C", x"0037", x"0033", x"002E", x"002A", x"0026", x"0022", x"001E", x"001B", x"0018", x"0015", x"0012",
        x"0010", x"000E", x"000C", x"000A", x"0008", x"0007", x"0006", x"0005", x"0004", x"0003", x"0002", x"0002", x"0001", x"0001", x"0001", x"0001",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
    );
    -- the curve: for x = 0, 8 .. 2040 (797 = 1): 1023 (1 - e^-1.7x) in the upper ten bits, twice its step to the next in the lower six
    signal r_xp : t_r16 := (
        x"0023", x"0462", x"08A1", x"0CE1", x"10E0", x"1520", x"191F", x"1CDF", x"20DE", x"249E", x"281D", x"2BDD", x"2F5C", x"331C", x"365B", x"39DB",
        x"3D1A", x"409A", x"43D9", x"46D9", x"4A19", x"4D18", x"5018", x"5317", x"5617", x"58D7", x"5BD6", x"5E96", x"6155", x"63D5", x"6695", x"6914",
        x"6B94", x"6E14", x"7093", x"7313", x"7593", x"77D2", x"7A12", x"7C52", x"7E91", x"80D1", x"82D1", x"8511", x"8710", x"8910", x"8B10", x"8D10",
        x"8F0F", x"910F", x"92CF", x"94CE", x"968E", x"984E", x"9A0E", x"9BCE", x"9D8D", x"9F0D", x"A0CD", x"A24D", x"A40C", x"A58C", x"A70C", x"A88C",
        x"AA0C", x"AB8B", x"ACCB", x"AE4B", x"AF8B", x"B10B", x"B24A", x"B38A", x"B50A", x"B64A", x"B78A", x"B8CA", x"B9C9", x"BB09", x"BC49", x"BD49",
        x"BE89", x"BF89", x"C0C9", x"C1C8", x"C2C8", x"C3C8", x"C4C8", x"C5C8", x"C6C8", x"C7C8", x"C8C7", x"C987", x"CA87", x"CB87", x"CC47", x"CD47",
        x"CE07", x"CF07", x"CFC7", x"D086", x"D146", x"D206", x"D306", x"D3C6", x"D486", x"D506", x"D5C6", x"D686", x"D745", x"D805", x"D885", x"D945",
        x"DA05", x"DA85", x"DB45", x"DBC5", x"DC85", x"DD05", x"DD85", x"DE45", x"DEC4", x"DF44", x"DFC4", x"E084", x"E104", x"E184", x"E204", x"E284",
        x"E304", x"E384", x"E404", x"E484", x"E4C4", x"E544", x"E5C4", x"E643", x"E6C3", x"E703", x"E783", x"E803", x"E843", x"E8C3", x"E903", x"E983",
        x"E9C3", x"EA43", x"EA83", x"EB03", x"EB43", x"EBC3", x"EC03", x"EC43", x"ECC3", x"ED03", x"ED43", x"ED82", x"EE02", x"EE42", x"EE82", x"EEC2",
        x"EF02", x"EF42", x"EFC2", x"F002", x"F042", x"F082", x"F0C2", x"F102", x"F142", x"F182", x"F1C2", x"F202", x"F242", x"F282", x"F282", x"F2C2",
        x"F302", x"F342", x"F382", x"F3C2", x"F402", x"F402", x"F442", x"F482", x"F4C1", x"F4C1", x"F501", x"F541", x"F581", x"F581", x"F5C1", x"F601",
        x"F601", x"F641", x"F681", x"F681", x"F6C1", x"F701", x"F701", x"F741", x"F741", x"F781", x"F781", x"F7C1", x"F801", x"F801", x"F841", x"F841",
        x"F881", x"F881", x"F8C1", x"F8C1", x"F901", x"F901", x"F901", x"F941", x"F941", x"F981", x"F981", x"F9C1", x"F9C1", x"F9C1", x"FA01", x"FA01",
        x"FA41", x"FA41", x"FA41", x"FA81", x"FA81", x"FA81", x"FAC1", x"FAC1", x"FAC1", x"FB01", x"FB01", x"FB01", x"FB41", x"FB41", x"FB41", x"FB81",
        x"FB81", x"FB81", x"FBC1", x"FBC1", x"FBC1", x"FBC1", x"FC01", x"FC01", x"FC01", x"FC00", x"FC40", x"FC40", x"FC40", x"FC40", x"FC80", x"FC80"
    );

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  mulq m: a = a x m / 32768 (a >= 0);  shr n;  jmp, jn (a < 0), jp (a >= 0);
    --   <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the address
    -- It leaves its results in the table "out"; the last loop hands them to the registers of p_reg, number by number.
    --
    --| .in  k 0                 ; K1 .. K6, -, P12: 0 .. 32736
    --| .in  s7 8                ; the switches, each as a sign
    --| .in  s8 9
    --| .in  s9 10
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  hi 12               ; the brightest and the darkest cell of the last field (x 32)
    --| .in  lo 13
    --| .in  sd 14               ; sign: a 4 : 3 size
    --| .in  s10 15
    --| .out x 8 4
    --| .out par 8 2
    --| .out fc 8 1
    --| .out rdy 7 2
    --|
    --| start:  ld   fc                  ; time in sixtieths of a second (the Osc)
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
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
    --|
    --| ; the scene's levels, eased: brightest and darkest cell, and .9 of what lies between them (at least 58 steps of light): the brightest cell
    --| ; stands for the few brightest points, which the range leaves out
    --|         ld   wu                  ; (in the first two fields after power-up they are taken as they come)
    --|         sub  c119
    --|         jn   lv1
    --|         ld   <hi
    --|         st   lvh
    --|         ld   <lo
    --|         st   lvl
    --|         jmp  lv2
    --| lv1:    ld   <hi
    --|         sub  lvh
    --|         shr  3
    --|         add  lvh
    --|         st   lvh
    --|         ld   <lo
    --|         sub  lvl
    --|         shr  3
    --|         add  lvl
    --|         st   lvl
    --| lv2:
    --|         ld   lvh
    --|         sub  lvl
    --|         sub  c2048
    --|         jp   rg1
    --|         ld   zero
    --| rg1:    add  c2048
    --|         mulq c09
    --|         st   rng
    --| ; the floor's ramp is .28 of that range: its steepness 460800 / range, found by trying (g16 = 256 times it, g16 x range / 65536 = 1800 when right)
    --|         ld   g16
    --|         mul  rng
    --|         st   t0
    --|         ld   c1800
    --|         sub  t0
    --|         st   t0
    --|         add  t0
    --|         add  g16
    --|         st   g16
    --|         sub  c16383
    --|         jn   gq1
    --|         ld   c16383
    --|         st   g16
    --| gq1:    ld   g16
    --|         sub  c256
    --|         jp   gq2
    --|         ld   c256
    --|         st   g16
    --| gq2:    ld   g16
    --|         shr  8
    --|         st   out+20
    --|
    --| ; K1 Floor: .10 + 1.3 K - .52 K^2 of the way from the darkest to the brightest (S10: from the brightest down)
    --|         ld   e
    --|         mulq e
    --|         mulq c052
    --|         st   t0
    --|         ld   e
    --|         mulq c065
    --|         st   t1
    --|         add  t1
    --|         sub  t0
    --|         add  c010
    --|         mulq rng
    --|         st   t0
    --|         ld   <s10
    --|         jn   dark
    --|         ld   lvl
    --|         add  t0
    --|         jmp  thr1
    --| dark:   ld   lvh
    --|         sub  t0
    --|         jp   thr1
    --|         ld   zero
    --| thr1:   shr  5
    --|         st   out
    --|
    --| ; K2 Length: what a row of smoke loses, 1 + 62 u^2 (.6 + .4 u) of 128, u = 1 - K
    --|         ld   c1
    --|         sub  e+1
    --|         st   t0
    --|         mulq c04
    --|         add  c06
    --|         mulq t0
    --|         mulq t0
    --|         mul  c124
    --|         add  one
    --|         st   out+2
    --|
    --| ; K5 Rise: a quarter .. four times the speed, 2 .. 31 of 256 a sixtieth: t1 doubles for every quarter of the knob, t0 = what is left over
    --|         ld   e+4
    --|         add  c18
    --|         st   t0
    --|         ld   c8
    --|         st   t1
    --| rt1:    ld   t0
    --|         sub  c8192
    --|         jn   rt2
    --|         st   t0
    --|         ld   t1
    --|         add  t1
    --|         st   t1
    --|         jmp  rt1
    --| rt2:    ld   t0
    --|         add  c8192
    --|         mulq t1
    --|         st   t2
    --|         ld   <ft
    --|         sub  c2
    --|         jn   rt3
    --|         ld   t2
    --|         add  t2
    --|         st   t2
    --| rt3:    ld   t2
    --|         st   out+1
    --|         ld   wu                  ; after power-up the map fills at the highest speed for 120 fields (the curtain keeps its pace)
    --|         sub  one
    --|         jn   wu1
    --|         st   wu
    --|         ld   c63
    --|         st   out+1
    --| wu1:
    --|
    --| ; the curtain's two layers slide with the smoke (S8: the other way): sa in 1/256 rows of the tile, sb in 1/2048, five eighths as fast
    --|         ld   t2
    --|         add  t2
    --|         st   t3
    --|         add  t3
    --|         add  t2
    --|         st   t3
    --|         ld   <s8
    --|         jn   fall
    --|         ld   sa
    --|         add  t2
    --|         st   sa
    --|         ld   sb
    --|         add  t3
    --|         st   sb
    --|         jmp  sc1
    --| fall:   ld   sa
    --|         sub  t2
    --|         st   sa
    --|         ld   sb
    --|         sub  t3
    --|         st   sb
    --| sc1:    ld   sa
    --|         shr  2
    --|         st   out+6
    --|         ld   sb
    --|         shr  4
    --|         st   out+7
    --|
    --| ; the sway's two waves travel (1024 = a step of 64 a turn)
    --|         ld   <ft
    --|         sub  c2
    --|         jn   sw1
    --|         ld   pa
    --|         add  c49
    --|         st   pa
    --|         ld   pb
    --|         sub  c34
    --|         st   pb
    --| sw1:    ld   pa
    --|         add  c49
    --|         st   pa
    --|         shr  10
    --|         st   out+4
    --|         ld   pb
    --|         sub  c34
    --|         st   pb
    --|         shr  10
    --|         st   out+5
    --|         ld   e+2                 ; K3 Sway
    --|         mul  c126
    --|         st   out+3
    --|
    --| ; P12 Turbulence: ka = (.1 + 1.5 P) / 2; the tile's strength, the slope across, the sway of the curtain (K3 x slope), the seams' depth
    --|         ld   e+7
    --|         mulq c075
    --|         add  c005
    --|         st   ka
    --|         mul  c1350
    --|         st   out+8
    --|         ld   ka
    --|         mul  c6452
    --|         st   out+9
    --|         st   t0
    --|         ld   e+2
    --|         mulq t0
    --|         mul  c1280
    --|         st   out+19
    --|         ld   e+7
    --|         mul  c69
    --|         add  c8
    --|         st   t0
    --|         sub  c38
    --|         jn   dp1
    --|         ld   c38
    --|         st   t0
    --| dp1:    ld   <s7
    --|         jn   lead
    --|         ld   c70                 ; S7 Clean: .55 + depth x seam
    --|         st   out+16
    --|         jmp  vl1
    --| lead:   ld   t0                  ; Leaded: .62 + .44 depth, less depth x seam
    --|         shr  2
    --|         st   t1
    --|         ld   t0
    --|         add  t0
    --|         sub  t1
    --|         add  c79
    --|         st   out+16
    --| vl1:    ld   t0
    --|         st   out+17
    --|
    --| ; K4 Colour: eight palettes (where the wheel starts, how far it turns a column, how strong); at 4 : 3 the picture starts 7.5 columns in
    --|         ld   h+3
    --|         shr  12
    --|         st   >x
    --|         ld   psp[x]
    --|         st   out+11
    --|         ld   psa[x]
    --|         st   out+12
    --|         ld   pst[x]
    --|         st   t0
    --|         ld   <sd
    --|         jp   pl1
    --|         ld   t0
    --|         add  pso[x]
    --|         st   t0
    --| pl1:    ld   t0
    --|         st   out+10
    --|
    --| ; K6 Camera. S9 Light: .3 of the picture, .5 more in its lights; Gel: all of it, as a print on paper that comes up as the camera goes
    --|         ld   <s9
    --|         jn   gel
    --|         ld   e+5
    --|         mul  c140
    --|         st   out+13
    --|         ld   e+5
    --|         mul  c118
    --|         st   out+14
    --|         ld   zero
    --|         st   out+18
    --|         jmp  cm1
    --| gel:    ld   e+5
    --|         mul  c510
    --|         st   out+13
    --|         ld   zero
    --|         st   out+14
    --|         ld   e+5
    --|         mul  c1412
    --|         add  c167
    --|         st   out+18
    --| cm1:    ld   rng                 ; where the lights begin: .6 of the way up
    --|         mulq c06
    --|         add  lvl
    --|         shr  5
    --|         st   out+15
    --|
    --|         ld   wu                  ; the very first field knows no levels yet: nothing gives off smoke, nothing counts as a light.
    --|         sub  c119                ; Camera and veil are shut in it: a plain black field (the base does not know the line's length yet
    --|         jn   outs                ; in that field's first lines: their last two pixels would show what lies beside the picture)
    --|         ld   c1023
    --|         st   out
    --|         st   out+15
    --|         ld   zero
    --|         st   out+13
    --|         st   out+14
    --|         st   out+16
    --|         st   out+17
    --| outs:   ld   c20
    --| outl:   st   xv
    --|         st   >x
    --|         ld   out[x]
    --|         st   >par
    --|         ld   xv
    --|         sub  one
    --|         jp   outl
    --|         st   >rdy
    --| halt:   jmp  halt
    --|
    --| .data
    --| .align 8
    --| h:      16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
    --| e:      16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
    --| pst:    3604, 3891, 1229, 82, 2294, 696, 0, 2826
    --| psp:    144, 35, 8, 9, 16, 13, 0, 288
    --| psa:    16, 28, 32, 28, 28, 28, 0, 31
    --| pso:    1080, 262, 60, 68, 120, 98, 0, 2160
    --| .align 32
    --| out:    0, 0, 0, 0, 0, 0, 0, 0
    --|         0, 0, 0, 0, 0, 0, 0, 0
    --|         0, 0, 0, 0, 0, 0, 0, 0
    --|         0, 0, 0, 0, 0, 0, 0, 0
    --| fc:     2400
    --| xv:     0
    --| t0:     0
    --| t1:     0
    --| t2:     0
    --| t3:     0
    --| ka:     0
    --| rng:    24000
    --| g16:    4915
    --| wu:     120
    --| lvh:    26000
    --| lvl:    2000
    --| sa:     19200
    --| sb:     52992
    --| pa:     46285
    --| pb:     4751
    --| zero:   0
    --| one:    1
    --| c2:     2
    --| c7:     7
    --| c8:     8
    --| c18:    18
    --| c20:    20
    --| c34:    34
    --| c38:    38
    --| c49:    49
    --| c63:    63
    --| c69:    69
    --| c70:    70
    --| c79:    79
    --| c118:   118
    --| c119:   119
    --| c124:   124
    --| c126:   126
    --| c128:   128
    --| c140:   140
    --| c256:   256
    --| c167:   167
    --| c510:   510
    --| c1023:  1023
    --| c1280:  1280
    --| c1350:  1350
    --| c1412:  1412
    --| c1800:  1800
    --| c2048:  2048
    --| c6452:  6452
    --| c8192:  8192
    --| c16383: 16383
    --| c005:   1638
    --| c010:   3277
    --| c04:    13107
    --| c052:   17039
    --| c06:    19661
    --| c065:   21299
    --| c075:   24576
    --| c09:    29491
    --| c1:     32767
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"0180",  -- 000 start  ld   fc                  ; time in sixtieths of a second (the Osc)
        x"120B",  -- 001        add  <ft
        x"8180",  -- 002        st   fc
        x"8302",  -- 003        st   >fc
        x"0193",  -- 004        ld   c7
        x"8181",  -- 005 hold   st   xv
        x"8310",  -- 006        st   >x
        x"0E00",  -- 007        ld   <k[x]
        x"3D20",  -- 008        sub  h[x]
        x"31A2",  -- 009        sub  c128
        x"E00D",  -- 010        jp   ho1
        x"11A4",  -- 011        add  c256
        x"E00F",  -- 012        jp   ho2
        x"0E00",  -- 013 ho1    ld   <k[x]
        x"8D20",  -- 014        st   h[x]
        x"0D20",  -- 015 ho2    ld   h[x]
        x"3D28",  -- 016        sub  e[x]
        x"5006",  -- 017        shr  3
        x"1D28",  -- 018        add  e[x]
        x"8D28",  -- 019        st   e[x]
        x"0181",  -- 020        ld   xv
        x"3191",  -- 021        sub  one
        x"E005",  -- 022        jp   hold
        x"0189",  -- 023        ld   wu                  ; (in the first two fields after power-up they are taken as they come)
        x"319F",  -- 024        sub  c119
        x"D01F",  -- 025        jn   lv1
        x"020C",  -- 026        ld   <hi
        x"818A",  -- 027        st   lvh
        x"020D",  -- 028        ld   <lo
        x"818B",  -- 029        st   lvl
        x"C029",  -- 030        jmp  lv2
        x"020C",  -- 031 lv1    ld   <hi
        x"318A",  -- 032        sub  lvh
        x"5006",  -- 033        shr  3
        x"118A",  -- 034        add  lvh
        x"818A",  -- 035        st   lvh
        x"020D",  -- 036        ld   <lo
        x"318B",  -- 037        sub  lvl
        x"5006",  -- 038        shr  3
        x"118B",  -- 039        add  lvl
        x"818B",  -- 040        st   lvl
        x"018A",  -- 041 lv2    ld   lvh
        x"318B",  -- 042        sub  lvl
        x"31AC",  -- 043        sub  c2048
        x"E02E",  -- 044        jp   rg1
        x"0190",  -- 045        ld   zero
        x"11AC",  -- 046 rg1    add  c2048
        x"61B7",  -- 047        mulq c09
        x"8187",  -- 048        st   rng
        x"0188",  -- 049        ld   g16
        x"4187",  -- 050        mul  rng
        x"8182",  -- 051        st   t0
        x"01AB",  -- 052        ld   c1800
        x"3182",  -- 053        sub  t0
        x"8182",  -- 054        st   t0
        x"1182",  -- 055        add  t0
        x"1188",  -- 056        add  g16
        x"8188",  -- 057        st   g16
        x"31AF",  -- 058        sub  c16383
        x"D03E",  -- 059        jn   gq1
        x"01AF",  -- 060        ld   c16383
        x"8188",  -- 061        st   g16
        x"0188",  -- 062 gq1    ld   g16
        x"31A4",  -- 063        sub  c256
        x"E043",  -- 064        jp   gq2
        x"01A4",  -- 065        ld   c256
        x"8188",  -- 066        st   g16
        x"0188",  -- 067 gq2    ld   g16
        x"5010",  -- 068        shr  8
        x"8174",  -- 069        st   out+20
        x"0128",  -- 070        ld   e
        x"6128",  -- 071        mulq e
        x"61B3",  -- 072        mulq c052
        x"8182",  -- 073        st   t0
        x"0128",  -- 074        ld   e
        x"61B5",  -- 075        mulq c065
        x"8183",  -- 076        st   t1
        x"1183",  -- 077        add  t1
        x"3182",  -- 078        sub  t0
        x"11B1",  -- 079        add  c010
        x"6187",  -- 080        mulq rng
        x"8182",  -- 081        st   t0
        x"020F",  -- 082        ld   <s10
        x"D057",  -- 083        jn   dark
        x"018B",  -- 084        ld   lvl
        x"1182",  -- 085        add  t0
        x"C05B",  -- 086        jmp  thr1
        x"018A",  -- 087 dark   ld   lvh
        x"3182",  -- 088        sub  t0
        x"E05B",  -- 089        jp   thr1
        x"0190",  -- 090        ld   zero
        x"500A",  -- 091 thr1   shr  5
        x"8160",  -- 092        st   out
        x"01B8",  -- 093        ld   c1
        x"3129",  -- 094        sub  e+1
        x"8182",  -- 095        st   t0
        x"61B2",  -- 096        mulq c04
        x"11B4",  -- 097        add  c06
        x"6182",  -- 098        mulq t0
        x"6182",  -- 099        mulq t0
        x"41A0",  -- 100        mul  c124
        x"1191",  -- 101        add  one
        x"8162",  -- 102        st   out+2
        x"012C",  -- 103        ld   e+4
        x"1195",  -- 104        add  c18
        x"8182",  -- 105        st   t0
        x"0194",  -- 106        ld   c8
        x"8183",  -- 107        st   t1
        x"0182",  -- 108 rt1    ld   t0
        x"31AE",  -- 109        sub  c8192
        x"D074",  -- 110        jn   rt2
        x"8182",  -- 111        st   t0
        x"0183",  -- 112        ld   t1
        x"1183",  -- 113        add  t1
        x"8183",  -- 114        st   t1
        x"C06C",  -- 115        jmp  rt1
        x"0182",  -- 116 rt2    ld   t0
        x"11AE",  -- 117        add  c8192
        x"6183",  -- 118        mulq t1
        x"8184",  -- 119        st   t2
        x"020B",  -- 120        ld   <ft
        x"3192",  -- 121        sub  c2
        x"D07E",  -- 122        jn   rt3
        x"0184",  -- 123        ld   t2
        x"1184",  -- 124        add  t2
        x"8184",  -- 125        st   t2
        x"0184",  -- 126 rt3    ld   t2
        x"8161",  -- 127        st   out+1
        x"0189",  -- 128        ld   wu                  ; after power-up the map fills at the highest speed for 120 fields (the curtain keeps its pace)
        x"3191",  -- 129        sub  one
        x"D086",  -- 130        jn   wu1
        x"8189",  -- 131        st   wu
        x"019A",  -- 132        ld   c63
        x"8161",  -- 133        st   out+1
        x"0184",  -- 134 wu1    ld   t2
        x"1184",  -- 135        add  t2
        x"8185",  -- 136        st   t3
        x"1185",  -- 137        add  t3
        x"1184",  -- 138        add  t2
        x"8185",  -- 139        st   t3
        x"0209",  -- 140        ld   <s8
        x"D095",  -- 141        jn   fall
        x"018C",  -- 142        ld   sa
        x"1184",  -- 143        add  t2
        x"818C",  -- 144        st   sa
        x"018D",  -- 145        ld   sb
        x"1185",  -- 146        add  t3
        x"818D",  -- 147        st   sb
        x"C09B",  -- 148        jmp  sc1
        x"018C",  -- 149 fall   ld   sa
        x"3184",  -- 150        sub  t2
        x"818C",  -- 151        st   sa
        x"018D",  -- 152        ld   sb
        x"3185",  -- 153        sub  t3
        x"818D",  -- 154        st   sb
        x"018C",  -- 155 sc1    ld   sa
        x"5004",  -- 156        shr  2
        x"8166",  -- 157        st   out+6
        x"018D",  -- 158        ld   sb
        x"5008",  -- 159        shr  4
        x"8167",  -- 160        st   out+7
        x"020B",  -- 161        ld   <ft
        x"3192",  -- 162        sub  c2
        x"D0AA",  -- 163        jn   sw1
        x"018E",  -- 164        ld   pa
        x"1199",  -- 165        add  c49
        x"818E",  -- 166        st   pa
        x"018F",  -- 167        ld   pb
        x"3197",  -- 168        sub  c34
        x"818F",  -- 169        st   pb
        x"018E",  -- 170 sw1    ld   pa
        x"1199",  -- 171        add  c49
        x"818E",  -- 172        st   pa
        x"5014",  -- 173        shr  10
        x"8164",  -- 174        st   out+4
        x"018F",  -- 175        ld   pb
        x"3197",  -- 176        sub  c34
        x"818F",  -- 177        st   pb
        x"5014",  -- 178        shr  10
        x"8165",  -- 179        st   out+5
        x"012A",  -- 180        ld   e+2                 ; K3 Sway
        x"41A1",  -- 181        mul  c126
        x"8163",  -- 182        st   out+3
        x"012F",  -- 183        ld   e+7
        x"61B6",  -- 184        mulq c075
        x"11B0",  -- 185        add  c005
        x"8186",  -- 186        st   ka
        x"41A9",  -- 187        mul  c1350
        x"8168",  -- 188        st   out+8
        x"0186",  -- 189        ld   ka
        x"41AD",  -- 190        mul  c6452
        x"8169",  -- 191        st   out+9
        x"8182",  -- 192        st   t0
        x"012A",  -- 193        ld   e+2
        x"6182",  -- 194        mulq t0
        x"41A8",  -- 195        mul  c1280
        x"8173",  -- 196        st   out+19
        x"012F",  -- 197        ld   e+7
        x"419B",  -- 198        mul  c69
        x"1194",  -- 199        add  c8
        x"8182",  -- 200        st   t0
        x"3198",  -- 201        sub  c38
        x"D0CD",  -- 202        jn   dp1
        x"0198",  -- 203        ld   c38
        x"8182",  -- 204        st   t0
        x"0208",  -- 205 dp1    ld   <s7
        x"D0D2",  -- 206        jn   lead
        x"019C",  -- 207        ld   c70                 ; S7 Clean: .55 + depth x seam
        x"8170",  -- 208        st   out+16
        x"C0DA",  -- 209        jmp  vl1
        x"0182",  -- 210 lead   ld   t0                  ; Leaded: .62 + .44 depth, less depth x seam
        x"5004",  -- 211        shr  2
        x"8183",  -- 212        st   t1
        x"0182",  -- 213        ld   t0
        x"1182",  -- 214        add  t0
        x"3183",  -- 215        sub  t1
        x"119D",  -- 216        add  c79
        x"8170",  -- 217        st   out+16
        x"0182",  -- 218 vl1    ld   t0
        x"8171",  -- 219        st   out+17
        x"0123",  -- 220        ld   h+3
        x"5018",  -- 221        shr  12
        x"8310",  -- 222        st   >x
        x"0D38",  -- 223        ld   psp[x]
        x"816B",  -- 224        st   out+11
        x"0D40",  -- 225        ld   psa[x]
        x"816C",  -- 226        st   out+12
        x"0D30",  -- 227        ld   pst[x]
        x"8182",  -- 228        st   t0
        x"020E",  -- 229        ld   <sd
        x"E0EA",  -- 230        jp   pl1
        x"0182",  -- 231        ld   t0
        x"1D48",  -- 232        add  pso[x]
        x"8182",  -- 233        st   t0
        x"0182",  -- 234 pl1    ld   t0
        x"816A",  -- 235        st   out+10
        x"020A",  -- 236        ld   <s9
        x"D0F7",  -- 237        jn   gel
        x"012D",  -- 238        ld   e+5
        x"41A3",  -- 239        mul  c140
        x"816D",  -- 240        st   out+13
        x"012D",  -- 241        ld   e+5
        x"419E",  -- 242        mul  c118
        x"816E",  -- 243        st   out+14
        x"0190",  -- 244        ld   zero
        x"8172",  -- 245        st   out+18
        x"C100",  -- 246        jmp  cm1
        x"012D",  -- 247 gel    ld   e+5
        x"41A6",  -- 248        mul  c510
        x"816D",  -- 249        st   out+13
        x"0190",  -- 250        ld   zero
        x"816E",  -- 251        st   out+14
        x"012D",  -- 252        ld   e+5
        x"41AA",  -- 253        mul  c1412
        x"11A5",  -- 254        add  c167
        x"8172",  -- 255        st   out+18
        x"0187",  -- 256 cm1    ld   rng                 ; where the lights begin: .6 of the way up
        x"61B4",  -- 257        mulq c06
        x"118B",  -- 258        add  lvl
        x"500A",  -- 259        shr  5
        x"816F",  -- 260        st   out+15
        x"0189",  -- 261        ld   wu                  ; the very first field knows no levels yet: nothing gives off smoke, nothing counts as a light.
        x"319F",  -- 262        sub  c119                ; Camera and veil are shut in it: a plain black field (the base does not know the line's length yet
        x"D110",  -- 263        jn   outs                ; in that field's first lines: their last two pixels would show what lies beside the picture)
        x"01A7",  -- 264        ld   c1023
        x"8160",  -- 265        st   out
        x"816F",  -- 266        st   out+15
        x"0190",  -- 267        ld   zero
        x"816D",  -- 268        st   out+13
        x"816E",  -- 269        st   out+14
        x"8170",  -- 270        st   out+16
        x"8171",  -- 271        st   out+17
        x"0196",  -- 272 outs   ld   c20
        x"8181",  -- 273 outl   st   xv
        x"8310",  -- 274        st   >x
        x"0D60",  -- 275        ld   out[x]
        x"8304",  -- 276        st   >par
        x"0181",  -- 277        ld   xv
        x"3191",  -- 278        sub  one
        x"E111",  -- 279        jp   outl
        x"8284",  -- 280        st   >rdy
        x"C119",  -- 281 halt   jmp  halt
        x"0000",  -- 282
        x"0000",  -- 283
        x"0000",  -- 284
        x"0000",  -- 285
        x"0000",  -- 286
        x"0000",  -- 287
        x"3FF0",  -- 288 h      16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"3FF0",  -- 289        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"3FF0",  -- 290        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"0800",  -- 291        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"3FF0",  -- 292        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"7FE0",  -- 293        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"0000",  -- 294        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"4CC0",  -- 295        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"3FF0",  -- 296 e      16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"3FF0",  -- 297        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"3FF0",  -- 298        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"0800",  -- 299        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"3FF0",  -- 300        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"7FE0",  -- 301        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"0000",  -- 302        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"4CC0",  -- 303        16368, 16368, 16368, 2048, 16368, 32736, 0, 19648
        x"0E14",  -- 304 pst    3604, 3891, 1229, 82, 2294, 696, 0, 2826
        x"0F33",  -- 305        3604, 3891, 1229, 82, 2294, 696, 0, 2826
        x"04CD",  -- 306        3604, 3891, 1229, 82, 2294, 696, 0, 2826
        x"0052",  -- 307        3604, 3891, 1229, 82, 2294, 696, 0, 2826
        x"08F6",  -- 308        3604, 3891, 1229, 82, 2294, 696, 0, 2826
        x"02B8",  -- 309        3604, 3891, 1229, 82, 2294, 696, 0, 2826
        x"0000",  -- 310        3604, 3891, 1229, 82, 2294, 696, 0, 2826
        x"0B0A",  -- 311        3604, 3891, 1229, 82, 2294, 696, 0, 2826
        x"0090",  -- 312 psp    144, 35, 8, 9, 16, 13, 0, 288
        x"0023",  -- 313        144, 35, 8, 9, 16, 13, 0, 288
        x"0008",  -- 314        144, 35, 8, 9, 16, 13, 0, 288
        x"0009",  -- 315        144, 35, 8, 9, 16, 13, 0, 288
        x"0010",  -- 316        144, 35, 8, 9, 16, 13, 0, 288
        x"000D",  -- 317        144, 35, 8, 9, 16, 13, 0, 288
        x"0000",  -- 318        144, 35, 8, 9, 16, 13, 0, 288
        x"0120",  -- 319        144, 35, 8, 9, 16, 13, 0, 288
        x"0010",  -- 320 psa    16, 28, 32, 28, 28, 28, 0, 31
        x"001C",  -- 321        16, 28, 32, 28, 28, 28, 0, 31
        x"0020",  -- 322        16, 28, 32, 28, 28, 28, 0, 31
        x"001C",  -- 323        16, 28, 32, 28, 28, 28, 0, 31
        x"001C",  -- 324        16, 28, 32, 28, 28, 28, 0, 31
        x"001C",  -- 325        16, 28, 32, 28, 28, 28, 0, 31
        x"0000",  -- 326        16, 28, 32, 28, 28, 28, 0, 31
        x"001F",  -- 327        16, 28, 32, 28, 28, 28, 0, 31
        x"0438",  -- 328 pso    1080, 262, 60, 68, 120, 98, 0, 2160
        x"0106",  -- 329        1080, 262, 60, 68, 120, 98, 0, 2160
        x"003C",  -- 330        1080, 262, 60, 68, 120, 98, 0, 2160
        x"0044",  -- 331        1080, 262, 60, 68, 120, 98, 0, 2160
        x"0078",  -- 332        1080, 262, 60, 68, 120, 98, 0, 2160
        x"0062",  -- 333        1080, 262, 60, 68, 120, 98, 0, 2160
        x"0000",  -- 334        1080, 262, 60, 68, 120, 98, 0, 2160
        x"0870",  -- 335        1080, 262, 60, 68, 120, 98, 0, 2160
        x"0000",  -- 336
        x"0000",  -- 337
        x"0000",  -- 338
        x"0000",  -- 339
        x"0000",  -- 340
        x"0000",  -- 341
        x"0000",  -- 342
        x"0000",  -- 343
        x"0000",  -- 344
        x"0000",  -- 345
        x"0000",  -- 346
        x"0000",  -- 347
        x"0000",  -- 348
        x"0000",  -- 349
        x"0000",  -- 350
        x"0000",  -- 351
        x"0000",  -- 352 out    0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 353        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 354        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 355        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 356        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 357        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 358        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 359        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 360        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 361        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 362        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 363        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 364        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 365        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 366        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 367        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 368        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 369        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 370        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 371        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 372        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 373        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 374        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 375        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 376        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 377        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 378        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 379        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 380        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 381        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 382        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 383        0, 0, 0, 0, 0, 0, 0, 0
        x"0960",  -- 384 fc     2400
        x"0000",  -- 385 xv     0
        x"0000",  -- 386 t0     0
        x"0000",  -- 387 t1     0
        x"0000",  -- 388 t2     0
        x"0000",  -- 389 t3     0
        x"0000",  -- 390 ka     0
        x"5DC0",  -- 391 rng    24000
        x"1333",  -- 392 g16    4915
        x"0078",  -- 393 wu     120
        x"6590",  -- 394 lvh    26000
        x"07D0",  -- 395 lvl    2000
        x"4B00",  -- 396 sa     19200
        x"CF00",  -- 397 sb     52992
        x"B4CD",  -- 398 pa     46285
        x"128F",  -- 399 pb     4751
        x"0000",  -- 400 zero   0
        x"0001",  -- 401 one    1
        x"0002",  -- 402 c2     2
        x"0007",  -- 403 c7     7
        x"0008",  -- 404 c8     8
        x"0012",  -- 405 c18    18
        x"0014",  -- 406 c20    20
        x"0022",  -- 407 c34    34
        x"0026",  -- 408 c38    38
        x"0031",  -- 409 c49    49
        x"003F",  -- 410 c63    63
        x"0045",  -- 411 c69    69
        x"0046",  -- 412 c70    70
        x"004F",  -- 413 c79    79
        x"0076",  -- 414 c118   118
        x"0077",  -- 415 c119   119
        x"007C",  -- 416 c124   124
        x"007E",  -- 417 c126   126
        x"0080",  -- 418 c128   128
        x"008C",  -- 419 c140   140
        x"0100",  -- 420 c256   256
        x"00A7",  -- 421 c167   167
        x"01FE",  -- 422 c510   510
        x"03FF",  -- 423 c1023  1023
        x"0500",  -- 424 c1280  1280
        x"0546",  -- 425 c1350  1350
        x"0584",  -- 426 c1412  1412
        x"0708",  -- 427 c1800  1800
        x"0800",  -- 428 c2048  2048
        x"1934",  -- 429 c6452  6452
        x"2000",  -- 430 c8192  8192
        x"3FFF",  -- 431 c16383 16383
        x"0666",  -- 432 c005   1638
        x"0CCD",  -- 433 c010   3277
        x"3333",  -- 434 c04    13107
        x"428F",  -- 435 c052   17039
        x"4CCD",  -- 436 c06    19661
        x"5333",  -- 437 c065   21299
        x"6000",  -- 438 c075   24576
        x"7333",  -- 439 c09    29491
        x"7FFF",  -- 440 c1     32767
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_q0, s_q1, s_q2, s_q3 : std_logic_vector(7 downto 0) := (others => '0');
    signal s_lvq, s_lcq, s_caq, s_saq, s_sbq, s_scq, s_vq, s_xq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_p0 : signal is true;
    attribute no_rw_check of r_p1 : signal is true;
    attribute no_rw_check of r_p2 : signal is true;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_lc : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_sa : signal is true;
    attribute no_rw_check of r_sb : signal is true;
    attribute no_rw_check of r_sc : signal is true;
    attribute no_rw_check of r_pm : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_sd, s_one : std_logic := '0';                           -- 4 : 3; one colour a field (480i, 576i)
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal s_hs   : unsigned(3 downto 0) := "0100";                  -- 1/128 cells a pixel
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);       -- 1/256 rows of cells a line
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_lc   : unsigned(5 downto 0) := to_unsigned(59, 6);      -- the last column
    signal s_lb   : unsigned(4 downto 0) := to_unsigned(29, 5);      -- the last pair of columns

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    -- input
    signal s1_y, s2_y, s3_y, s4_y : unsigned(9 downto 0) := (others => '0');
    signal s1_u, s2_u, s1_v, s2_v : unsigned(9 downto 1) := (others => '0');
    signal s3_u, s3_v : std_logic_vector(8 downto 0) := (others => '0');   -- colour with its source chosen, signed
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s5_y   : unsigned(9 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(14 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_ra, o_rb, o_rc, o_op : unsigned(11 downto 0) := (others => '0');
    signal o_t    : unsigned(5 downto 0) := (others => '0');
    signal o_n    : std_logic := '0';
    signal o_s    : signed(7 downto 0) := (others => '0');
    signal o_acc  : signed(10 downto 0) := (others => '0');
    signal o_r    : unsigned(7 downto 0) := (others => '0');
    signal o_a8   : signed(7 downto 0) := (others => '0');
    signal o_ma, o_mb : unsigned(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);
    signal s4_ou, s4_ov : signed(7 downto 0) := (others => '0');

    -- the rings' way out
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 1) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '1');
    signal s_par  : std_logic := '0';                                -- odd pixel, as it goes into the ring
    signal l_y    : unsigned(9 downto 0) := (others => '0');

    -- rows of cells
    signal k_cv, k_le, k_go, k_top, k_sm, k_pre : std_logic := '0';
    signal k_d    : unsigned(13 downto 0) := (others => '0');
    signal k_th   : unsigned(7 downto 0) := to_unsigned(32, 8);
    signal k_n    : unsigned(3 downto 0) := (others => '0');
    signal k_cr   : unsigned(5 downto 0) := (others => '0');
    signal k_q    : std_logic_vector(9 downto 0) := (others => '0');
    signal k_a    : unsigned(7 downto 0) := (others => '0');
    signal k_f, k_w0, k_w2 : unsigned(6 downto 0) := (others => '0');
    signal k_ra, k_rb, k_rc : unsigned(1 downto 0) := "00";
    signal kf_a   : unsigned(7 downto 0) := (others => '0');         -- the same for the curtain's half rows
    signal kf_f, k_w0f, k_w2f : unsigned(6 downto 0) := (others => '0');
    signal k_fa, k_fb, k_fc : unsigned(1 downto 0) := "00";

    -- cells coming in
    signal h_x    : unsigned(12 downto 0) := (others => '0');
    signal h_o    : std_logic := '0';
    signal h_tk   : std_logic_vector(5 downto 1) := (others => '0');
    signal h_fl   : std_logic_vector(4 downto 1) := (others => '0');
    signal h_g, h_gw : unsigned(5 downto 0) := (others => '0');
    signal h_a    : unsigned(10 downto 0) := (others => '0');
    signal h_sy   : unsigned(13 downto 0) := (others => '0');
    signal h_su, h_sv : signed(12 downto 0) := (others => '0');
    signal h_c, h_c6 : signed(8 downto 0) := (others => '0');
    signal h_cx   : std_logic_vector(3 downto 0) := (others => '0');
    signal h_q    : signed(15 downto 0) := (others => '0');
    signal s_caa, s_cwa : unsigned(7 downto 0) := (others => '0');
    signal s_cwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cwe  : std_logic := '0';
    signal h_p, h_p1 : signed(8 downto 0) := (others => '0');        -- the live colour two stages before h_c
    signal h_par  : std_logic_vector(8 downto 0) := (others => '0'); -- which of the two it is (1 = Cr), from h_p on

    -- the unit
    signal u_on, u_go, u_rq, u_fq, u_gq, u_cv, u_c2, u_v, u_vw, u_zr, u_fn : std_logic := '0';
    signal u_job  : std_logic_vector(1 downto 0) := "00";            -- 0 a row comes in and moves, 1 smoke goes out, 2 curtain goes out
    signal u_t    : unsigned(3 downto 0) := (others => '0');         -- the clock in a cell
    signal u_ir, u_h, u_rb, u_bn, u_cw, u_tc, u_pha, u_phb : unsigned(5 downto 0) := (others => '0');
    signal u_g, u_r : unsigned(6 downto 0) := (others => '0');
    signal u_cc   : signed(6 downto 0) := (others => '0');           -- the column, from -2
    signal u_sa   : unsigned(7 downto 0);
    signal u_hac  : unsigned(11 downto 0) := (others => '0');
    signal u_lf   : std_logic_vector(15 downto 0) := x"ACE1";
    signal u_sn   : signed(6 downto 0) := (others => '0');
    signal u_sn2  : signed(7 downto 0) := (others => '0');
    signal u_f4   : unsigned(3 downto 0) := (others => '0');
    signal u_mx, p_hi : unsigned(9 downto 0) := (others => '0');
    signal u_mn, p_lo : unsigned(9 downto 0) := (others => '1');
    signal s_pra, s_pwa : unsigned(10 downto 0) := (others => '0');
    signal s_prp, s_prq : std_logic_vector(1 downto 0) := "00";
    signal s_prz, s_pry : std_logic := '0';
    signal s_pwd, u_pq : std_logic_vector(7 downto 0) := (others => '0');
    signal s_pwe  : std_logic_vector(2 downto 0) := "000";
    signal m_x    : signed(9 downto 0) := (others => '0');           -- the unit's side multiplier: m_x x m_g, there three clocks on
    signal m_g    : unsigned(5 downto 0) := (others => '0');
    signal m_a, m_b : signed(12 downto 0) := (others => '0');
    signal m_p    : signed(15 downto 0) := (others => '0');
    signal i_b    : unsigned(5 downto 0) := (others => '0');         -- a cell's light above the floor
    signal r_u, r_v : signed(8 downto 0) := (others => '0');
    signal i_su, i_sv : signed(7 downto 0) := (others => '0');
    signal b_0, b_1, b_2, b_3, b_4, b_5, b_6, o_a, o_b, o_c, e9_n : std_logic_vector(7 downto 0) := (others => '0');
    signal e1_d, e1_c : signed(8 downto 0) := (others => '0');
    signal e2_p   : signed(12 downto 0) := (others => '0');
    signal e3_l, e5_t : signed(10 downto 0) := (others => '0');
    signal e4_a, e4_b : signed(13 downto 0) := (others => '0');
    signal e6_d   : signed(11 downto 0) := (others => '0');
    signal e7_a, e7_b : signed(14 downto 0) := (others => '0');
    signal e8_s   : signed(17 downto 0) := (others => '0');
    signal f_a, g_t0, g_t1, g_ga, g_gb : unsigned(7 downto 0) := (others => '0');
    signal f_pu, f_pv : signed(6 downto 0) := (others => '0');
    signal f_x1, f_x2 : signed(10 downto 0) := (others => '0');
    signal g_d    : signed(8 downto 0) := (others => '0');
    signal g_gs   : unsigned(8 downto 0) := (others => '0');
    signal g_ya, g_gf : unsigned(10 downto 0) := (others => '0');
    signal g_rp   : unsigned(14 downto 0) := (others => '0');
    signal g_ts, g_q : signed(9 downto 0) := (others => '0');
    signal g_yb   : unsigned(11 downto 0) := (others => '0');
    signal s_rwa  : unsigned(7 downto 0) := (others => '0');
    signal s_rda, s_rdb : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rwe, s_fwe : std_logic := '0';

    -- the surfaces
    signal f_x    : unsigned(12 downto 0) := (others => '0');
    signal f_col  : unsigned(5 downto 0) := (others => '0');
    signal f_g0, f_go, f_pr, f_fst : std_logic := '0';
    signal f_oa, f_ob : unsigned(1 downto 0) := "00";
    signal f_t    : unsigned(4 downto 0) := (others => '1');
    signal s_sfa, s_sfc : unsigned(7 downto 0) := (others => '0');
    signal y_x, y_1, y_2, y_b, y_c : signed(10 downto 0) := (others => '0');
    signal y_d0, y_d2 : signed(11 downto 0) := (others => '0');
    signal y_w    : unsigned(3 downto 0) := (others => '0');
    signal y_p    : signed(14 downto 0) := (others => '0');
    signal yf_x, yf_1, yf_2, yf_b, y_cf : signed(10 downto 0) := (others => '0');
    signal yf_d0, yf_d2 : signed(11 downto 0) := (others => '0');
    signal yf_w   : unsigned(3 downto 0) := (others => '0');
    signal yf_p   : signed(14 downto 0) := (others => '0');
    type t_s14 is array (0 to 3) of signed(13 downto 0);
    type t_s16 is array (0 to 3) of signed(15 downto 0);
    type t_s17 is array (0 to 3) of signed(16 downto 0);
    signal z_q1, z_q2, z_c0, z_c1, z_c2, z_c3, z_ca, z_dq : signed(10 downto 0) := (others => '0');
    signal z_dn, z_d1, z_d2, z_d3, z_do, z_db, z_d8, z_g, z_g1 : signed(11 downto 0) := (others => '0');
    signal z_e, z_dm : signed(12 downto 0) := (others => '0');
    signal z_em, z_ds : signed(13 downto 0) := (others => '0');
    signal z_e8   : signed(9 downto 0) := (others => '0');
    signal z_sd, z_s0 : signed(16 downto 0) := (others => '0');
    signal z_v0   : signed(15 downto 0) := (others => '0');
    signal z_ld   : std_logic_vector(8 downto 1) := (others => '0');
    signal z_v    : t_s16 := (others => (others => '0'));            -- 0 the curtain, 1 the smoke, 2 its Cb, 3 its Cr
    signal z_s    : t_s17 := (others => (others => '0'));
    signal z_dd   : t_s14 := (others => (others => '0'));

    -- the pixel
    signal s_l, l2_l, l3_l, l4_l : unsigned(9 downto 0) := (others => '0');
    signal q2_r   : unsigned(6 downto 0) := (others => '0');
    signal q3_a, q3_b : signed(10 downto 0) := (others => '0');
    signal q4_g, v4_v : unsigned(7 downto 0) := (others => '0');
    signal q5_a, q5_b : signed(14 downto 0) := (others => '0');
    signal c5_a, c5_b : signed(11 downto 0) := (others => '0');
    signal q6_y   : unsigned(9 downto 0) := (others => '0');
    signal q6_c   : signed(9 downto 0) := (others => '0');
    signal v1_k   : unsigned(6 downto 0) := (others => '0');
    signal v2_a, v2_b : signed(10 downto 0) := (others => '0');
    signal s5_a, s5_b : signed(13 downto 0) := (others => '0');
    signal t5_a, t5_b : signed(14 downto 0) := (others => '0');
    signal s6_y   : unsigned(10 downto 0) := (others => '0');
    signal s6_c, y7, c7 : signed(12 downto 0) := (others => '0');
    signal y8     : unsigned(10 downto 0) := (others => '0');
    signal c8, c9, c10 : signed(11 downto 0) := (others => '0');
    signal y9_f, y10_f : unsigned(2 downto 0) := (others => '0');
    signal x10_v, y11, y12, y13 : unsigned(9 downto 0) := (others => '0');
    signal x10_i  : unsigned(5 downto 0) := (others => '0');
    signal c11_a, c11_b : signed(14 downto 0) := (others => '0');
    signal q7_c, q8_u, q8_v : signed(9 downto 0) := (others => '0');

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(4 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng   : std_logic;
    signal c_hold, c_gr, c_rdy : std_logic := '0';
    signal w_x, w_par, w_fc, w_rdy : std_logic;
    signal s_fc   : unsigned(12 downto 0) := to_unsigned(2400, 13);  -- time, 1/60 s
    -- what it hands out (their first values are those of the power-up settings)
    signal p_thr  : unsigned(9 downto 0) := to_unsigned(543, 10);    -- 0  the floor: a cell brighter than this gives off smoke
    signal p_a    : unsigned(5 downto 0) := to_unsigned(8, 6);       -- 1  how far a cell goes towards its new value in a field, of 256
    signal p_eps  : unsigned(5 downto 0) := to_unsigned(13, 6);      -- 2  what a row of smoke loses, of 128
    signal p_swk  : unsigned(5 downto 0) := to_unsigned(31, 6);      -- 3  the sway
    signal p_pa, p_pb : unsigned(5 downto 0) := (others => '0');     -- 4, 5  its two waves
    signal p_sa   : unsigned(10 downto 0) := (others => '0');        -- 6  the curtain's first layer: rows of the tile, 5.6
    signal p_sb   : unsigned(11 downto 0) := (others => '0');        -- 7  its second, 5.7
    signal p_amp  : unsigned(9 downto 0) := to_unsigned(337, 10);    -- 8  the tile's strength, 64 = 1
    signal p_rst  : unsigned(11 downto 0) := to_unsigned(1613, 12);  -- 9  the slope across, a column (2048 = a fold)
    signal p_hst  : unsigned(11 downto 0) := to_unsigned(3604, 12);  -- 10 the palette: where the wheel starts (4096 = a turn)
    signal p_hsp  : unsigned(9 downto 0) := to_unsigned(144, 10);    -- 11 how far it turns a column
    signal p_sat  : unsigned(5 downto 0) := to_unsigned(16, 6);      -- 12 how strong
    signal p_g0   : unsigned(7 downto 0) := to_unsigned(70, 8);      -- 13 the camera in the dark (256 = 1)
    signal p_k6   : unsigned(5 downto 0) := to_unsigned(59, 6);      -- 14 what its lights get more
    signal p_t0   : unsigned(9 downto 0) := to_unsigned(525, 10);    -- 15 where the lights begin
    signal p_vb   : unsigned(7 downto 0) := to_unsigned(70, 8);      -- 16 the veil between seams (128 = 1)
    signal p_vd   : unsigned(5 downto 0) := to_unsigned(28, 6);      -- 17 the seams' depth (32 = 1)
    signal p_pap  : unsigned(9 downto 0) := (others => '0');         -- 18 paper (Gel)
    signal p_swr  : unsigned(5 downto 0) := to_unsigned(15, 6);      -- 19 the sway of the curtain (16 = a fold)
    signal p_gq   : unsigned(5 downto 0) := to_unsigned(19, 6);      -- 20 the steepness of the floor's ramp (64 = 1)
    signal i_d    : signed(9 downto 0) := (others => '0');
    signal i_y    : unsigned(9 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

begin
    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_hs <= "1000"; s_wm1 <= to_unsigned(719, 11);     -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_hs <= "1000"; s_wm1 <= to_unsigned(719, 11);     -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_hs <= "0110"; s_wm1 <= to_unsigned(1279, 11);    -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_hs <= "0100"; s_wm1 <= to_unsigned(1919, 11);    -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 256 / the lines of a row of cells
                when 0          => k_dl <= to_unsigned(36, 6);
                when 4          => k_dl <= to_unsigned(18, 6);
                when 8          => k_dl <= to_unsigned(30, 6);
                when 12         => k_dl <= to_unsigned(15, 6);
                when 5 | 6 | 14 => k_dl <= to_unsigned(12, 6);
                when 1 | 2 | 10 => k_dl <= to_unsigned(16, 6);
                when others     => k_dl <= to_unsigned(8, 6);
            end case;
            s_one <= '0';
            if s_tid(2 downto 0) = "000" then                                  -- 480i, 576i: one colour a field
                s_one <= '1';
            end if;
            s_sd <= s_vc(1);
            if s_vc(1) = '1' then
                s_lc <= to_unsigned(44, 6);
                s_lb <= to_unsigned(22, 5);
            else
                s_lc <= to_unsigned(59, 6);
                s_lb <= to_unsigned(29, 5);
            end if;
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
            s1_u  <= unsigned(data_in.v(9 downto 1));  -- the hardware carries Cr on u and Cb on v
            s1_v  <= unsigned(data_in.u(9 downto 1));
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;  s2_u <= s1_u;  s2_v <= s1_v;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            if s_sw(4) = '1' then                      -- S11: colour is chosen two stages before light (see p_cam)
                s3_u <= std_logic_vector(resize(s4_ou, 9));
                s3_v <= std_logic_vector(resize(s4_ov, 9));
                s5_y <= s4_oy & "00";
            else
                s3_u <= (not s2_u(9)) & std_logic_vector(s2_u(8 downto 1));
                s3_v <= (not s2_v(9)) & std_logic_vector(s2_v(8 downto 1));
                s5_y <= s4_y;
            end if;
            s_av  <= s_av(13 downto 5) & g_avid;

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

            if g_avid = '1' and s_av(5) = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;
            end if;
            s_wp <= s_wp + 1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: three travelling waves on a 4-pixel grid, one square table shared, summed and clipped into lights.
    -- The value of the group of four that began 8 pixels ago; before that the value at the line's start.
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_y, v_x, v_r : unsigned(11 downto 0);
        variable v_q  : unsigned(7 downto 0);
        variable v_a  : unsigned(10 downto 0);
        variable v_v  : signed(9 downto 0);
        variable v_m, v_l : unsigned(6 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            -- the three phases at the line's start (1024 a period; the row count is the height)
            v_y  := shift_right(k_d, 2)(11 downto 0) + shift_right(k_d, 4)(11 downto 0);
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
                if s_sd = '1' then                                        -- (4 : 3 shows the middle: 240 units on)
                    o_vx <= to_unsigned(480, 13);
                end if;
            else
                o_vx <= o_vx + resize(s_vstep, 13);
            end if;
            -- the group in the pipe when the line starts is dropped
            if g_go = '1' then
                o_ok <= '0';
            elsif o_ph = 1 and g_avid = '1' and s_av(5) = '1' and s_x(2) = '1' then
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
                o_s <= signed('1' & f_sq6(o_t)) + 4;                      -- -(124 - sq)
            else
                o_s <= to_signed(124, 8) - signed('0' & f_sq6(o_t));
            end if;
            -- colour: a slow up-and-down along the first two waves, as sign and size
            if o_ph = 1 then
                o_ma <= (o_op(9) xor o_op(10)) & (o_op(8 downto 2) xor (6 downto 0 => not o_op(9)));
            end if;
            if o_ph = 2 then
                o_mb <= (o_op(9) xor o_op(10)) & (o_op(8 downto 2) xor (6 downto 0 => not o_op(9)));
            end if;

            if o_ph = 2 then
                o_acc <= to_signed(13, 11);
            else
                o_acc <= o_acc + resize(o_s, 11);
            end if;
            -- the light's ramp, x 1.5, clipped at 0 and 160; the wave itself stays on it as a little shading
            v_a := resize(unsigned(o_acc(9 downto 0)), 11) + resize(unsigned(o_acc(9 downto 1)), 11);
            if o_ph = 2 then
                if o_acc(10) = '1' then
                    o_r <= (others => '0');
                elsif v_a(10 downto 8) /= "000" or (v_a(7) = '1' and v_a(6 downto 5) /= "00") then
                    o_r <= to_unsigned(160, 8);
                else
                    o_r <= v_a(7 downto 0);
                end if;
                o_a8 <= resize(shift_right(o_acc, 3), 8);
            end if;

            if o_ph = 3 then
                v_m := o_ma(6 downto 0); v_n := o_ma(7);
            else
                v_m := o_mb(6 downto 0); v_n := o_mb(7);
            end if;
            if o_r(7) = '1' or v_m < o_r(6 downto 0) then v_l := v_m; else v_l := o_r(6 downto 0); end if;
            if o_ok = '1' then
                if o_ph = 3 then
                    v_v := signed(resize(o_r, 10)) + resize(o_a8, 10) + 44;
                    if v_v < 16 then
                        s4_oy <= to_unsigned(16, 8);
                    elsif v_v > 235 then
                        s4_oy <= to_unsigned(235, 8);
                    else
                        s4_oy <= unsigned(v_v(7 downto 0));
                    end if;
                    s4_ou <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
                if o_ph = 0 then
                    s4_ov <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The rings. r_lv: written with light and avid at t5, syncs at t2; read so that light and avid are at C_P - 1 in s_lvq. r_lc: colour at t3, Cb of the
    -- even pixels and Cr of the odd ones, bit 0 = odd; at C_P + 2 in s_lcq.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
        variable v_x : std_logic;
        variable v_c : std_logic_vector(8 downto 0);
    begin
        if rising_edge(clk) then
            v_x   := not s_par and not g_go;
            s_par <= v_x;
            if v_x = '0' then v_c := s3_u; else v_c := s3_v; end if;
            r_lv(to_integer(s_wp)) <= "000" & std_logic_vector(s5_y) & s_av(5) & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_P - 7)));
            r_lc(to_integer(s_wp)) <= "000000" & v_c & v_x;
            s_lcq <= r_lc(to_integer(s_wp - (C_P - 2)));
        end if;
    end process;

    -- syncs and avid go on through flip-flops
    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_hs(C_LAT - 1 downto C_P - 3) <= p_hs(C_LAT - 2 downto C_P - 4);
            p_vs(C_LAT - 1 downto C_P - 3) <= p_vs(C_LAT - 2 downto C_P - 4);
            p_av(C_LAT - 1 downto C_P) <= p_av(C_LAT - 2 downto C_P - 1);
        end if;
    end process;
    p_hs(C_P - 4) <= s_lvq(0);
    p_vs(C_P - 4) <= s_lvq(1);
    p_av(C_P - 1) <= s_lvq(2);

    ---------------------------------------------------------------------------
    -- Rows of cells: k_d = the line's place in them, row (6 bits) and 1/256. A row is taken in from the lines that cross 32, 56, 80 .. (s_one: 32,
    -- 80 ..), so its last quarter is free: there the finished row is worked out (k_cv, k_cr). k_le = the end of a line, after its cells.
    -- Then the line to come: its weights (w0, w2: the rows above and below, of 128), and the first column of the surfaces (k_pre).
    ---------------------------------------------------------------------------
    p_row : process(clk)
        variable v_d : unsigned(13 downto 0);
        variable v_a : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            k_cv <= '0';
            k_le <= p_av(C_P + 9) and not p_av(C_P + 8);
            k_go <= k_le or (u_c2 and k_top);                             -- (line 0: once the first cells are there)
            if s_fld = '1' then
                k_top <= '1';
            elsif s_av(5) = '1' then
                k_top <= '0';
            end if;
            v_d  := k_d + k_dl;
            if s_fld = '1' then
                k_d  <= resize(k_dl, 14) + 32;
                k_th <= to_unsigned(32, 8);
                k_n  <= (others => '0');
            elsif k_le = '1' then
                k_d <= v_d;
                if v_d(8) /= k_d(8) then
                    k_th <= to_unsigned(32, 8);
                    k_n  <= (others => '0');
                elsif k_sm = '1' then
                    k_n <= k_n + 1;
                    if s_one = '1' then
                        k_th <= k_th + 48;
                    else
                        k_th <= k_th + 24;
                    end if;
                end if;
                if k_sm = '1' and k_n(1 downto 0) = 3 and (k_n(2) or s_one) = '1' then
                    k_cv <= '1';
                    k_cr <= k_d(13 downto 8);
                end if;
            end if;
            k_sm <= '0';
            if k_d(7 downto 0) >= k_th and k_n(3) = '0' and (k_n(2) and s_one) = '0' then
                k_sm <= '1';
            end if;

            -- f (f + 1) / 128, rounded, a bit a clock; the other one is 127 - 2 f more
            k_pre <= '0';
            k_q   <= k_q(8 downto 0) & k_go;
            v_a   := '0' & k_a;
            if k_f(0) = '1' then
                v_a := v_a + k_d(7 downto 1);
            end if;
            if k_q(0) = '1' then
                k_a <= k_d(7) & (not k_d(7)) & k_d(6 downto 1);           -- f + 64
                k_f <= k_d(7 downto 1);
            else
                k_a <= v_a(8 downto 1);
                k_f <= '0' & k_f(6 downto 1);
            end if;
            if k_q(8) = '1' then
                k_w2 <= k_a(6 downto 0);
            end if;
            if k_q(9) = '1' then
                k_w0  <= k_w2 + ((not k_d(6 downto 1)) & '1');
                k_pre <= '1';
            end if;
            -- the three rows' places in r_sf
            k_rb <= k_d(9 downto 8);
            k_ra <= k_d(9 downto 8) - 1;
            k_rc <= k_d(9 downto 8) + 1;
            if k_d(13 downto 8) = 0 then
                k_ra <= "00";
            end if;
            if k_d(13) = '1' and k_d(8) = '1' then
                k_rc <= "01";                                             -- (row 33 is the last)
            end if;
        end if;
    end process;

    -- the curtain's rows are half as high: their weights from the lower seven bits of k_d, in the same turns
    p_rwf : process(clk)
        variable v_a : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            v_a := '0' & kf_a;
            if kf_f(0) = '1' then
                v_a := v_a + k_d(6 downto 0);
            end if;
            if k_q(0) = '1' then
                kf_a <= k_d(6) & (not k_d(6)) & k_d(5 downto 0);
                kf_f <= k_d(6 downto 0);
            else
                kf_a <= v_a(8 downto 1);
                kf_f <= '0' & kf_f(6 downto 1);
            end if;
            if k_q(8) = '1' then
                k_w2f <= kf_a(6 downto 0);
            end if;
            if k_q(9) = '1' then
                k_w0f <= k_w2f + ((not k_d(5 downto 0)) & '1');
            end if;
            k_fb <= k_d(8 downto 7);
            k_fa <= k_d(8 downto 7) - 1;
            k_fc <= k_d(8 downto 7) + 1;
            if k_d(13 downto 7) = 0 then
                k_fa <= "00";
            end if;
            if k_d(13) = '1' and k_d(8 downto 7) = "11" then
                k_fc <= "11";                                             -- (half row 67 is the last)
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells coming in. h_x = the pixel's place in them, column (6 bits) and 1/128, at C_P + 1. Pairs of pixels, 8 of them a cell and line: light, and
    -- one Cb and one Cr (h_c at C_P + 5). r_ca holds the running sums: light, Cb, Cr by column; r_ca's word of the cell being summed waits in h_q.
    ---------------------------------------------------------------------------
    p_sum : process(clk)
        variable v_s, v_n : std_logic;
        variable v_o : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P + 1
            if p_av(C_P + 1) = '0' or p_av(C_P) = '0' then
                h_x <= resize(s_hs(3 downto 1), 13);
                h_o <= '0';
            else
                h_x <= h_x + s_hs;
                h_o <= not h_o;
            end if;
            -- a pair's first pixel decides whether it is taken, and whether the cell before is complete
            case s_vc is
                when "00"   => v_s := not h_x(3);
                when "01"   => v_s := not (h_x(3) and h_x(2));
                when others => v_s := '1';
            end case;
            h_tk <= h_tk(4 downto 1) & (v_s and k_sm and p_av(C_P + 1) and not h_o);
            v_n  := '0';
            if p_av(C_P + 2) = '1' and k_sm = '1' and h_o = '0' and (p_av(C_P + 1) = '0' or h_x(7) /= h_g(0)) then
                v_n := '1';
            end if;
            h_fl <= h_fl(3 downto 1) & v_n;
            if h_o = '0' and p_av(C_P + 1) = '1' then
                h_g <= h_x(12 downto 7);
            end if;
            if v_n = '1' then
                h_gw <= h_g;
            end if;

            -- light: two pixels, then the cell's pairs; the colours one after the other
            h_a <= resize(s_l, 11) + resize(l2_l, 11);
            if h_fl(1) = '1' then
                h_sy <= (others => '0');
            elsif h_tk(2) = '1' then
                h_sy <= h_sy + h_a;
            end if;
            if h_fl(3) = '1' then
                h_su <= (others => '0');
            elsif h_tk(4) = '1' then
                h_su <= h_su + h_c;
            end if;
            if h_fl(4) = '1' then
                h_sv <= (others => '0');
            elsif h_tk(5) = '1' then
                h_sv <= h_sv + h_c;
            end if;

            -- into the running sums
            if u_cv = '1' then
                s_caa <= u_sa;
            elsif v_n = '1' then
                s_caa <= "01" & h_g;
            elsif h_fl(1) = '1' then
                s_caa <= "10" & h_gw;
            else
                s_caa <= "00" & h_g;
            end if;
            if k_n = 0 and u_cv = '0' then
                h_q <= (others => '0');
            else
                h_q <= signed(s_caq);
            end if;
            if h_fl(3) = '1' then
                v_o := h_su;
            elsif h_fl(4) = '1' then
                v_o := h_sv;
            else
                v_o := signed('0' & h_sy(13 downto 2));
            end if;
            s_cwd <= std_logic_vector(h_q + v_o);
            s_cwe <= h_fl(1) or h_fl(3) or h_fl(4);
            s_cwa <= h_fl(4) & h_fl(3) & h_gw;
        end if;
    end process;

    p_rca : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_ca(to_integer(s_cwa)) <= s_cwd;
            end if;
            s_caq <= r_ca(to_integer(s_caa));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The unit's turns. A row of the picture that has come in goes first (its sums must be read before the next row's lines begin), then the
    -- curtain's next half row, then the smoke's next row; these two are kept two rows ahead of the beam (u_g, u_h = the next to go out).
    -- A turn runs from column 0 (the first kind: from -2, to fill its window) to one past the last; u_t counts the 16 clocks of a cell.
    ---------------------------------------------------------------------------
    u_sa <= u_t(1 downto 0) & unsigned(u_cc(5 downto 0));                 -- the sums of a cell: light, Cb, Cr at clocks 0, 1, 2

    p_sch : process(clk)
    begin
        if rising_edge(clk) then
            if k_cv = '1' and c_rdy = '1' then
                u_rq <= '1';
                u_ir <= k_cr;
            end if;
            u_fq <= '0';
            if u_h <= k_d(13 downto 8) + 2 and u_h /= 34 and c_rdy = '1' then
                u_fq <= '1';
            end if;
            u_gq <= '0';
            if u_g <= k_d(13 downto 7) + 2 and u_g /= 68 and c_rdy = '1' then
                u_gq <= '1';
            end if;

            u_go <= '0';
            if u_on = '0' and u_go = '0' then
                if u_rq = '1' then
                    u_job <= "00";
                    u_r   <= '0' & u_ir;
                    u_rq  <= '0';
                    u_cv  <= '1';
                    u_go  <= '1';
                elsif u_gq = '1' then
                    u_job <= "10";
                    u_r   <= u_g;
                    u_g   <= u_g + 1;
                    u_go  <= '1';
                elsif u_fq = '1' then
                    u_job <= "01";
                    u_r   <= '0' & u_h;
                    u_h   <= u_h + 1;
                    u_go  <= '1';
                end if;
            end if;
            if s_fld = '1' then
                u_h <= (others => '0');
                u_g <= (others => '0');
            end if;

            if u_go = '1' then
                u_on <= '1';
                u_t  <= (others => '0');
                u_cw <= (others => '0');
                u_vw <= '0';
                u_bn <= (others => '0');
                if u_job = "00" then
                    u_cc <= to_signed(-2, 7);
                    u_v  <= '0';
                else
                    u_cc <= (others => '0');
                    u_v  <= '1';
                end if;
            elsif u_on = '1' then
                u_t <= u_t + 1;
                if u_t = 15 then
                    u_cc <= u_cc + 1;
                    u_cw <= unsigned(u_cc(5 downto 0));
                    u_vw <= u_v;
                    if u_cc = -1 then
                        u_v <= '1';
                    elsif unsigned(u_cc(5 downto 0)) = s_lc then
                        u_v <= '0';
                    end if;
                    if u_cc /= -2 and u_bn /= s_lc then
                        u_bn <= u_bn + 1;
                    end if;
                    if u_v = '0' and u_vw = '1' then
                        u_on <= '0';
                        u_cv <= '0';
                    end if;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The unit's work. What is asked of a plane at clock t is in u_pq at t + 3; of the cell sums, in h_q at t + 3; of the multiplier, in m_p at t + 3.
    --   a row comes in (0):  clocks 0 / 4 / 8 ask for the cell's own smoke, Cb, Cr; 1 / 5 / 9 for the same of the cell below and one on (b_0 .. b_6
    --                        = that row's cells c + 1, c, c - 1 for the three numbers). Each number then goes through nine stages, four clocks apart:
    --                        1 side - below   2 x sway   3 = what comes up (L, in quarters)   4, 5 less what is lost   6 + what the cell gives off - its
    --                        own   7, 8 x speed, + noise below the last bit   9 + its own, held in range; then written.
    --                        Beside that: the cell's light above the floor (clock 4) x the ramp's steepness (5 -> 8), its colour x that (9, 10 -> 12, 13), the next cell's sway (13 .. 2)
    --   smoke goes out (1):  the palette's colour of this column (a sine and a cosine x strength), x the smoke; + the smoke's own colour x 1.6
    --   curtain goes out (2): two rows of the tile for each layer, straight between them; first + .375 second, x strength, + the slope so far, + the sway's wave
    ---------------------------------------------------------------------------
    p_wnd : process(clk)
        variable v_k   : std_logic_vector(5 downto 0);
        variable v_ty  : unsigned(4 downto 0);
        variable v_tc  : unsigned(5 downto 0);
        variable v_q   : std_logic_vector(7 downto 0);
        variable v_ph  : unsigned(5 downto 0);
        variable v_sn  : signed(6 downto 0);
        variable v_x   : signed(9 downto 0);
        variable v_g   : unsigned(5 downto 0);
        variable v_y   : unsigned(9 downto 0);
        variable v_c   : signed(8 downto 0);
        variable v_ya, v_yb, v_d : signed(10 downto 0);
        variable v_sd  : std_logic_vector(7 downto 0);
        variable v_u   : std_logic;
        variable v_pe  : signed(16 downto 0);
        variable v_src, v_old : signed(8 downto 0);
        variable v_n   : signed(9 downto 0);
        variable v_col : unsigned(5 downto 0);
        variable v_b   : unsigned(7 downto 0);
        variable v_gl  : signed(8 downto 0);
        variable v_ph10 : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            v_k  := u_job & std_logic_vector(u_t);
            u_lf <= u_lf(14 downto 0) & (u_lf(15) xor u_lf(13) xor u_lf(12) xor u_lf(10));

            -- a turn begins: where it starts
            if u_go = '1' then
                if s_sw(1) = '0' then                                     -- the row the smoke comes from: below (S8: above); none past the edge
                    u_rb <= u_r(5 downto 0) + 1;
                else
                    u_rb <= u_r(5 downto 0) + 63;
                end if;
                u_zr <= '0';
                if (s_sw(1) = '0' and u_r(5 downto 0) = 33) or (s_sw(1) = '1' and u_r(5 downto 0) = 0) then
                    if u_job = "01" then
                        u_rb <= u_r(5 downto 0);                          -- (the picture shows the edge row once more,
                    else
                        u_zr <= '1';                                      --  and nothing comes in from outside)
                    end if;
                end if;
                u_pha <= p_pa + (u_r(3 downto 0) & "00");
                u_phb <= p_pb + u_r(5 downto 0) + (u_r(4 downto 0) & '0');
                u_hac <= p_hst;
                g_ya  <= (u_r(5 downto 0) & "00000") + p_sa;                -- first layer: half a row of the tile a row of the curtain
                g_yb  <= (u_r(5 downto 0) & "000000") + p_sb;               -- second: the same, in its own place
                g_rp  <= (others => '0');
                u_tc  <= (others => '0');
                if s_sd = '1' then                                        -- (4 : 3 shows the middle: 7.5 columns on)
                    g_rp <= p_rst & "000";
                    u_tc <= to_unsigned(8, 6);
                end if;
            elsif u_t = 15 then
                u_hac <= u_hac + p_hsp;
                u_tc  <= u_tc + 1;
                g_rp  <= g_rp + p_rst;
            end if;
            if u_t = 12 then
                u_pha <= u_pha + 3;
                u_phb <= u_phb - 2;
            end if;

            -- the planes: asking
            s_prz <= '0';
            case u_job is
                when "00" =>
                    s_prp <= std_logic_vector(u_t(3 downto 2));
                    if u_t(0) = '0' then
                        s_pra <= f_la(u_r(5 downto 0), unsigned(u_cc(5 downto 0)));
                    else
                        s_pra <= f_la(u_rb, u_bn);
                        s_prz <= u_zr;
                    end if;
                when "01" =>
                    s_prp <= std_logic_vector(u_t(1 downto 0));
                    s_pra <= f_la(u_rb, unsigned(u_cc(5 downto 0)));
                    s_prz <= u_zr;
                when others =>
                    s_prp <= "11";
                    if u_t(1) = '0' then
                        v_ty := g_ya(10 downto 6);
                        v_tc := u_tc;
                    else
                        v_ty := g_yb(11 downto 7);
                        v_tc := u_tc + 37;
                    end if;
                    if u_t(0) = '1' then
                        v_ty := v_ty + 1;
                    end if;
                    s_pra <= v_ty & v_tc;
            end case;
            -- and getting
            s_prq <= s_prp;
            s_pry <= s_prz;
            case s_prq is
                when "00"   => v_q := s_q0;
                when "01"   => v_q := s_q1;
                when "10"   => v_q := s_q2;
                when others => v_q := s_q3;
            end case;
            if s_pry = '1' then
                v_q := (others => '0');
            end if;
            u_pq <= v_q;

            -- one sine table
            case v_k is
                when "001101" => v_ph := u_pha;
                when "001110" => v_ph := u_phb;
                when "010000" => v_ph := u_hac(11 downto 6) + 16;
                when others   => v_ph := u_hac(11 downto 6);
            end case;
            v_sn := f_sin(v_ph);
            u_sn <= v_sn;
            if u_t = 14 then
                u_sn2 <= resize(u_sn, 8) + resize(v_sn, 8);
            end if;

            -- one multiplier
            v_x := (others => '-');
            v_g := (others => '-');
            case v_k is
                when "001111"            => v_x := resize(u_sn2, 10);    v_g := p_swk;
                when "000101"            => v_x := i_d;                  v_g := p_gq;
                when "001001"            => v_x := resize(r_u, 10);      v_g := i_b;
                when "001010"            => v_x := resize(r_v, 10);      v_g := i_b;
                when "010001" | "010010" => v_x := resize(u_sn, 10);     v_g := p_sat;
                when "010101"            => v_x := resize(f_pu, 10);     v_g := f_a(7 downto 2);
                when "010110"            => v_x := resize(f_pv, 10);     v_g := f_a(7 downto 2);
                when "010111"            => v_x := resize(r_u, 10);      v_g := to_unsigned(52, 6);
                when "011000"            => v_x := resize(r_v, 10);      v_g := to_unsigned(52, 6);
                when "100101"            => v_x := resize(g_d, 10);      v_g := g_ya(5 downto 0);
                when "100111"            => v_x := resize(g_d, 10);      v_g := g_yb(6 downto 1);
                when "101000"            => v_x := g_ts;                 v_g := '0' & unsigned(g_ts(8 downto 4) xor (4 downto 0 => not g_ts(9)));
                when "101110"            => v_x := g_q;                  v_g := p_swr;
                when "101100"            => v_x := f_s(g_gs);            v_g := p_amp(9 downto 4);
                when "101101"            => v_x := f_s(g_gs);            v_g := "00" & p_amp(3 downto 0);
                when others              => null;
            end case;
            m_x <= v_x;
            m_g <= v_g;
            m_a <= f_mul(m_x, m_g(2 downto 0));
            m_b <= f_mul(m_x, m_g(5 downto 3));
            m_p <= resize(m_a, 16) + shift_left(resize(m_b, 16), 3);

            -- a row comes in: the cell's light and colour
            if s_one = '1' then
                v_y := unsigned(h_q(13 downto 4));
                v_c := h_q(13 downto 5);
            else
                v_y := unsigned(h_q(14 downto 5));
                v_c := h_q(14 downto 6);
            end if;
            i_y <= v_y;                                                   -- (the light: a clock later, clock 4)
            if s_sw(3) = '0' then                                         -- S10: the dark gives off the smoke
                v_ya := f_s(i_y);
                v_yb := f_s(p_thr);
            else
                v_ya := f_s(p_thr);
                v_yb := f_s(i_y);
            end if;
            v_d := v_ya - v_yb;
            if s_fld = '1' then
                p_hi <= u_mx;
                p_lo <= u_mn;
                u_mx <= (others => '0');
                u_mn <= (others => '1');
            elsif v_k = "000100" and u_v = '1' then
                if i_y > u_mx then u_mx <= i_y; end if;
                if i_y < u_mn then u_mn <= i_y; end if;
            end if;
            if u_job = "00" then
                if u_t = 4 then                                           -- how far over the floor, x the ramp's steepness (set by the scene's range)
                    if v_d(10) = '1' then
                        i_d <= (others => '0');
                    elsif v_d(9) = '1' then
                        i_d <= to_signed(511, 10);
                    else
                        i_d <= v_d(9 downto 0);
                    end if;
                end if;
                if u_t = 8 then
                    if m_p(14 downto 12) /= "000" then
                        i_b <= (others => '1');
                    else
                        i_b <= unsigned(m_p(11 downto 6));
                    end if;
                end if;
                if u_t = 4 then r_u <= v_c; end if;
                if u_t = 5 then r_v <= v_c; end if;
                if u_t = 12 then i_su <= m_p(14 downto 7); end if;
                if u_t = 13 then i_sv <= m_p(14 downto 7); end if;
                if u_t = 2 then                                           -- the sway of this cell: which side, how much (of 16)
                    u_fn <= m_p(15);
                    u_f4 <= unsigned(m_p(12 downto 9) xor (3 downto 0 => m_p(15)));
                end if;
            end if;

            -- the row below passes by; the cell's own values wait
            if u_t(1 downto 0) = 0 and u_t(3 downto 2) /= 0 then
                b_0 <= u_pq; b_1 <= b_0; b_2 <= b_1; b_3 <= b_2; b_4 <= b_3; b_5 <= b_4; b_6 <= b_5;
            end if;
            if u_t(1 downto 0) = 3 then
                o_a <= u_pq; o_b <= o_a; o_c <= o_b;
            end if;

            -- the nine stages
            case u_t(1 downto 0) is
                when "01" =>
                    -- 1 (clocks 5, 9, 13)
                    v_u := '0';
                    if u_t(3 downto 2) = 1 then v_u := '1'; end if;
                    if u_fn = '0' then v_sd := b_0; else v_sd := b_6; end if;
                    e1_d <= f_x9(v_sd, v_u) - f_x9(b_3, v_u);
                    e1_c <= f_x9(b_3, v_u);
                    -- 5
                    v_pe := resize(e4_a, 17) + shift_left(resize(e4_b, 17), 3);
                    e5_t <= e3_l - resize(v_pe(16 downto 7), 11);
                    -- 9 (clocks 13, 1, 5)
                    v_u := '0';
                    if u_t(3 downto 2) = 3 then v_u := '1'; end if;
                    v_n := resize(f_x9(o_c, v_u), 10) + resize(e8_s(17 downto 10), 10);
                    e9_n <= std_logic_vector(v_n(7 downto 0));
                    if v_u = '1' then
                        if v_n(9) = '1' then
                            e9_n <= (others => '0');
                        elsif v_n(8) = '1' then
                            e9_n <= (others => '1');
                        end if;
                    elsif v_n(9) = '0' and v_n(8 downto 7) /= "00" then
                        e9_n <= "01111111";
                    elsif v_n(9) = '1' and v_n(8 downto 7) /= "11" then
                        e9_n <= "10000001";
                    end if;
                when "10" =>
                    -- 2
                    e2_p <= f_mul(e1_d, u_f4);
                    -- 6 (clocks 10, 14, 2)
                    v_u := '0';
                    case u_t(3 downto 2) is
                        when "10"   => v_src := signed(std_logic_vector'('0' & std_logic_vector(i_b) & "00")); v_u := '1';
                        when "11"   => v_src := resize(i_su, 9);
                        when others => v_src := resize(i_sv, 9);
                    end case;
                    v_old := f_x9(o_b, v_u);
                    e6_d  <= resize(e5_t, 12) + resize(v_src, 12) - shift_left(resize(v_old, 12), 2);
                when "11" =>
                    -- 3
                    e3_l <= shift_left(resize(e1_c, 11), 2) + resize(e2_p(12 downto 2), 11);
                    -- 7
                    e7_a <= f_mul(e6_d, p_a(2 downto 0));
                    e7_b <= f_mul(e6_d, p_a(5 downto 3));
                when others =>
                    -- 4
                    e4_a <= f_mul(e3_l, p_eps(2 downto 0));
                    e4_b <= f_mul(e3_l, p_eps(5 downto 3));
                    -- 8
                    e8_s <= resize(e7_a, 18) + shift_left(resize(e7_b, 18), 3) + signed(resize(unsigned(u_lf(9 downto 0)), 18));
            end case;
            -- written (clocks 14, 2, 6): this cell's smoke, the cell before's colours
            s_pwe <= "000";
            v_col := u_cw;
            if u_t(3 downto 2) = 3 then
                v_col := unsigned(u_cc(5 downto 0));
            end if;
            if u_job = "00" and u_on = '1' and u_t(1 downto 0) = 2 then
                case u_t(3 downto 2) is
                    when "11"   => s_pwe(0) <= u_v;
                    when "00"   => s_pwe(1) <= u_vw;
                    when "01"   => s_pwe(2) <= u_vw;
                    when others => null;
                end case;
            end if;
            s_pwa <= f_la(u_r(5 downto 0), v_col);
            s_pwd <= e9_n;

            -- smoke goes out
            if u_job = "01" then
                if u_t = 3 then f_a <= unsigned(u_pq); end if;
                if u_t = 4 then
                    r_u  <= resize(signed(u_pq), 9);
                    f_pu <= m_p(12 downto 6);
                end if;
                if u_t = 5 then
                    r_v  <= resize(signed(u_pq), 9);
                    f_pv <= m_p(12 downto 6);
                end if;
                if u_t = 8 then f_x1 <= resize(m_p(12 downto 3), 11); end if;
                if u_t = 9 then f_x2 <= resize(m_p(12 downto 3), 11); end if;
                if u_t = 10 then f_x1 <= f_x1 + resize(m_p(13 downto 5), 11); end if;
                if u_t = 11 then f_x2 <= f_x2 + resize(m_p(13 downto 5), 11); end if;
            end if;
            s_rwe <= '0';
            if v_k = "011100" and u_on = '1' then
                s_rwe <= u_v;
            end if;
            s_rda <= std_logic_vector(f_x1(4 downto 0)) & "00" & std_logic_vector(f_a) & '0';
            s_rdb <= std_logic_vector(f_x2(10 downto 1)) & std_logic_vector(f_x1(10 downto 5));

            -- curtain goes out
            if u_job = "10" then
                if u_t = 3 then g_t0 <= unsigned(u_pq); end if;
                if u_t = 5 then g_t1 <= unsigned(u_pq); end if;
                v_b := g_t1;
                if u_t = 4 then
                    v_b := g_t0;
                end if;
                if u_t = 4 or u_t = 6 then
                    g_d <= f_s(unsigned(u_pq)) - f_s(v_b);
                end if;
                v_gl := f_s(g_t1) + m_p(14 downto 6);
                if u_t = 8 then
                    v_gl := f_s(g_t0) + m_p(14 downto 6);
                    g_ga <= unsigned(v_gl(7 downto 0));
                end if;
                if u_t = 10 then g_gb <= unsigned(v_gl(7 downto 0)); end if;
                if u_t = 11 then
                    g_gs <= resize(g_ga, 9) + resize(g_gb(7 downto 2), 9) + resize(g_gb(7 downto 3), 9);
                end if;
                -- the sway: one long wave across the first layer's rows (1024 = a turn, a turn also every 32 columns), t (1 - |t|), x its strength
                if u_t = 7 then
                    v_ph10 := g_ya(10 downto 1) + (u_tc(4 downto 0) & "00000");
                    g_ts   <= signed((not v_ph10(9)) & std_logic_vector(v_ph10(8 downto 0)));
                end if;
                if u_t = 11 then g_q <= m_p(12 downto 3); end if;
                -- the fold number, 128 = a fold: slope so far + tile x strength (64 = 1) + sway
                if u_t = 15 then g_gf <= g_rp(14 downto 4) + unsigned(m_p(12 downto 2)); end if;
                if u_t = 0 then g_gf <= g_gf + unsigned(resize(m_p(12 downto 6), 11)); end if;
                if u_t = 1 then g_gf <= g_gf + unsigned(resize(m_p(15 downto 6), 11)); end if;
            end if;
            s_fwe <= '0';
            if v_k = "100001" and u_on = '1' then
                s_fwe <= u_vw;
            end if;
            if u_job = "01" then
                s_rwa <= u_r(1 downto 0) & unsigned(u_cc(5 downto 0));
            else
                s_rwa <= u_r(1 downto 0) & u_cw;
            end if;
        end if;
    end process;

    -- the first cells of a row are out: the top line may be made ready (p_row)
    p_uc2 : process(clk)
    begin
        if rising_edge(clk) then
            u_c2 <= '0';
            if (s_rwe = '1' or s_fwe = '1') and s_rwa(5 downto 0) = 2 then
                u_c2 <= '1';
            end if;
        end if;
    end process;

    p_rp0 : process(clk)
    begin
        if rising_edge(clk) then
            if s_pwe(0) = '1' then
                r_p0(to_integer(s_pwa)) <= s_pwd;
            end if;
            s_q0 <= r_p0(to_integer(s_pra));
        end if;
    end process;
    p_rp1 : process(clk)
    begin
        if rising_edge(clk) then
            if s_pwe(1) = '1' then
                r_p1(to_integer(s_pwa)) <= s_pwd;
            end if;
            s_q1 <= r_p1(to_integer(s_pra));
        end if;
    end process;
    p_rp2 : process(clk)
    begin
        if rising_edge(clk) then
            if s_pwe(2) = '1' then
                r_p2(to_integer(s_pwa)) <= s_pwd;
            end if;
            s_q2 <= r_p2(to_integer(s_pra));
        end if;
    end process;
    p_rtl : process(clk)
    begin
        if rising_edge(clk) then
            s_q3 <= r_tl(to_integer(s_pra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- What a pixel reads: r_sa, r_sb = four rows of cells (three in use, one coming in), three numbers of 11 bits a cell: the smoke x 2, its Cb and
    -- Cr with the palette's colour (the last one's lowest bit is lost); r_sc = four half rows of the curtain, 11 bits that go round.
    -- p_vgo: in cell g the next column, g + 1, is worked out for this line: f_t clocks after f_go. (A cell is only 16 clocks long at SD: there the end
    -- of one column runs beside the start of the next.) Before a line column 0.
    ---------------------------------------------------------------------------
    p_rsf : process(clk)
    begin
        if rising_edge(clk) then
            if s_rwe = '1' then
                r_sa(to_integer(s_rwa)) <= s_rda;
            end if;
            s_saq <= r_sa(to_integer(s_sfa));
        end if;
    end process;

    p_rsg : process(clk)
    begin
        if rising_edge(clk) then
            if s_rwe = '1' then
                r_sb(to_integer(s_rwa)) <= s_rdb;
            end if;
            s_sbq <= r_sb(to_integer(s_sfa));
        end if;
    end process;

    p_rsc : process(clk)
    begin
        if rising_edge(clk) then
            if s_fwe = '1' then
                r_sc(to_integer(s_rwa)) <= "00000" & std_logic_vector(g_gf);
            end if;
            s_scq <= r_sc(to_integer(s_sfc));
        end if;
    end process;

    p_vgo : process(clk)
        variable v_x : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            v_x  := f_x + s_hs;
            f_g0 <= '0';
            if s_av(5) = '1' and s_av(6) = '0' then
                f_x   <= resize(s_hs(3 downto 1), 13);
                f_col <= to_unsigned(1, 6);
                f_g0  <= '1';
                f_pr  <= '0';
                f_fst <= '1';
            elsif s_av(5) = '1' then
                f_x <= v_x;
                if v_x(7) /= f_x(7) then
                    f_g0  <= '1';
                    f_fst <= '0';
                    if f_col /= s_lc then
                        f_col <= f_col + 1;
                    end if;
                end if;
            elsif k_pre = '1' then
                f_g0  <= '1';
                f_pr  <= '1';
                f_fst <= '1';
                f_col <= (others => '0');
            end if;
            f_go <= f_g0;
            if f_g0 = '1' then
                f_oa <= f_x(2 downto 1);                                  -- 720p: a cell starts between two pixels, by thirds
            end if;
            if f_go = '1' then
                f_t <= to_unsigned(1, 5);
            elsif f_t /= 31 then
                f_t <= f_t + 1;
            end if;
            if f_t = 12 then
                f_ob <= f_oa;
            end if;

            case f_t(1 downto 0) is
                when "01"   => s_sfa <= k_ra & f_col;
                when "10"   => s_sfa <= k_rb & f_col;
                when others => s_sfa <= k_rc & f_col;
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Down: b + ((a - b) w0 + (c - b) w2) / 256 of the rows a, b, c; one number after the other, 4 clocks each, two bits of the weights a clock
    ---------------------------------------------------------------------------
    p_ver : process(clk)
        variable v_t : unsigned(3 downto 0);
        variable v_p : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            v_t := f_t(3 downto 0) + 1;
            case v_t(3 downto 2) is
                when "01"   => y_x <= signed(s_saq(10 downto 0));
                when "10"   => y_x <= signed(std_logic_vector'(s_sbq(5 downto 0) & s_saq(15 downto 11)));
                when others => y_x <= signed(std_logic_vector'(s_sbq(15 downto 6) & '0'));
            end case;
            y_1 <= y_x;
            y_2 <= y_1;
            if f_t(1 downto 0) = 2 then
                y_d0 <= resize(y_2, 12) - resize(y_1, 12);
                y_d2 <= resize(y_x, 12) - resize(y_1, 12);
            end if;
            if f_t(1 downto 0) = 3 then
                y_b <= y_2;
            end if;
            case f_t(1 downto 0) is                                       -- (the digits of the clock after this one)
                when "10"   => y_w <= k_w2(1 downto 0) & k_w0(1 downto 0);
                when "11"   => y_w <= k_w2(3 downto 2) & k_w0(3 downto 2);
                when "00"   => y_w <= k_w2(5 downto 4) & k_w0(5 downto 4);
                when others => y_w <= '0' & k_w2(6) & '0' & k_w0(6);
            end case;
            if f_t(1 downto 0) = 3 then v_p := (others => '0'); else v_p := shift_right(y_p, 2); end if;
            if y_w(0) = '1' then v_p := v_p + y_d0; end if;
            if y_w(1) = '1' then v_p := v_p + shift_left(resize(y_d0, 15), 1); end if;
            if y_w(2) = '1' then v_p := v_p + y_d2; end if;
            if y_w(3) = '1' then v_p := v_p + shift_left(resize(y_d2, 15), 1); end if;
            y_p <= v_p;
            if f_t(1 downto 0) = 3 then
                y_c <= y_b + signed(y_p(12 downto 2));
            end if;
        end if;
    end process;

    -- the same for the curtain, from its own rows and weights; the differences go the short way round. Its value stands from f_t = 12 on
    p_vfo : process(clk)
        variable v_p : signed(14 downto 0);
        variable v_e : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            case f_t(1 downto 0) is
                when "01"   => s_sfc <= k_fa & f_col;
                when "10"   => s_sfc <= k_fb & f_col;
                when others => s_sfc <= k_fc & f_col;
            end case;
            yf_x <= signed(s_scq(10 downto 0));
            yf_1 <= yf_x;
            yf_2 <= yf_1;
            if f_t(1 downto 0) = 2 then
                v_e   := yf_2 - yf_1;
                yf_d0 <= resize(v_e, 12);
                v_e   := yf_x - yf_1;
                yf_d2 <= resize(v_e, 12);
            end if;
            if f_t(1 downto 0) = 3 then
                yf_b <= yf_2;
            end if;
            case f_t(1 downto 0) is
                when "10"   => yf_w <= k_w2f(1 downto 0) & k_w0f(1 downto 0);
                when "11"   => yf_w <= k_w2f(3 downto 2) & k_w0f(3 downto 2);
                when "00"   => yf_w <= k_w2f(5 downto 4) & k_w0f(5 downto 4);
                when others => yf_w <= '0' & k_w2f(6) & '0' & k_w0f(6);
            end case;
            if f_t(1 downto 0) = 3 then v_p := (others => '0'); else v_p := shift_right(yf_p, 2); end if;
            if yf_w(0) = '1' then v_p := v_p + yf_d0; end if;
            if yf_w(1) = '1' then v_p := v_p + shift_left(resize(yf_d0, 15), 1); end if;
            if yf_w(2) = '1' then v_p := v_p + yf_d2; end if;
            if yf_w(3) = '1' then v_p := v_p + shift_left(resize(yf_d2, 15), 1); end if;
            yf_p <= v_p;
            if f_t = 11 then
                y_cf <= yf_b + signed(yf_p(12 downto 2));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Across: in a cell the value goes up by the slope, the slope by a constant; all three are set anew at its start, so nothing adds up along a line.
    -- N pixels a cell, d = this column less the one before, e = the next d less this one:  value C - d / 2 (z_v, 11.5 bits), slope d / N + e / N^2
    -- (z_s, 1 / 512), step e / N^2. The four numbers take turns, a clock apart: the curtain at f_t = 18, then smoke, Cb, Cr.
    ---------------------------------------------------------------------------
    p_hor : process(clk)
        variable v_a, v_f : std_logic;
        variable v_n : signed(10 downto 0);
        variable v_d : signed(11 downto 0);
        variable v_s : signed(16 downto 0);
        variable v_v : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            v_a := '0';
            if (f_t(4) = '1' or (s_sd = '1' and f_fst = '0')) and f_t(3 downto 0) >= 2 and f_t(3 downto 0) <= 5 then
                v_a := '1';                                               -- f_t = 18 .. 21 (a cell has at least 21 clocks at 720p, 16 at SD)
            end if;
            v_f := '0';
            if f_t(3 downto 0) = 2 then
                v_f := '1';
            end if;
            -- the new columns wait: smoke in z_q2, Cb in z_q1; Cr comes from y_c just in time
            if f_t(1 downto 0) = 0 then
                z_q1 <= y_c;
            end if;
            if f_t(1 downto 0) = 3 then
                z_q2 <= z_q1;
            elsif v_a = '1' and f_t(1 downto 0) = 0 then
                z_q2 <= y_c;
            end if;
            if v_a = '1' then
                if v_f = '1' then v_n := y_cf; else v_n := z_q2; end if;
                z_c0 <= v_n;
                z_c1 <= z_c0;
                z_c2 <= z_c1;
                z_c3 <= z_c2;
                z_d1 <= z_dn;
                z_d2 <= z_d1;
                z_d3 <= z_d2;
                v_d  := resize(v_n, 12) - resize(z_c3, 12);
                if v_f = '1' then
                    v_d(11) := v_d(10);                                   -- the curtain goes round: the short way
                end if;
                if f_pr = '1' then
                    z_dn <= (others => '0');
                else
                    z_dn <= v_d;
                end if;
            end if;
            z_ld <= z_ld(7 downto 1) & (v_a and v_f);
            z_ca <= z_c3;
            z_do <= z_d3;
            -- 22
            z_e  <= resize(z_dn, 13) - resize(z_do, 13);
            z_g  <= signed(z_ca & '0') - z_do;
            z_db <= z_do;
            -- 23
            case s_vc is
                when "00"   => z_em <= resize(shift_right(z_e, 1), 14); z_dm <= resize(z_db, 13);
                when "01"   => z_em <= resize(z_e, 14);                 z_dm <= resize(z_db, 13);
                when others => z_em <= z_e & '0';                       z_dm <= z_db & '0';
            end case;
            z_e8 <= z_e(12 downto 3);
            z_d8 <= z_db;
            z_dq <= z_db(11 downto 1) xor (10 downto 0 => not f_ob(1));
            if s_vc /= "01" then
                z_e8 <= (others => '0');
                z_d8 <= (others => '0');
            end if;
            if s_vc /= "01" or f_ob = "01" then
                z_dq <= (others => '0');
            end if;
            z_g1 <= z_g;
            -- 24
            z_ds <= z_em + z_e8;
            z_sd <= signed'(z_dm & "0000") + shift_left(resize(z_d8, 17), 3);
            z_v0 <= signed'(z_g1 & "0000") + z_dq;
            -- 25
            z_s0 <= z_sd + z_ds;

            for c in 0 to 3 loop
                v_s := z_s(c);
                v_v := (z_v(c) & '1') + resize(v_s(16 downto 3), 17);     -- (rounded)
                if z_ld(4 + c) = '1' then
                    z_v(c)  <= z_v0;
                    z_dd(c) <= z_ds;
                else
                    z_v(c) <= v_v(16 downto 1);
                end if;
                if z_ld(5 + c) = '1' then
                    z_s(c) <= z_s0;
                else
                    z_s(c) <= v_s + z_dd(c);
                end if;
            end loop;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- A pixel. The picture: light x strength, the strength growing over the lights (q4_g; the colour gets the same, a pixel ahead of the light, so
    -- that both colours of the first pixel are there). The curtain's place in its fold -> a seam's light (table) x depth, on or off the veil's
    -- ground (S7). Smoke and its colour of this pixel's kind (Cb on even pixels, Cr on odd) x veil. Light: picture + smoke; Gel: paper - smoke.
    -- Then the curve: its value and step for the light, the step also the colour's strength.
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_d  : signed(10 downto 0);
        variable v_k  : signed(13 downto 0);
        variable v_y  : signed(18 downto 0);
        variable v_c  : signed(15 downto 0);
        variable v_v  : signed(13 downto 0);
        variable v_x  : std_logic_vector(9 downto 0);
        variable v_w  : signed(10 downto 0);
        variable v_a  : unsigned(8 downto 0);
        variable v_cc : signed(10 downto 0);
        variable v_s  : signed(17 downto 0);
        variable v_m  : signed(18 downto 0);
        variable v_z  : std_logic_vector(12 downto 0);
        variable v_t  : signed(13 downto 0);
        variable v_i  : signed(9 downto 0);
        variable v_e  : signed(17 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            l_y <= unsigned(s_lvq(12 downto 3));                          -- C_P
            -- C_P + 1: black = 0
            s_l <= (l_y(9 downto 6) - 1) & l_y(5 downto 0);
            if l_y(9 downto 6) = 0 then
                s_l <= (others => '0');
            end if;
            -- + 2: how far into the lights, 0 .. 127 over 256 steps of light
            l2_l <= s_l;
            v_d  := f_s(s_l) - f_s(p_t0);
            if v_d(10) = '1' then
                q2_r <= (others => '0');
            elsif v_d(9 downto 8) /= "00" then
                q2_r <= (others => '1');
            else
                q2_r <= unsigned(v_d(7 downto 1));
            end if;
            -- + 3, + 4: the camera's strength here, 256 = 1
            l3_l <= l2_l;
            q3_a <= f_mul(f_s(q2_r), p_k6(2 downto 0));
            q3_b <= f_mul(f_s(q2_r), p_k6(5 downto 3));
            l4_l <= l3_l;
            v_k  := resize(q3_a, 14) + shift_left(resize(q3_b, 14), 3);
            q4_g <= p_g0 + unsigned(v_k(13 downto 6));
            -- + 5, + 6: the picture's light (797 = 1) and colour
            q5_a <= f_mul(f_s(l4_l), q4_g(3 downto 0));
            q5_b <= f_mul(f_s(l4_l), q4_g(7 downto 4));
            c5_a <= f_mul(h_p, q4_g(4 downto 2));
            c5_b <= f_mul(h_p, q4_g(7 downto 5));
            v_y  := resize(q5_a, 19) + shift_left(resize(q5_b, 19), 4);
            q6_y <= unsigned(v_y(17 downto 8));
            v_c  := resize(c5_a, 16) + shift_left(resize(c5_b, 16), 3);
            q6_c <= v_c(14 downto 5) - resize(v_c(14 downto 7), 10);     -- (x .75)

            -- the live colour: Cb with the even pixel, Cr with the odd one
            h_p   <= signed(s_lcq(9 downto 1));
            h_par <= h_par(7 downto 0) & s_lcq(0);
            h_p1  <= h_p;
            h_c   <= h_p1;                                                -- C_P + 5 (p_sum)

            -- the veil. C_P + 1: the seam's light; + 3, + 4: x depth, on the ground or off it, 128 = 1
            s_vq <= r_vl(to_integer(unsigned(z_v(0)(11 downto 5))));
            v1_k <= unsigned(s_vq(6 downto 0));
            v2_a <= f_mul(f_s(v1_k), p_vd(2 downto 0));
            v2_b <= f_mul(f_s(v1_k), p_vd(5 downto 3));
            v_v  := resize(v2_a, 14) + shift_left(resize(v2_b, 14), 3);
            v_n  := s_sw(0);
            v_x  := ('0' & std_logic_vector(v_v(13 downto 5))) xor (9 downto 0 => v_n);
            v_w  := signed(std_logic_vector'("00" & std_logic_vector(p_vb) & '1')) + signed(std_logic_vector'(v_x & v_n));
            if v_w(10) = '1' then
                v4_v <= (others => '0');
            elsif v_w(9) = '1' then
                v4_v <= (others => '1');
            else
                v4_v <= unsigned(v_w(8 downto 1));
            end if;
            -- + 5, + 6: smoke x veil
            -- (held at both ends: at 720p the surface across runs up to 8 past its columns where they bend sharply, and full smoke is 510 of 511)
            v_a := unsigned(z_v(1)(13 downto 5));
            if z_v(1)(15) = '1' then
                v_a := (others => '0');
            elsif z_v(1)(14) = '1' then
                v_a := (others => '1');
            end if;
            if h_par(0) = '0' then
                v_cc := z_v(2)(15 downto 5);
            else
                v_cc := z_v(3)(15 downto 5);
            end if;
            s5_a <= f_mul(f_s(v_a), v4_v(3 downto 0));
            s5_b <= f_mul(f_s(v_a), v4_v(7 downto 4));
            t5_a <= f_mul(v_cc, v4_v(3 downto 0));
            t5_b <= f_mul(v_cc, v4_v(7 downto 4));
            v_s  := resize(s5_a, 18) + shift_left(resize(s5_b, 18), 4);
            s6_y <= unsigned(v_s(16 downto 6));
            v_m  := resize(t5_a, 19) + shift_left(resize(t5_b, 19), 4);
            s6_c <= v_m(18 downto 6);
            -- + 7, + 8: together (S9 Gel: the same sum on the negative: paper - picture + smoke, turned over after the curve)
            v_n := s_sw(2);
            v_z := ("000" & std_logic_vector(q6_y)) xor (12 downto 0 => v_n);
            v_t := signed(std_logic_vector'("00" & std_logic_vector(s6_y) & '1')) + signed(std_logic_vector'(v_z & v_n));
            y7  <= v_t(13 downto 1) + signed(resize(p_pap, 13));
            c7  <= resize(q6_c, 13) + s6_c;
            if y7(12) = '1' then
                y8 <= (others => '0');
            elsif y7(11) = '1' then
                y8 <= (others => '1');
            else
                y8 <= unsigned(y7(10 downto 0));
            end if;
            c8 <= c7(11 downto 0);
            if c7(12) = '0' and c7(11) = '1' then
                c8 <= to_signed(2047, 12);
            elsif c7(12) = '1' and c7(11) = '0' then
                c8 <= to_signed(-2047, 12);
            end if;
            -- + 9, + 10: the curve
            s_xq  <= r_xp(to_integer(y8(10 downto 3)));
            y9_f  <= y8(2 downto 0);
            c9    <= c8;
            x10_v <= unsigned(s_xq(15 downto 6));
            x10_i <= unsigned(s_xq(5 downto 0));
            y10_f <= y9_f;
            c10   <= c9;
            -- + 11, + 12
            v_i   := f_mul(f_s(x10_i), y10_f);
            y11   <= x10_v + unsigned(v_i(8 downto 4));
            c11_a <= f_mul(c10, x10_i(2 downto 0));
            c11_b <= f_mul(c10, x10_i(5 downto 3));
            y12   <= y11 xor (9 downto 0 => s_sw(2));
            v_e   := resize(c11_a, 18) + shift_left(resize(c11_b, 18), 3);
            q7_c  <= v_e(13 downto 4);
            if v_e(17 downto 4) > 440 then
                q7_c <= to_signed(440, 10);
            elsif v_e(17 downto 4) < -440 then
                q7_c <= to_signed(-440, 10);
            end if;
            -- + 13: the two colours, each kept for two pixels
            y13 <= y12;
            if p_av(C_P + 11) = '1' then
                if h_par(8) = '0' then
                    q8_u <= q7_c;
                else
                    q8_v <= q7_c;
                end if;
            end if;
            -- + 14 = C_E
            s_ey <= y13;
            s_eu <= q8_u;
            s_ev <= q8_v;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32 or 30) or a shift (2 a place) runs. Starts over at every field start.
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

    c_ad(C_PMA - 1 downto 5) <= unsigned(c_ir(C_PMA - 1 downto 5));
    c_ad(4 downto 2) <= unsigned(c_ir(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => c_ir(11) and c_ir(10))));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
    c_hold  <= '0';
    c_gr    <= '0';
    c_ra    <= c_ad when c_ph(1) = '1' else c_pc;

    p_cpu : process(clk)
        variable v_m : std_logic_vector(15 downto 0);
        variable v_s : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- numbers from outside (.in)
            case to_integer(c_ad(3 downto 0)) is
                when 0      => c_in <= '0' & registers_in(0) & "00000";
                when 1      => c_in <= '0' & registers_in(1) & "00000";
                when 2      => c_in <= '0' & registers_in(2) & "00000";
                when 3      => c_in <= '0' & registers_in(3) & "00000";
                when 4      => c_in <= '0' & registers_in(4) & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= s_sw(0) & "000000000000000";
                when 9      => c_in <= s_sw(1) & "000000000000000";
                when 10     => c_in <= s_sw(2) & "000000000000000";
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= '0' & std_logic_vector(p_hi) & "00000";
                when 13     => c_in <= '0' & std_logic_vector(p_lo) & "00000";
                when 14     => c_in <= s_sd & "000000000000000";
                when 15     => c_in <= s_sw(3) & "000000000000000";
                when others => c_in <= (others => '-');
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if s_fld = '1' then
                c_on <= '1';
                c_ph  <= "00";
                c_pc  <= (others => '0');
                c_cnt <= (others => '0');
                c_mu  <= '0';
            elsif c_on = '1' then
                case to_integer(c_ph) is
                    when 0 =>
                        if c_cnt = 0 then
                            c_ph <= '0' & not c_hold;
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
            if c_ph = 3 then
                c_qq <= unsigned(c_a(15 downto 0));
            elsif c_cnt(0) = '1' then
                c_qq <= c_a(0) & c_qq(15 downto 1);
            end if;
        end if;
    end process;

    -- what it hands out (.out)
    w_x   <= c_ow and c_ir(8) and c_ir(4);
    w_par <= c_ow and c_ir(8) and c_ir(2);
    w_fc  <= c_ow and c_ir(8) and c_ir(1);
    w_rdy <= c_ow and c_ir(7) and c_ir(2);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x  = '1' then c_xr <= std_logic_vector(c_a(4 downto 0)); end if;
            if w_fc = '1' then s_fc <= unsigned(c_a(12 downto 0)); end if;
            if w_par = '1' then
                case to_integer(unsigned(c_xr)) is
                    when 0      => p_thr <= unsigned(c_a(9 downto 0));
                    when 1      => p_a   <= unsigned(c_a(5 downto 0));
                    when 2      => p_eps <= unsigned(c_a(5 downto 0));
                    when 3      => p_swk <= unsigned(c_a(5 downto 0));
                    when 4      => p_pa  <= unsigned(c_a(5 downto 0));
                    when 5      => p_pb  <= unsigned(c_a(5 downto 0));
                    when 6      => p_sa  <= unsigned(c_a(10 downto 0));
                    when 7      => p_sb  <= unsigned(c_a(11 downto 0));
                    when 8      => p_amp <= unsigned(c_a(9 downto 0));
                    when 9      => p_rst <= unsigned(c_a(11 downto 0));
                    when 10     => p_hst <= unsigned(c_a(11 downto 0));
                    when 11     => p_hsp <= unsigned(c_a(9 downto 0));
                    when 12     => p_sat <= unsigned(c_a(5 downto 0));
                    when 13     => p_g0  <= unsigned(c_a(7 downto 0));
                    when 14     => p_k6  <= unsigned(c_a(5 downto 0));
                    when 15     => p_t0  <= unsigned(c_a(9 downto 0));
                    when 16     => p_vb  <= unsigned(c_a(7 downto 0));
                    when 17     => p_vd  <= unsigned(c_a(5 downto 0));
                    when 18     => p_pap <= unsigned(c_a(9 downto 0));
                    when 19     => p_swr <= unsigned(c_a(5 downto 0));
                    when 20     => p_gq  <= unsigned(c_a(5 downto 0));
                    when others => null;
                end case;
            end if;
            if s_fld = '1' then
                c_rdy <= '0';
            elsif w_rdy = '1' then
                c_rdy <= '1';                                             -- the field's numbers are there: the unit may work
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
