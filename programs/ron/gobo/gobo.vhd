-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Gobo
-- Author:              czartroniks
--
-- The room goes dark and a patterned lamp is thrown across whoever is in it: blinds, a spectrum, dots, a net, rings, leaves, water, words.
-- The pattern is light, so it bends over a face the way light does: its place is moved by the height of a smooth map of the picture's
-- brightness. The lamp stands at the upper left: what turns to it is bright, what stands in the way throws a soft shadow.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch, source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: two slow travelling waves; also the swells of the program's own wall
--   p_rlv     a ring in block RAM carries picture, avid and syncs to the engine's last stages
--   p_cam     K6: the picture fades to the program's own pale wall
--   p_cell    the cell clock, and the two lines counted down the screen: one for the cells coming in, one for the map on its way out
--   p_cap     80 x 45 cells: 8 x 8 samples each, a sample = two pixels side by side
--   p_pas     a finished row of cells goes into the map: levels, camera strength. In between, in clocks of its own: a column of the map
--             x the bend
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor for everything that happens once a field, and the pattern's place at the start of every line. Its program
--             is in this file, in the lines that start with "--|"; the table below them (r_pm) is made from those lines
--   p_red     the map worked out for the next line, a column at a time (quadratic B-spline), its slope down, and the two horizons
--   p_walk    the pattern's phase along the line: the map x the bend, and the steps of the turned pattern; whole numbers, exact
--   p_kind    what sort of pattern
--   p_pha     its three phases, folded; one CORDIC makes the radius for dots and rings; the distance from an edge
--   p_abr, p_abc     letters, and the hash they share with the dots' colours     p_nor, p_noi     smooth noise for leaves and water
--   p_edge    how wide an edge has to be here: a good pixel, or more where the pattern is finer than the pixels can carry
--   p_alr, p_alf     how much light gets through at that distance
--   p_ltr, p_lad, p_lit     the light of both lamps for the next line, a column at a time: lean, shadow, fall-off, evening, a sum of
--             logarithms
--   p_lsr, p_dda     that light, straight between the columns
--   p_clr, p_col     the light's colours     p_mix, p_ton     light x its colour, the scene x that, a soft shoulder
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--
--   t4  s4_y, s4_oy     t5  s5_y; s_x = the pixel's number
--   t13 d_v, d_s        phase along the bent axis: 2^18 a period on every raster, and its slope
--   t14 the three phases, 7.10 periods     t15 odd rows shifted     t16, t17 folded     t18 .. t23 CORDIC, distance
--   t16 .. t22 letters (dw22), noise (dn23)     t24 the three as one     t25 .. t27 how much light gets through: cut to 7 bits, table
--   t28 x the lamp's light     t29 .. t31 x its colour, both lamps and the room added
--   t31 (C_P) l_y, l_u, l_v    the live picture: light is the 10-bit code (black 64, white 940), colour +-256
--   t32 .. t34 scene x light   t35 .. t37 shoulder table   t38 .. t40 (C_E) s_ey, s_eu, s_ev     C_E + 4 = 44 = data_out
--   The second lamp's stripes run about ten pixels ahead of all that, and the first lamp's light one: neither is seen, and both save carrying
--   the pattern along.
--
-- Cells are 24 pixels at 1080 lines, 16 at 720, 9 at SD; 48 rows are kept (three below the picture, for the curves between the rows).
-- A row of cells is written when the lines that read it are done with it: the whole picture is drawn from the last field's map.
-- Each new cell counts half, what was there the other half.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture gobo of program_top is
    -- K1 has names: at program load the firmware writes the start name as its number (0 .. 7); a turned knob or a preset
    -- writes a 0 .. 1023 position. s_lbl1 = the position, or the middle of the named one's zone until a position has come.
    signal s_lbl1  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_live1_n : std_logic := '0';

    constant C_P   : natural := 31;            -- the stage of l_y, l_u, l_v
    constant C_E   : natural := 40;            -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_PB  : natural := 10;            -- bits of the map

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

    -- a parabola from 0 at 0 to 96 at 63: one swing of a wave
    function f_wav(t : unsigned(5 downto 0)) return unsigned is
        type t_wv is array (0 to 63) of unsigned(6 downto 0);
        variable r : t_wv;
    begin
        for i in 0 to 63 loop
            r(i) := to_unsigned(96 - ((63 - i) * (63 - i) * 3 + 64) / 128, 7);
        end loop;
        return r(to_integer(t));
    end function;

    -- seven bits of a distance: from bit -2, 0, 2 or 4 on, held at their ends where it does not fit
    function f_cut(d : signed(10 downto 0); c : unsigned(1 downto 0)) return unsigned is
        variable s, o : std_logic;
        variable x : unsigned(6 downto 0);
        variable e : std_logic_vector(10 downto 0);
    begin
        s := d(10);
        e := std_logic_vector(d) xor (10 downto 0 => s);
        case c is
            when "00"   => x := unsigned(d(4 downto 0)) & "00"; o := (or e(9 downto 8)) or (or e(7 downto 6)) or (or e(5 downto 4));
            when "01"   => x := unsigned(d(6 downto 0));        o := (or e(9 downto 8)) or (or e(7 downto 6));
            when "10"   => x := unsigned(d(8 downto 2));        o := or e(9 downto 8);
            when others => x := unsigned(d(10 downto 4));       o := '0';
        end case;
        x(6) := s;
        if o = '1' then
            x(5 downto 0) := (others => not s);
        end if;
        return x;
    end function;

    -- a third list of 80 beside the two at 0 .. 79 and 128 .. 207 of a 256-word RAM: the places 80 .. 127 and 208 .. 239
    function f_th(c : unsigned(6 downto 0)) return unsigned is
        variable g : unsigned(2 downto 0);
    begin
        case c(6 downto 4) is
            when "000"  => g := "001";
            when "001"  => g := "010";
            when "010"  => g := "011";
            when "011"  => g := "101";
            when others => g := "110";
        end case;
        return g(2) & '1' & g(1 downto 0) & c(3 downto 0);
    end function;

    -- the place of a cell in a map of 48 rows of 80: the last 16 columns lie behind row 47
    function f_ma(r : unsigned(5 downto 0); c : unsigned(6 downto 0)) return unsigned is
    begin
        if c(6) = '1' then
            return "11" & r & c(3 downto 0);
        end if;
        return r & c(5 downto 0);
    end function;

    ---------------------------------------------------------------------------
    -- Tables
    ---------------------------------------------------------------------------
    type t_rom8  is array (natural range <>) of std_logic_vector(7 downto 0);
    type t_rom16 is array (natural range <>) of std_logic_vector(15 downto 0);
    type t_rom4  is array (0 to 1023) of std_logic_vector(3 downto 0);

    -- 32 letters of 8 x 8 points (A .. Z, then E A T O N S once more): a row a word, two bits a point, the left one first; column 0 and row 7 are empty
    constant C_ABC : t_rom16(0 to 255) := (
        x"02E0", x"03B0", x"0774", x"0B38", x"0EAC", x"1EAD", x"2C0E", x"0000",  -- A
        x"3FF4", x"396C", x"3978", x"3BF5", x"3C2D", x"396D", x"3FF5", x"0000",  -- B
        x"07FE", x"1F56", x"2D00", x"2D00", x"2D00", x"1F56", x"07FE", x"0000",  -- C
        x"3FE4", x"397D", x"381E", x"3C0E", x"381E", x"39AD", x"3FE4", x"0000",  -- D
        x"0FFD", x"0E55", x"0E54", x"0EFC", x"0E00", x"0E55", x"0FFD", x"0000",  -- E
        x"0FFD", x"0E55", x"0E55", x"0EFD", x"0F01", x"0F00", x"0F00", x"0000",  -- F
        x"07FE", x"1E56", x"2D00", x"293B", x"2D1B", x"1E4B", x"07FE", x"0000",  -- G
        x"3C0F", x"3C0F", x"395B", x"3BFB", x"3C0F", x"3C0F", x"3C0F", x"0000",  -- H
        x"03D0", x"03D0", x"03D0", x"03D0", x"03D0", x"03D0", x"03D0", x"0000",  -- I
        x"00F4", x"00F4", x"00F4", x"00F4", x"00F4", x"00F4", x"00F4", x"0000",  -- J
        x"3C3C", x"28F0", x"2B80", x"2F40", x"2AD0", x"28F4", x"3C3D", x"0000",  -- K
        x"0F00", x"0F00", x"0F00", x"0F00", x"0F00", x"0E55", x"0FFE", x"0000",  -- L
        x"3D1F", x"3E2F", x"3667", x"36A7", x"35D7", x"3597", x"380B", x"0000",  -- M
        x"3E0F", x"3E4F", x"3B8F", x"39DB", x"3CAB", x"3C7F", x"3C2F", x"0000",  -- N
        x"17F5", x"1E2D", x"2C0E", x"2C0E", x"2C0E", x"1E2D", x"17F8", x"0000",  -- O
        x"0FF9", x"0E5E", x"0E0E", x"0EAE", x"0EA4", x"0E00", x"0F00", x"0000",  -- P
        x"1BF8", x"291E", x"380E", x"380E", x"2D2D", x"0BF5", x"0038", x"0000",  -- Q
        x"3FE4", x"3978", x"3878", x"3AE0", x"39A4", x"3878", x"3C2D", x"0000",  -- R
        x"07FD", x"0E19", x"0E50", x"07FD", x"105E", x"195A", x"1BFD", x"0000",  -- S
        x"3FFD", x"2695", x"02C0", x"02C0", x"02C0", x"02C0", x"02C0", x"0000",  -- T
        x"3C1F", x"3C1E", x"3C1E", x"3C1E", x"3C1E", x"2D2E", x"1BF8", x"0000",  -- U
        x"2C0E", x"1D1D", x"0E2C", x"0B38", x"0774", x"03B0", x"02E0", x"0000",  -- V
        x"32CE", x"32CD", x"36CC", x"26DC", x"2E78", x"1D78", x"1D74", x"0000",  -- W
        x"2D1E", x"0B38", x"06E4", x"02E0", x"07B4", x"0F3C", x"2D1E", x"0000",  -- X
        x"3C2D", x"1D78", x"0BB0", x"06D0", x"02C0", x"02C0", x"02C0", x"0000",  -- Y
        x"1FFF", x"155E", x"0078", x"00E0", x"0390", x"1B55", x"1FFF", x"0000",  -- Z
        x"0FFD", x"0E55", x"0E54", x"0EFC", x"0E00", x"0E55", x"0FFD", x"0000",  -- E
        x"02E0", x"03B0", x"0774", x"0B38", x"0EAC", x"1EAD", x"2C0E", x"0000",  -- A
        x"3FFD", x"2695", x"02C0", x"02C0", x"02C0", x"02C0", x"02C0", x"0000",  -- T
        x"17F5", x"1E2D", x"2C0E", x"2C0E", x"2C0E", x"1E2D", x"17F8", x"0000",  -- O
        x"3E0F", x"3E4F", x"3B8F", x"39DB", x"3CAB", x"3C7F", x"3C2F", x"0000",  -- N
        x"07FD", x"0E19", x"0E50", x"07FD", x"105E", x"195A", x"1BFD", x"0000"   -- S
    );

    -- a tile of smooth noise, 32 x 32, for the leaves and the water
    constant C_NOI : t_rom8(0 to 1023) := (
        x"35", x"49", x"60", x"35", x"7C", x"DA", x"D6", x"AF", x"6B", x"7D", x"94", x"BB", x"EF", x"A5", x"6B", x"7D",
        x"50", x"21", x"17", x"1D", x"14", x"63", x"B7", x"86", x"71", x"3E", x"17", x"3B", x"66", x"50", x"33", x"40",
        x"4F", x"52", x"31", x"58", x"C3", x"E3", x"B4", x"91", x"7B", x"81", x"90", x"8E", x"B4", x"77", x"3E", x"51",
        x"32", x"11", x"32", x"23", x"20", x"D3", x"F5", x"D1", x"CD", x"96", x"33", x"10", x"41", x"34", x"11", x"2E",
        x"83", x"7B", x"5D", x"9A", x"C6", x"C0", x"77", x"9E", x"A7", x"6F", x"72", x"63", x"56", x"67", x"6E", x"42",
        x"1C", x"13", x"3F", x"3B", x"6B", x"FF", x"F9", x"D6", x"DA", x"A3", x"80", x"47", x"56", x"64", x"37", x"43",
        x"C9", x"CD", x"AA", x"36", x"3B", x"6B", x"66", x"67", x"4A", x"78", x"A3", x"B3", x"9B", x"A2", x"C4", x"64",
        x"48", x"96", x"A1", x"C2", x"C4", x"D6", x"D2", x"30", x"2A", x"96", x"AE", x"97", x"B3", x"A6", x"6E", x"9F",
        x"EA", x"DB", x"84", x"1F", x"4C", x"9A", x"76", x"37", x"2E", x"7E", x"AA", x"9D", x"85", x"B4", x"CB", x"63",
        x"61", x"D1", x"C8", x"C8", x"CA", x"9A", x"80", x"18", x"03", x"6A", x"9B", x"8E", x"DE", x"D8", x"92", x"BD",
        x"AD", x"89", x"6A", x"75", x"B5", x"CE", x"6E", x"05", x"20", x"37", x"21", x"0B", x"00", x"2D", x"75", x"BC",
        x"A5", x"A8", x"AC", x"7D", x"9C", x"9E", x"7C", x"5D", x"4B", x"68", x"AB", x"C4", x"E1", x"F5", x"E4", x"CE",
        x"8F", x"51", x"60", x"6D", x"6C", x"88", x"70", x"1D", x"44", x"3E", x"28", x"32", x"35", x"29", x"65", x"EB",
        x"AF", x"72", x"9C", x"BD", x"C8", x"B5", x"9A", x"84", x"6A", x"66", x"B5", x"E9", x"E6", x"CC", x"D3", x"DD",
        x"BE", x"29", x"20", x"3B", x"52", x"36", x"4B", x"87", x"AD", x"AB", x"94", x"5B", x"41", x"28", x"4B", x"86",
        x"3C", x"2E", x"49", x"AC", x"DD", x"A8", x"9E", x"A6", x"69", x"50", x"5B", x"98", x"C3", x"D0", x"D4", x"F1",
        x"99", x"41", x"57", x"9C", x"AD", x"53", x"3E", x"68", x"A7", x"92", x"4E", x"1E", x"0B", x"13", x"40", x"69",
        x"45", x"3C", x"3A", x"74", x"8C", x"4E", x"61", x"9E", x"95", x"8A", x"89", x"9E", x"BD", x"C9", x"CB", x"D9",
        x"8C", x"55", x"4A", x"D7", x"C9", x"88", x"8B", x"5E", x"7C", x"55", x"38", x"51", x"6A", x"BF", x"A8", x"48",
        x"42", x"19", x"19", x"8B", x"75", x"04", x"1C", x"7F", x"99", x"D1", x"EF", x"C7", x"9E", x"67", x"8C", x"BC",
        x"AD", x"4E", x"24", x"BC", x"D0", x"92", x"91", x"70", x"54", x"39", x"44", x"81", x"B3", x"F7", x"D7", x"35",
        x"18", x"08", x"39", x"C7", x"81", x"06", x"15", x"48", x"8B", x"CA", x"CA", x"8A", x"5D", x"64", x"9D", x"C1",
        x"AB", x"3D", x"0C", x"95", x"BB", x"5E", x"49", x"B8", x"CF", x"A0", x"8B", x"58", x"73", x"81", x"69", x"75",
        x"59", x"5F", x"92", x"B1", x"78", x"2E", x"44", x"82", x"C2", x"DC", x"B9", x"66", x"74", x"AC", x"C5", x"B8",
        x"92", x"16", x"00", x"62", x"B4", x"7D", x"56", x"C6", x"DE", x"D5", x"E5", x"76", x"61", x"3F", x"2C", x"93",
        x"AB", x"B7", x"93", x"61", x"6D", x"6C", x"A0", x"D1", x"CF", x"C4", x"B6", x"70", x"70", x"8D", x"A1", x"BA",
        x"5C", x"12", x"00", x"43", x"C3", x"D4", x"80", x"8A", x"7B", x"B7", x"E7", x"CC", x"B4", x"7E", x"6C", x"82",
        x"C1", x"E4", x"BD", x"A8", x"AD", x"A9", x"C1", x"AE", x"99", x"4B", x"42", x"69", x"60", x"2C", x"47", x"7A",
        x"7B", x"6D", x"2C", x"49", x"98", x"97", x"6B", x"A3", x"8A", x"A5", x"B1", x"A4", x"9F", x"8F", x"65", x"36",
        x"A7", x"CC", x"8E", x"BF", x"C1", x"90", x"78", x"5D", x"83", x"4D", x"2D", x"48", x"55", x"2E", x"39", x"57",
        x"4C", x"95", x"B5", x"5B", x"29", x"52", x"6E", x"C0", x"B6", x"5A", x"5B", x"52", x"5C", x"59", x"22", x"14",
        x"5C", x"A5", x"5E", x"55", x"5A", x"20", x"2D", x"83", x"B6", x"A3", x"6D", x"78", x"95", x"94", x"98", x"59",
        x"29", x"5C", x"B9", x"9D", x"50", x"66", x"90", x"D3", x"DE", x"8D", x"61", x"6E", x"83", x"45", x"17", x"1F",
        x"4D", x"7F", x"51", x"38", x"28", x"0B", x"31", x"A9", x"C8", x"97", x"52", x"85", x"CE", x"D6", x"D0", x"6D",
        x"57", x"AF", x"EC", x"C5", x"74", x"73", x"B8", x"F6", x"F2", x"C2", x"B0", x"E4", x"CC", x"33", x"1E", x"33",
        x"3E", x"58", x"72", x"9B", x"75", x"26", x"2F", x"39", x"46", x"59", x"34", x"5F", x"AC", x"DE", x"B0", x"4C",
        x"57", x"DB", x"FC", x"C2", x"7C", x"58", x"94", x"F7", x"F0", x"B1", x"B2", x"DF", x"B9", x"22", x"2F", x"7F",
        x"4C", x"63", x"C0", x"DD", x"9C", x"56", x"71", x"29", x"36", x"7C", x"44", x"3C", x"80", x"C1", x"A0", x"4D",
        x"4B", x"7D", x"A3", x"A9", x"B0", x"90", x"9C", x"FF", x"FB", x"CE", x"BD", x"AF", x"9B", x"3A", x"60", x"C7",
        x"76", x"5F", x"C8", x"CB", x"86", x"D0", x"EA", x"63", x"3F", x"56", x"2D", x"25", x"41", x"43", x"4C", x"48",
        x"53", x"7A", x"88", x"89", x"85", x"AD", x"B8", x"E9", x"D2", x"98", x"B6", x"BA", x"95", x"57", x"96", x"C5",
        x"91", x"8E", x"A9", x"B1", x"91", x"C4", x"E9", x"65", x"25", x"30", x"19", x"4C", x"61", x"31", x"2F", x"24",
        x"4F", x"B0", x"C7", x"BB", x"A2", x"9A", x"83", x"5E", x"2A", x"18", x"40", x"54", x"2A", x"45", x"8F", x"88",
        x"73", x"7C", x"71", x"C0", x"BE", x"7A", x"84", x"5F", x"73", x"85", x"5E", x"AE", x"D9", x"A6", x"70", x"2A",
        x"70", x"9F", x"86", x"99", x"C6", x"9F", x"77", x"6A", x"40", x"15", x"0F", x"1E", x"1F", x"2F", x"68", x"76",
        x"5D", x"56", x"51", x"C4", x"EB", x"73", x"3F", x"7E", x"96", x"92", x"8E", x"B4", x"E1", x"C9", x"6D", x"3C",
        x"AA", x"A2", x"77", x"6D", x"89", x"A1", x"AC", x"AE", x"98", x"4F", x"3D", x"44", x"3A", x"0F", x"2B", x"4B",
        x"2E", x"2B", x"2C", x"3B", x"6A", x"43", x"30", x"4F", x"47", x"5B", x"4B", x"54", x"B9", x"E8", x"B8", x"A7",
        x"AB", x"83", x"72", x"92", x"71", x"AE", x"DA", x"9F", x"5D", x"5B", x"80", x"6F", x"54", x"32", x"21", x"23",
        x"40", x"53", x"65", x"25", x"1B", x"3B", x"38", x"17", x"27", x"8A", x"6C", x"52", x"84", x"BE", x"CE", x"C2",
        x"B2", x"50", x"34", x"BD", x"CF", x"C6", x"BF", x"93", x"54", x"62", x"9E", x"82", x"88", x"85", x"68", x"87",
        x"B0", x"DB", x"DC", x"9C", x"97", x"58", x"26", x"21", x"43", x"B6", x"E3", x"E7", x"CF", x"80", x"8D", x"BF",
        x"9D", x"3C", x"2D", x"A0", x"BB", x"86", x"5C", x"76", x"99", x"87", x"A2", x"79", x"53", x"8E", x"A6", x"BF",
        x"CE", x"E2", x"E1", x"DD", x"D6", x"4A", x"1C", x"37", x"67", x"D8", x"E3", x"E0", x"DB", x"9A", x"86", x"A0",
        x"6C", x"1A", x"14", x"79", x"BA", x"69", x"3F", x"24", x"60", x"8D", x"49", x"25", x"39", x"B3", x"C3", x"72",
        x"93", x"DC", x"E3", x"D4", x"B2", x"87", x"74", x"91", x"C1", x"FF", x"E4", x"74", x"87", x"79", x"71", x"94",
        x"94", x"69", x"42", x"9B", x"CE", x"78", x"7B", x"27", x"1A", x"81", x"58", x"1F", x"44", x"91", x"A3", x"6A",
        x"68", x"D3", x"DF", x"77", x"7D", x"B2", x"AF", x"CD", x"DF", x"F3", x"ED", x"A4", x"98", x"93", x"A8", x"C8",
        x"7A", x"C5", x"CB", x"7B", x"4A", x"6B", x"8F", x"3D", x"2D", x"5F", x"7A", x"8E", x"7E", x"57", x"6C", x"8D",
        x"96", x"DC", x"E5", x"89", x"65", x"7D", x"7F", x"AB", x"D2", x"D2", x"DA", x"B8", x"99", x"C0", x"B7", x"81",
        x"38", x"AF", x"E1", x"84", x"5A", x"A7", x"72", x"2F", x"52", x"34", x"6B", x"CD", x"BE", x"79", x"48", x"45",
        x"77", x"D9", x"DE", x"BA", x"A1", x"75", x"3D", x"83", x"CC", x"B8", x"C7", x"D9", x"AC", x"A4", x"7E", x"26",
        x"41", x"95", x"B3", x"8A", x"9F", x"C9", x"A1", x"8F", x"7A", x"3F", x"77", x"C9", x"E0", x"BA", x"73", x"4E",
        x"51", x"65", x"55", x"5B", x"6F", x"68", x"49", x"71", x"95", x"43", x"4D", x"BF", x"A3", x"68", x"50", x"26"
    );

    -- which letter a cell shows: a mixed-up count, and the letters in a mixed-up order
    type t_box is array (0 to 31) of unsigned(4 downto 0);
    type t_ord is array (0 to 31) of natural range 0 to 31;
    constant C_BOX : t_box := (
        "11111", "11100", "10010", "01010", "00001", "00101", "00010", "11101",
        "01110", "00100", "11000", "01111", "10000", "10001", "10110", "01001",
        "00011", "11001", "00111", "11010", "10111", "11011", "10100", "00000",
        "10101", "01000", "01100", "10011", "01011", "00110", "11110", "01101"
    );
    constant C_ORD : t_ord := (28, 19, 12, 4, 13, 21, 31, 8, 20, 11, 29, 0, 3, 24, 22, 7, 18, 30, 6, 26, 23, 5, 15, 2, 25, 27, 16, 14, 10, 17, 9, 1);

    -- one half of the letters' points (even or odd columns): two bits of this row, two of the next
    function f_abc(odd : natural) return t_rom4 is
        variable r : t_rom4;
        variable k : natural;
    begin
        for g in 0 to 31 loop
            for j in 0 to 7 loop
                for c in 0 to 3 loop
                    k := 15 - 2 * (2 * c + odd);
                    r(g * 32 + j * 4 + c) := C_ABC(C_ORD(g) * 8 + j)(k downto k - 1) & C_ABC(C_ORD(g) * 8 + ((j + 1) mod 8))(k downto k - 1);
                end loop;
            end loop;
        end loop;
        return r;
    end function;

    -- one half of the noise (even or odd columns)
    function f_noi(odd : natural) return t_rom8 is
        variable r : t_rom8(0 to 511);
    begin
        for i in 0 to 511 loop
            r(i) := C_NOI(2 * i + odd);
        end loop;
        return r;
    end function;

    -- the lamp's light in 1/64 octaves of darkness:
    --   0 .. 191    lean: the slope toward the lamp, 1/128 of the whole range a cell, 128 = level
    --   192 .. 239  fall-off, half rows from the middle      448 .. 511  the same, columns from the middle
    --   256 .. 383  shadow: how far the horizon stands above this place, 1/1024
    --   384 .. 447  the way back: 2 ^ -(k / 64) x 255
    function f_lit return t_rom8 is
        variable r : t_rom8(0 to 511) := (others => (others => '0'));
        variable e, d, u : real;
        function dark(x : real) return std_logic_vector is
        begin
            if x < 0.0625 then
                return x"FF";
            end if;
            return std_logic_vector(to_unsigned(integer(round(-64.0 * log2(realmin(x, 1.0)))), 8));
        end function;
    begin
        for i in 0 to 191 loop
            e := 0.5542 * 1.2 * real(i - 128) / 128.0;
            d := realmin(1.0, realmax(0.0001, 1.15 * (0.6996 + e) / sqrt(1.0 + (e / 0.7145) ** 2)));
            r(i) := dark(d ** 1.2);
        end loop;
        for i in 0 to 47 loop
            r(192 + i) := dark(1.0 - 1.1 * (real(i) / 90.0) ** 2);
        end loop;
        for i in 0 to 127 loop
            u := realmin(1.0, 9.0 * realmax(0.0, real(i) - 12.0) / 1024.0);      -- (a line's own fall casts no shadow)
            r(256 + i) := dark(1.0 - 0.75 * u);
        end loop;
        for i in 0 to 63 loop
            r(384 + i) := std_logic_vector(to_unsigned(integer(round(255.0 * 2.0 ** (-real(i) / 64.0))), 8));
            r(448 + i) := dark(1.0 - 1.1 * (realmin(real(i) + 0.5, 40.0) / 80.0) ** 2);
        end loop;
        return r;
    end function;

    -- how much light gets through (15 = all) at a distance d from an edge (7 bits, below 0 = outside), for eight widths: quarters of two octaves.
    -- A pixel each way = 2 / 4 x 2 ^ .. of them; the shape is a smooth step 1.2 pixels each way
    function f_alp return t_rom4 is
        variable r : t_rom4;
        variable d, x : real;
    begin
        for i in 0 to 1023 loop
            d := real(i mod 128) + 0.5;
            if d > 64.0 then
                d := d - 128.0;
            end if;
            x := 16.0 * (1.125 + 0.25 * real((i / 128) mod 4));
            if i >= 512 then
                x := 2.0 * x;
            end if;
            x := realmax(0.0, realmin(1.0, 0.5 + d / (2.4 * x)));
            r(i) := std_logic_vector(to_unsigned(integer(round(15.0 * x * x * (3.0 - 2.0 * x))), 4));
        end loop;
        return r;
    end function;

    -- the light's colours: Y (6 bits, 63 = white), Cb and Cr (sign and 4 bits, 32 = 1.0). Four lamps (white, warm, pink, rainbow) x 64:
    --   0 .. 31 the spectrum's stripes, 32 .. 47 the rings, 48 .. 55 the dots, 56 + the pattern's number: one colour (leaves, water, words),
    --   57 the second lamp (its Y is in its light, its Cb and Cr count twice); the rainbow lamp has 64 hues instead.
    -- Fitted together with the curve below, so that light and colour come out as if red, green and blue were each multiplied and bent.
    function f_col return t_rom16 is
        constant r : t_rom16(0 to 255) := (
            x"5AAA", x"A7A5", x"BFE0", x"9379", x"8A5F", x"8C9F", x"64F9", x"2900", x"48E7", x"54CA", x"4C0B", x"7709", x"BFE4", x"B7F3", x"771C", x"881F",
            x"88BF", x"4CF6", x"3502", x"50E9", x"508A", x"464B", x"9367", x"C3E2", x"A7B6", x"82BE", x"8C7F", x"74DC", x"3913", x"4105", x"54EA", x"506B",
            x"AC9B", x"8CB7", x"68F3", x"68E2", x"74C5", x"84C8", x"7C68", x"7809", x"8288", x"AF05", x"D363", x"D371", x"BF35", x"A2F9", x"AA5B", x"AC3B",
            x"9807", x"E322", x"BA97", x"B497", x"90A3", x"9807", x"E322", x"BA97", x"F800", x"00D4", x"F800", x"F800", x"F800", x"DAA2", x"CC57", x"E661",
            x"4EAA", x"9787", x"ABE2", x"7F57", x"729B", x"7C3D", x"5077", x"20A0", x"3C87", x"4C6B", x"462B", x"66E9", x"ABE5", x"9FB1", x"6B1A", x"765C",
            x"705B", x"3C94", x"2CA3", x"4889", x"482B", x"426B", x"8348", x"B3E4", x"9394", x"6EDB", x"763C", x"6079", x"2CB2", x"3485", x"508B", x"480B",
            x"8C17", x"7454", x"5471", x"5463", x"6446", x"7049", x"6C09", x"6A49", x"72A9", x"9727", x"B785", x"B782", x"A352", x"8AF7", x"8EB7", x"9658",
            x"8268", x"BF44", x"9ED4", x"9414", x"7825", x"8268", x"BF44", x"9ED4", x"D2A3", x"00D4", x"D2A3", x"D2A3", x"D2A3", x"BB05", x"AA53", x"C2C4",
            x"3E6B", x"56CA", x"56C7", x"3A61", x"3013", x"3473", x"2071", x"1881", x"3468", x"404B", x"3A2B", x"468B", x"5ACA", x"4EA5", x"2A52", x"3033",
            x"3073", x"2091", x"2063", x"3869", x"3C2B", x"3A6B", x"4AAA", x"5EE9", x"4683", x"2E32", x"3453", x"2872", x"1880", x"2C66", x"404B", x"3C0B",
            x"4441", x"3C62", x"3062", x"3465", x"4048", x"4C4B", x"480B", x"4A2B", x"4A6B", x"568A", x"62AA", x"5EA8", x"5265", x"4241", x"4401", x"4421",
            x"4E2A", x"668A", x"4E43", x"4C43", x"4848", x"4E2A", x"668A", x"4E43", x"762A", x"00BA", x"762A", x"762A", x"762A", x"664A", x"5424", x"6A4A",
            x"6A69", x"7689", x"82A8", x"8EC7", x"9AE7", x"A706", x"AF25", x"BB44", x"C364", x"CF83", x"D7A2", x"DBA2", x"D7A1", x"CF80", x"CB91", x"C772",
            x"C373", x"BB55", x"B336", x"AB37", x"A318", x"9AFA", x"9ADA", x"9EBB", x"9E9B", x"A25B", x"A63C", x"A41C", x"A43C", x"A43C", x"AC5D", x"AC7D",
            x"AC9D", x"A49C", x"A0BB", x"94BA", x"8CB9", x"84D8", x"7CD7", x"70D5", x"68F4", x"60F3", x"54F2", x"4CF1", x"54E0", x"58E1", x"5CE2", x"64E4",
            x"68E4", x"6CE5", x"6CC6", x"70C7", x"74C8", x"74C8", x"78C9", x"78A9", x"7489", x"7489", x"7469", x"7049", x"7029", x"6C09", x"6E29", x"6A49");
    begin
        return r;
    end function;

    -- the shoulder: T = 1 - exp(-1.55 y) (10 bits), and what that leaves of the colour when it bends red, green and blue one by one
    -- (6 bits, 32.5 = 1.0). y = 853 a unit, in three ranges:
    -- 0 .. 255 by 2, .. 1023 by 4, .. 4095 by 16
    function f_ton(hi : natural) return t_rom8 is
        variable r : t_rom8(0 to 511);
        variable y, t : real;
        variable q : std_logic_vector(15 downto 0);
    begin
        for i in 0 to 511 loop
            if i < 128 then
                y := real(2 * i) + 1.0;
            elsif i < 320 then
                y := real(4 * (i - 64)) + 2.0;
            else
                y := real(16 * (i - 256)) + 8.0;
            end if;
            y := y / 853.0;
            t := 1.0 - exp(-1.55 * y);
            q := std_logic_vector(to_unsigned(integer(round(1023.0 * t)), 10)) & std_logic_vector(to_unsigned(integer(round(realmin(63.0, 32.5 * (0.95 * exp(-6.0 * y) + 1.02 * exp(-0.85 * y))))), 6));
            if hi = 1 then
                r(i) := q(15 downto 8);
            else
                r(i) := q(7 downto 0);
            end if;
        end loop;
        return r;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r32  is array (0 to 255)  of std_logic_vector(31 downto 0);
    type t_map  is array (0 to 4095) of std_logic_vector(C_PB - 1 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_lv  : t_r32  := (others => (others => '0'));   -- the live picture, avid and syncs
    signal r_ca  : t_r16  := (others => (others => '0'));   -- the cells' running sums, two banks of 80: even and odd rows
    signal r_cb  : t_r16  := (others => (others => '0'));   -- the map on this line and the next, two banks of 80
    signal r_mp  : t_map  := (others => (others => '0'));   -- the map (f_ma)
    signal r_ls  : t_r16  := (others => (others => '0'));   -- the lamps' light on this line and the next, two banks of 80; their horizons (f_th)

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output
    --
    --| .in  k1 0
    --| .in  k2 1
    --| .in  k3 2
    --| .in  p12 3
    --| .in  k5 4
    --| .in  k6 5
    --| .in  s8 6                 ; below 0: two lamps
    --| .in  k4 7
    --| .in  n 8                  ; cells counted beyond the line, 0 .. 512
    --| .in  av 9                 ; below 0: a line is being drawn
    --| .in  cls 10               ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480; + 4 = interlaced
    --| .in  ft 11                ; sixtieths of a second in a field: 1 or 2
    --| .out x 8 4                ; (three bits here: [x] reaches 8 numbers. A table of 4 that must not feel the third lies in the upper half of 8)
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out g0 8 0
    --| .out gk 7 4
    --| .out cam 7 3
    --| .out lmp 7 2
    --| .out fc 7 1
    --| .out cl 7 0
    --| .out gy 6 4
    --| .out dyp 6 3
    --| .out kf 6 2
    --| .out pat 6 1
    --| .out p0 6 0
    --| .out q0 5 4
    --| .out w0 5 3
    --| .out dxp 5 2
    --| .out dxq 5 1
    --| .out dxw 5 0
    --|
    --| ; time in sixtieths of a second
    --| start:  ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|
    --| ; knobs, 32 a count: a held one follows once it is 4 or more counts away. h = K1 K2 K3 P12 K5 K6 S8 K4
    --|         ld   seven
    --| hold:   st   xv
    --|         st   >x
    --|         ld   <k1[x]
    --|         sub  h[x]
    --|         st   t
    --|         jp   hold1
    --|         ld   zero
    --|         sub  t
    --| hold1:  sub  c128
    --|         jn   hold2
    --|         ld   <k1[x]
    --|         st   h[x]
    --| hold2:  ld   xv
    --|         sub  one
    --|         jp   hold
    --|
    --| ; levels: tg = how far the dark bound is from 0 and the light one from the top (32 a count of 1023). Four fields take turns: is there
    --| ; too much beyond the dark one, beyond the light one (then out), too little beyond the dark one, the light one, a step further in (then in)
    --|         ld   ph
    --|         shr  14
    --|         st   >x                  ; bit 0: which bound, bit 1: in
    --|         ld   <n
    --|         sub  c64                 ; 64 of the 3,440 cells counted are enough
    --|         st   t
    --|         ld   ph
    --|         jn   lin
    --|         ld   t
    --|         jn   lnext
    --|         ld   tg[b]
    --|         sub  c1024
    --|         st   tg[b]
    --|         sub  c2048
    --|         jp   lnext
    --|         ld   c2048
    --|         st   tg[b]
    --|         jmp  lnext
    --| lin:    ld   t
    --|         add  <n
    --|         jp   lnext
    --|         ld   tg
    --|         add  tg+1
    --|         add  c1024
    --|         sub  c25771              ; never closer together than 0.21
    --|         jp   lnext
    --|         ld   tg[b]
    --|         add  c1024
    --|         st   tg[b]
    --| lnext:  ld   ph                  ; the line for the next count
    --|         add  c4000
    --|         st   ph
    --|         shr  14
    --|         st   >x
    --|         ld   ph
    --|         jn   lin2
    --|         ld   zero
    --|         jmp  lthr
    --| lin2:   ld   c1024
    --| lthr:   add  tg[b]
    --|         st   >thr
    --|
    --| ; range; 15/16 of it, in the middle, becomes 0 .. 1
    --|         ld   c7fff
    --|         sub  us
    --|         sub  us+1
    --|         st   t
    --|         shr  5
    --|         add  us
    --|         st   >low
    --|         ld   t
    --|         shr  4
    --|         st   r
    --|         ld   t
    --|         sub  r
    --|         st   r
    --|
    --| ; the size glides: r+1 = 128 s, s = 34 .. 190 pixels of the 1080-line picture (K2 squared)
    --|         ld   h+1
    --|         mul  h+1
    --|         st   t
    --|         mul  c14490
    --|         add  t
    --|         add  c4352
    --|         sub  r+1
    --|         shr  3
    --|         add  r+1
    --|         st   r+1
    --| ; y = 2^27 / r, twice: one step of Newton's a field, y (2 - r y). y+1 = 2^20 / s
    --|         ld   one
    --| nw:     st   xv
    --|         st   >x
    --|         ld   y[b]
    --|         mul  r[b]
    --|         st   t
    --|         ld   c4096
    --|         sub  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   y[b]
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   y[b]
    --|         sub  c4096
    --|         jp   nw1
    --|         ld   c4096
    --|         st   y[b]
    --| nw1:    ld   tg[b]               ; the bounds in use ease toward tg; angle (e) and bend (e+1) glide after K3 and P12
    --|         sub  us[b]
    --|         shr  3
    --|         add  us[b]
    --|         st   us[b]
    --|         ld   h+2[b]
    --|         sub  e[b]
    --|         shr  3
    --|         add  e[b]
    --|         st   e[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   nw
    --|         ld   y
    --|         st   >g
    --|         ld   h+5                 ; camera strength in 64 steps
    --|         add  c256
    --|         st   >cam
    --| ; lamp 0 .. 3, pattern 0 .. 7; its scales along the bent axis and across it (16384 = 1); va = periods a pixel, 2^-18.
    --| ; The blinds bend and drift down the screen, the others across
    --|         ld   h+4
    --|         st   >lmp
    --|         ld   h
    --|         st   >pat
    --|         shr  12
    --|         st   pt
    --|         st   >x
    --|         ld   y+1
    --|         mul  kp[x]
    --|         st   va
    --|         st   va+2
    --|         ld   y+1
    --|         mul  kq[x]
    --|         st   va+1
    --|         ld   pt
    --|         sub  one
    --|         jp   pat1
    --|         ld   c614
    --|         st   sa
    --|         ld   c4000
    --|         jmp  pat2
    --| pat1:   ld   c2389
    --|         st   sa
    --|         ld   zero
    --| pat2:   st   ty
    --| ; this raster: a pixel's width, half the width, a line's part of the height
    --|         ld   <cls
    --|         st   >x
    --|         ld   tpx[x]
    --|         st   rpx
    --|         ld   thw[x]
    --|         st   rhw
    --|         ld   tk[x]
    --|         st   lk8                 ; (8 x)
    --|         shr  3
    --|         st   lk
    --| ; the bend, 620 x P12^2 pixels from black to white: g0 = 1024 x the periods that makes, gk for the walk, gy for the slope down
    --|         ld   e+1
    --|         mul  e+1
    --|         st   t
    --|         ld   va
    --|         add  va
    --|         st   u
    --|         add  u
    --|         mul  t
    --|         st   t
    --|         mul  c25771
    --|         add  t
    --|         add  t
    --|         st   u
    --|         st   >g0
    --|         mul  tgk[x]
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   >gk
    --|         ld   u
    --|         mul  lk8
    --|         st   >gy
    --| ; how dark the light starts, 1/64 octaves: more for a bright picture, which needs less; more for two lamps
    --|         ld   h+6
    --|         mul  c21
    --|         add  tcl[x]
    --|         st   t
    --|         ld   us
    --|         add  c7fff
    --|         sub  us+1
    --|         mul  c42
    --|         add  t
    --|         st   >cl
    --| ; K4: speed (its input stands still around the middle)
    --|         ld   h+7
    --|         sub  c4000
    --|         st   v
    --|         ld   <ft
    --|         sub  two
    --|         jn   mov3
    --|         ld   v
    --|         add  v
    --|         st   v
    --| ; drift: of = 1/2048 periods; 140 pixels a second at the ends (blinds 36), a quarter of that the other way
    --| mov3:   ld   va
    --|         mul  sa
    --|         mul  v
    --|         st   t
    --|         add  of
    --|         st   of
    --|         ld   of+2
    --|         sub  t
    --|         st   of+2
    --|         ld   t
    --|         shr  2
    --|         add  of+1
    --|         st   of+1
    --| ; the rings' middle wanders round the screen's, a turn in 17 seconds at most
    --|         ld   c256
    --|         mul  v
    --|         add  th
    --|         st   th
    --|         add  c14490
    --|         st   p+1
    --|         ld   c8000
    --|         st   ax
    --|         ld   th
    --|         jmp  sine0
    --| ring:   ld   va
    --|         add  va
    --|         add  va
    --|         mul  s
    --|         st   rx
    --|         ld   va+1
    --|         mul  s+1
    --|         st   ry
    --| ; three axes: 2 = the second lamp's stripes, 1 = across the bend, 0 = along it. an = the angle
    --|         ld   e
    --|         add  ty
    --|         st   an+1
    --|         sub  c4000
    --|         st   an
    --|         ld   c25771
    --|         sub  e
    --|         add  ty
    --|         st   an+2
    --|         ld   two
    --| axis:   st   ax
    --|         st   >x
    --|         ld   an[x]
    --|         st   p+1
    --| sine0:  add  c4000
    --|         st   p
    --| ; s = the sine of p (65536 = a turn), for p+1 and p
    --|         ld   one
    --| sine:   st   xv
    --|         st   >x
    --|         ld   p[b]
    --|         jp   sine1
    --|         add  c8000
    --| sine1:  st   t
    --|         ld   c7fff
    --|         sub  t
    --|         st   q
    --|         ld   t
    --|         add  t
    --|         mul  q
    --|         st   q
    --|         add  q
    --|         st   q
    --|         add  q
    --|         st   q
    --|         mul  q
    --|         st   t
    --|         ld   q
    --|         shr  1
    --|         add  q
    --|         add  t
    --|         shr  1
    --|         st   s[b]
    --|         ld   p[b]
    --|         jp   sine2
    --|         ld   zero
    --|         sub  s[b]
    --|         st   s[b]
    --| sine2:  ld   xv
    --|         sub  one
    --|         jp   sine
    --|         ld   ax
    --|         jn   ring
    --| ; the step a pixel (2^-18 periods), all the way down the screen (1/512), and the place at the first pixel of the first line: the middle stays
    --|         st   >x
    --|         ld   va[x]
    --|         add  va[x]
    --|         st   t
    --|         add  t
    --|         st   t
    --|         mul  rpx
    --|         st   u
    --|         add  u
    --|         mul  s
    --|         st   dx[x]
    --|         ld   t
    --|         mul  rhw
    --|         st   u
    --|         add  u
    --|         mul  s
    --|         st   u
    --|         ld   t
    --|         mul  c3584
    --|         add  t
    --|         mul  s+1
    --|         st   dy[x]
    --|         shr  1
    --|         add  u
    --|         st   u
    --|         ld   of[x]
    --|         shr  2
    --|         sub  u
    --|         st   hi[x]
    --|         ld   ax
    --|         sub  one
    --|         jp   axis
    --|         ld   lk8
    --|         mul  dy
    --|         st   >dyp
    --|         ld   va
    --|         st   >kf
    --|         ld   dx+1
    --|         st   >dxq
    --|         ld   dx+2
    --|         add  dx
    --|         st   >dxw
    --| ; the rings are round that middle
    --|         ld   pt
    --|         sub  four
    --|         jn   lin0
    --|         sub  one
    --|         jp   lin0
    --|         ld   hi
    --|         add  rx
    --|         st   hi
    --|         ld   hi+1
    --|         add  ry
    --|         st   hi+1
    --| lin0:   ld   hi
    --|         st   >p0
    --|         ld   zero
    --|         st   ln
    --|         ld   hi+1
    --|         st   q0n
    --|         ld   hi+2
    --|         add  hi
    --|         st   w0n
    --| ; line by line. Between two lines: the first axis's step and the other two's places. Then the places on the next line, hi + ln x dy (ln = how
    --| ; far down the screen, 65536 = all the way); the first axis's is handed out once the line before it runs
    --| line:   ld   dx
    --|         st   >dxp
    --|         ld   q0n
    --|         st   >q0
    --|         ld   w0n
    --|         st   >w0
    --|         ld   ln
    --|         add  lk
    --|         st   ln
    --|         mul  dy+1
    --|         add  hi+1
    --|         st   q0n
    --|         ld   ln
    --|         mul  dy
    --|         add  hi
    --|         st   u
    --|         ld   ln
    --|         mul  dy+2
    --|         add  hi+2
    --|         add  u
    --|         st   w0n
    --| on:     ld   <av
    --|         jp   on
    --|         ld   u
    --|         st   >p0
    --| off:    ld   <av
    --|         jn   off
    --|         jmp  line
    --|
    --| .data
    --| .align 8
    --| h:      0, 0, 0, 0, 0
    --|         32736
    --|         0, 0
    --| kp:     16384, 26214, 15565, 18842, 14937, 9175, 21299, 30474
    --| kq:     16384, 16384, 17973, 18842, 14937, 9175, 21299, 14746
    --| tk:     480, 728, 904, 1088, 968, 728, 1816, 2184
    --| va:     0, 0, 0
    --| ax:     0
    --| tpx:    16384, 24576, 32767, 32767
    --| an:     0, 0, 0
    --| pt:     0
    --| thw:    30720, 30720, 23040, 23040
    --| dx:     0, 0, 0
    --| ty:     0
    --| tgk:    3641, 8192, 25891, 25891
    --| dy:     0, 0, 0
    --| v:      0
    --| tcl:    0, 27, 37, 37
    --| hi:     0, 0, 0
    --| rx:     0
    --| of:     0, 0, 0
    --| ry:     0
    --| s:      0, 0
    --| p:      0, 0
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| r:      23000, 8192
    --| y:      5836, 16384
    --| ph:     0
    --| fc:     0
    --| e:      16384, 0
    --| rpx:    0
    --| lk:     0
    --| lk8:    0
    --| rhw:    0
    --| sa:     0
    --| th:     -4733
    --| ln:     0
    --| q0n:    0
    --| w0n:    0
    --| xv:     0
    --| t:      0
    --| u:      0
    --| q:      0
    --| zero:   0
    --| one:    1
    --| two:    2
    --| four:   4
    --| seven:  7
    --| c21:    21
    --| c42:    42
    --| c64:    64
    --| c128:   128
    --| c256:   256
    --| c614:   614
    --| c1024:  1024
    --| c2048:  2048
    --| c2389:  2389
    --| c3584:  3584
    --| c4096:  4096
    --| c4352:  4352
    --| c14490: 14490
    --| c25771: 25771
    --| c4000:  16#4000#
    --| c7fff:  16#7FFF#
    --| c8000:  -32768
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"01D5",  -- 000 start  ld   fc
        x"120B",  -- 001        add  <ft
        x"81D5",  -- 002        st   fc
        x"8282",  -- 003        st   >fc
        x"01E9",  -- 004        ld   seven
        x"81E1",  -- 005 hold   st   xv
        x"8310",  -- 006        st   >x
        x"0E00",  -- 007        ld   <k1[x]
        x"3D80",  -- 008        sub  h[x]
        x"81E2",  -- 009        st   t
        x"E00D",  -- 010        jp   hold1
        x"01E5",  -- 011        ld   zero
        x"31E2",  -- 012        sub  t
        x"31ED",  -- 013 hold1  sub  c128
        x"D011",  -- 014        jn   hold2
        x"0E00",  -- 015        ld   <k1[x]
        x"8D80",  -- 016        st   h[x]
        x"01E1",  -- 017 hold2  ld   xv
        x"31E6",  -- 018        sub  one
        x"E005",  -- 019        jp   hold
        x"01D4",  -- 020        ld   ph
        x"501C",  -- 021        shr  14
        x"8310",  -- 022        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 023        ld   <n
        x"31EC",  -- 024        sub  c64                 ; 64 of the 3,440 cells counted are enough
        x"81E2",  -- 025        st   t
        x"01D4",  -- 026        ld   ph
        x"D026",  -- 027        jn   lin
        x"01E2",  -- 028        ld   t
        x"D031",  -- 029        jn   lnext
        x"05CC",  -- 030        ld   tg[b]
        x"31F0",  -- 031        sub  c1024
        x"85CC",  -- 032        st   tg[b]
        x"31F1",  -- 033        sub  c2048
        x"E031",  -- 034        jp   lnext
        x"01F1",  -- 035        ld   c2048
        x"85CC",  -- 036        st   tg[b]
        x"C031",  -- 037        jmp  lnext
        x"01E2",  -- 038 lin    ld   t
        x"1208",  -- 039        add  <n
        x"E031",  -- 040        jp   lnext
        x"01CC",  -- 041        ld   tg
        x"11CD",  -- 042        add  tg+1
        x"11F0",  -- 043        add  c1024
        x"31F7",  -- 044        sub  c25771              ; never closer together than 0.21
        x"E031",  -- 045        jp   lnext
        x"05CC",  -- 046        ld   tg[b]
        x"11F0",  -- 047        add  c1024
        x"85CC",  -- 048        st   tg[b]
        x"01D4",  -- 049 lnext  ld   ph                  ; the line for the next count
        x"11F8",  -- 050        add  c4000
        x"81D4",  -- 051        st   ph
        x"501C",  -- 052        shr  14
        x"8310",  -- 053        st   >x
        x"01D4",  -- 054        ld   ph
        x"D03A",  -- 055        jn   lin2
        x"01E5",  -- 056        ld   zero
        x"C03B",  -- 057        jmp  lthr
        x"01F0",  -- 058 lin2   ld   c1024
        x"15CC",  -- 059 lthr   add  tg[b]
        x"8308",  -- 060        st   >thr
        x"01F9",  -- 061        ld   c7fff
        x"31CE",  -- 062        sub  us
        x"31CF",  -- 063        sub  us+1
        x"81E2",  -- 064        st   t
        x"500A",  -- 065        shr  5
        x"11CE",  -- 066        add  us
        x"8304",  -- 067        st   >low
        x"01E2",  -- 068        ld   t
        x"5008",  -- 069        shr  4
        x"81D0",  -- 070        st   r
        x"01E2",  -- 071        ld   t
        x"31D0",  -- 072        sub  r
        x"81D0",  -- 073        st   r
        x"0181",  -- 074        ld   h+1
        x"4181",  -- 075        mul  h+1
        x"81E2",  -- 076        st   t
        x"41F6",  -- 077        mul  c14490
        x"11E2",  -- 078        add  t
        x"11F5",  -- 079        add  c4352
        x"31D1",  -- 080        sub  r+1
        x"5006",  -- 081        shr  3
        x"11D1",  -- 082        add  r+1
        x"81D1",  -- 083        st   r+1
        x"01E6",  -- 084        ld   one
        x"81E1",  -- 085 nw     st   xv
        x"8310",  -- 086        st   >x
        x"05D2",  -- 087        ld   y[b]
        x"45D0",  -- 088        mul  r[b]
        x"81E2",  -- 089        st   t
        x"01F4",  -- 090        ld   c4096
        x"31E2",  -- 091        sub  t
        x"81E2",  -- 092        st   t
        x"11E2",  -- 093        add  t
        x"81E2",  -- 094        st   t
        x"11E2",  -- 095        add  t
        x"81E2",  -- 096        st   t
        x"11E2",  -- 097        add  t
        x"81E2",  -- 098        st   t
        x"05D2",  -- 099        ld   y[b]
        x"41E2",  -- 100        mul  t
        x"81E2",  -- 101        st   t
        x"11E2",  -- 102        add  t
        x"81E2",  -- 103        st   t
        x"11E2",  -- 104        add  t
        x"85D2",  -- 105        st   y[b]
        x"31F4",  -- 106        sub  c4096
        x"E06E",  -- 107        jp   nw1
        x"01F4",  -- 108        ld   c4096
        x"85D2",  -- 109        st   y[b]
        x"05CC",  -- 110 nw1    ld   tg[b]               ; the bounds in use ease toward tg; angle (e) and bend (e+1) glide after K3 and P12
        x"35CE",  -- 111        sub  us[b]
        x"5006",  -- 112        shr  3
        x"15CE",  -- 113        add  us[b]
        x"85CE",  -- 114        st   us[b]
        x"0582",  -- 115        ld   h+2[b]
        x"35D6",  -- 116        sub  e[b]
        x"5006",  -- 117        shr  3
        x"15D6",  -- 118        add  e[b]
        x"85D6",  -- 119        st   e[b]
        x"01E1",  -- 120        ld   xv
        x"31E6",  -- 121        sub  one
        x"E055",  -- 122        jp   nw
        x"01D2",  -- 123        ld   y
        x"8302",  -- 124        st   >g
        x"0185",  -- 125        ld   h+5                 ; camera strength in 64 steps
        x"11EE",  -- 126        add  c256
        x"8288",  -- 127        st   >cam
        x"0184",  -- 128        ld   h+4
        x"8284",  -- 129        st   >lmp
        x"0180",  -- 130        ld   h
        x"8242",  -- 131        st   >pat
        x"5018",  -- 132        shr  12
        x"81AB",  -- 133        st   pt
        x"8310",  -- 134        st   >x
        x"01D3",  -- 135        ld   y+1
        x"4D88",  -- 136        mul  kp[x]
        x"81A0",  -- 137        st   va
        x"81A2",  -- 138        st   va+2
        x"01D3",  -- 139        ld   y+1
        x"4D90",  -- 140        mul  kq[x]
        x"81A1",  -- 141        st   va+1
        x"01AB",  -- 142        ld   pt
        x"31E6",  -- 143        sub  one
        x"E095",  -- 144        jp   pat1
        x"01EF",  -- 145        ld   c614
        x"81DC",  -- 146        st   sa
        x"01F8",  -- 147        ld   c4000
        x"C098",  -- 148        jmp  pat2
        x"01F2",  -- 149 pat1   ld   c2389
        x"81DC",  -- 150        st   sa
        x"01E5",  -- 151        ld   zero
        x"81B3",  -- 152 pat2   st   ty
        x"020A",  -- 153        ld   <cls
        x"8310",  -- 154        st   >x
        x"0DA4",  -- 155        ld   tpx[x]
        x"81D8",  -- 156        st   rpx
        x"0DAC",  -- 157        ld   thw[x]
        x"81DB",  -- 158        st   rhw
        x"0D98",  -- 159        ld   tk[x]
        x"81DA",  -- 160        st   lk8                 ; (8 x)
        x"5006",  -- 161        shr  3
        x"81D9",  -- 162        st   lk
        x"01D7",  -- 163        ld   e+1
        x"41D7",  -- 164        mul  e+1
        x"81E2",  -- 165        st   t
        x"01A0",  -- 166        ld   va
        x"11A0",  -- 167        add  va
        x"81E3",  -- 168        st   u
        x"11E3",  -- 169        add  u
        x"41E2",  -- 170        mul  t
        x"81E2",  -- 171        st   t
        x"41F7",  -- 172        mul  c25771
        x"11E2",  -- 173        add  t
        x"11E2",  -- 174        add  t
        x"81E3",  -- 175        st   u
        x"8301",  -- 176        st   >g0
        x"4DB4",  -- 177        mul  tgk[x]
        x"81E2",  -- 178        st   t
        x"11E2",  -- 179        add  t
        x"81E2",  -- 180        st   t
        x"11E2",  -- 181        add  t
        x"8290",  -- 182        st   >gk
        x"01E3",  -- 183        ld   u
        x"41DA",  -- 184        mul  lk8
        x"8250",  -- 185        st   >gy
        x"0186",  -- 186        ld   h+6
        x"41EA",  -- 187        mul  c21
        x"1DBC",  -- 188        add  tcl[x]
        x"81E2",  -- 189        st   t
        x"01CE",  -- 190        ld   us
        x"11F9",  -- 191        add  c7fff
        x"31CF",  -- 192        sub  us+1
        x"41EB",  -- 193        mul  c42
        x"11E2",  -- 194        add  t
        x"8281",  -- 195        st   >cl
        x"0187",  -- 196        ld   h+7
        x"31F8",  -- 197        sub  c4000
        x"81BB",  -- 198        st   v
        x"020B",  -- 199        ld   <ft
        x"31E7",  -- 200        sub  two
        x"D0CD",  -- 201        jn   mov3
        x"01BB",  -- 202        ld   v
        x"11BB",  -- 203        add  v
        x"81BB",  -- 204        st   v
        x"01A0",  -- 205 mov3   ld   va
        x"41DC",  -- 206        mul  sa
        x"41BB",  -- 207        mul  v
        x"81E2",  -- 208        st   t
        x"11C4",  -- 209        add  of
        x"81C4",  -- 210        st   of
        x"01C6",  -- 211        ld   of+2
        x"31E2",  -- 212        sub  t
        x"81C6",  -- 213        st   of+2
        x"01E2",  -- 214        ld   t
        x"5004",  -- 215        shr  2
        x"11C5",  -- 216        add  of+1
        x"81C5",  -- 217        st   of+1
        x"01EE",  -- 218        ld   c256
        x"41BB",  -- 219        mul  v
        x"11DD",  -- 220        add  th
        x"81DD",  -- 221        st   th
        x"11F6",  -- 222        add  c14490
        x"81CB",  -- 223        st   p+1
        x"01FA",  -- 224        ld   c8000
        x"81A3",  -- 225        st   ax
        x"01DD",  -- 226        ld   th
        x"C0FA",  -- 227        jmp  sine0
        x"01A0",  -- 228 ring   ld   va
        x"11A0",  -- 229        add  va
        x"11A0",  -- 230        add  va
        x"41C8",  -- 231        mul  s
        x"81C3",  -- 232        st   rx
        x"01A1",  -- 233        ld   va+1
        x"41C9",  -- 234        mul  s+1
        x"81C7",  -- 235        st   ry
        x"01D6",  -- 236        ld   e
        x"11B3",  -- 237        add  ty
        x"81A9",  -- 238        st   an+1
        x"31F8",  -- 239        sub  c4000
        x"81A8",  -- 240        st   an
        x"01F7",  -- 241        ld   c25771
        x"31D6",  -- 242        sub  e
        x"11B3",  -- 243        add  ty
        x"81AA",  -- 244        st   an+2
        x"01E7",  -- 245        ld   two
        x"81A3",  -- 246 axis   st   ax
        x"8310",  -- 247        st   >x
        x"0DA8",  -- 248        ld   an[x]
        x"81CB",  -- 249        st   p+1
        x"11F8",  -- 250 sine0  add  c4000
        x"81CA",  -- 251        st   p
        x"01E6",  -- 252        ld   one
        x"81E1",  -- 253 sine   st   xv
        x"8310",  -- 254        st   >x
        x"05CA",  -- 255        ld   p[b]
        x"E102",  -- 256        jp   sine1
        x"11FA",  -- 257        add  c8000
        x"81E2",  -- 258 sine1  st   t
        x"01F9",  -- 259        ld   c7fff
        x"31E2",  -- 260        sub  t
        x"81E4",  -- 261        st   q
        x"01E2",  -- 262        ld   t
        x"11E2",  -- 263        add  t
        x"41E4",  -- 264        mul  q
        x"81E4",  -- 265        st   q
        x"11E4",  -- 266        add  q
        x"81E4",  -- 267        st   q
        x"11E4",  -- 268        add  q
        x"81E4",  -- 269        st   q
        x"41E4",  -- 270        mul  q
        x"81E2",  -- 271        st   t
        x"01E4",  -- 272        ld   q
        x"5002",  -- 273        shr  1
        x"11E4",  -- 274        add  q
        x"11E2",  -- 275        add  t
        x"5002",  -- 276        shr  1
        x"85C8",  -- 277        st   s[b]
        x"05CA",  -- 278        ld   p[b]
        x"E11B",  -- 279        jp   sine2
        x"01E5",  -- 280        ld   zero
        x"35C8",  -- 281        sub  s[b]
        x"85C8",  -- 282        st   s[b]
        x"01E1",  -- 283 sine2  ld   xv
        x"31E6",  -- 284        sub  one
        x"E0FD",  -- 285        jp   sine
        x"01A3",  -- 286        ld   ax
        x"D0E4",  -- 287        jn   ring
        x"8310",  -- 288        st   >x
        x"0DA0",  -- 289        ld   va[x]
        x"1DA0",  -- 290        add  va[x]
        x"81E2",  -- 291        st   t
        x"11E2",  -- 292        add  t
        x"81E2",  -- 293        st   t
        x"41D8",  -- 294        mul  rpx
        x"81E3",  -- 295        st   u
        x"11E3",  -- 296        add  u
        x"41C8",  -- 297        mul  s
        x"8DB0",  -- 298        st   dx[x]
        x"01E2",  -- 299        ld   t
        x"41DB",  -- 300        mul  rhw
        x"81E3",  -- 301        st   u
        x"11E3",  -- 302        add  u
        x"41C8",  -- 303        mul  s
        x"81E3",  -- 304        st   u
        x"01E2",  -- 305        ld   t
        x"41F3",  -- 306        mul  c3584
        x"11E2",  -- 307        add  t
        x"41C9",  -- 308        mul  s+1
        x"8DB8",  -- 309        st   dy[x]
        x"5002",  -- 310        shr  1
        x"11E3",  -- 311        add  u
        x"81E3",  -- 312        st   u
        x"0DC4",  -- 313        ld   of[x]
        x"5004",  -- 314        shr  2
        x"31E3",  -- 315        sub  u
        x"8DC0",  -- 316        st   hi[x]
        x"01A3",  -- 317        ld   ax
        x"31E6",  -- 318        sub  one
        x"E0F6",  -- 319        jp   axis
        x"01DA",  -- 320        ld   lk8
        x"41B8",  -- 321        mul  dy
        x"8248",  -- 322        st   >dyp
        x"01A0",  -- 323        ld   va
        x"8244",  -- 324        st   >kf
        x"01B1",  -- 325        ld   dx+1
        x"8222",  -- 326        st   >dxq
        x"01B2",  -- 327        ld   dx+2
        x"11B0",  -- 328        add  dx
        x"8221",  -- 329        st   >dxw
        x"01AB",  -- 330        ld   pt
        x"31E8",  -- 331        sub  four
        x"D155",  -- 332        jn   lin0
        x"31E6",  -- 333        sub  one
        x"E155",  -- 334        jp   lin0
        x"01C0",  -- 335        ld   hi
        x"11C3",  -- 336        add  rx
        x"81C0",  -- 337        st   hi
        x"01C1",  -- 338        ld   hi+1
        x"11C7",  -- 339        add  ry
        x"81C1",  -- 340        st   hi+1
        x"01C0",  -- 341 lin0   ld   hi
        x"8241",  -- 342        st   >p0
        x"01E5",  -- 343        ld   zero
        x"81DE",  -- 344        st   ln
        x"01C1",  -- 345        ld   hi+1
        x"81DF",  -- 346        st   q0n
        x"01C2",  -- 347        ld   hi+2
        x"11C0",  -- 348        add  hi
        x"81E0",  -- 349        st   w0n
        x"01B0",  -- 350 line   ld   dx
        x"8224",  -- 351        st   >dxp
        x"01DF",  -- 352        ld   q0n
        x"8230",  -- 353        st   >q0
        x"01E0",  -- 354        ld   w0n
        x"8228",  -- 355        st   >w0
        x"01DE",  -- 356        ld   ln
        x"11D9",  -- 357        add  lk
        x"81DE",  -- 358        st   ln
        x"41B9",  -- 359        mul  dy+1
        x"11C1",  -- 360        add  hi+1
        x"81DF",  -- 361        st   q0n
        x"01DE",  -- 362        ld   ln
        x"41B8",  -- 363        mul  dy
        x"11C0",  -- 364        add  hi
        x"81E3",  -- 365        st   u
        x"01DE",  -- 366        ld   ln
        x"41BA",  -- 367        mul  dy+2
        x"11C2",  -- 368        add  hi+2
        x"11E3",  -- 369        add  u
        x"81E0",  -- 370        st   w0n
        x"0209",  -- 371 on     ld   <av
        x"E173",  -- 372        jp   on
        x"01E3",  -- 373        ld   u
        x"8241",  -- 374        st   >p0
        x"0209",  -- 375 off    ld   <av
        x"D177",  -- 376        jn   off
        x"C15E",  -- 377        jmp  line
        x"0000",  -- 378
        x"0000",  -- 379
        x"0000",  -- 380
        x"0000",  -- 381
        x"0000",  -- 382
        x"0000",  -- 383
        x"0000",  -- 384 h      0, 0, 0, 0, 0
        x"0000",  -- 385        0, 0, 0, 0, 0
        x"0000",  -- 386        0, 0, 0, 0, 0
        x"0000",  -- 387        0, 0, 0, 0, 0
        x"0000",  -- 388        0, 0, 0, 0, 0
        x"7FE0",  -- 389        32736
        x"0000",  -- 390        0, 0
        x"0000",  -- 391        0, 0
        x"4000",  -- 392 kp     16384, 26214, 15565, 18842, 14937, 9175, 21299, 30474
        x"6666",  -- 393        16384, 26214, 15565, 18842, 14937, 9175, 21299, 30474
        x"3CCD",  -- 394        16384, 26214, 15565, 18842, 14937, 9175, 21299, 30474
        x"499A",  -- 395        16384, 26214, 15565, 18842, 14937, 9175, 21299, 30474
        x"3A59",  -- 396        16384, 26214, 15565, 18842, 14937, 9175, 21299, 30474
        x"23D7",  -- 397        16384, 26214, 15565, 18842, 14937, 9175, 21299, 30474
        x"5333",  -- 398        16384, 26214, 15565, 18842, 14937, 9175, 21299, 30474
        x"770A",  -- 399        16384, 26214, 15565, 18842, 14937, 9175, 21299, 30474
        x"4000",  -- 400 kq     16384, 16384, 17973, 18842, 14937, 9175, 21299, 14746
        x"4000",  -- 401        16384, 16384, 17973, 18842, 14937, 9175, 21299, 14746
        x"4635",  -- 402        16384, 16384, 17973, 18842, 14937, 9175, 21299, 14746
        x"499A",  -- 403        16384, 16384, 17973, 18842, 14937, 9175, 21299, 14746
        x"3A59",  -- 404        16384, 16384, 17973, 18842, 14937, 9175, 21299, 14746
        x"23D7",  -- 405        16384, 16384, 17973, 18842, 14937, 9175, 21299, 14746
        x"5333",  -- 406        16384, 16384, 17973, 18842, 14937, 9175, 21299, 14746
        x"399A",  -- 407        16384, 16384, 17973, 18842, 14937, 9175, 21299, 14746
        x"01E0",  -- 408 tk     480, 728, 904, 1088, 968, 728, 1816, 2184
        x"02D8",  -- 409        480, 728, 904, 1088, 968, 728, 1816, 2184
        x"0388",  -- 410        480, 728, 904, 1088, 968, 728, 1816, 2184
        x"0440",  -- 411        480, 728, 904, 1088, 968, 728, 1816, 2184
        x"03C8",  -- 412        480, 728, 904, 1088, 968, 728, 1816, 2184
        x"02D8",  -- 413        480, 728, 904, 1088, 968, 728, 1816, 2184
        x"0718",  -- 414        480, 728, 904, 1088, 968, 728, 1816, 2184
        x"0888",  -- 415        480, 728, 904, 1088, 968, 728, 1816, 2184
        x"0000",  -- 416 va     0, 0, 0
        x"0000",  -- 417        0, 0, 0
        x"0000",  -- 418        0, 0, 0
        x"0000",  -- 419 ax     0
        x"4000",  -- 420 tpx    16384, 24576, 32767, 32767
        x"6000",  -- 421        16384, 24576, 32767, 32767
        x"7FFF",  -- 422        16384, 24576, 32767, 32767
        x"7FFF",  -- 423        16384, 24576, 32767, 32767
        x"0000",  -- 424 an     0, 0, 0
        x"0000",  -- 425        0, 0, 0
        x"0000",  -- 426        0, 0, 0
        x"0000",  -- 427 pt     0
        x"7800",  -- 428 thw    30720, 30720, 23040, 23040
        x"7800",  -- 429        30720, 30720, 23040, 23040
        x"5A00",  -- 430        30720, 30720, 23040, 23040
        x"5A00",  -- 431        30720, 30720, 23040, 23040
        x"0000",  -- 432 dx     0, 0, 0
        x"0000",  -- 433        0, 0, 0
        x"0000",  -- 434        0, 0, 0
        x"0000",  -- 435 ty     0
        x"0E39",  -- 436 tgk    3641, 8192, 25891, 25891
        x"2000",  -- 437        3641, 8192, 25891, 25891
        x"6523",  -- 438        3641, 8192, 25891, 25891
        x"6523",  -- 439        3641, 8192, 25891, 25891
        x"0000",  -- 440 dy     0, 0, 0
        x"0000",  -- 441        0, 0, 0
        x"0000",  -- 442        0, 0, 0
        x"0000",  -- 443 v      0
        x"0000",  -- 444 tcl    0, 27, 37, 37
        x"001B",  -- 445        0, 27, 37, 37
        x"0025",  -- 446        0, 27, 37, 37
        x"0025",  -- 447        0, 27, 37, 37
        x"0000",  -- 448 hi     0, 0, 0
        x"0000",  -- 449        0, 0, 0
        x"0000",  -- 450        0, 0, 0
        x"0000",  -- 451 rx     0
        x"0000",  -- 452 of     0, 0, 0
        x"0000",  -- 453        0, 0, 0
        x"0000",  -- 454        0, 0, 0
        x"0000",  -- 455 ry     0
        x"0000",  -- 456 s      0, 0
        x"0000",  -- 457        0, 0
        x"0000",  -- 458 p      0, 0
        x"0000",  -- 459        0, 0
        x"1000",  -- 460 tg     4096, 4096
        x"1000",  -- 461        4096, 4096
        x"1000",  -- 462 us     4096, 4096
        x"1000",  -- 463        4096, 4096
        x"59D8",  -- 464 r      23000, 8192
        x"2000",  -- 465        23000, 8192
        x"16CC",  -- 466 y      5836, 16384
        x"4000",  -- 467        5836, 16384
        x"0000",  -- 468 ph     0
        x"0000",  -- 469 fc     0
        x"4000",  -- 470 e      16384, 0
        x"0000",  -- 471        16384, 0
        x"0000",  -- 472 rpx    0
        x"0000",  -- 473 lk     0
        x"0000",  -- 474 lk8    0
        x"0000",  -- 475 rhw    0
        x"0000",  -- 476 sa     0
        x"ED83",  -- 477 th     -4733
        x"0000",  -- 478 ln     0
        x"0000",  -- 479 q0n    0
        x"0000",  -- 480 w0n    0
        x"0000",  -- 481 xv     0
        x"0000",  -- 482 t      0
        x"0000",  -- 483 u      0
        x"0000",  -- 484 q      0
        x"0000",  -- 485 zero   0
        x"0001",  -- 486 one    1
        x"0002",  -- 487 two    2
        x"0004",  -- 488 four   4
        x"0007",  -- 489 seven  7
        x"0015",  -- 490 c21    21
        x"002A",  -- 491 c42    42
        x"0040",  -- 492 c64    64
        x"0080",  -- 493 c128   128
        x"0100",  -- 494 c256   256
        x"0266",  -- 495 c614   614
        x"0400",  -- 496 c1024  1024
        x"0800",  -- 497 c2048  2048
        x"0955",  -- 498 c2389  2389
        x"0E00",  -- 499 c3584  3584
        x"1000",  -- 500 c4096  4096
        x"1100",  -- 501 c4352  4352
        x"389A",  -- 502 c14490 14490
        x"64AB",  -- 503 c25771 25771
        x"4000",  -- 504 c4000  16#4000#
        x"7FFF",  -- 505 c7fff  16#7FFF#
        x"8000",  -- 506 c8000  -32768
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_lvq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_caq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cbq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_mpq  : std_logic_vector(C_PB - 1 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');

    constant C_LIT : t_rom8(0 to 511)  := f_lit;
    constant C_ABE : t_rom4            := f_abc(0);
    constant C_ABO : t_rom4            := f_abc(1);
    constant C_NOE : t_rom8(0 to 511)  := f_noi(0);
    constant C_NOO : t_rom8(0 to 511)  := f_noi(1);
    constant C_COL : t_rom16(0 to 255) := f_col;
    constant C_AL1 : t_rom4            := f_alp;
    constant C_AL2 : t_rom4            := f_alp;
    constant C_TOH : t_rom8(0 to 511)  := f_ton(1);
    constant C_TOL : t_rom8(0 to 511)  := f_ton(0);

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_cb : signal is true;
    attribute no_rw_check of r_mp : signal is true;
    attribute no_rw_check of r_pm : signal is true;
    attribute no_rw_check of r_ls : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                                -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- 1080-line units a pixel, in halves
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_inc  : unsigned(15 downto 0) := to_unsigned(2731, 16);  -- rows of the map a line, 0.16

    ---------------------------------------------------------------------------
    -- Generated avid
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    signal s1_y, s2_y, s3_y, s4_y : unsigned(9 downto 0) := (others => '0');
    signal s1_u, s2_u, s1_v, s2_v : unsigned(9 downto 1) := (others => '0');
    signal s3_u, s3_v : std_logic_vector(8 downto 0) := (others => '0');   -- colour with its source chosen, signed
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s5_y   : unsigned(9 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(14 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_ln   : unsigned(10 downto 0) := (others => '0');        -- the active line, 0 at the top
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11

    -- Osc
    signal o_ph   : std_logic := '0';
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_yy, o_op : unsigned(7 downto 0) := (others => '0');
    signal o_w, o_a : signed(7 downto 0) := (others => '0');
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);
    signal s4_ou, s4_ov : signed(7 downto 0) := (others => '0');

    -- the live picture at the engine's end
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P - 7) := (others => '1');
    signal l0_y, l1_y, l2_y : unsigned(9 downto 0) := (others => '0');
    signal s_par  : std_logic := '0';                                -- odd pixel, as it goes into the ring
    signal l0_x, l1_x, l2_x : std_logic := '0';
    signal l0_c, l2_c, l3_c : signed(8 downto 0) := (others => '0');
    signal l1_ca  : signed(11 downto 0) := (others => '0');
    signal l1_cb  : signed(12 downto 0) := (others => '0');
    signal l1_d   : signed(10 downto 0) := (others => '0');
    signal l2_pa  : signed(13 downto 0) := (others => '0');
    signal l2_pb  : signed(14 downto 0) := (others => '0');
    constant C_WALL : unsigned(9 downto 0) := to_unsigned(760, 10);    -- its own scene: a pale wall
    signal l_y    : unsigned(9 downto 0) := (others => '0');
    signal l_u, l_v : signed(8 downto 0) := (others => '0');

    -- cell clock
    signal c_h    : unsigned(4 downto 0) := (others => '0');         -- the clock within a cell, 0 when its first pixel is at t6
    signal c_s    : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(6 downto 0) := (others => '0');      -- its column; the one before
    signal c_run, c_pre, c_v1, c_end, c_q8, c_q9 : std_logic := '0';
    signal c_l    : std_logic := '0';                              -- a cell's last clock
    signal s_cm2  : unsigned(4 downto 0);
    signal c_go   : std_logic := '0';                                -- a line of its own in vertical blanking
    signal z_run  : std_logic := '0';                                -- nine of them after every field
    signal z_n    : unsigned(3 downto 0) := (others => '0');
    signal k_fy   : unsigned(21 downto 0) := (others => '0');        -- rows of cells, 6.16, at this line
    signal k_l0, k_r1, k_r2 : std_logic := '0';                      -- first line of a row; a row above it, two rows
    signal k_ls   : unsigned(1 downto 0) := (others => '0');
    signal k_ln   : unsigned(3 downto 0) := (others => '0');         -- lines of the row counted so far
    signal k_cnt, k_fst : std_logic := '0';
    signal s_fy   : unsigned(15 downto 0) := (others => '0');        -- the place in row s_vb of the line being prepared, 0.16
    signal s_va, s_vb, s_vd : unsigned(5 downto 0) := (others => '0');
    signal c_bk   : std_logic := '0';

    -- cells coming in
    signal s6_y, s6_r : unsigned(9 downto 0) := (others => '0');
    signal s_cs   : unsigned(12 downto 0) := (others => '0');
    signal s_sm, s_ct : unsigned(15 downto 0) := (others => '0');
    signal s_caa  : unsigned(7 downto 0);
    signal s_cwa  : unsigned(7 downto 0) := (others => '0');
    signal s_cwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cwe  : std_logic := '0';

    -- the passes: q(k) = k clocks after a cell's first one
    signal q_b    : std_logic := '0';                                -- this line finishes a row of cells
    signal q      : std_logic_vector(15 downto 1) := (others => '0');
    signal s_cw   : unsigned(6 downto 0) := (others => '0');         -- the column being finished (from q(8) on)
    signal x_a    : signed(12 downto 0) := (others => '0');
    signal x_al   : signed(1 downto 0) := (others => '0');
    signal x_b    : unsigned(7 downto 0) := (others => '0');
    signal x_p    : signed(22 downto 0);                             -- the product: two halves, added where it is used
    signal x_pl, x_ph : signed(18 downto 0) := (others => '0');
    signal s_pl   : signed(12 downto 0) := (others => '0');
    signal s_gs   : signed(19 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := (others => '0');
    signal s_hv   : unsigned(11 downto 0) := to_unsigned(1720, 12);  -- its own scene: a few slow swells in the wall
    signal s_mvr  : unsigned(5 downto 0) := (others => '0');         -- the row being written
    signal s_mwa  : unsigned(11 downto 0) := (others => '0');
    signal s_mwd  : std_logic_vector(C_PB - 1 downto 0) := (others => '0');
    signal s_mwe  : std_logic := '0';

    -- cells beyond a line
    signal s_thr  : unsigned(9 downto 0) := to_unsigned(128, 10);    -- the line, counted from the dark end or (s_inv) from the light end
    signal s_inv  : std_logic := '0';
    signal s_byd, s_smp : std_logic := '0';
    signal s_cnt  : unsigned(9 downto 0) := (others => '0');         -- stops at 512

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(2 downto 0) := "000";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal w_thr  : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_cam  : unsigned(6 downto 0) := to_unsigned(64, 7);      -- camera strength, 0 .. 64
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - that
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

    -- the map on its way out
    signal s_adr  : unsigned(11 downto 0) := (others => '0');
    signal s_sq1, s_sq2, s_rb : unsigned(C_PB - 1 downto 0) := (others => '0');
    signal s_ma   : signed(C_PB downto 0) := (others => '0');
    signal s_mb   : unsigned(7 downto 0) := (others => '0');
    signal s_mpl  : signed(C_PB + 4 downto 0) := (others => '0');
    signal s_mph  : signed(C_PB + 4 downto 0) := (others => '0');
    signal s_mp   : signed(C_PB + 8 downto 0);
    signal s_wa, s_wc : unsigned(7 downto 0) := (others => '0');
    signal s_sum  : signed(C_PB + 9 downto 0) := (others => '0');
    signal s_bwa  : unsigned(7 downto 0) := (others => '0');
    signal s_bwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bwe  : std_logic := '0';
    signal s_cba  : unsigned(7 downto 0);

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the engine's light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

    ---------------------------------------------------------------------------
    -- Engine
    ---------------------------------------------------------------------------
    -- what the processor hands out for it
    signal s_pat  : unsigned(2 downto 0) := "001";                   -- the pattern: 0 blinds, spectrum, dots, grid, rings, leaves, water, 7 words
    signal s_lmp  : unsigned(1 downto 0) := "00";                    -- the lamp: white, warm, pink, rainbow
    signal s_new, s_old : unsigned(C_PB - 1 downto 0) := (others => '0');    -- a cell of this field, and what the map holds there
    signal s_gk, s_g0 : unsigned(15 downto 0) := (others => '0');    -- the map's steps -> phase: along the line, at its start
    signal s_gy   : unsigned(7 downto 0) := (others => '0');         -- the same for the slope down
    signal s_cl   : unsigned(8 downto 0) := (others => '0');         -- how dark the light starts, 1/64 octaves
    signal s_kf   : unsigned(8 downto 0) := (others => '0');         -- how steep the pattern is by itself, 1/4096 period a pixel
    signal s_dyp  : signed(11 downto 0) := (others => '0');          -- the bent axis down the screen, 1/4096 period a line
    signal s_dxp  : signed(15 downto 0) := (others => '0');          -- and across, 2^-18 period a pixel: used once a line, then 0
    signal s_dxq  : signed(14 downto 0) := (others => '0');          -- the other axis, and both lamps' together, 2^-17 period a pixel
    signal s_dxw  : signed(15 downto 0) := (others => '0');
    signal s_p0, s_q0 : unsigned(15 downto 0) := (others => '0');    -- phases at the first pixel of a line, 7.9 periods
    signal s_w0   : unsigned(9 downto 0) := (others => '0');         -- 0.10

    -- which kind of pattern
    signal m_str, m_dot, m_grd, m_rng, m_wrd, m_noi, m_fld, m_rot : std_logic := '0';
    signal m_thr  : unsigned(9 downto 0) := (others => '0');
    signal m_shf  : unsigned(3 downto 0) := (others => '0');         -- odd rows: quarters of a period

    -- the walk's gain
    signal x_k    : unsigned(1 downto 0) := "00";
    signal d_rq   : unsigned(C_PB + 3 downto 0) := (others => '0');
    signal d_go   : std_logic := '0';
    signal d_st, d_sd : unsigned(1 downto 0) := "00";                -- the three cells of its own after a line; the one whose P is on its way
    signal d_e    : std_logic := '0';
    signal d_rp   : unsigned(6 downto 0) := (others => '0');
    signal d_gs   : signed(22 downto 0) := (others => '0');          -- P of a column: 2 N^2 P = 2^18 x its periods
    signal d_r0   : unsigned(16 downto 0) := (others => '0');        -- the phase at the line's start, 7.10 periods
    signal d_rl   : signed(16 downto 0) := (others => '0');
    signal d_dn, d_dl : signed(17 downto 0) := (others => '0');
    signal d_en, d_ec : signed(18 downto 0) := (others => '0');
    signal d_es   : signed(19 downto 0) := (others => '0');
    signal d_s    : signed(22 downto 0) := (others => '0');
    signal d_v    : unsigned(24 downto 0) := (others => '0');
    signal d_qa   : unsigned(23 downto 0) := (others => '0');
    signal d_wa   : unsigned(16 downto 0) := (others => '0');

    -- the slope down the map, the horizons
    signal s_sy   : signed(12 downto 0) := (others => '0');          -- row above less row below, 1/4096
    signal h_q, h_o : std_logic_vector(15 downto 0) := (others => '0');   -- the horizons' words of this column and the one before
    signal h_oo   : unsigned(7 downto 0) := (others => '0');
    signal h_b    : unsigned(7 downto 0) := (others => '0');
    signal h_d    : signed(8 downto 0) := (others => '0');
    signal h_e    : signed(9 downto 0) := (others => '0');
    signal h_in   : signed(10 downto 0) := (others => '0');
    signal h_df   : signed(11 downto 0) := (others => '0');

    -- the lamp's light, a column at a time
    signal lq     : std_logic_vector(20 downto 9) := (others => '0');
    signal l_rm, l_r0, l_rp : unsigned(9 downto 0) := (others => '0');
    signal l_sx   : signed(10 downto 0) := (others => '0');
    signal l_tu   : unsigned(10 downto 0) := (others => '0');
    signal l_ts   : std_logic := '0';
    signal l_e    : signed(12 downto 0) := (others => '0');
    signal l_w    : unsigned(6 downto 0) := (others => '0');         -- the column
    signal l_wv, l_lwv : std_logic := '0';
    signal l_last, l_lst, l_bk, l_ini : std_logic := '0';
    signal l_ad   : unsigned(8 downto 0);
    signal s_ltq, l_lq : std_logic_vector(7 downto 0) := (others => '0');
    signal l_a, l_c : unsigned(9 downto 0) := (others => '0');
    signal l_o    : unsigned(3 downto 0) := (others => '0');
    signal l_x, l_xh : unsigned(7 downto 0) := (others => '0');
    signal l_lwa  : unsigned(6 downto 0) := (others => '0');
    signal s_lsa  : unsigned(7 downto 0);
    signal s_lsq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_lwa  : unsigned(7 downto 0) := (others => '0');
    signal s_lwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_lwe  : std_logic := '0';

    -- straight between the columns
    signal a_c    : unsigned(4 downto 0) := (others => '0');
    signal a_l    : std_logic := '0';
    signal a_g    : unsigned(6 downto 0) := (others => '0');
    signal a_nx, a_cu : std_logic_vector(15 downto 0) := (others => '0');
    signal a_d1, a_d2 : signed(10 downto 0) := (others => '0');
    signal a_v1, a_v2 : unsigned(12 downto 0) := (others => '0');

    -- how wide an edge is
    signal k_v    : signed(13 downto 0) := (others => '0');
    signal k_u, k_m, k_f : unsigned(10 downto 0) := (others => '0');
    signal k_a, k_b : unsigned(2 downto 0) := "000";                 -- which edge in the table; which 7 bits of the distance; no pattern left
    signal k_c    : unsigned(1 downto 0) := "00";
    signal k_z    : std_logic := '0';

    -- phases, 7.10 periods
    signal p14, q14, p15 : unsigned(16 downto 0) := (others => '0');
    signal w14, w15 : unsigned(9 downto 0) := (others => '0');
    signal p16, q16 : unsigned(15 downto 0) := (others => '0');
    signal p17, q17 : unsigned(15 downto 0) := (others => '0');
    signal x18, x19, x20, x21, x22 : signed(17 downto 0) := (others => '0');
    signal y18, y19, y20, y21 : signed(17 downto 0) := (others => '0');
    signal y22    : signed(10 downto 0) := (others => '0');
    signal d23, d24, dw22, dn23 : signed(10 downto 0) := (others => '0');
    signal n23    : unsigned(4 downto 0) := (others => '0');
    signal d25, f17 : unsigned(6 downto 0) := (others => '0');
    signal s_al1, s_al2 : std_logic_vector(3 downto 0) := (others => '0');
    signal a27, f19 : unsigned(3 downto 0) := (others => '0');
    signal f16    : signed(10 downto 0) := (others => '0');          -- the second lamp's distance

    -- letters, and the hash they share with the dots
    signal h_2    : unsigned(4 downto 0) := (others => '0');
    signal h_c    : unsigned(2 downto 0) := (others => '0');
    signal t16_ke, t16_ko : unsigned(1 downto 0) := (others => '0');
    signal t16_s, t17_s : std_logic := '0';
    signal t16_fx, t17_fx, t18_fx : unsigned(3 downto 0) := (others => '0');
    signal t16_fy, t17_fy, t18_fy, t19_fy : unsigned(3 downto 0) := (others => '0');
    signal t16_r  : unsigned(2 downto 0) := (others => '0');
    signal t16_w, t17_w : std_logic := '0';
    signal s_abe, s_abo : std_logic_vector(3 downto 0) := (others => '0');
    signal t18_a, t18_b, t18_c, t18_d : unsigned(1 downto 0) := (others => '0');
    signal t19_t, t19_b, t20_t : unsigned(5 downto 0) := (others => '0');
    signal t20_p  : signed(10 downto 0) := (others => '0');
    signal t21_v  : unsigned(7 downto 0) := (others => '0');

    -- noise: a value every eight pixels from two places in the tile
    signal n_en   : std_logic := '0';
    signal n_pre  : unsigned(5 downto 0) := (others => '0');
    signal n_c    : unsigned(2 downto 0) := "000";
    signal n_u, n_v : unsigned(11 downto 0) := (others => '0');
    signal n_ae, n_ao : unsigned(8 downto 0) := (others => '0');
    signal n_f1   : unsigned(7 downto 0) := (others => '0');
    signal n_f2, n_f3 : unsigned(6 downto 0) := (others => '0');
    signal s_noe, s_noo : std_logic_vector(7 downto 0) := (others => '0');
    signal n_a, n_b : unsigned(7 downto 0) := (others => '0');
    signal n_x1, n_x2, n_r, n_r0, n_ha : unsigned(9 downto 0) := (others => '0');
    signal n_fr   : unsigned(6 downto 0) := (others => '0');
    signal n_d    : signed(10 downto 0) := (others => '0');
    signal n_p    : signed(14 downto 0) := (others => '0');
    signal n_ph   : signed(13 downto 0) := (others => '0');
    signal n_cx   : signed(11 downto 0) := (others => '0');
    signal n_cn, n_co : signed(10 downto 0) := (others => '0');
    signal n_dl   : signed(11 downto 0) := (others => '0');
    signal n_ac   : signed(13 downto 0) := (others => '0');

    -- colours
    signal i24    : unsigned(5 downto 0) := (others => '0');
    signal i25    : unsigned(5 downto 0) := (others => '0');
    signal i_c, i_b : unsigned(9 downto 0) := (others => '0');
    signal s_cla  : unsigned(7 downto 0) := (others => '0');
    signal s_clq  : std_logic_vector(15 downto 0) := (others => '0');
    signal c1_y   : unsigned(5 downto 0) := (others => '0');          -- the first lamp's Y; both lamps' Cr, waiting; Cb or Cr for this pixel
    signal c1_v, c2_v, c1_c, c2_c : unsigned(4 downto 0) := (others => '0');

    -- light x colour x scene
    signal m28_1, m28_2, m29_2 : unsigned(8 downto 0) := (others => '0');
    signal m29_1a, m29_1b : signed(12 downto 0) := (others => '0');
    signal m29_c1, m29_c2 : signed(13 downto 0) := (others => '0');
    signal m29_s1, m29_s2 : std_logic := '0';
    signal m30_1  : unsigned(8 downto 0) := (others => '0');
    signal m30_c1 : signed(8 downto 0) := (others => '0');
    signal m31_y  : unsigned(8 downto 0) := (others => '0');
    signal m31_c  : signed(8 downto 0) := (others => '0');
    signal m32_s  : unsigned(8 downto 0) := (others => '0');
    signal m32_k  : signed(8 downto 0) := (others => '0');
    signal m33_ya : signed(13 downto 0) := (others => '0');
    signal m33_yb : signed(14 downto 0) := (others => '0');
    signal m33_ua, m33_ub : signed(11 downto 0) := (others => '0');
    signal m33_va : signed(12 downto 0) := (others => '0');
    signal m33_vb : signed(11 downto 0) := (others => '0');
    signal m34_y  : unsigned(12 downto 0) := (others => '0');
    signal m34_u  : signed(14 downto 0) := (others => '0');
    signal m34_v  : signed(15 downto 0) := (others => '0');
    signal m35_i  : unsigned(8 downto 0) := (others => '0');
    signal m35_c, m36_c, m37_c : signed(10 downto 0) := (others => '0');
    signal s_toq  : std_logic_vector(15 downto 0) := (others => '0');
    signal m37_t  : std_logic_vector(15 downto 0) := (others => '0');
    signal m38_a, m38_b : signed(13 downto 0) := (others => '0');
    signal m38_t, m39_t : unsigned(9 downto 0) := (others => '0');
    signal m39_c  : signed(13 downto 0) := (others => '0');

begin

    p_lbl1 : process(clk)
    begin
        if rising_edge(clk) then
            s_lbl1 <= registers_in(0);
            if unsigned(registers_in(0)) >= 8 then
                s_live1_n <= '1';
            elsif s_live1_n = '0' then
                s_lbl1 <= registers_in(0)(2 downto 0) & "1000000";
            end if;
        end if;
    end process p_lbl1;

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);    -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);    -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_wm1 <= to_unsigned(1279, 11);    -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11);    -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 45 x 65536 / lines a field
                when 0          => s_inc <= to_unsigned(12288, 16);
                when 4          => s_inc <= to_unsigned(6144, 16);
                when 8          => s_inc <= to_unsigned(10240, 16);
                when 12         => s_inc <= to_unsigned(5120, 16);
                when 5 | 6 | 14 => s_inc <= to_unsigned(4096, 16);
                when 1 | 2 | 10 => s_inc <= to_unsigned(5462, 16);
                when others     => s_inc <= to_unsigned(2731, 16);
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
                s_x <= s_x + 1;                        -- (runs on after the line: later stages use its low bits)
            end if;
            if s_fld = '1' then
                s_ln <= (others => '0');
            elsif s_av(7) = '1' and s_av(6) = '0' then
                s_ln <= s_ln + 1;
            end if;

            s_wp <= s_wp + 1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: two slow travelling waves, a clock each (x 1.9 across and 1.4 up the screen, x .9 and 1.4 down), light = their sum, Cb and Cr = one
    -- each. The same sum is the swells in the program's own wall (s_hv, for p_pas; turned round there, which nobody can tell).
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_y  : unsigned(8 downto 0);
        variable v_x  : unsigned(7 downto 0);
        variable v_w  : unsigned(6 downto 0);
        variable v_s  : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            v_y := k_fy(20 downto 12);
            if z_run = '1' then
                v_y := resize((s_mvr + 2) & "0000", 9);
            end if;
            v_y  := v_y + s_fc(9 downto 1);
            o_yy <= v_y(8 downto 1);

            o_ph <= not o_ph;
            if (g_avid = '0' and z_run = '0') or c_go = '1' then
                o_vx <= (others => '0');
            else
                o_vx <= o_vx + resize(s_vstep, 13);
            end if;
            if o_ph = '0' then v_x := o_vx(10 downto 3); else v_x := not o_vx(11 downto 4); end if;
            o_op <= o_yy + v_x;

            -- a parabola up, one down: 96 at the crest
            v_w  := f_wav(o_op(5 downto 0) xor (5 downto 0 => o_op(6)));
            o_w  <= signed('0' & v_w) xor (7 downto 0 => o_op(7));
            if o_ph = '0' then
                o_a   <= o_w;
                s4_ou <= shift_right(o_w, 1);
            else
                v_s   := resize(o_a, 9) + resize(o_w, 9);
                s4_oy <= (not v_s(8)) & unsigned(v_s(7 downto 1));              -- 32 .. 224
                s4_ov <= shift_right(o_w, 1);
            end if;
            s_hv <= s4_oy(7) & not s4_oy(7) & s4_oy(6 downto 0) & "000";
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The ring. Written with light and avid at t5, colour at t3 (so it is two pixels ahead), syncs at t2; read so that light and avid are
    -- at C_P - 4 in s_lvq. s_lvq(2) = the pixel's number is odd; right from two pixels before the line on, where the first colours are.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
        variable v_x : std_logic;
    begin
        if rising_edge(clk) then
            v_x   := not s_par and not g_go;
            s_par <= v_x;
            r_lv(to_integer(s_wp)) <= std_logic_vector(s5_y) & s3_u & s3_v & s_av(5) & v_x & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_P - 10)));
        end if;
    end process;

    -- syncs and avid go on through flip-flops
    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_hs(C_LAT - 1 downto C_P - 6) <= p_hs(C_LAT - 2 downto C_P - 7);
            p_vs(C_LAT - 1 downto C_P - 6) <= p_vs(C_LAT - 2 downto C_P - 7);
            p_av(C_LAT - 1 downto C_P - 3) <= p_av(C_LAT - 2 downto C_P - 4);
        end if;
    end process;
    p_hs(C_P - 7) <= s_lvq(0);
    p_vs(C_P - 7) <= s_lvq(1);
    p_av(C_P - 4) <= s_lvq(3);

    ---------------------------------------------------------------------------
    -- Camera strength: light + (own - light) (64 - K6) / 64, colour x K6 / 64. The program's own wall goes in beside the pixel at
    -- C_P - 3; it has no colour. One multiplier for the colours: Cb of the even pixel, Cr of the odd one, both held for a pair (2k - 1, 2k).
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_y : signed(17 downto 0);
        variable v_c : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P - 3
            l0_y <= unsigned(s_lvq(31 downto 22));
            l0_x <= s_lvq(2);
            if s_lvq(2) = '0' then
                l0_c <= signed(s_lvq(21 downto 13));
            else
                l0_c <= signed(s_lvq(12 downto 4));
            end if;
            -- C_P - 2
            l1_y  <= l0_y;
            l1_d  <= f_s(C_WALL) - f_s(l0_y);
            l1_x  <= l0_x;
            l1_ca <= f_mul(l0_c, s_cam(2 downto 0));
            l1_cb <= f_mul(l0_c, s_cam(6 downto 3));
            -- C_P - 1
            l2_y  <= l1_y;
            l2_pa <= f_mul(l1_d, s_nc(2 downto 0));
            l2_pb <= f_mul(l1_d, s_nc(6 downto 3));
            l2_x  <= l1_x;
            v_c   := resize(l1_ca, 16) + shift_left(resize(l1_cb, 16), 3);
            l2_c  <= v_c(14 downto 6);
            -- C_P
            v_y  := resize(l2_pa, 18) + shift_left(resize(l2_pb, 18), 3);
            l_y  <= unsigned(signed(l2_y) + v_y(15 downto 6));
            l3_c <= l2_c;
            if l2_x = '1' and p_av(C_P - 3) = '1' then           -- (its colour is still inside the line)
                l_u <= l3_c;
                l_v <= l2_c;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The cell clock, and the lines of a row of cells.
    -- A row's first line (k_l0) finishes the row two above it, whose sums are in the bank that its own cells take from the second line on.
    -- After the last line nine lines of their own in blanking do the rest, every second one a row: 43, 44, then rows 45, 46 and 47 from
    -- row 44's cells once more. The last of them also prepares line 0. So the lines being drawn never read a row that is being written.
    ---------------------------------------------------------------------------
    s_cm2 <= (s_vc(1) nor s_vc(0)) & (not s_vc(1) and s_vc(0)) & "11" & s_vc(1);  -- a cell's width - 2: 22, 14 or 7

    p_cell : process(clk)
        variable v_ky, v_fy : unsigned(16 downto 0);
        variable v_ls : unsigned(1 downto 0);
        variable v_st : std_logic;
    begin
        if rising_edge(clk) then
            c_end <= '0';
            c_q8  <= '0';
            c_q9  <= c_q8;
            c_l   <= '0';
            c_go  <= '0';
            if (s_av(5) = '1' and s_av(6) = '0') or c_go = '1' then
                c_h   <= (others => '0');
                c_s   <= (others => '0');
                c_g   <= (others => '0');
                c_v1  <= '0';
                c_run <= '1';
                c_pre <= c_go;
            else
                if c_l = '1' then
                    c_h  <= (others => '0');
                    c_s  <= (others => '0');
                    c_gp <= c_g;
                    if c_run = '1' then
                        c_g  <= c_g + 1;
                        c_v1 <= not c_pre;
                    end if;
                else
                    c_h <= c_h + 1;
                    if c_h = s_cm2 then
                        c_l <= '1';
                    end if;
                    if c_s = 2 then c_s <= (others => '0'); else c_s <= c_s + 1; end if;
                end if;
                if c_h = 8 then
                    c_q8 <= '1';
                    if c_run = '1' and c_g(6) = '1' and c_g(4) = '1' then       -- one cell after the last
                        c_run <= '0';
                        c_v1  <= '0';
                        c_end <= '1';
                    end if;
                end if;
            end if;

            if s_av(5) = '1' and s_av(6) = '0' then
                z_run <= '0';
            elsif s_fld = '1' then
                z_run <= '1';
                z_n   <= (others => '0');
                c_go  <= '1';
            elsif c_end = '1' and z_run = '1' then
                if z_n(3) = '1' then
                    z_run <= '0';
                else
                    z_n  <= z_n + 1;
                    c_go <= '1';
                end if;
            end if;

            -- the row coming in
            if s_vc = "00" and s_il = '0' then                                  -- every third line, every second, every one
                v_ls := "10";
            elsif s_vc = "01" then
                v_ls := "01";
            else
                v_ls := "00";
            end if;
            v_ky := resize(k_fy(15 downto 0), 17) + resize(s_inc, 17);
            if s_fld = '1' then
                k_fy <= (others => '0');
                k_l0 <= '1';
                k_r1 <= '0';
                k_r2 <= '0';
                k_ls <= (others => '0');
                k_ln <= (others => '0');
            elsif c_end = '1' and c_pre = '0' then
                k_fy <= (k_fy(21 downto 16) + v_ky(16 downto 16)) & v_ky(15 downto 0);
                k_l0 <= v_ky(16);
                if v_ky(16) = '1' then
                    k_r1 <= '1';
                    k_r2 <= k_r1;
                    k_ls <= (others => '0');
                    k_ln <= (others => '0');
                elsif k_l0 = '0' then
                    if k_ls = v_ls then k_ls <= (others => '0'); else k_ls <= k_ls + 1; end if;
                    if k_ls = 0 and k_ln(3) = '0' then
                        k_ln <= k_ln + 1;
                    end if;
                end if;
            end if;
            k_cnt <= '0';
            if k_l0 = '0' and k_ls = 0 and k_ln(3) = '0' and not (s_vc(1) = '1' and s_il = '1' and k_ln(2) = '1') then
                k_cnt <= '1';
            end if;
            k_fst <= '0';
            if k_ln = 0 then k_fst <= '1'; end if;

            -- does this line finish a row of cells
            if z_run = '1' then
                q_b <= not z_n(0);
            else
                q_b <= k_l0 and k_r2;
            end if;
            if c_end = '1' then
                if z_run = '1' and z_n(3) = '1' then
                    s_mvr <= (others => '0');
                elsif q_b = '1' then
                    s_mvr <= s_mvr + 1;
                end if;
            end if;

            -- the row going out: s_va, s_vb, s_vd = the rows above, at and below the line being prepared
            v_fy := resize(s_fy, 17) + resize(s_inc, 17);
            v_st := '0';
            l_last <= v_fy(16);                                                 -- the last line of a row
            if c_end = '1' and (c_pre = '0' or z_n(3) = '1') then
                c_bk <= not c_bk;
                s_fy <= v_fy(15 downto 0);
                v_st := v_fy(16);
            end if;
            if s_fld = '1' then
                s_fy <= (others => '0');
                s_va <= (others => '0');
                s_vb <= (others => '0');
                s_vd <= to_unsigned(1, 6);
            elsif v_st = '1' then
                s_va <= s_vb;
                s_vb <= s_vd;
                if s_vd /= 47 then
                    s_vd <= s_vd + 1;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells coming in: 8 x 8 samples each, a pair of pixels a sample, their sums in two banks, even and odd rows
    ---------------------------------------------------------------------------
    s_caa <= k_fy(16) & c_g when z_run = '0' else '1' & c_g when z_n = 0 else '0' & c_g;    -- (rows 43, 44)

    p_rca : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_ca(to_integer(s_cwa)) <= s_cwd;
            end if;
            s_caq <= r_ca(to_integer(s_caa));
        end if;
    end process;

    p_cap : process(clk)
        variable v_smp : std_logic;
        variable v_2   : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            if c_h = 1 then
                s_sm <= unsigned(s_caq);
            end if;
            s6_r <= s5_y;
            v_2  := resize(s5_y, 11) + s6_r;
            s6_y <= v_2(10 downto 1);
            case s_vc is
                when "00"   => v_smp := c_s(0);
                when "01"   => v_smp := c_h(0);
                when others => v_smp := '1';
            end case;
            if c_h = 0 then
                s_cs <= (others => '0');
                s_ct <= (s_sm and (15 downto 0 => not k_fst)) + s_cs;
            elsif v_smp = '1' then
                s_cs <= s_cs + s6_y;
            end if;

            s_cwe <= '0';
            if c_h = 2 then
                s_cwa <= k_fy(16) & c_gp;
                s_cwd <= std_logic_vector(s_ct);
                s_cwe <= c_v1 and k_cnt;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A finished row of cells goes into the map: one subtract, one multiply, one add. q(k) = k clocks into a cell (on into the next one at SD).
    --   6, 7 less the dark bound, x gain    11 camera strength, toward s_hv    14 done    15 half of it, half of what the map holds there
    -- (the last field's: camera noise and the difference between the two fields of an interlaced picture would shake the lines)
    -- In between, clocks 4 and 5 of every cell of every line: a column of the map, less .42, x the bend, eight bits of it at a time (p_walk).
    ---------------------------------------------------------------------------
    x_p <= shift_left(resize(x_ph, 23), 4) + x_pl;

    p_pas : process(clk)
        variable v_t, v_s : unsigned(11 downto 0);
        variable v_g  : unsigned(15 downto 0);
        variable v_a  : signed(14 downto 0);
        variable v_r  : signed(17 downto 0);
        variable v_w  : unsigned(11 downto 0);
        variable v_m  : unsigned(C_PB downto 0);
    begin
        if rising_edge(clk) then
            q <= q(14 downto 1) & '0';
            if c_h = 0 and c_run = '1' and not (c_g(6) = '1' and c_g(4) = '1') then
                q(1) <= q_b;
            end if;
            if c_h = 8 then
                s_cw <= c_g;
            end if;

            x_k <= "00";
            if c_h = 3 then x_k <= "01"; end if;
            if c_h = 4 then x_k <= "10"; end if;
            if d_st = 1 then v_g := s_g0; else v_g := s_gk; end if;

            if x_k(0) = '1' then
                v_t := d_rq(13 downto 2);
                v_s := to_unsigned(1720, 12);
            elsif q(6) = '1' then
                if s_vc(1) = '1' and s_il = '1' then v_t := s_sm(14 downto 3); else v_t := s_sm(15 downto 4); end if;
                v_s := s_low;
            else
                v_t := s_hv;
                v_s := s_w;
            end if;
            if q(7) = '0' and x_k(1) = '0' then
                x_a  <= f_s(v_t) - f_s(v_s);
                x_al <= "00";
                if x_k(0) = '1' then x_al <= signed(d_rq(1 downto 0)); end if;
            end if;
            if x_k(0) = '1' then
                x_b <= v_g(7 downto 0);
            elsif x_k(1) = '1' then
                x_b <= v_g(15 downto 8);
            elsif q(6) = '1' then
                x_b <= s_g(5 downto 0) & "00";
            elsif q(7) = '1' then
                x_b <= s_g(11 downto 6) & "00";
            else
                x_b <= (s_nc(5 downto 0) & "00") or (7 downto 0 => s_nc(6));
            end if;
            v_a  := x_a & x_al;
            x_pl <= f_mul(v_a, x_b(3 downto 0));
            x_ph <= f_mul(v_a, x_b(7 downto 4));

            -- levels
            if q(8) = '1' then
                s_pl <= x_p(22 downto 10);
            end if;
            if q(9) = '1' then
                s_gs <= resize(s_pl, 20) + resize(x_p(22 downto 4), 20);
            end if;
            if s_gs(19) = '1' then
                v_w := (others => '0');
            elsif s_gs(18 downto 14) /= "00000" then
                v_w := (others => '1');
            else
                v_w := unsigned(s_gs(13 downto 2));
            end if;
            if q(10) = '1' then
                s_w <= v_w;
            end if;

            -- done: into the map
            v_r   := signed(unsigned'('0' & s_w & "10000")) + x_p(22 downto 5);
            s_new <= unsigned(v_r(16 downto 17 - C_PB));
            if c_q8 = '1' then
                s_old <= s_sq1;
            end if;
            v_m   := resize(s_new, C_PB + 1) + s_old;
            s_mwd <= std_logic_vector(v_m(C_PB downto 1));
            s_mwa <= f_ma(s_mvr, s_cw);
            s_mwe <= q(14);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Levels: how many cells lie beyond a line. The processor reads the count after the field and sets the next line.
    ---------------------------------------------------------------------------
    p_srv : process(clk)
        variable v_m : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_smp <= q(6) and q_b and not c_pre;
            s_byd <= '0';
            if s_vc(1) = '1' and s_il = '1' then v_m := s_sm(14 downto 5); else v_m := s_sm(15 downto 6); end if;
            if (v_m xor (9 downto 0 => s_inv)) < s_thr then
                s_byd <= '1';
            end if;
            if w_thr = '1' then
                s_cnt <= (others => '0');
                s_thr <= unsigned(c_a(14 downto 5));
                s_inv <= c_xr(0);
            elsif s_smp = '1' and s_byd = '1' and s_cnt(9) = '0' then
                s_cnt <= s_cnt + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32) or a shift (2 a place) runs. Starts over at every field start.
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

    c_ad(C_PMA - 1 downto 3) <= unsigned(c_ir(C_PMA - 1 downto 3));
    c_ad(2) <= c_ir(2) or (c_ir(11) and c_ir(10) and c_xr(2));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ra    <= c_ad when c_ph(1) = '1' else c_pc;

    p_cpu : process(clk)
        variable v_m : std_logic_vector(15 downto 0);
        variable v_s : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- numbers from outside (.in)
            case to_integer(c_ad(3 downto 0)) is
                when 0      => c_in <= '0' & s_lbl1 & "00000";
                when 1      => c_in <= '0' & registers_in(1) & "00000";
                when 2      => c_in <= '0' & registers_in(2) & "00000";
                when 3      => c_in <= '0' & registers_in(7) & "00000";
                when 4      => c_in <= '0' & registers_in(4) & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 6      => c_in <= s_sw(1) & "000000000000000";
                when 7      =>                                                    -- (K4 stands still around its middle)
                    if registers_in(3)(9 downto 3) = "0111111" or registers_in(3)(9 downto 3) = "1000000" then
                        c_in <= "0100000000000000";
                    else
                        c_in <= '0' & registers_in(3) & "00000";
                    end if;
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= s_av(14) & "000000000000000";
                when 10     => c_in <= x"000" & '0' & s_il & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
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
                                c_cnt <= "100000";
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
                c_m <= v_m xor (15 downto 0 => c_ir(13) and not c_ir(15));
            end if;

            -- the accumulator (add / sub / ld, a multiplication's adds; its shifts and shr's)
            v_s := (c_a & '1') + (resize(signed(c_m), 17) & (c_ir(13) and not c_ir(15)));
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

    w_thr <= c_ow and c_ir(8) and c_ir(3);

    -- what it hands out (.out)
    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            s_nc <= 64 - s_cam;
            if s_av(10) = '1' then
                s_dxp <= (others => '0');
            end if;
            if c_ow = '1' and c_ir(8) = '1' then
                if c_ir(4) = '1' then c_xr  <= std_logic_vector(c_a(2 downto 0)); end if;
                if c_ir(2) = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
                if c_ir(1) = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
                if c_ir(0) = '1' then s_g0  <= unsigned(c_a(15 downto 0)); end if;
            end if;
            if c_ow = '1' and c_ir(7) = '1' then
                if c_ir(4) = '1' then s_gk  <= unsigned(c_a(15 downto 0)); end if;
                if c_ir(3) = '1' then s_cam <= unsigned(c_a(15 downto 9)); end if;
                if c_ir(2) = '1' then s_lmp <= unsigned(c_a(14 downto 13)); end if;
                if c_ir(1) = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
                if c_ir(0) = '1' then s_cl  <= unsigned(c_a(8 downto 0)); end if;
            end if;
            if c_ow = '1' and c_ir(6) = '1' then
                if c_ir(4) = '1' then s_gy  <= unsigned(c_a(10 downto 3)); end if;
                if c_ir(3) = '1' then s_dyp <= c_a(11 downto 0); end if;
                if c_ir(2) = '1' then s_kf  <= unsigned(c_a(14 downto 6)); end if;
                if c_ir(1) = '1' then s_pat <= unsigned(c_a(14 downto 12)); end if;
                if c_ir(0) = '1' then s_p0  <= unsigned(c_a(15 downto 0)); end if;
            end if;
            if c_ow = '1' and c_ir(5) = '1' then
                if c_ir(4) = '1' then s_q0  <= unsigned(c_a(15 downto 0)); end if;
                if c_ir(3) = '1' then s_w0  <= unsigned(c_a(8 downto 0)) & '0'; end if;
                if c_ir(2) = '1' then s_dxp <= c_a(15 downto 0); end if;
                if c_ir(1) = '1' then s_dxq <= c_a(15 downto 1); end if;
                if c_ir(0) = '1' then s_dxw <= c_a(16 downto 1); end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The map for the next line, one column a cell: b + (a - b) (1 - t)^2 / 2 + (c - b) t^2 / 2, a / b / c = the rows above / at / below.
    -- It is written into one bank of r_cb while the other is drawn.
    -- The one multiplier here, by the clock it is loaded in (the product is there two clocks later):
    --   1 (1 - t)^2    3 t^2    4, 5 the two terms    6 the first lamp's horizon    7, 8 the slope down, (a - b)(1 - t) + (b - c) t
    --   9 the second lamp's horizon    11 that slope x the bend
    ---------------------------------------------------------------------------
    p_rmp : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe = '1' then
                r_mp(to_integer(s_mwa)) <= s_mwd;
            end if;
            s_mpq <= r_mp(to_integer(s_adr));
        end if;
    end process;

    s_cba <= c_bk & d_rp;

    p_rcb : process(clk)
    begin
        if rising_edge(clk) then
            if s_bwe = '1' then
                r_cb(to_integer(s_bwa)) <= s_bwd;
            end if;
            s_cbq <= r_cb(to_integer(s_cba));
        end if;
    end process;

    s_mp <= resize(shift_left(resize(s_mph, C_PB + 10), 4) + s_mpl, C_PB + 9);

    p_red : process(clk)
        variable v_b : unsigned(5 downto 0);
        variable v_t : unsigned(7 downto 0);
        variable v_d : signed(C_PB downto 0);
    begin
        if rising_edge(clk) then
            case to_integer(c_h) is
                when 0 | 3  => v_b := s_va;
                when 1 | 4  => v_b := s_vb;
                when 2 | 5  => v_b := s_vd;
                when others => v_b := s_mvr;                                    -- (at 6, for p_pas)
            end case;
            s_adr <= f_ma(v_b, c_g);
            s_sq1 <= unsigned(s_mpq);
            s_sq2 <= s_sq1;
            if c_h = 4 then
                s_rb <= s_sq1;
            end if;
            v_t := s_fy(15 downto 8);
            v_d := f_s(s_sq2) - f_s(s_sq1);
            case to_integer(c_h) is
                when 1      => s_ma <= f_s("00" & not v_t);        s_mb <= not v_t;
                when 3      => s_ma <= f_s("00" & v_t);            s_mb <= v_t;
                when 4      => s_ma <= v_d;                        s_mb <= s_wa;
                when 5      => s_ma <= not v_d;                    s_mb <= s_wc;
                when 6      => s_ma <= resize(h_e, C_PB + 1);      s_mb <= v_t;
                when 7      => s_ma <= v_d;                        s_mb <= not v_t;
                when 8      => s_ma <= v_d;                        s_mb <= v_t;
                when others =>
                    if lq(9) = '1' then
                        s_ma <= resize(h_e, C_PB + 1);             s_mb <= v_t;
                    else
                        s_ma <= s_sy(12 downto 2);                 s_mb <= s_gy;
                    end if;
            end case;
            s_mpl <= f_mul(s_ma, s_mb(3 downto 0));
            s_mph <= f_mul(s_ma, s_mb(7 downto 4));
            if c_h = 5 then
                s_sum <= signed(resize(s_rb & "100000000", C_PB + 10));
            else
                s_sum <= s_sum + resize(s_mp, C_PB + 10);
            end if;
            if c_h = 3 then
                s_wa <= unsigned(s_mp(15 downto 8));
            end if;
            if c_h = 5 then
                s_wc <= unsigned(s_mp(15 downto 8));
            end if;
            if c_q8 = '1' then
                s_sy <= s_mp(18 downto 6);
            elsif c_q9 = '1' then
                s_sy <= s_sy + s_mp(18 downto 6);
            end if;

            s_bwe <= '0';
            if c_h = 8 then
                s_bwa <= (not c_bk) & c_g;
                s_bwd <= "00" & std_logic_vector(s_sum(C_PB + 8 downto 5));
                s_bwe <= c_run and not (c_g(6) and c_g(4));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk along the line. P = the map's columns on this line, less .42, x a gain that makes 2 N^2 P = 2^18 x periods (N = a cell's
    -- width in pixels), so that the walk's own factor 2 N^2 cancels and the phase is a slice of d_v. Inside a cell the slope changes evenly:
    --   d_v += d_s;  d_s += 2 e(g), or e(g) + e(g + 1) where a cell ends;  e(g) = P(g+1) - 2 P(g) + P(g-1)
    -- and it starts with the turned pattern's own step a pixel. d_v = 2^18 x (periods here - periods at the line's start) at t13, modulo 128.
    -- Three cells of its own after every line prepare the next one: column 0 x another gain, + the pattern's place = the phase it starts with,
    -- then columns 0 and 1; cell g of the line itself then works on column g + 2. It runs on for 17 pixels beyond the line's end: the second
    -- lamp's stripes are worked out that much ahead.
    ---------------------------------------------------------------------------
    p_walk : process(clk)
        variable v_p : signed(16 downto 0);
        variable v_e : signed(19 downto 0);
    begin
        if rising_edge(clk) then
            if c_end = '1' and (c_pre = '0' or z_n(3) = '1') then
                d_go <= '1';
                d_rp <= (others => '0');
            elsif c_l = '1' then
                d_go <= '0';
                if d_go = '1' then
                    d_st <= "01";
                elsif d_st = 1 then
                    d_st <= "10";
                elsif d_st = 2 then
                    d_st <= "11";
                    d_rp <= to_unsigned(1, 7);
                elsif d_st = 3 then
                    d_st <= "00";
                    d_rp <= to_unsigned(2, 7);
                elsif c_run = '1' and d_rp /= 79 then
                    d_rp <= d_rp + 1;
                end if;
            end if;
            if c_h = 1 then
                d_rq <= unsigned(s_cbq(C_PB + 3 downto 0));
            end if;
            -- the product's two parts
            if c_h = 6 then
                d_gs <= x_p;
            elsif c_h = 7 then
                d_gs <= shift_right(d_gs, 8) + x_p;
            end if;
            v_p := d_gs(22 downto 6);
            if c_h = 8 then
                d_sd <= d_st;
                d_e  <= '0';
                if d_st = 1 then
                    d_r0 <= unsigned(v_p) + (s_p0 & '0');
                elsif d_st /= 0 or c_run = '1' then
                    d_e  <= '1';
                    d_rl <= v_p;
                    d_dn <= resize(v_p, 18) - resize(d_rl, 18);
                end if;
            end if;
            if c_q8 = '1' and d_e = '1' then
                if d_sd = 2 then
                    d_dl <= (others => '0');
                else
                    d_dl <= d_dn;
                end if;
                d_en <= resize(d_dn, 19) - resize(d_dl, 19);
            end if;
            if c_q9 = '1' and d_e = '1' then
                d_es <= resize(d_ec, 20) + resize(d_en, 20);
            end if;
            if s_av(12) = '0' then
                d_ec <= (others => '0');
            elsif c_h = 6 then
                d_ec <= d_en;
            end if;
            if c_h = 6 then
                v_e := d_es;
            else
                v_e := (d_ec & '0') or resize(s_dxp, 20);     -- (never both)
            end if;
            if s_av(10) = '0' and p_av(C_P - 4) = '0' then
                d_s <= (others => '0');
            else
                d_s <= d_s + resize(v_e, 23);
            end if;
            if s_av(13) = '0' and p_av(C_P - 4) = '0' then
                d_v <= (others => '0');
            else
                d_v <= d_v + unsigned(resize(d_s, 25));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- What kind of pattern: how far its edge lies from its middle (1/1024 of a period; the dots' and rings' on the CORDIC's scale), whether
    -- it is folded there, goes through the CORDIC, or has its odd rows shifted (quarters of a period)
    ---------------------------------------------------------------------------
    p_kind : process(clk)
        variable v_n : natural range 0 to 7;
    begin
        if rising_edge(clk) then
            v_n   := to_integer(s_pat);
            m_str <= '0';
            m_dot <= '0';
            m_grd <= '0';
            m_rng <= '0';
            m_wrd <= '0';
            m_noi <= '0';
            m_shf <= "0000";
            m_thr <= to_unsigned(297, 10);
            case v_n is
                when 0      => m_str <= '1';
                when 1      => m_str <= '1'; m_thr <= to_unsigned(369, 10);
                when 2      => m_dot <= '1'; m_thr <= to_unsigned(606, 10); m_shf <= "0010";
                when 3      => m_grd <= '1'; m_thr <= to_unsigned(102, 10);
                when 4      => m_rng <= '1'; m_thr <= to_unsigned(276, 10);
                when 7      => m_wrd <= '1'; m_shf <= "1101";
                when others => m_noi <= '1';
            end case;
            m_fld <= m_str or m_rng;
            m_rot <= m_dot or m_rng;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The three phases, 7.10 periods: p along the bent axis, q across it, w = the second lamp's stripes (bent the other way: both lamps'
    -- straight parts together, less p). Then odd rows shifted, folded into a distance from the middle of a cell, and turned into a radius.
    ---------------------------------------------------------------------------
    p_pha : process(clk)
        variable v_g  : unsigned(3 downto 0);
        variable v_p, v_q : unsigned(8 downto 0);
        variable v_o  : unsigned(8 downto 0);
        variable v_x  : signed(17 downto 0);
        variable v_f  : unsigned(10 downto 0);
        variable v_h  : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            -- t13
            if s_av(13) = '0' and p_av(C_P - 4) = '0' then
                d_qa <= (others => '0');
                d_wa <= (others => '0');
            else
                d_qa <= d_qa + unsigned(resize(s_dxq, 24));
                d_wa <= d_wa + unsigned(resize(s_dxw, 17));
            end if;
            -- t14
            p14 <= d_r0 + d_v(24 downto 8);
            q14 <= (s_q0 & '0') + d_qa(23 downto 7);
            w14 <= s_w0 + d_wa(16 downto 7);
            -- t15
            v_g := m_shf and (3 downto 0 => q14(10));
            p15 <= (p14(16 downto 8) + v_g) & p14(7 downto 0);
            w15 <= w14 - p14(9 downto 0);

            -- t16: stripes as they are, rings without their signs, dots and grid as the distance from the middle of a cell (q is a pixel ahead
            -- from here on, which nobody sees)
            v_p := p15(8 downto 0);
            if (m_rng and p15(16)) = '1' or (m_str = '0' and m_rng = '0' and p15(9) = '0') then
                v_p := not v_p;
            end if;
            v_q := q14(8 downto 0);
            if (m_rng and q14(16)) = '1' or (m_rng = '0' and q14(9) = '0') then
                v_q := not v_q;
            end if;
            p16 <= (p15(15 downto 9) xor (6 downto 0 => m_rng and p15(16))) & v_p;
            q16 <= (q14(15 downto 9) xor (6 downto 0 => q14(16))) & v_q;
            if m_dot = '1' or m_grd = '1' then
                p16(15 downto 9) <= (others => '0');
            end if;
            if m_rng = '0' then
                q16(15 downto 9) <= (others => '0');
            end if;
            if m_str = '1' then
                q16(8 downto 0) <= (others => '0');
            end if;
            v_p := w15(8 downto 0) xor (8 downto 0 => not w15(9));
            f16 <= to_signed(297, 11) - f_s(v_p);

            -- t17: the grid's nearer line; the dots' rows are 7/8 of their distance apart
            p17 <= p16;
            if m_grd = '1' and q16(8 downto 0) < p16(8 downto 0) then
                p17(8 downto 0) <= q16(8 downto 0);
            end if;
            v_o := "000" & (q16(8 downto 3) and (5 downto 0 => m_dot));
            q17 <= q16(15 downto 9) & (q16(8 downto 0) - v_o);
            if m_grd = '1' then
                q17 <= (others => '0');
            end if;

            -- t18 .. t23: radius x 1.6465 = the first axis after six turns that bring the other one to 0
            x18 <= f_s('0' & p17) + f_s('0' & q17);
            y18 <= f_s('0' & q17) - f_s('0' & p17);
            v_x := y18 xor (17 downto 0 => y18(17));
            x19 <= x18 + shift_right(v_x, 1);
            y19 <= v_x - shift_right(x18, 1);
            v_x := y19 xor (17 downto 0 => y19(17));
            x20 <= x19 + shift_right(v_x, 2);
            y20 <= v_x - shift_right(x19, 2);
            v_x := y20 xor (17 downto 0 => y20(17));
            x21 <= x20 + shift_right(v_x, 3);
            y21 <= v_x - shift_right(x20, 3);
            v_x := y21 xor (17 downto 0 => y21(17));
            x22 <= x21 + shift_right(v_x, 4);
            y22 <= resize(v_x(17 downto 4), 11) - resize(x21(17 downto 8), 11);     -- / 16
            if m_rot = '0' then
                y18 <= (others => '0');
                y19 <= (others => '0');
                y20 <= (others => '0');
                y21 <= (others => '0');
                y22 <= (others => '0');
            end if;

            -- t23: how far inside the edge, 1/1024 of a period; which stripe or ring
            v_h := y22 xor (10 downto 0 => y22(10));
            v_x := x22 + v_h(9 downto 1);
            v_f := unsigned(v_x(10 downto 0));
            if m_fld = '1' then
                v_f := "00" & (v_f(8 downto 0) xor (8 downto 0 => not v_f(9)));
            end if;
            d23 <= signed(resize(m_thr, 11)) - signed(v_f);
            if m_wrd = '1' or m_noi = '1' then
                d23 <= (others => '0');
            end if;
            n23 <= unsigned(v_x(14 downto 10));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Letters. A cell is 8 points wide and 16 high; the letter stands in rows 4 to 10. Which one: BOX(column ^ row, mixed) + row, mixed again:
    -- every row has each of the 32 once, and no group of them comes back. The dots take their hue from the same number.
    ---------------------------------------------------------------------------
    p_abr : process(clk)
    begin
        if rising_edge(clk) then
            s_abe <= C_ABE(to_integer(h_2 & t16_r & t16_ke));
            s_abo <= C_ABO(to_integer(h_2 & t16_r & t16_ko));
        end if;
    end process;

    p_abc : process(clk)
        variable v_c, v_r : unsigned(4 downto 0);
        variable v_a, v_b, v_n : unsigned(5 downto 0);
        variable v_d : signed(6 downto 0);
        variable v_s : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- t16: this point's column and the next one lie in different halves
            v_c    := p15(14 downto 10);
            v_r    := q14(14 downto 10);
            h_2    <= C_BOX(to_integer(v_c xor (v_r(0) & v_r(3) & v_r(2) & v_r(4) & v_r(1)))) + unsigned'(v_r(2) & v_r(4) & v_r(3) & v_r(1) & v_r(0));
            t16_ko <= p15(9 downto 8);
            t16_ke <= p15(9 downto 8) + unsigned'("0" & p15(7));
            t16_s  <= p15(7);
            t16_fx <= p15(6 downto 3);
            t16_fy <= q14(5 downto 2);
            t16_r  <= (not q14(8)) & q14(7 downto 6);
            t16_w  <= '0';
            if q14(9 downto 6) >= 3 and q14(9 downto 6) <= 10 then
                t16_w <= m_wrd;
            end if;
            -- t17 (with s_abe, s_abo)
            t17_s  <= t16_s;
            t17_fx <= t16_fx;
            t17_fy <= t16_fy;
            t17_w  <= t16_w;
            -- t18: the four points around, a b over c d
            if t17_s = '0' then
                t18_a <= unsigned(s_abe(3 downto 2)); t18_c <= unsigned(s_abe(1 downto 0));
                t18_b <= unsigned(s_abo(3 downto 2)); t18_d <= unsigned(s_abo(1 downto 0));
            else
                t18_a <= unsigned(s_abo(3 downto 2)); t18_c <= unsigned(s_abo(1 downto 0));
                t18_b <= unsigned(s_abe(3 downto 2)); t18_d <= unsigned(s_abe(1 downto 0));
            end if;
            if t17_w = '0' then
                t18_a <= "00"; t18_b <= "00"; t18_c <= "00"; t18_d <= "00";
            end if;
            t18_fx <= t17_fx;
            t18_fy <= t17_fy;
            -- t19: across, 0 .. 45
            v_n := "00" & not t18_fx;
            v_a := (v_n and (5 downto 0 => t18_a(0))) + ((v_n(4 downto 0) & '0') and (5 downto 0 => t18_a(1)));
            v_n := "00" & t18_fx;
            v_b := (v_n and (5 downto 0 => t18_b(0))) + ((v_n(4 downto 0) & '0') and (5 downto 0 => t18_b(1)));
            t19_t <= v_a + v_b;
            v_n := "00" & not t18_fx;
            v_a := (v_n and (5 downto 0 => t18_c(0))) + ((v_n(4 downto 0) & '0') and (5 downto 0 => t18_c(1)));
            v_n := "00" & t18_fx;
            v_b := (v_n and (5 downto 0 => t18_d(0))) + ((v_n(4 downto 0) & '0') and (5 downto 0 => t18_d(1)));
            t19_b  <= v_a + v_b;
            t19_fy <= t18_fy;
            -- t20, t21: down, 0 .. 720
            v_d   := f_s(t19_b) - f_s(t19_t);
            t20_p <= f_mul(v_d, t19_fy);
            t20_t <= t19_t;
            v_s   := ('0' & t20_t & "0000") + unsigned(t20_p);
            t21_v <= v_s(9 downto 2);
            -- t22: cut at 76, soft ones at 100 (a pixel early, which nobody sees)
            dw22 <= signed(resize(t21_v, 11)) - signed(std_logic_vector'("00001" & s_sw(0) & '0' & not s_sw(0) & "100"));
            if m_wrd = '0' then
                dw22 <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Smooth noise for the leaves and the water: a value every eight pixels from two places A and B in one tile, straight lines between.
    -- Each place takes two reads (two points side by side at a time) and three blends of the one blender, which takes three clocks.
    -- n_c = the pixel at t15, modulo 8. It has a clock enable of its own: when a line's start is known it runs 32 clocks, then waits for the line.
    -- A value taken at pixel x is reached at pixel x + 16.
    ---------------------------------------------------------------------------
    p_nor : process(clk)
    begin
        if rising_edge(clk) then
            if n_en = '1' then
                s_noe <= C_NOE(to_integer(n_ae));
                s_noo <= C_NOO(to_integer(n_ao));
            end if;
        end if;
    end process;

    p_noi : process(clk)
        variable v_x, v_y : unsigned(9 downto 0);
        variable v_f  : unsigned(6 downto 0);
        variable v_s  : std_logic;
        variable v_c  : signed(11 downto 0);
        variable v_l  : signed(10 downto 0);
        variable v_p  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            n_en <= s_av(14) or p_av(C_P - 4) or n_pre(5);
            if d_st = 3 and c_l = '1' then
                n_pre <= "100000";
            elsif n_pre(5) = '1' then
                n_pre <= n_pre + 1;
            end if;
            if n_en = '1' then
                n_c <= n_c + 1;
                -- places, in 1/128 of a point; two points a period
                if n_c = 0 then
                    n_u <= p15(13 downto 2);
                    n_v <= q14(13 downto 2);
                end if;
                if n_c = 2 then
                    if s_pat(1) = '1' then                                      -- water: axes changed, twice as wide, and it drifts
                        n_u <= q14(13 downto 2);
                        n_v <= p15(14 downto 3) + (s_fc(10 downto 0) & '0');
                    else                                                        -- leaves: that and four times as fine
                        n_u <= q14(11 downto 0);
                        n_v <= p15(11 downto 0);
                    end if;
                    n_f1 <= n_u(7 downto 0);
                    n_f2 <= n_v(6 downto 0);
                end if;
                if n_c = 0 then
                    n_f3 <= n_v(6 downto 0);
                end if;
                -- 1, 2: A's two rows   3, 4: B's
                n_ae <= (n_v(11 downto 7) + unsigned'("0" & not n_c(0))) & (n_u(11 downto 8) + unsigned'("0" & n_u(7)));
                n_ao <= (n_v(11 downto 7) + unsigned'("0" & not n_c(0))) & n_u(11 downto 8);
                -- 3, 4: A's points   5, 6: B's
                v_s := n_u(7);
                if n_c = 3 or n_c = 4 then
                    v_s := n_f1(7);
                end if;
                if v_s = '0' then
                    n_a <= unsigned(s_noe);
                    n_b <= unsigned(s_noo);
                else
                    n_a <= unsigned(s_noo);
                    n_b <= unsigned(s_noe);
                end if;
                -- the blender: 4, 5 across A   6, 7 across B   0 down A   2 down B
                v_x := n_a & "00";
                v_y := n_b & "00";
                if n_c(2) = '0' then
                    v_x := n_r0;
                    v_y := n_r;
                end if;
                case to_integer(n_c) is
                    when 4 | 5  => v_f := n_f1(6 downto 0);
                    when 6 | 7  => v_f := n_u(6 downto 0);
                    when 0      => v_f := n_f2;
                    when others => v_f := n_f3;
                end case;
                n_d  <= f_s(v_y) - f_s(v_x);
                n_fr <= v_f;
                n_x1 <= v_x;
                n_p  <= f_mul(n_d, n_fr(3 downto 0));
                n_ph <= f_mul(n_d, n_fr(6 downto 4));
                n_x2 <= n_x1;
                v_p  := n_ph + resize(n_p(14 downto 4), 14);
                n_r  <= n_x2 + unsigned(v_p(12 downto 3));
                if n_c = 7 or n_c = 1 then
                    n_r0 <= n_r;
                end if;
                if n_c = 3 then
                    n_ha <= n_r;
                end if;
                -- leaves: 156 - (A + B / 2)   water: B - A, x 4
                if s_pat(1) = '1' then
                    n_cx <= f_s('0' & n_ha) - f_s('0' & n_r);
                    v_c  := (others => '0');
                else
                    n_cx <= f_s('0' & n_ha) + f_s("00" & n_r(9 downto 1));
                    v_c  := to_signed(624, 12);
                end if;
                v_c := v_c - n_cx;
                if n_c = 6 then
                    n_cn <= v_c(10 downto 0);
                end if;
                -- straight on to it
                if n_c = 7 then
                    n_co <= n_cn;
                    n_dl <= resize(n_cn, 12) - resize(n_co, 12);
                end if;
                n_ac <= n_ac + resize(n_dl, 14);
            end if;
            if d_st = 3 or m_noi = '0' then
                n_c  <= (others => '0');
                n_co <= (others => '0');
                n_dl <= (others => '0');
                n_ac <= (others => '0');
            end if;
            -- water: thin lines where A and B are equal, bright within 24 of it. Both: spread by a 4 x 4 pattern, or the light's 16 steps show
            v_l := n_ac(13 downto 3);
            if s_pat(1) = '1' then
                v_l := v_l xor (10 downto 0 => not n_ac(13));
            end if;
            dn23 <= v_l + signed(std_logic_vector'("0000" & s_pat(1) & s_pat(1) & "00" & (s_x(0) xor s_ln(0)) & s_ln(0) & (s_x(1) xor s_ln(1))));
            if m_noi = '0' then
                dn23 <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- How much light gets through at an edge: half in the middle of it, none and all a good pixel away on either side; where the pattern is finer
    -- than the pixels, the edges are so wide that only its average is left. From a table, by k_a (how wide) and the distance, 7 bits of it cut
    -- out by k_c. The second lamp's stripes run 10 pixels ahead (t16 .. t18), which saves carrying them along; its light is that wide anyway.
    ---------------------------------------------------------------------------
    p_alr : process(clk)
    begin
        if rising_edge(clk) then
            s_al1 <= C_AL1(to_integer(k_b & d25));
            s_al2 <= C_AL2(to_integer(k_b & f17));
        end if;
    end process;

    p_alf : process(clk)
    begin
        if rising_edge(clk) then
            -- the pattern: t24 which distance, t25, t26 the table, t27
            d24 <= d23 or dw22 or dn23;
            d25 <= f_cut(d24, k_c);
            f17 <= f_cut(f16, k_c);
            k_b <= k_a;
            if k_z = '1' then
                d25 <= (others => '0');
                f17 <= (others => '0');
            end if;
            a27 <= unsigned(s_al1) xor (3 downto 0 => s_sw(3));
            f19 <= unsigned(s_al2) xor (3 downto 0 => s_sw(3));
            if s_sw(1) = '0' then
                f19 <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- How steep the pattern is around this cell (1/4096 of a period a pixel): the larger of its own, its slope down with the bend, its slope
    -- along the line. An edge is that wide on either side, .1 of a period more with S7 (the letters .04, or their points show); leaves and
    -- water have soft edges anyway. Then in quarters
    -- of octaves; from four pixels a period on the light fades to the pattern's average, which is all that is left at two and a quarter.
    ---------------------------------------------------------------------------
    p_edge : process(clk)
        variable v_w : signed(16 downto 0);
        variable v_u : unsigned(10 downto 0);
        variable v_f : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            if lq(13) = '1' then
                k_v <= resize(s_dyp, 14) - resize(s_mp(16 downto 3), 14);
            end if;
            if lq(14) = '1' then
                v_w := resize(k_v, 17);
            else
                v_w := d_s(22 downto 6);
            end if;
            v_w := v_w xor (16 downto 0 => v_w(16));
            v_u := unsigned(v_w(10 downto 0));
            if v_w(15 downto 11) /= 0 then
                v_u := (others => '1');
            end if;
            k_u <= v_u;
            if lq(15) = '1' then
                v_u := "00" & s_kf;
            else
                v_u := k_m;
            end if;
            if k_u > v_u then
                v_u := k_u;
            end if;
            if lq(15) = '1' or lq(16) = '1' then
                k_m <= v_u;
            end if;
            v_f := (others => '0');
            if s_sw(0) = '1' and m_wrd = '0' then
                v_f := to_unsigned(416, 12);
            elsif s_sw(0) = '1' or m_noi = '1' then
                v_f := to_unsigned(160, 12);
            end if;
            v_f := v_f + k_m;
            k_f <= v_f(10 downto 0) or (10 downto 0 => v_f(11));
            if lq(18) = '1' then
                k_z <= '0';
                if k_f(10) = '1' then
                    k_c <= "11"; k_a <= '0' & k_f(9 downto 8);
                    case k_f(9 downto 8) is
                        when "00"   => null;
                        when "01"   => k_a <= "101";
                        when "10"   => k_a <= "111";
                        when others => k_z <= '1';
                    end case;
                elsif k_f(9) = '1' then
                    k_c <= "10"; k_a <= '1' & k_f(8 downto 7);
                elsif k_f(8) = '1' then
                    k_c <= "10"; k_a <= '0' & k_f(7 downto 6);
                elsif k_f(7) = '1' then
                    k_c <= "01"; k_a <= '1' & k_f(6 downto 5);
                elsif k_f(6) = '1' then
                    k_c <= "01"; k_a <= '0' & k_f(5 downto 4);
                elsif k_f(5) = '1' then
                    k_c <= "00"; k_a <= '1' & k_f(4 downto 3);
                else
                    k_c <= "00"; k_a <= '0' & (k_f(3 downto 2) and (1 downto 0 => k_f(4)));
                end if;
                -- letters stay legible, and black between them
                if m_wrd = '1' and (k_f(10 downto 9) /= 0 or (k_f(8) = '1' and (s_sw(0) = '0' or k_f(7 downto 6) = "11"))) then
                    k_z <= '0';
                    k_c <= s_sw(0) & not s_sw(0);
                    k_a <= (not s_sw(0)) & '1' & not s_sw(0);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The light of both lamps for the next line, a column at a time, as darkness in 1/64 octaves: how bright the picture is there anyway (the
    -- scene is evened out), the fall-off, how much the form leans to the lamp (upper left; the second one upper right), its shadow.
    -- Shadow: a horizon that sinks on its way down and across, by .2 of the whole range a row. Row by row the list keeps, for each lamp, the
    -- higher of the form and what came in; at this line the one that comes in lies between the list's column here and the one next to it.
    -- lq(n) = clock n of a cell, counted on into the next one; the column is the cell's own less one.
    ---------------------------------------------------------------------------
    p_ltr : process(clk)
    begin
        if rising_edge(clk) then
            s_ltq <= C_LIT(to_integer(l_ad));
        end if;
    end process;

    p_lad : process(all)
        variable v_w : unsigned(6 downto 0);
        variable v_y : unsigned(6 downto 0);
        variable v_e : signed(9 downto 0);
        variable v_t : signed(2 downto 0);
        variable v_s : unsigned(6 downto 0);
    begin
        v_w := l_w - 40;
        v_y := (s_vb & s_fy(15)) - 46;
        v_e := l_e(12 downto 3);
        v_t := v_e(9 downto 7) + 1;
        v_s := unsigned(h_df(6 downto 0));
        if h_df(11) = '1' then
            v_s := (others => '0');
        elsif h_df(10 downto 7) /= 0 then
            v_s := (others => '1');
        end if;
        if lq(9) = '1' then
            l_ad <= "111" & (v_w(5 downto 0) xor (5 downto 0 => v_w(6)));
        elsif lq(10) = '1' then
            l_ad <= "011" & (v_y(5 downto 0) xor (5 downto 0 => v_y(6)));
        elsif lq(11) = '1' or lq(13) = '1' then
            if v_t(2) = '1' then
                l_ad <= (others => '0');
            elsif v_t(1) = '1' or (v_t(0) = '1' and v_e(6) = '1') then
                l_ad <= "010111111";
            else
                l_ad <= '0' & v_t(0) & unsigned(v_e(6 downto 0));
            end if;
        elsif lq(12) = '1' or lq(14) = '1' then
            l_ad <= "10" & v_s;
        else
            l_ad <= "110" & l_a(5 downto 0);
        end if;
    end process;

    p_lit : process(clk)
        variable v_r : unsigned(9 downto 0);
        variable v_a : unsigned(9 downto 0);
        variable v_b : unsigned(7 downto 0);
        variable v_x : unsigned(7 downto 0);
        variable v_n : unsigned(7 downto 0);
        variable v_d : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            lq <= lq(19 downto 9) & '0';
            if c_h = 8 and c_run = '1' then
                lq(9) <= '1';
                v_r   := unsigned(s_sum(18 downto 9));
                l_rm  <= l_r0;
                l_r0  <= l_rp;
                l_wv  <= '1';
                if c_g = 0 then
                    l_r0 <= v_r;
                    l_wv <= '0';
                end if;
                if (c_g(6) and c_g(4)) = '0' then
                    l_rp <= v_r;
                end if;
                l_w   <= c_g - 1;
                l_bk  <= not c_bk;
                l_ini <= z_run and z_n(3);
                l_lst <= l_last or (z_run and z_n(3));
            end if;

            -- lean: across x 1, down x 1.5 (above less below)
            if lq(9) = '1' then
                l_sx <= f_s(l_rp) - f_s(l_rm);
                l_tu <= resize(unsigned(s_sy(11 downto 2)), 11) + unsigned(s_sy(11 downto 3));    -- (without the sign, which counts 3 x -512)
                l_ts <= s_sy(12);
            end if;
            if lq(11) = '1' then
                l_sx <= not l_sx;
            end if;
            v_d := signed('0' & l_tu);
            if l_ts = '1' then
                v_d(11 downto 9) := '1' & (l_tu(10) or l_tu(9)) & (l_tu(10) or not l_tu(9));
            end if;
            l_e <= resize(l_sx, 13) - resize(v_d, 13);

            -- horizons: what comes in, less the form
            if c_h = 1 and c_run = '1' then
                h_q  <= s_lsq;
                h_o  <= h_q;
                h_oo <= unsigned(h_o(15 downto 8));
                if (c_g(6) and c_g(4)) = '1' then
                    h_q <= (others => '0');
                end if;
                if c_g = 0 then
                    h_o <= (others => '0');
                end if;
            end if;
            if c_h = 7 then
                h_d <= f_s(unsigned(h_q(7 downto 0))) - f_s(unsigned(h_o(7 downto 0)));
            else
                h_d <= f_s(h_oo) - f_s(unsigned(h_o(15 downto 8)));
            end if;
            h_e <= resize(h_d, 10) - 51;
            if c_h = 7 then
                h_b <= unsigned(h_o(15 downto 8));
            elsif lq(9) = '1' then
                h_b <= unsigned(h_o(7 downto 0));
            end if;
            if c_h = 8 or lq(11) = '1' then
                h_in <= f_s(h_b & "00") + s_mp(16 downto 6);
                if l_ini = '1' then
                    h_in <= (others => '0');
                end if;
            end if;
            h_df <= resize(h_in, 12) - signed(resize(l_r0, 12));

            -- the sum
            v_a := l_a;
            if lq(9) = '1' then
                v_a := '0' & s_cl;
            elsif lq(15) = '1' then
                v_a := l_c;
            end if;
            v_b := unsigned(l_lq);
            if lq(9) = '1' then
                v_b := "00" & l_r0(9 downto 4);
            elsif lq(10) = '1' then
                v_b := "0000" & l_r0(9 downto 6);
            end if;
            l_a  <= v_a + v_b;
            l_lq <= s_ltq;
            if lq(13) = '1' then
                l_c <= l_a + 60;                                                -- the second lamp's colour is .52 as bright
            end if;

            -- light = 255 x 2 ^ -(sum / 64)
            if lq(15) = '1' or lq(17) = '1' then
                l_o <= l_a(9 downto 6);
            end if;
            v_x := unsigned(l_lq);
            if l_o(0) = '1' then v_x := shift_right(v_x, 1); end if;
            if l_o(1) = '1' then v_x := shift_right(v_x, 2); end if;
            if l_o(2) = '1' then v_x := shift_right(v_x, 4); end if;
            if l_o(3) = '1' then v_x := (others => '0'); end if;
            l_x <= v_x;

            -- into the lists: at 14 the horizons (only a row's last line), at 20 the light
            v_n := unsigned(h_in(9 downto 2));
            if h_df(11) = '1' then
                v_n := l_r0(9 downto 2);
            end if;
            if lq(11) = '1' then
                l_xh <= v_n;
            elsif lq(18) = '1' then
                l_xh <= l_x;
            end if;
            if lq(16) = '1' then
                l_lwa <= l_w;
                l_lwv <= l_wv;
            end if;
            s_lwe <= '0';
            if lq(14) = '1' then
                s_lwa <= f_th(l_w);
                s_lwd <= std_logic_vector(l_xh) & std_logic_vector(v_n);
                s_lwe <= l_wv and l_lst;
            else
                s_lwa <= l_bk & l_lwa;
                s_lwd <= std_logic_vector(l_xh) & std_logic_vector(l_x);
                s_lwe <= lq(20) and l_lwv;
            end if;
        end if;
    end process;

    -- the lists: light for this line and the next, 80 words each, and the horizons (f_th)
    s_lsa <= f_th(c_g) when c_h = 0 else c_bk & a_g;

    p_lsr : process(clk)
    begin
        if rising_edge(clk) then
            if s_lwe = '1' then
                r_ls(to_integer(s_lwa)) <= s_lwd;
            end if;
            s_lsq <= r_ls(to_integer(s_lsa));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- That light straight between the columns' middles: a_v = a cell's width x light, exact, at t27; x 1.5 and more in steps of 1/16.
    ---------------------------------------------------------------------------
    p_dda : process(clk)
        variable v_st : std_logic;
        variable v_1, v_2 : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            if p_av(C_P - 4) = '0' then
                a_c <= '0' & (not s_vc(1)) & (s_vc(1) or not s_vc(0)) & "00";   -- half a cell
                a_l <= '0';
            elsif a_l = '1' then
                a_c <= (others => '0');
                a_l <= '0';
            else
                a_c <= a_c + 1;
                a_l <= '0';
                if a_c = s_cm2 then
                    a_l <= '1';
                end if;
            end if;
            if c_h = 4 then
                a_nx <= s_lsq;
            end if;
            v_st := '0';
            if (p_av(C_P - 4) = '1' and a_l = '1') or (d_st = 2 and c_l = '1') then
                v_st := '1';
            end if;
            if d_st = 1 then
                a_g  <= (others => '0');
                a_cu <= (others => '0');
            elsif v_st = '1' then
                if a_g /= 79 then
                    a_g <= a_g + 1;
                end if;
                a_cu <= a_nx;
            end if;
            v_1 := f_s(unsigned(a_nx(15 downto 8))) - f_s(unsigned(a_cu(15 downto 8)));
            v_2 := f_s(unsigned(a_nx(7 downto 0)))  - f_s(unsigned(a_cu(7 downto 0)));
            if v_st = '1' then
                case s_vc is
                    when "00"   => a_d1 <= resize(v_1, 11);
                                   a_d2 <= resize(v_2, 11);
                    when "01"   => a_d1 <= resize(v_1 & '0', 11);
                                   a_d2 <= resize(v_2 & '0', 11);
                    when others => a_d1 <= v_1 & "00";
                                   a_d2 <= v_2 & "00";
                end case;
            elsif d_st = 3 and c_l = '1' then
                a_d1 <= (others => '0');
                a_d2 <= (others => '0');
            end if;
            a_v1 <= a_v1 + unsigned(resize(a_d1, 13));
            a_v2 <= a_v2 + unsigned(resize(a_d2, 13));
            if d_st = 2 then
                a_v1 <= (others => '0');
                a_v2 <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The light's colours, both lamps by turns through one table. The rainbow lamp: a hue that runs over the width and turns slowly, the
    -- pattern's own steps added; in 64 steps, spread by a 4 x 4 pattern.
    ---------------------------------------------------------------------------
    p_clr : process(clk)
    begin
        if rising_edge(clk) then
            s_clq <= C_COL(to_integer(s_cla));
        end if;
    end process;

    p_col : process(clk)
        variable v_i : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            i_c <= resize(c_g & "00", 10) + c_g;
            i_b <= i_c + s_fc(9 downto 0);
            if s_lmp /= 3 then
                i_b <= (others => '0');
            end if;
            -- the dots' hue: the next dot's as soon as this one has ended; the first one's before the line starts
            if d23(10) = '1' or (s_av(14) = '0' and p_av(C_P - 4) = '0') then
                h_c <= (h_2(4) xor h_2(0)) & h_2(3) & (h_2(2) xor h_2(1) xor h_2(0));
            end if;
            -- t24
            if m_str = '1' and s_pat(0) = '1' then
                i24 <= '0' & n23;
            elsif m_rng = '1' then
                i24 <= "10" & n23(3 downto 0);
            elsif m_dot = '1' then
                i24 <= "110" & h_c;
            else
                i24 <= "111" & s_pat;
            end if;
            -- t25
            if s_x(0) = '1' then
                if s_lmp = 3 then i25 <= to_unsigned(29, 6); else i25 <= to_unsigned(57, 6); end if;
            elsif s_lmp = 3 then
                i25 <= i24(3 downto 0) & "00";
                if i24(5 downto 3) = "111" then
                    i25 <= (others => '0');
                end if;
            else
                i25 <= i24;
            end if;
            -- t26
            v_i   := (i25 & (s_x(0) xor s_ln(0)) & s_ln(0) & (s_x(1) xor s_ln(1)) & s_ln(1)) + i_b;
            s_cla <= s_lmp & v_i(9 downto 4);
            -- t28: each lamp's Cb in an even pixel, its Cr in the odd one
            if s_x(0) = '1' then
                c1_y <= unsigned(s_clq(15 downto 10));
                c1_c <= unsigned(s_clq(9 downto 5));
                c1_v <= unsigned(s_clq(4 downto 0));
                c2_c <= c2_v;
            else
                c1_c <= c1_v;
                c2_c <= unsigned(s_clq(9 downto 5));
                c2_v <= unsigned(s_clq(4 downto 0));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- What falls on the scene: how much gets through x the lamp's light x its colour, both lamps and the room (which has the second lamp's
    -- colour). Then the scene x that, and the shoulder 1 - exp(-1.55 y) from a table, which also has what is left of the colour.
    -- One colour a pixel: Cb where the even pixels go out, Cr for the odd ones. The light is a pixel ahead of the scene, which nobody sees.
    ---------------------------------------------------------------------------
    p_ton : process(clk)
    begin
        if rising_edge(clk) then
            s_toq <= C_TOH(to_integer(m35_i)) & C_TOL(to_integer(m35_i));
        end if;
    end process;

    p_mix : process(clk)
        variable v_p  : signed(13 downto 0);
        variable v_y  : signed(15 downto 0);
        variable v_z  : signed(18 downto 0);
        variable v_c  : signed(16 downto 0);
        variable v_k  : signed(9 downto 0);
        variable v_r  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- t28: the lamps' light
            v_p   := f_mul(f_s(a_v1(12 downto 4)), a27);
            m28_1 <= unsigned(v_p(12 downto 4));
            v_p   := f_mul(f_s(a_v2(12 downto 4)), f19);
            m28_2 <= unsigned(v_p(12 downto 4));
            -- t29: x colour. Where the second lamp gives next to nothing there is the room, never quite dark: 1, or 7 with S9
            m29_2 <= m28_2;
            if m28_2(8 downto 3) = 0 then
                m29_2(2 downto 0) <= m28_2(2 downto 0) or (s_sw(2) & s_sw(2) & '1');
            end if;
            m29_1a <= f_mul(f_s(m28_1), c1_y(2 downto 0));
            m29_1b <= f_mul(f_s(m28_1), c1_y(5 downto 3));
            m29_c1 <= f_mul(f_s(m28_1), c1_c(3 downto 0));
            m29_s1 <= c1_c(4);
            m29_c2 <= f_mul(f_s(m29_2), c2_c(3 downto 0));
            m29_s2 <= c2_c(4);
            -- t30
            v_y    := resize(m29_1a, 16) + shift_left(resize(m29_1b, 16), 3);
            m30_1  <= unsigned(v_y(14 downto 6));
            m30_c1 <= m29_c1(13 downto 5) xor (8 downto 0 => m29_s1);
            -- t31: both
            m31_y  <= m30_1 + m29_2;
            v_k    := (m30_c1 & '1') + ((m29_c2(12 downto 4) xor (8 downto 0 => m29_s2)) & m29_s2);
            m31_c  <= v_k(9 downto 1);
            -- t32: the picture's light and colour
            if l_y(9 downto 6) = 0 then
                m32_s <= (others => '0');
            else
                m32_s <= l_y(9 downto 1) - 32;
            end if;
            if s_x(0) = '0' then
                m32_k <= l_u;
            else
                m32_k <= l_v;
            end if;
            -- t33, t34: light x light; scene x lamp's colour + its own colour x light
            m33_ya <= f_mul(f_s(m32_s), m31_y(3 downto 0));
            m33_yb <= f_mul(f_s(m32_s), m31_y(8 downto 4));
            m33_ua <= f_mul(m31_c, m32_s(5 downto 3));
            m33_ub <= f_mul(m31_c, m32_s(8 downto 6));
            m33_va <= f_mul(m32_k, m31_y(5 downto 2));
            m33_vb <= f_mul(m32_k, m31_y(8 downto 6));
            v_z    := resize(m33_ya, 19) + shift_left(resize(m33_yb, 19), 4);
            m34_y  <= unsigned(v_z(17 downto 5));
            m34_u  <= resize(m33_ua, 15) + shift_left(resize(m33_ub, 15), 3);
            m34_v  <= resize(m33_va, 16) + shift_left(resize(m33_vb, 16), 4);
            -- t35: 0 .. 255 by 2, .. 1023 by 4, .. 4095 by 16
            if m34_y(12) = '1' then
                m35_i <= (others => '1');
            elsif m34_y(11 downto 10) /= 0 then
                m35_i <= '1' & m34_y(11 downto 4);
            elsif m34_y(9 downto 8) /= 0 then
                m35_i <= (('0' & m34_y(9 downto 8)) + 1) & m34_y(7 downto 2);
            else
                m35_i <= "00" & m34_y(7 downto 1);
            end if;
            v_r   := (resize(m34_u(14 downto 3), 13) & '1') + (resize(m34_v(15 downto 4), 13) & '1');    -- (rounded: cut off, it turns green)
            m35_c <= v_r(12 downto 2);
            m36_c <= m35_c;
            -- t37
            m37_t <= s_toq;
            m37_c <= m36_c;
            -- t38, t39
            m38_a <= f_mul(m37_c, unsigned(m37_t(2 downto 0)));
            m38_b <= f_mul(m37_c, unsigned(m37_t(5 downto 3)));
            m38_t <= unsigned(m37_t(15 downto 6));
            v_c   := resize(m38_a, 17) + shift_left(resize(m38_b, 17), 3);
            m39_c <= v_c(16 downto 3);
            m39_t <= m38_t;
            -- t40 (C_E)
            s_ey <= m39_t;
            v_z  := resize(m39_c, 19);
            if m39_c(13) = '0' and m39_c(12 downto 9) /= 0 then
                v_z := to_signed(511, 19);
            elsif m39_c(13) = '1' and m39_c(12 downto 9) /= "1111" then
                v_z := to_signed(-511, 19);
            end if;
            if s_x(0) = '0' then
                s_eu <= v_z(9 downto 0);
            else
                s_ev <= v_z(9 downto 0);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), black / neutral outside the line, [1 2 1] / 4, gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if p_av(C_E) = '1' then                                           -- (outside the line the last pixel stays)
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
            if p_av(C_E + 2) = '0' then                                       -- the first pixel is its own neighbour on the left, as the last is on the right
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
