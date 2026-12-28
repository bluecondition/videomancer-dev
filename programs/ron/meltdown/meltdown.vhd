-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Meltdown
-- Author:              czartroniks
--
-- Everything bright in the picture turns to melt and runs down the screen, cooling as it goes: white-hot where the scene is bright, and from
-- each bright thing a comb of drips, yellow at the root, orange, then red at the tip. The dark of the scene stays dark and dull, like rock.
--
-- The heat is kept on a belt: 80 columns of 24 units (a unit = a pixel of the 1080-line picture; 60 columns on 4 : 3) x 48 rows of 24 units, 8 bits.
-- Every field the belt moves on by Flow; every cell on the screen cools by the way it went / its column's length, and takes the scene's heat
-- at its place if that is more. So melt travels from where a bright thing is, and what a thing that moved away has shed runs on and goes out.
-- Melt cools slower as it gets colder, so a dim source still gives a long thin red drip. Lumps that are fixed to the belt travel down the drips
-- as swellings; under a tip one may go on as a loose drop.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft coloured lights
--   p_rlv     two rings in block RAM carry picture, avid and syncs to the last stages (p_syn: from there on flip-flops)
--   p_cam     K6: the light fades to the program's own scene (p_own: four round lights)
--   p_lev     levels: a gain that follows the scene's brightest stretch (down at once, up slowly) -> one multiplier on the light
--   p_col     the pixel's place in its column, the column's sum of light
--   p_belt    the line's place on the belt: rows above and below, how far between them, the line on which a row is renewed
--   p_unit    one column in 15 stages: its light smoothed across three columns and down the lines -> heat; the belt's two rows -> the heat that
--             hangs here, with its lump -> temperature and width for the pixels of the line to come; on a row's line the row is renewed
--   p_pix     the pixel: the words of three columns -> glow, drip (edge to a quarter of a pixel), melt (laid on by its strength), the step of
--             temperature -> its colour from a table (p_rom) + what lies under (rock, glass or the live picture)
--   p_cpu     a tiny processor for everything that happens once a field. Its program is in this file, in the lines that start
--             with "--|"; the table r_pm below them is made from those lines
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, colour smoothed wider at the HD timings, blanking gate, U / V swapped back
--
-- The lines that start with "--|" are the source of the table r_pm.
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--   t4  s4_y, s4_oy        t5  s5_y; s_x = the pixel's number
--   C_P        l_y         the picture's light (black 64, white 940), after K6
--   C_S        x_l         the levelled light (255 = the scene's white), x_q, x_c = the pixel's place
--   C_E        s_ey, s_eu, s_ev        C_E + 8 = data_out

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture meltdown of program_top is

    constant C_P   : natural := 30;            -- the stage of l_y
    constant C_S   : natural := C_P + 5;       -- the stage of x_l, x_q, x_c
    constant C_E   : natural := C_S + 13;      -- the picture's last stage
    constant C_LAT : natural := C_E + 8;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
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

    -- 0 .. 7 -> its square
    function f_sq3(t : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(t) is
            when 0      => return "000000";
            when 1      => return "000001";
            when 2      => return "000100";
            when 3      => return "001001";
            when 4      => return "010000";
            when 5      => return "011001";
            when 6      => return "100100";
            when others => return "110001";
        end case;
    end function;

    -- tables of 64: the smooth step x 192; Cooling's two bends x 199 (the cube root of v - v, v - its cube); (.25 + .75 root v) x 32; 256 / width
    type t_t64 is array (0 to 63) of natural range 0 to 255;
    function f_sst(v : unsigned(5 downto 0)) return unsigned is
        constant C : t_t64 := (
            -- [[sst
              0,   0,   1,   1,   2,   3,   5,   7,   9,  11,  13,  16,  18,  21,  24,  27,
             31,  34,  38,  42,  46,  50,  54,  58,  62,  67,  71,  76,  80,  85,  89,  94,
             98, 103, 107, 112, 116, 121, 125, 130, 134, 138, 142, 146, 150, 154, 158, 161,
            165, 168, 171, 174, 176, 179, 181, 183, 185, 187, 189, 190, 191, 191, 192, 192
            -- ]]sst
        );
    begin
        return to_unsigned(C(to_integer(v)), 8);
    end function;

    function f_bup(v : unsigned(5 downto 0)) return unsigned is
        constant C : t_t64 := (
            -- [[bup
              0,  47,  57,  63,  67,  70,  72,  74,  75,  76,  76,  76,  77,  77,  76,  76,
             75,  75,  74,  73,  73,  72,  71,  70,  68,  67,  66,  65,  63,  62,  61,  59,
             58,  56,  55,  53,  51,  50,  48,  46,  45,  43,  41,  39,  38,  36,  34,  32,
             30,  28,  26,  24,  22,  20,  18,  16,  14,  12,  10,   8,   6,   4,   2,   0
            -- ]]bup
        );
    begin
        return to_unsigned(C(to_integer(v)), 7);
    end function;

    function f_bdn(v : unsigned(5 downto 0)) return unsigned is
        constant C : t_t64 := (
            -- [[bdn
              0,   3,   6,   9,  13,  16,  19,  22,  25,  28,  31,  34,  37,  39,  42,  45,
             47,  50,  52,  55,  57,  59,  61,  63,  65,  67,  68,  70,  71,  72,  73,  74,
             75,  76,  76,  76,  77,  77,  76,  76,  75,  75,  74,  73,  71,  70,  68,  66,
             64,  61,  58,  56,  52,  49,  45,  41,  37,  33,  28,  23,  18,  12,   6,   0
            -- ]]bdn
        );
    begin
        return to_unsigned(C(to_integer(v)), 7);
    end function;

    function f_shp(v : unsigned(5 downto 0)) return unsigned is
        constant C : t_t64 := (
            -- [[shp
              8,  11,  12,  13,  14,  15,  15,  16,  17,  17,  18,  18,  18,  19,  19,  20,
             20,  20,  21,  21,  22,  22,  22,  23,  23,  23,  23,  24,  24,  24,  25,  25,
             25,  25,  26,  26,  26,  26,  27,  27,  27,  27,  28,  28,  28,  28,  29,  29,
             29,  29,  29,  30,  30,  30,  30,  30,  31,  31,  31,  31,  31,  32,  32,  32
            -- ]]shp
        );
    begin
        return to_unsigned(C(to_integer(v)), 6);
    end function;

    function f_inv(v : unsigned(5 downto 0)) return unsigned is
        constant C : t_t64 := (
            -- [[inv
             63,  63,  63,  63,  63,  51,  43,  37,  32,  28,  26,  23,  21,  20,  18,  17,
             16,  15,  14,  13,  13,  12,  12,  11,  11,  10,  10,   9,   9,   9,   9,   8,
              8,   8,   8,   7,   7,   7,   7,   7,   6,   6,   6,   6,   6,   6,   6,   5,
              5,   5,   5,   5,   5,   5,   5,   5,   5,   4,   4,   4,   4,   4,   4,   4
            -- ]]inv
        );
    begin
        return to_unsigned(C(to_integer(v)), 6);
    end function;

    -- the lump along a drip: 24 (1 - ((p - 32) / 32)^2), p = 0 .. 63
    function f_lump(p : unsigned(5 downto 0)) return unsigned is
        type t_l is array (0 to 63) of unsigned(4 downto 0);
        variable r : t_l;
    begin
        for i in 0 to 63 loop
            r(i) := to_unsigned((24 * (1024 - (i - 32) * (i - 32))) / 1024, 5);
        end loop;
        return r(to_integer(p));
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_m   is array (0 to 4095) of std_logic_vector(7 downto 0);
    type t_r16 is array (0 to 255)  of std_logic_vector(15 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm  is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    type t_r8  is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r4  is array (0 to 1023) of std_logic_vector(3 downto 0);
    type t_cd  is array (1 to 6) of signed(9 downto 0);
    type t_yd  is array (1 to 4) of unsigned(9 downto 0);

    -- the colours: 8 sets x 64 steps of temperature, light, Cb, Cr (8 bits each; colour x 4 is the program's scale). Steps 14 .. 63 the fire from
    -- its cold end to white heat, 0 .. 13 the glow: the set's middle colour, dim
    signal r_py : t_r8 := (
        -- [[py
        x"00", x"04", x"09", x"0D", x"11", x"15", x"19", x"1D", x"23", x"29", x"2F", x"32", x"34", x"34", x"34", x"36",
        x"3A", x"3E", x"43", x"48", x"4D", x"52", x"57", x"5B", x"5F", x"62", x"65", x"67", x"68", x"6A", x"6D", x"72",
        x"77", x"7D", x"83", x"89", x"8F", x"94", x"98", x"9C", x"9F", x"A1", x"A3", x"A5", x"A7", x"AB", x"AF", x"B4",
        x"B8", x"BC", x"C0", x"C2", x"C5", x"C6", x"C8", x"C9", x"CC", x"CE", x"D1", x"D3", x"D5", x"D6", x"D7", x"D8",
        x"00", x"03", x"07", x"0A", x"0D", x"11", x"14", x"17", x"1A", x"1D", x"20", x"20", x"20", x"1F", x"1F", x"21",
        x"24", x"27", x"2C", x"30", x"34", x"39", x"3D", x"41", x"44", x"47", x"4A", x"4B", x"4D", x"4F", x"52", x"58",
        x"5E", x"64", x"6B", x"72", x"79", x"7F", x"84", x"89", x"8C", x"8F", x"91", x"94", x"98", x"9D", x"A3", x"AA",
        x"B0", x"B6", x"BB", x"BF", x"C2", x"C4", x"C6", x"C8", x"CA", x"CD", x"D0", x"D3", x"D6", x"D7", x"D8", x"D9",
        x"00", x"03", x"06", x"08", x"0B", x"0E", x"10", x"13", x"16", x"1A", x"1E", x"20", x"22", x"22", x"22", x"24",
        x"26", x"29", x"2C", x"2F", x"33", x"36", x"39", x"3C", x"3E", x"41", x"42", x"44", x"45", x"46", x"48", x"4C",
        x"4F", x"54", x"58", x"5D", x"62", x"66", x"6A", x"6D", x"70", x"72", x"73", x"76", x"7A", x"7F", x"86", x"8C",
        x"93", x"99", x"9E", x"A2", x"A6", x"A8", x"AB", x"AF", x"B5", x"BB", x"C1", x"C6", x"CB", x"CE", x"D0", x"D1",
        x"00", x"04", x"08", x"0B", x"0F", x"13", x"16", x"1A", x"1E", x"24", x"2A", x"2E", x"31", x"32", x"32", x"34",
        x"37", x"3A", x"3E", x"41", x"45", x"49", x"4C", x"4F", x"52", x"54", x"56", x"57", x"58", x"5A", x"5D", x"62",
        x"67", x"6D", x"73", x"79", x"7F", x"85", x"8A", x"8E", x"92", x"94", x"96", x"99", x"9C", x"A2", x"A7", x"AD",
        x"B3", x"B8", x"BC", x"C0", x"C3", x"C5", x"C6", x"C8", x"CA", x"CD", x"D0", x"D3", x"D5", x"D6", x"D8", x"D8",
        x"00", x"05", x"0A", x"0E", x"13", x"17", x"1C", x"20", x"26", x"2E", x"35", x"3A", x"3D", x"3F", x"3F", x"42",
        x"46", x"4B", x"50", x"55", x"5B", x"60", x"65", x"6A", x"6E", x"71", x"74", x"76", x"77", x"79", x"7C", x"81",
        x"86", x"8B", x"91", x"97", x"9C", x"A1", x"A5", x"A8", x"AB", x"AD", x"AF", x"B0", x"B2", x"B5", x"B9", x"BC",
        x"C0", x"C3", x"C6", x"C8", x"CA", x"CB", x"CC", x"CE", x"D0", x"D2", x"D4", x"D6", x"D7", x"D8", x"D9", x"D9",
        x"00", x"05", x"0A", x"0F", x"14", x"19", x"1E", x"22", x"2A", x"33", x"3C", x"44", x"49", x"4C", x"4D", x"50",
        x"55", x"5A", x"60", x"66", x"6C", x"72", x"78", x"7D", x"82", x"86", x"89", x"8C", x"8D", x"8F", x"91", x"94",
        x"97", x"9B", x"9F", x"A3", x"A7", x"AB", x"AE", x"B1", x"B3", x"B5", x"B6", x"B7", x"B9", x"BC", x"BF", x"C2",
        x"C5", x"C8", x"CB", x"CD", x"CE", x"D0", x"D0", x"D1", x"D2", x"D4", x"D5", x"D7", x"D8", x"D8", x"D9", x"D9",
        x"00", x"04", x"07", x"0B", x"0E", x"12", x"15", x"19", x"1E", x"25", x"2B", x"30", x"34", x"36", x"36", x"38",
        x"3B", x"3F", x"43", x"48", x"4C", x"51", x"55", x"59", x"5D", x"60", x"62", x"64", x"65", x"67", x"6A", x"6D",
        x"72", x"76", x"7C", x"81", x"86", x"8B", x"8F", x"92", x"95", x"98", x"99", x"9C", x"9F", x"A4", x"AA", x"B0",
        x"B6", x"BB", x"BF", x"C3", x"C6", x"C8", x"C9", x"CB", x"CD", x"D0", x"D2", x"D5", x"D7", x"D8", x"D9", x"DA",
        x"00", x"05", x"0B", x"10", x"15", x"1A", x"1F", x"24", x"2B", x"34", x"3D", x"43", x"48", x"4A", x"4B", x"4F",
        x"54", x"5A", x"61", x"68", x"6F", x"76", x"7D", x"83", x"88", x"8D", x"90", x"93", x"95", x"97", x"99", x"9C",
        x"A1", x"A5", x"AA", x"AE", x"B3", x"B7", x"BA", x"BD", x"C0", x"C2", x"C3", x"C4", x"C5", x"C7", x"C9", x"CC",
        x"CE", x"D0", x"D2", x"D4", x"D5", x"D6", x"D7", x"D7", x"D8", x"D8", x"D9", x"D9", x"DA", x"DA", x"DB", x"DB"
        -- ]]py
    );
    signal r_pu : t_r8 := (
        -- [[pu
        x"00", x"FE", x"FC", x"FA", x"F8", x"F6", x"F5", x"F3", x"F0", x"ED", x"EA", x"E8", x"E8", x"E7", x"E7", x"E6",
        x"E4", x"E2", x"E0", x"DE", x"DB", x"D9", x"D7", x"D5", x"D3", x"D1", x"D0", x"CF", x"CE", x"CD", x"CC", x"CB",
        x"C9", x"C7", x"C5", x"C3", x"C1", x"C0", x"BE", x"BD", x"BC", x"BC", x"BB", x"BC", x"BE", x"C1", x"C4", x"C8",
        x"CB", x"CE", x"D1", x"D3", x"D5", x"D6", x"D9", x"DD", x"E2", x"E8", x"ED", x"F2", x"F5", x"F8", x"FA", x"FA",
        x"00", x"02", x"04", x"06", x"08", x"09", x"0B", x"0D", x"10", x"16", x"1D", x"23", x"27", x"2A", x"2B", x"2C",
        x"2E", x"30", x"31", x"33", x"35", x"36", x"37", x"38", x"39", x"3A", x"3A", x"3A", x"3B", x"3A", x"39", x"37",
        x"35", x"33", x"30", x"2E", x"2B", x"29", x"28", x"26", x"25", x"24", x"23", x"22", x"20", x"1D", x"1A", x"17",
        x"14", x"12", x"0F", x"0D", x"0C", x"0B", x"0A", x"09", x"08", x"06", x"05", x"04", x"02", x"02", x"01", x"01",
        x"00", x"FF", x"FE", x"FD", x"FB", x"FA", x"F9", x"F8", x"F7", x"F6", x"F4", x"F4", x"F3", x"F3", x"F3", x"F3",
        x"F2", x"F1", x"EF", x"EE", x"ED", x"EC", x"EB", x"E9", x"E9", x"E8", x"E7", x"E7", x"E6", x"E6", x"E5", x"E4",
        x"E2", x"E1", x"DF", x"DE", x"DC", x"DB", x"D9", x"D8", x"D7", x"D6", x"D6", x"D6", x"D6", x"D6", x"D7", x"D7",
        x"D7", x"D8", x"D8", x"D9", x"D9", x"DA", x"DB", x"DE", x"E3", x"E7", x"EB", x"EF", x"F2", x"F4", x"F5", x"F6",
        x"00", x"00", x"01", x"01", x"02", x"02", x"02", x"03", x"05", x"0A", x"10", x"15", x"1A", x"1D", x"1D", x"1E",
        x"1E", x"1E", x"1F", x"1F", x"20", x"20", x"21", x"21", x"22", x"22", x"23", x"23", x"23", x"23", x"21", x"20",
        x"1E", x"1B", x"19", x"17", x"15", x"13", x"11", x"0F", x"0E", x"0D", x"0D", x"0C", x"0A", x"09", x"07", x"05",
        x"03", x"01", x"00", x"FF", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FF", x"FF", x"FF", x"FF",
        x"00", x"FE", x"FC", x"FA", x"F8", x"F6", x"F4", x"F3", x"F0", x"EE", x"EC", x"EB", x"EB", x"EB", x"EB", x"EA",
        x"E8", x"E6", x"E5", x"E3", x"E1", x"DF", x"DD", x"DB", x"DA", x"D9", x"D8", x"D7", x"D7", x"D6", x"D4", x"D2",
        x"D0", x"CD", x"CA", x"C8", x"C5", x"C3", x"C1", x"BF", x"BE", x"BD", x"BC", x"BD", x"BF", x"C1", x"C4", x"C7",
        x"CA", x"CC", x"CF", x"D1", x"D3", x"D4", x"D6", x"DB", x"E1", x"E8", x"EE", x"F3", x"F7", x"FA", x"FB", x"FC",
        x"00", x"FE", x"FC", x"FA", x"F8", x"F6", x"F4", x"F2", x"EF", x"EB", x"E6", x"E2", x"DF", x"DE", x"DD", x"DC",
        x"DA", x"D8", x"D5", x"D3", x"D0", x"CE", x"CC", x"CA", x"C8", x"C6", x"C5", x"C4", x"C4", x"C3", x"C3", x"C3",
        x"C3", x"C3", x"C3", x"C3", x"C4", x"C4", x"C4", x"C4", x"C4", x"C5", x"C5", x"C7", x"CA", x"CF", x"D4", x"D9",
        x"DE", x"E2", x"E6", x"E8", x"EB", x"EC", x"ED", x"EF", x"F2", x"F4", x"F7", x"F9", x"FB", x"FC", x"FD", x"FD",
        x"00", x"01", x"02", x"03", x"04", x"05", x"05", x"06", x"09", x"0D", x"12", x"17", x"1B", x"1D", x"1E", x"1E",
        x"1E", x"1F", x"1F", x"1F", x"20", x"20", x"20", x"21", x"21", x"21", x"21", x"21", x"21", x"21", x"20", x"1F",
        x"1E", x"1D", x"1C", x"1B", x"19", x"18", x"17", x"16", x"16", x"15", x"15", x"14", x"13", x"11", x"0F", x"0E",
        x"0C", x"0A", x"09", x"08", x"07", x"07", x"06", x"06", x"05", x"04", x"03", x"02", x"02", x"01", x"01", x"01",
        x"00", x"00", x"00", x"00", x"01", x"01", x"01", x"01", x"01", x"02", x"03", x"04", x"04", x"05", x"05", x"05",
        x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"04", x"04",
        x"04", x"04", x"04", x"03", x"03", x"03", x"03", x"03", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02",
        x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"00", x"00", x"00", x"00", x"00", x"00", x"00"
        -- ]]pu
    );
    signal r_pv : t_r8 := (
        -- [[pv
        x"00", x"02", x"04", x"06", x"08", x"0A", x"0C", x"0D", x"13", x"1C", x"26", x"2F", x"36", x"3B", x"3C", x"3D",
        x"3E", x"3F", x"40", x"41", x"41", x"42", x"42", x"43", x"43", x"43", x"43", x"43", x"43", x"42", x"40", x"3E",
        x"3A", x"37", x"34", x"30", x"2D", x"2A", x"28", x"26", x"24", x"23", x"22", x"21", x"1F", x"1D", x"1A", x"18",
        x"15", x"13", x"10", x"0F", x"0D", x"0C", x"0C", x"0A", x"09", x"07", x"06", x"05", x"03", x"03", x"02", x"02",
        x"00", x"FF", x"FD", x"FC", x"FB", x"F9", x"F8", x"F7", x"F6", x"F5", x"F4", x"F4", x"F5", x"F5", x"F6", x"F4",
        x"F3", x"F1", x"EF", x"ED", x"EB", x"E9", x"E7", x"E5", x"E3", x"E2", x"E1", x"E0", x"DF", x"DF", x"DE", x"DD",
        x"DB", x"DA", x"D9", x"D8", x"D7", x"D6", x"D6", x"D5", x"D5", x"D4", x"D4", x"D6", x"D8", x"DB", x"DE", x"E2",
        x"E5", x"E8", x"EA", x"EC", x"EE", x"EF", x"F0", x"F2", x"F4", x"F6", x"F9", x"FB", x"FC", x"FD", x"FE", x"FE",
        x"00", x"02", x"05", x"07", x"09", x"0B", x"0D", x"0F", x"12", x"17", x"1C", x"20", x"23", x"25", x"25", x"27",
        x"29", x"2B", x"2E", x"30", x"33", x"35", x"38", x"3A", x"3B", x"3D", x"3E", x"3F", x"3F", x"3F", x"3F", x"3F",
        x"3F", x"3E", x"3E", x"3D", x"3D", x"3C", x"3C", x"3B", x"3B", x"3A", x"3A", x"39", x"37", x"34", x"30", x"2D",
        x"2A", x"27", x"24", x"22", x"20", x"1F", x"1D", x"1A", x"17", x"13", x"10", x"0C", x"0A", x"08", x"07", x"06",
        x"00", x"02", x"04", x"06", x"08", x"0A", x"0C", x"0E", x"11", x"14", x"18", x"1B", x"1D", x"1F", x"1F", x"21",
        x"23", x"26", x"29", x"2D", x"30", x"33", x"35", x"37", x"39", x"3B", x"3C", x"3D", x"3D", x"3D", x"3C", x"3B",
        x"39", x"37", x"35", x"33", x"31", x"2F", x"2E", x"2C", x"2B", x"2A", x"29", x"28", x"26", x"23", x"1F", x"1C",
        x"18", x"15", x"12", x"10", x"0E", x"0D", x"0C", x"0B", x"0A", x"08", x"07", x"05", x"04", x"03", x"02", x"02",
        x"00", x"FF", x"FE", x"FE", x"FD", x"FC", x"FB", x"FB", x"F8", x"F4", x"F0", x"EB", x"E7", x"E4", x"E3", x"E2",
        x"E1", x"E0", x"DE", x"DC", x"DB", x"D9", x"D8", x"D7", x"D6", x"D5", x"D4", x"D4", x"D4", x"D5", x"D7", x"DA",
        x"DE", x"E2", x"E6", x"EA", x"EE", x"F1", x"F4", x"F6", x"F8", x"F9", x"FA", x"FB", x"FB", x"FD", x"FE", x"FF",
        x"01", x"02", x"03", x"03", x"04", x"04", x"04", x"04", x"03", x"02", x"01", x"01", x"01", x"00", x"00", x"00",
        x"00", x"01", x"02", x"03", x"04", x"05", x"06", x"07", x"09", x"0C", x"10", x"13", x"15", x"16", x"17", x"17",
        x"18", x"18", x"19", x"19", x"1A", x"1A", x"1A", x"1B", x"1B", x"1B", x"1B", x"1B", x"1B", x"1B", x"1B", x"1A",
        x"19", x"19", x"18", x"17", x"17", x"16", x"15", x"15", x"14", x"14", x"14", x"13", x"12", x"11", x"0F", x"0D",
        x"0C", x"0A", x"09", x"08", x"07", x"07", x"06", x"06", x"05", x"04", x"03", x"03", x"02", x"01", x"01", x"01",
        x"00", x"FF", x"FD", x"FC", x"FB", x"FA", x"F9", x"F7", x"F5", x"F1", x"ED", x"E9", x"E6", x"E5", x"E4", x"E3",
        x"E2", x"E0", x"DF", x"DD", x"DB", x"DA", x"D8", x"D7", x"D5", x"D4", x"D3", x"D3", x"D2", x"D2", x"D3", x"D3",
        x"D4", x"D4", x"D5", x"D6", x"D7", x"D8", x"D9", x"D9", x"DA", x"DA", x"DB", x"DC", x"DE", x"E1", x"E5", x"E8",
        x"EB", x"EE", x"F0", x"F2", x"F4", x"F4", x"F5", x"F6", x"F8", x"F9", x"FB", x"FC", x"FE", x"FE", x"FF", x"FF",
        x"00", x"00", x"00", x"00", x"00", x"00", x"FF", x"FF", x"FF", x"FF", x"FF", x"FE", x"FE", x"FE", x"FE", x"FE",
        x"FE", x"FE", x"FE", x"FE", x"FE", x"FD", x"FD", x"FD", x"FD", x"FD", x"FD", x"FD", x"FD", x"FD", x"FD", x"FD",
        x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00"
        -- ]]pv
    );
    -- the melt's mottle: 32 x 32 cells of 8 x 8 units, it repeats
    signal r_mot : t_r4 := (
        -- [[mot
        x"C", x"C", x"C", x"D", x"D", x"E", x"F", x"F", x"F", x"F", x"F", x"F", x"F", x"F", x"D", x"C", x"C", x"B", x"A", x"9", x"7", x"5", x"5", x"4", x"4", x"4", x"4", x"4", x"5", x"7", x"9", x"B",
        x"B", x"B", x"C", x"C", x"D", x"E", x"E", x"F", x"F", x"F", x"F", x"F", x"F", x"E", x"D", x"C", x"B", x"B", x"A", x"9", x"7", x"6", x"5", x"4", x"4", x"4", x"4", x"5", x"5", x"7", x"9", x"A",
        x"9", x"A", x"A", x"B", x"C", x"D", x"E", x"F", x"F", x"F", x"F", x"F", x"E", x"D", x"C", x"B", x"A", x"A", x"9", x"8", x"7", x"6", x"6", x"5", x"5", x"5", x"5", x"5", x"6", x"7", x"8", x"9",
        x"7", x"8", x"9", x"A", x"C", x"D", x"E", x"E", x"E", x"E", x"E", x"E", x"D", x"C", x"A", x"9", x"9", x"9", x"8", x"8", x"7", x"7", x"7", x"7", x"7", x"7", x"6", x"6", x"7", x"7", x"7", x"7",
        x"6", x"6", x"8", x"9", x"B", x"C", x"D", x"E", x"E", x"E", x"E", x"D", x"C", x"A", x"9", x"7", x"7", x"7", x"7", x"7", x"7", x"8", x"8", x"8", x"8", x"8", x"8", x"7", x"7", x"7", x"6", x"6",
        x"5", x"5", x"7", x"9", x"A", x"C", x"D", x"E", x"E", x"E", x"D", x"C", x"A", x"8", x"6", x"5", x"4", x"4", x"5", x"6", x"7", x"8", x"9", x"A", x"A", x"A", x"9", x"8", x"7", x"7", x"6", x"5",
        x"4", x"4", x"6", x"8", x"9", x"B", x"D", x"E", x"F", x"E", x"D", x"B", x"8", x"6", x"4", x"3", x"2", x"2", x"3", x"4", x"6", x"8", x"A", x"C", x"C", x"C", x"B", x"9", x"8", x"6", x"5", x"4",
        x"3", x"4", x"5", x"7", x"9", x"B", x"D", x"E", x"F", x"E", x"C", x"9", x"7", x"4", x"2", x"1", x"0", x"1", x"2", x"3", x"5", x"8", x"B", x"D", x"E", x"D", x"C", x"A", x"8", x"6", x"5", x"4",
        x"3", x"4", x"5", x"7", x"8", x"A", x"D", x"E", x"F", x"E", x"C", x"9", x"6", x"3", x"1", x"0", x"0", x"0", x"1", x"3", x"5", x"8", x"B", x"D", x"F", x"E", x"C", x"A", x"8", x"6", x"5", x"3",
        x"4", x"4", x"5", x"7", x"9", x"B", x"C", x"E", x"E", x"E", x"C", x"9", x"6", x"4", x"2", x"0", x"0", x"0", x"1", x"3", x"5", x"8", x"B", x"D", x"E", x"D", x"C", x"A", x"8", x"6", x"5", x"4",
        x"5", x"5", x"7", x"8", x"A", x"B", x"C", x"D", x"E", x"D", x"B", x"9", x"7", x"5", x"3", x"1", x"1", x"1", x"2", x"4", x"6", x"8", x"A", x"B", x"C", x"B", x"B", x"A", x"8", x"7", x"6", x"5",
        x"6", x"7", x"8", x"A", x"B", x"B", x"C", x"C", x"C", x"C", x"B", x"A", x"8", x"6", x"4", x"2", x"2", x"2", x"3", x"5", x"6", x"8", x"9", x"9", x"9", x"9", x"9", x"9", x"9", x"8", x"7", x"7",
        x"8", x"8", x"9", x"B", x"B", x"B", x"B", x"B", x"B", x"B", x"A", x"9", x"8", x"6", x"5", x"3", x"3", x"3", x"4", x"5", x"7", x"7", x"8", x"8", x"7", x"8", x"8", x"9", x"9", x"9", x"9", x"8",
        x"A", x"A", x"B", x"B", x"B", x"B", x"A", x"A", x"A", x"A", x"9", x"9", x"8", x"6", x"5", x"4", x"3", x"4", x"4", x"5", x"6", x"6", x"6", x"6", x"6", x"6", x"7", x"8", x"9", x"9", x"9", x"A",
        x"B", x"B", x"C", x"C", x"B", x"B", x"A", x"9", x"8", x"8", x"8", x"8", x"7", x"6", x"5", x"4", x"4", x"4", x"4", x"5", x"5", x"5", x"5", x"5", x"5", x"5", x"6", x"7", x"8", x"9", x"A", x"B",
        x"C", x"D", x"C", x"C", x"C", x"A", x"9", x"8", x"7", x"7", x"7", x"7", x"7", x"6", x"5", x"4", x"3", x"4", x"4", x"4", x"5", x"4", x"4", x"4", x"4", x"4", x"5", x"6", x"8", x"9", x"B", x"C",
        x"D", x"D", x"D", x"C", x"C", x"A", x"9", x"8", x"7", x"7", x"7", x"7", x"7", x"6", x"5", x"4", x"3", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"5", x"6", x"7", x"9", x"B", x"C",
        x"D", x"D", x"C", x"C", x"B", x"A", x"9", x"8", x"7", x"7", x"7", x"7", x"7", x"6", x"5", x"4", x"4", x"4", x"4", x"4", x"5", x"4", x"4", x"4", x"4", x"4", x"5", x"6", x"7", x"9", x"B", x"C",
        x"C", x"C", x"B", x"B", x"A", x"9", x"9", x"8", x"8", x"8", x"8", x"7", x"7", x"6", x"6", x"5", x"5", x"5", x"5", x"5", x"5", x"5", x"5", x"5", x"5", x"5", x"6", x"6", x"7", x"9", x"A", x"C",
        x"B", x"B", x"A", x"9", x"9", x"8", x"8", x"9", x"9", x"9", x"8", x"7", x"7", x"7", x"6", x"6", x"6", x"6", x"6", x"6", x"6", x"6", x"6", x"6", x"6", x"6", x"6", x"6", x"7", x"8", x"9", x"B",
        x"A", x"9", x"9", x"8", x"7", x"8", x"8", x"9", x"9", x"9", x"8", x"8", x"7", x"7", x"7", x"7", x"7", x"7", x"7", x"7", x"7", x"7", x"7", x"7", x"7", x"7", x"7", x"6", x"6", x"7", x"8", x"9",
        x"8", x"8", x"7", x"7", x"7", x"7", x"8", x"8", x"9", x"8", x"8", x"7", x"7", x"7", x"7", x"8", x"8", x"8", x"8", x"8", x"8", x"8", x"8", x"8", x"8", x"8", x"7", x"6", x"6", x"6", x"7", x"7",
        x"6", x"6", x"6", x"6", x"6", x"6", x"7", x"8", x"8", x"8", x"7", x"7", x"7", x"7", x"8", x"8", x"9", x"8", x"8", x"8", x"8", x"8", x"8", x"9", x"9", x"8", x"8", x"7", x"6", x"6", x"6", x"6",
        x"4", x"4", x"4", x"5", x"5", x"6", x"6", x"7", x"7", x"7", x"7", x"6", x"6", x"7", x"8", x"9", x"9", x"9", x"8", x"8", x"8", x"8", x"9", x"9", x"9", x"9", x"8", x"7", x"6", x"5", x"5", x"4",
        x"4", x"4", x"4", x"4", x"5", x"5", x"6", x"7", x"7", x"7", x"6", x"6", x"6", x"7", x"8", x"9", x"A", x"9", x"9", x"8", x"8", x"8", x"9", x"9", x"A", x"9", x"8", x"7", x"6", x"5", x"4", x"4",
        x"4", x"4", x"4", x"5", x"5", x"6", x"6", x"7", x"7", x"7", x"7", x"7", x"7", x"7", x"9", x"A", x"A", x"A", x"9", x"8", x"8", x"8", x"9", x"9", x"9", x"9", x"8", x"7", x"6", x"5", x"5", x"4",
        x"6", x"6", x"6", x"6", x"6", x"7", x"7", x"7", x"7", x"8", x"8", x"8", x"8", x"9", x"A", x"A", x"A", x"A", x"A", x"9", x"9", x"9", x"9", x"9", x"9", x"8", x"7", x"6", x"6", x"5", x"5", x"5",
        x"7", x"7", x"7", x"8", x"8", x"9", x"9", x"8", x"8", x"9", x"9", x"A", x"A", x"A", x"B", x"B", x"B", x"B", x"B", x"A", x"9", x"9", x"8", x"8", x"8", x"7", x"7", x"6", x"5", x"6", x"6", x"7",
        x"8", x"8", x"9", x"9", x"A", x"A", x"A", x"A", x"A", x"A", x"B", x"C", x"C", x"C", x"C", x"C", x"C", x"C", x"B", x"B", x"A", x"9", x"8", x"7", x"7", x"6", x"6", x"5", x"5", x"6", x"7", x"8",
        x"A", x"A", x"A", x"A", x"B", x"B", x"B", x"B", x"B", x"C", x"C", x"D", x"D", x"D", x"D", x"C", x"C", x"C", x"B", x"A", x"9", x"8", x"7", x"6", x"6", x"5", x"5", x"5", x"5", x"6", x"8", x"9",
        x"B", x"B", x"B", x"B", x"C", x"D", x"D", x"D", x"D", x"D", x"E", x"E", x"E", x"E", x"D", x"C", x"C", x"C", x"B", x"A", x"8", x"7", x"6", x"5", x"5", x"5", x"5", x"5", x"5", x"7", x"8", x"A",
        x"C", x"C", x"C", x"C", x"D", x"E", x"E", x"E", x"E", x"F", x"F", x"F", x"F", x"E", x"D", x"C", x"C", x"B", x"A", x"9", x"7", x"6", x"5", x"4", x"4", x"4", x"4", x"4", x"5", x"7", x"9", x"B"
        -- ]]mot
    );
    signal r_m  : t_m   := (others => (others => '0'));                    -- the belt: 48 rows x 80 columns of heat
    signal r_z  : t_r16 := (others => (others => '0'));                    -- a column's light, smoothed down the lines
    signal r_da, r_db : t_r16 := (others => (others => '0'));              -- a column's numbers for the pixels
    signal r_lv : t_r16 := (others => (others => '0'));                    -- the live picture: light, avid, syncs
    signal r_lc : t_r16 := (others => (others => '0'));                    -- its colour
    -- a column's own numbers (0 .. 127): its middle -4 .. 4 units (15 .. 12), its length's class (11 .. 8), its width 5 .. 12 units (7 .. 5),
    -- its lumps: every 192 or 384 units (4), a loose drop under the tip (4 .. 3 = 11), where they stand (2 .. 0);  128 .. 143: how much each class
    -- cools in this field, 16 a step of heat (the processor writes them)
    signal r_cc : t_r16 := (
        -- [[cc
        x"1756", x"E5AB", x"FC68", x"423C", x"EC1A", x"1376", x"D816", x"1DF0",
        x"27A5", x"0C74", x"215A", x"2125", x"F884", x"1977", x"F417", x"1FD0",
        x"326D", x"E74C", x"1435", x"1585", x"1C1A", x"FECE", x"FD81", x"275C",
        x"49C4", x"F010", x"1E46", x"D59A", x"2AB8", x"0B36", x"07E3", x"16C1",
        x"C35D", x"E729", x"277B", x"0D46", x"3AA1", x"0B88", x"E2FD", x"3274",
        x"3E59", x"3798", x"05D8", x"0538", x"1156", x"093F", x"4C48", x"1373",
        x"04B8", x"C2AA", x"228A", x"004F", x"CD8B", x"4656", x"4834", x"CD9C",
        x"FE59", x"2558", x"2AD3", x"CED1", x"39D4", x"FA84", x"FD96", x"2A89",
        x"1088", x"1B0A", x"000E", x"F7CF", x"3232", x"195D", x"E2D6", x"E95F",
        x"DC37", x"D663", x"00EF", x"EE6F", x"CF61", x"231E", x"11B6", x"0A78",
        x"2071", x"300F", x"4887", x"0F87", x"0E7F", x"DCE4", x"05A6", x"4C41",
        x"EE62", x"FC9D", x"FBAF", x"43D1", x"D1B0", x"091C", x"FC51", x"461B",
        x"D55C", x"1638", x"1CA5", x"170D", x"3A5A", x"4181", x"F231", x"312F",
        x"EB6C", x"D608", x"1EBA", x"0F7E", x"FC89", x"E868", x"CC62", x"FB58",
        x"182B", x"2ECF", x"098A", x"EDE8", x"3E25", x"12B8", x"C48C", x"CCD1",
        x"EB0C", x"04EB", x"2412", x"0C07", x"DC7E", x"3A63", x"C5C7", x"3521",
        others => x"0000"
        -- ]]cc
    );

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  mulq m: a = a x m / 32768 (a >= 0);  shr n;  jmp, jn (a < 0), jp (a >= 0);
    --   <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the address, [b] only bit 0, [c] only bit 1
    --
    --| .in  k 0                 ; K1 .. K6, -, P12, 32 a count
    --| .in  up 9                ; sign: S8, the melt runs up
    --| .in  cls 10              ; bit 1: the 4 : 3 sizes
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  ra 12               ; how far the own scene's two clocks go in it (65536 a turn)
    --| .in  rb 13
    --| .out x 8 4
    --| .out lo 8 3
    --| .out nc 8 2
    --| .out fc 8 1
    --| .out phi 7 4
    --| .out base 7 3
    --| .out clr 7 2
    --| .out dc 7 1
    --| .out lx 7 0
    --| .out ly 6 4
    --| .out ca 6 3
    --| .out wk 6 2
    --| .out pal 6 1
    --| .out mo 6 0
    --|
    --| start:  ld   fc                  ; time in sixtieths of a second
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
    --| ; K6: the light's 1 - K6
    --|         ld   c7fff
    --|         sub  h+5
    --|         add  c256
    --|         st   >nc
    --|
    --| ; K1 Heat: what melts is brighter than lo = .84 - .48 K1 - .40 (K1 - .5 where that is more than 0)
    --|         ld   e
    --|         mulq c048
    --|         st   t
    --|         ld   e
    --|         sub  c16384
    --|         jp   he1
    --|         ld   zero
    --| he1:    mulq c040
    --|         add  t
    --|         st   t
    --|         ld   c084
    --|         sub  t
    --|         st   >lo
    --|
    --| ; K2 Flow: the belt's way in this field, dp (1024 = a unit): 20 + 150 K2 + 530 K2^3 units a second
    --|         ld   e+1
    --|         mulq e+1
    --|         mulq e+1
    --|         mulq c9045
    --|         st   t
    --|         ld   e+1
    --|         mulq c2560
    --|         add  t
    --|         add  c341
    --|         st   dp
    --|         ld   <ft
    --|         sub  c2
    --|         jn   fl1
    --|         ld   dp
    --|         add  dp
    --|         st   dp
    --| ; phi = how far the belt's rows stand below their places (0 .. 24 units); a whole row: the first row's number changes, and the row that
    --| ; came round is cleared. mo = the same way for the melt's mottle (128 = a unit)
    --| fl1:    ld   <up
    --|         jn   flu
    --|         ld   dp
    --|         shr  3
    --|         add  mo
    --|         st   mo
    --|         ld   phi
    --|         add  dp
    --|         st   phi
    --|         sub  c24576
    --|         jn   fl9
    --|         st   phi
    --|         ld   base
    --|         sub  one
    --|         jp   fl2
    --|         ld   c47
    --| fl2:    st   base
    --|         st   >clr
    --|         jmp  fl9
    --| flu:    ld   dp
    --|         shr  3
    --|         st   t
    --|         ld   mo
    --|         sub  t
    --|         st   mo
    --|         ld   phi
    --|         sub  dp
    --|         st   phi
    --|         jp   fl9
    --|         add  c24576
    --|         st   phi
    --|         ld   base
    --|         st   >clr
    --|         add  one
    --|         st   base
    --|         sub  c48
    --|         jn   fl9
    --|         st   base
    --| fl9:    ld   mo
    --|         st   >mo
    --|         ld   base
    --|         st   >base
    --|         ld   phi
    --|         st   >phi
    --|
    --| ; P12 Length: what a unit of way cools white-hot melt, for the shortest columns (rs) and the longest (rl): 1572864 x 1.35 / length, with
    --| ; q = 1 - P12; shortest 70 .. 160 .. 500 units, longest 120 .. 496 .. 3500 (at 0, 60, 100 %). (Colder melt cools slower, so a drip from a
    --| ; white-hot source is about 1.4 of that long, one from a dim source about .5.)
    --|         ld   c7fff
    --|         sub  e+7
    --|         st   t
    --|         mulq t
    --|         st   u
    --|         ld   t
    --|         mulq crs1
    --|         st   rs
    --|         ld   u
    --|         mulq crs2
    --|         add  rs
    --|         add  crs0
    --|         st   rs
    --|         ld   t
    --|         mulq crl1
    --|         st   rl
    --|         ld   u
    --|         mulq crl2
    --|         add  rl
    --|         add  crl0
    --|         st   rl
    --|         ld   rs
    --|         sub  rl
    --|         st   rs
    --| ; the 16 classes between them: this field's cooling, 16 a step of heat = dp x rate / 32768 / 16
    --|         ld   c15
    --| cl:     st   xv
    --|         st   >x
    --|         ld   rs
    --|         mulq g16[x]
    --|         add  rl
    --|         st   t
    --|         ld   dp
    --|         mulq t
    --|         shr  4
    --|         st   >dc
    --|         ld   xv
    --|         sub  one
    --|         jp   cl
    --|
    --| ; K3 Cooling: a = 1 - 2 K3 (as sign and size); K5 Width: .25 + .7 K5 + 1.6 K5^2 (8192 = 1); K4 Fire: 8 steps
    --|         ld   c16384
    --|         sub  e+2
    --|         st   >ca
    --|         ld   e+4
    --|         mulq e+4
    --|         mulq c13107
    --|         st   t
    --|         ld   e+4
    --|         mulq c5734
    --|         add  t
    --|         add  c2112
    --|         st   >wk
    --|         ld   h+3
    --|         shr  12
    --|         st   >pal
    --|
    --| ; the own scene's four lights (s = 11 .. 8): all ride on two clocks, of which every light takes one across and one down, forwards
    --| ; or backwards
    --|         ld   ph
    --|         add  <ra
    --|         st   ph
    --|         st   an
    --|         ld   ph+1
    --|         add  <rb
    --|         st   ph+1
    --|         st   an+1
    --|         ld   c11
    --|         st   s
    --| nl:     ld   an+1
    --|         add  k1
    --|         st   t
    --|         ld   k0
    --|         sub  an
    --|         st   an+1
    --|         ld   t
    --|         st   an
    --| ; sines of an, an + 1 (65536 = a turn): p = 4 x (1 - |x|), then p (.774 + .225 |p|)
    --|         ld   one
    --| si1:    st   xv
    --|         st   >x
    --|         ld   an[b]
    --|         jn   si2
    --|         ld   c7fff
    --|         sub  an[b]
    --|         jmp  si3
    --| si2:    sub  cmin
    --| si3:    mulq an[b]
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         jp   si4
    --|         ld   mone
    --|         sub  t
    --| si4:    mulq c225
    --|         add  c774
    --|         mulq t
    --|         st   sn[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   si1
    --| ; a light, 1024 a cell of 32 units: across 29.5 (SD: 22) + 19.8 sine, down 15.49 + 8.78 sine
    --|         ld   <cls
    --|         st   >x
    --|         ld   cax
    --|         mulq sn
    --|         add  cxo[c]
    --|         st   >lx
    --|         ld   cay
    --|         mulq sn+1
    --|         add  cyo
    --|         st   >ly
    --|         ld   s
    --|         sub  one
    --|         st   s
    --|         sub  c8
    --|         jp   nl
    --| halt:   jmp  halt
    --| .data
    --| one:    1
    --| mone:   -1
    --| cmin:   -32768
    --| c2:     2
    --| c7:     7
    --| c8:     8
    --| c11:    11
    --| c15:    15
    --| c47:    47
    --| c48:    48
    --| c128:   128
    --| c256:   256
    --| c341:   341
    --| c2112:  2112
    --| c2560:  2560
    --| c5734:  5734
    --| c9045:  9045
    --| c13107: 13107
    --| crs0:   4247
    --| crs1:   20216
    --| crs2:   5870
    --| crl0:   606
    --| crl1:   3914
    --| crl2:   13175
    --| c16384: 16384
    --| c24576: 24576
    --| c048:   15729
    --| c040:   13107
    --| c084:   27525
    --| c225:   7373
    --| c774:   25362
    --| cax:    20275
    --| cay:    8986
    --| cyo:    15859
    --| zero:   0
    --| c7fff:  32767
    --| fc:     2400
    --| xv:     0
    --| t:      0
    --| u:      0
    --| s:      0
    --| dp:     0
    --| rs:     0
    --| rl:     0
    --| phi:    0
    --| base:   0
    --| mo:     0
    --| .align 8
    --| h:      16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
    --| e:      16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
    --| .align 16
    -- [[g16
    --| g16:    32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
    -- ]]g16
    --| cxo:    30208
    --| k0:     25000
    --| cxs:    22528
    --| k1:     30500
    --| an:     0, 0
    --| sn:     0, 0
    --| ph:     27119, 9362
    --
    signal r_pm : t_pm := (
        -- <<<
        x"00F8",  -- 000 start  ld   fc                  ; time in sixtieths of a second
        x"120B",  -- 001        add  <ft
        x"80F8",  -- 002        st   fc
        x"8302",  -- 003        st   >fc
        x"00D8",  -- 004        ld   c7
        x"80F9",  -- 005 hold   st   xv
        x"8310",  -- 006        st   >x
        x"0E00",  -- 007        ld   <k[x]
        x"3D08",  -- 008        sub  h[x]
        x"30DE",  -- 009        sub  c128
        x"E00D",  -- 010        jp   ho1
        x"10DF",  -- 011        add  c256
        x"E00F",  -- 012        jp   ho2
        x"0E00",  -- 013 ho1    ld   <k[x]
        x"8D08",  -- 014        st   h[x]
        x"0D08",  -- 015 ho2    ld   h[x]
        x"3D10",  -- 016        sub  e[x]
        x"5006",  -- 017        shr  3
        x"1D10",  -- 018        add  e[x]
        x"8D10",  -- 019        st   e[x]
        x"00F9",  -- 020        ld   xv
        x"30D4",  -- 021        sub  one
        x"E005",  -- 022        jp   hold
        x"00F7",  -- 023        ld   c7fff
        x"310D",  -- 024        sub  h+5
        x"10DF",  -- 025        add  c256
        x"8304",  -- 026        st   >nc
        x"0110",  -- 027        ld   e
        x"60EE",  -- 028        mulq c048
        x"80FA",  -- 029        st   t
        x"0110",  -- 030        ld   e
        x"30EC",  -- 031        sub  c16384
        x"E022",  -- 032        jp   he1
        x"00F6",  -- 033        ld   zero
        x"60EF",  -- 034 he1    mulq c040
        x"10FA",  -- 035        add  t
        x"80FA",  -- 036        st   t
        x"00F0",  -- 037        ld   c084
        x"30FA",  -- 038        sub  t
        x"8308",  -- 039        st   >lo
        x"0111",  -- 040        ld   e+1
        x"6111",  -- 041        mulq e+1
        x"6111",  -- 042        mulq e+1
        x"60E4",  -- 043        mulq c9045
        x"80FA",  -- 044        st   t
        x"0111",  -- 045        ld   e+1
        x"60E2",  -- 046        mulq c2560
        x"10FA",  -- 047        add  t
        x"10E0",  -- 048        add  c341
        x"80FD",  -- 049        st   dp
        x"020B",  -- 050        ld   <ft
        x"30D7",  -- 051        sub  c2
        x"D038",  -- 052        jn   fl1
        x"00FD",  -- 053        ld   dp
        x"10FD",  -- 054        add  dp
        x"80FD",  -- 055        st   dp
        x"0209",  -- 056 fl1    ld   <up
        x"D04B",  -- 057        jn   flu
        x"00FD",  -- 058        ld   dp
        x"5006",  -- 059        shr  3
        x"1102",  -- 060        add  mo
        x"8102",  -- 061        st   mo
        x"0100",  -- 062        ld   phi
        x"10FD",  -- 063        add  dp
        x"8100",  -- 064        st   phi
        x"30ED",  -- 065        sub  c24576
        x"D05E",  -- 066        jn   fl9
        x"8100",  -- 067        st   phi
        x"0101",  -- 068        ld   base
        x"30D4",  -- 069        sub  one
        x"E048",  -- 070        jp   fl2
        x"00DC",  -- 071        ld   c47
        x"8101",  -- 072 fl2    st   base
        x"8284",  -- 073        st   >clr
        x"C05E",  -- 074        jmp  fl9
        x"00FD",  -- 075 flu    ld   dp
        x"5006",  -- 076        shr  3
        x"80FA",  -- 077        st   t
        x"0102",  -- 078        ld   mo
        x"30FA",  -- 079        sub  t
        x"8102",  -- 080        st   mo
        x"0100",  -- 081        ld   phi
        x"30FD",  -- 082        sub  dp
        x"8100",  -- 083        st   phi
        x"E05E",  -- 084        jp   fl9
        x"10ED",  -- 085        add  c24576
        x"8100",  -- 086        st   phi
        x"0101",  -- 087        ld   base
        x"8284",  -- 088        st   >clr
        x"10D4",  -- 089        add  one
        x"8101",  -- 090        st   base
        x"30DD",  -- 091        sub  c48
        x"D05E",  -- 092        jn   fl9
        x"8101",  -- 093        st   base
        x"0102",  -- 094 fl9    ld   mo
        x"8241",  -- 095        st   >mo
        x"0101",  -- 096        ld   base
        x"8288",  -- 097        st   >base
        x"0100",  -- 098        ld   phi
        x"8290",  -- 099        st   >phi
        x"00F7",  -- 100        ld   c7fff
        x"3117",  -- 101        sub  e+7
        x"80FA",  -- 102        st   t
        x"60FA",  -- 103        mulq t
        x"80FB",  -- 104        st   u
        x"00FA",  -- 105        ld   t
        x"60E7",  -- 106        mulq crs1
        x"80FE",  -- 107        st   rs
        x"00FB",  -- 108        ld   u
        x"60E8",  -- 109        mulq crs2
        x"10FE",  -- 110        add  rs
        x"10E6",  -- 111        add  crs0
        x"80FE",  -- 112        st   rs
        x"00FA",  -- 113        ld   t
        x"60EA",  -- 114        mulq crl1
        x"80FF",  -- 115        st   rl
        x"00FB",  -- 116        ld   u
        x"60EB",  -- 117        mulq crl2
        x"10FF",  -- 118        add  rl
        x"10E9",  -- 119        add  crl0
        x"80FF",  -- 120        st   rl
        x"00FE",  -- 121        ld   rs
        x"30FF",  -- 122        sub  rl
        x"80FE",  -- 123        st   rs
        x"00DB",  -- 124        ld   c15
        x"80F9",  -- 125 cl     st   xv
        x"8310",  -- 126        st   >x
        x"00FE",  -- 127        ld   rs
        x"6D20",  -- 128        mulq g16[x]
        x"10FF",  -- 129        add  rl
        x"80FA",  -- 130        st   t
        x"00FD",  -- 131        ld   dp
        x"60FA",  -- 132        mulq t
        x"5008",  -- 133        shr  4
        x"8282",  -- 134        st   >dc
        x"00F9",  -- 135        ld   xv
        x"30D4",  -- 136        sub  one
        x"E07D",  -- 137        jp   cl
        x"00EC",  -- 138        ld   c16384
        x"3112",  -- 139        sub  e+2
        x"8248",  -- 140        st   >ca
        x"0114",  -- 141        ld   e+4
        x"6114",  -- 142        mulq e+4
        x"60E5",  -- 143        mulq c13107
        x"80FA",  -- 144        st   t
        x"0114",  -- 145        ld   e+4
        x"60E3",  -- 146        mulq c5734
        x"10FA",  -- 147        add  t
        x"10E1",  -- 148        add  c2112
        x"8244",  -- 149        st   >wk
        x"010B",  -- 150        ld   h+3
        x"5018",  -- 151        shr  12
        x"8242",  -- 152        st   >pal
        x"0138",  -- 153        ld   ph
        x"120C",  -- 154        add  <ra
        x"8138",  -- 155        st   ph
        x"8134",  -- 156        st   an
        x"0139",  -- 157        ld   ph+1
        x"120D",  -- 158        add  <rb
        x"8139",  -- 159        st   ph+1
        x"8135",  -- 160        st   an+1
        x"00DA",  -- 161        ld   c11
        x"80FC",  -- 162        st   s
        x"0135",  -- 163 nl     ld   an+1
        x"1133",  -- 164        add  k1
        x"80FA",  -- 165        st   t
        x"0131",  -- 166        ld   k0
        x"3134",  -- 167        sub  an
        x"8135",  -- 168        st   an+1
        x"00FA",  -- 169        ld   t
        x"8134",  -- 170        st   an
        x"00D4",  -- 171        ld   one
        x"80F9",  -- 172 si1    st   xv
        x"8310",  -- 173        st   >x
        x"0534",  -- 174        ld   an[b]
        x"D0B3",  -- 175        jn   si2
        x"00F7",  -- 176        ld   c7fff
        x"3534",  -- 177        sub  an[b]
        x"C0B4",  -- 178        jmp  si3
        x"30D6",  -- 179 si2    sub  cmin
        x"6534",  -- 180 si3    mulq an[b]
        x"80FA",  -- 181        st   t
        x"10FA",  -- 182        add  t
        x"80FA",  -- 183        st   t
        x"10FA",  -- 184        add  t
        x"80FA",  -- 185        st   t
        x"E0BD",  -- 186        jp   si4
        x"00D5",  -- 187        ld   mone
        x"30FA",  -- 188        sub  t
        x"60F1",  -- 189 si4    mulq c225
        x"10F2",  -- 190        add  c774
        x"60FA",  -- 191        mulq t
        x"8536",  -- 192        st   sn[b]
        x"00F9",  -- 193        ld   xv
        x"30D4",  -- 194        sub  one
        x"E0AC",  -- 195        jp   si1
        x"020A",  -- 196        ld   <cls
        x"8310",  -- 197        st   >x
        x"00F3",  -- 198        ld   cax
        x"6136",  -- 199        mulq sn
        x"1930",  -- 200        add  cxo[c]
        x"8281",  -- 201        st   >lx
        x"00F4",  -- 202        ld   cay
        x"6137",  -- 203        mulq sn+1
        x"10F5",  -- 204        add  cyo
        x"8250",  -- 205        st   >ly
        x"00FC",  -- 206        ld   s
        x"30D4",  -- 207        sub  one
        x"80FC",  -- 208        st   s
        x"30D9",  -- 209        sub  c8
        x"E0A3",  -- 210        jp   nl
        x"C0D3",  -- 211 halt   jmp  halt
        x"0001",  -- 212 one    1
        x"FFFF",  -- 213 mone   -1
        x"8000",  -- 214 cmin   -32768
        x"0002",  -- 215 c2     2
        x"0007",  -- 216 c7     7
        x"0008",  -- 217 c8     8
        x"000B",  -- 218 c11    11
        x"000F",  -- 219 c15    15
        x"002F",  -- 220 c47    47
        x"0030",  -- 221 c48    48
        x"0080",  -- 222 c128   128
        x"0100",  -- 223 c256   256
        x"0155",  -- 224 c341   341
        x"0840",  -- 225 c2112  2112
        x"0A00",  -- 226 c2560  2560
        x"1666",  -- 227 c5734  5734
        x"2355",  -- 228 c9045  9045
        x"3333",  -- 229 c13107 13107
        x"1097",  -- 230 crs0   4247
        x"4EF8",  -- 231 crs1   20216
        x"16EE",  -- 232 crs2   5870
        x"025E",  -- 233 crl0   606
        x"0F4A",  -- 234 crl1   3914
        x"3377",  -- 235 crl2   13175
        x"4000",  -- 236 c16384 16384
        x"6000",  -- 237 c24576 24576
        x"3D71",  -- 238 c048   15729
        x"3333",  -- 239 c040   13107
        x"6B85",  -- 240 c084   27525
        x"1CCD",  -- 241 c225   7373
        x"6312",  -- 242 c774   25362
        x"4F33",  -- 243 cax    20275
        x"231A",  -- 244 cay    8986
        x"3DF3",  -- 245 cyo    15859
        x"0000",  -- 246 zero   0
        x"7FFF",  -- 247 c7fff  32767
        x"0960",  -- 248 fc     2400
        x"0000",  -- 249 xv     0
        x"0000",  -- 250 t      0
        x"0000",  -- 251 u      0
        x"0000",  -- 252 s      0
        x"0000",  -- 253 dp     0
        x"0000",  -- 254 rs     0
        x"0000",  -- 255 rl     0
        x"0000",  -- 256 phi    0
        x"0000",  -- 257 base   0
        x"0000",  -- 258 mo     0
        x"0000",  -- 259
        x"0000",  -- 260
        x"0000",  -- 261
        x"0000",  -- 262
        x"0000",  -- 263
        x"4000",  -- 264 h      16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"4000",  -- 265        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"4000",  -- 266        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"0800",  -- 267        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"4000",  -- 268        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"7FE0",  -- 269        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"0000",  -- 270        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"4CC0",  -- 271        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"4000",  -- 272 e      16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"4000",  -- 273        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"4000",  -- 274        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"0800",  -- 275        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"4000",  -- 276        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"7FE0",  -- 277        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"0000",  -- 278        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"4CC0",  -- 279        16384, 16384, 16384, 2048, 16384, 32736, 0, 19648
        x"0000",  -- 280
        x"0000",  -- 281
        x"0000",  -- 282
        x"0000",  -- 283
        x"0000",  -- 284
        x"0000",  -- 285
        x"0000",  -- 286
        x"0000",  -- 287
        x"7FFF",  -- 288 g16    32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"68CB",  -- 289        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"56AA",  -- 290        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"481C",  -- 291        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"3C2B",  -- 292        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"3232",  -- 293        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"29BD",  -- 294        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"227A",  -- 295        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"1C2D",  -- 296        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"16A7",  -- 297        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"11C7",  -- 298        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"0D70",  -- 299        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"098D",  -- 300        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"060D",  -- 301        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"02E2",  -- 302        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"0000",  -- 303        32767, 26827, 22186, 18460, 15403, 12850, 10685, 8826, 7213, 5799, 4551, 3440, 2445, 1549, 738, 0
        x"7600",  -- 304 cxo    30208
        x"61A8",  -- 305 k0     25000
        x"5800",  -- 306 cxs    22528
        x"7724",  -- 307 k1     30500
        x"0000",  -- 308 an     0, 0
        x"0000",  -- 309        0, 0
        x"0000",  -- 310 sn     0, 0
        x"0000",  -- 311        0, 0
        x"69EF",  -- 312 ph     27119, 9362
        x"2492",  -- 313        27119, 9362
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_mq   : std_logic_vector(7 downto 0) := (others => '0');
    signal s_lvq, s_lcq, s_zq, s_ccq, s_daq, s_dbq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_m  : signal is true;
    attribute no_rw_check of r_z  : signal is true;
    attribute no_rw_check of r_da : signal is true;
    attribute no_rw_check of r_db : signal is true;
    attribute no_rw_check of r_cc : signal is true;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_lc : signal is true;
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
    signal s_wmin : unsigned(2 downto 0) := "010";                   -- half a pixel in quarter units
    signal s_lc0  : unsigned(6 downto 0) := (others => '0');         -- the first column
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

    -- the rings' way out, camera strength
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P - 7) := (others => '1');
    signal s_par  : std_logic := '0';                                -- odd pixel, as it goes into the ring
    signal l0_y, l1_y, l2_y, l_y, l_ya, l_yb : unsigned(9 downto 0) := (others => '0');
    signal l1_d   : signed(10 downto 0) := (others => '0');
    signal l2_pa  : signed(13 downto 0) := (others => '0');
    signal l2_pb  : signed(14 downto 0) := (others => '0');
    signal s_ow   : unsigned(9 downto 0) := to_unsigned(64, 10);     -- the program's own scene at C_P - 3

    -- the line's height
    signal k_le   : std_logic := '0';
    signal k_d    : unsigned(13 downto 0) := (others => '0');        -- the line's place down the picture, 8 a unit

    -- levels
    signal s_l    : unsigned(9 downto 0) := (others => '0');
    signal v_m    : unsigned(13 downto 0) := (others => '0');
    signal v_lv, v_mx : unsigned(9 downto 0) := (others => '0');
    signal v_w    : unsigned(4 downto 0) := (others => '0');
    signal s_gn   : unsigned(7 downto 0) := to_unsigned(75, 8);      -- the gain, 64 = 1
    signal s_lo   : unsigned(7 downto 0) := to_unsigned(153, 8);     -- Heat: what melts is brighter than this
    signal g2_a, g2_b : signed(14 downto 0) := (others => '0');
    signal x_l    : unsigned(7 downto 0) := (others => '0');
    signal x_h    : unsigned(7 downto 0);

    -- the pixel's place
    signal x_q    : unsigned(6 downto 0) := (others => '0');         -- in its column, quarter units: 0 .. 95
    signal x_c, x_ec : unsigned(6 downto 0) := (others => '0');      -- its column
    signal x_n    : unsigned(1 downto 0) := "00";
    signal x_s    : unsigned(11 downto 0) := (others => '0');
    signal x_e    : std_logic := '0';
    signal s_lcol : unsigned(6 downto 0) := to_unsigned(79, 7);

    -- the belt
    signal s_base : unsigned(5 downto 0) := (others => '0');         -- the belt's row that stands first (above the picture)
    signal b_fa   : unsigned(8 downto 0) := (others => '0');         -- the line's way below the row above it, 8 a unit (192 = a row)
    signal b_i    : unsigned(5 downto 0) := (others => '0');
    signal b_kn, b_go : std_logic := '0';
    signal b_cnt  : unsigned(5 downto 0) := (others => '0');
    signal b_j0, b_j1 : unsigned(5 downto 0) := (others => '0');
    signal b_a0, b_a1 : unsigned(11 downto 0) := (others => '0');
    signal b_f8   : unsigned(7 downto 0) := (others => '0');
    signal cl_on  : std_logic := '0';
    signal cl_n   : unsigned(6 downto 0) := (others => '0');
    signal cl_a   : unsigned(11 downto 0) := (others => '0');

    -- the column unit
    signal u_t    : std_logic_vector(16 downto 0) := (others => '0');
    signal u_fst  : std_logic := '1';
    signal u_l1   : std_logic := '1';
    signal u_s1, u_s2, u0_a, u0_b, u0_d : unsigned(11 downto 0) := (others => '0');
    signal u_c, u_cb : unsigned(6 downto 0) := (others => '0');
    signal u1_s, u2_s, u3_s, u4_s : unsigned(14 downto 0) := (others => '0');
    signal u2_z, u3_z, u4_z, u5_z : unsigned(15 downto 0) := (others => '0');
    signal u_cc   : std_logic_vector(15 downto 0) := (others => '0');
    signal u_jb   : std_logic_vector(3 downto 0) := (others => '0');
    signal u3_d   : signed(16 downto 0) := (others => '0');
    signal u4_p   : signed(20 downto 0) := (others => '0');
    signal u3_m0, u4_m1 : unsigned(7 downto 0) := (others => '0');
    signal u4_dc  : unsigned(11 downto 0) := (others => '0');
    signal u5_da  : signed(15 downto 0) := (others => '0');
    signal u5_db  : signed(14 downto 0) := (others => '0');
    signal u6_dec : unsigned(7 downto 0) := (others => '0');
    signal u5_dm  : signed(8 downto 0) := (others => '0');
    signal u6_e   : signed(10 downto 0) := (others => '0');
    signal u6_lp  : signed(12 downto 0) := (others => '0');
    signal u_zm   : unsigned(5 downto 0) := (others => '0');
    signal u6_ph  : unsigned(7 downto 0) := (others => '0');
    signal u7_us, u7_mi, u7_mc, u8_vm : unsigned(7 downto 0) := (others => '0');
    signal u7_bw, u8_bw : unsigned(4 downto 0) := (others => '0');
    signal u9_xt, u9_xw : signed(9 downto 0) := (others => '0');
    signal u10_v, u10_vw : unsigned(5 downto 0) := (others => '0');
    signal u10_l, u11_l, u12_l : unsigned(7 downto 0) := (others => '0');
    signal u10_dd, u11_dd, u12_dd : std_logic := '0';
    signal u11_g  : unsigned(6 downto 0) := (others => '0');
    signal u11_sh : unsigned(5 downto 0) := (others => '0');
    signal u12_cp : signed(11 downto 0) := (others => '0');
    signal u12_w1 : signed(10 downto 0) := (others => '0');
    signal u13_t  : unsigned(7 downto 0) := (others => '0');
    signal u13_wa : signed(13 downto 0) := (others => '0');
    signal u13_wb : signed(13 downto 0) := (others => '0');
    signal u14_wv : unsigned(5 downto 0) := (others => '0');
    signal s_dth  : unsigned(7 downto 0);
    signal s_mra, s_mwa : unsigned(11 downto 0) := (others => '0');
    signal s_mwd  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_mwe  : std_logic := '0';
    signal s_cca  : unsigned(7 downto 0);
    signal k_iir  : unsigned(3 downto 0) := "0010";
    signal s_cas  : std_logic := '0';                                -- Cooling: the bend's sign and size
    signal s_cam  : unsigned(3 downto 0) := (others => '0');
    signal s_wk   : unsigned(5 downto 0) := to_unsigned(16, 6);      -- Width, 16 = 1
    signal s_pal  : unsigned(2 downto 0) := "000";
    signal s_mo   : unsigned(7 downto 0) := (others => '0');

    -- the pixel
    signal d_ra   : unsigned(6 downto 0);
    signal d_nxa, d_nxb, d_cua, d_cub, d_pra, d_prb : std_logic_vector(15 downto 0) := (others => '0');
    signal d_fst  : std_logic := '1';
    signal y1_q, y2_q, y1_c, y2_c : unsigned(6 downto 0) := (others => '0');
    signal y1_h, y1_l, y2_l, y2_hr, y2_hs : unsigned(7 downto 0) := (others => '0');
    signal y1_lst, y2_lst : std_logic := '0';
    signal y3_tw  : unsigned(5 downto 0) := (others => '0');
    signal y3_dt  : signed(8 downto 0) := (others => '0');
    signal y3_ds  : signed(6 downto 0) := (others => '0');
    signal y3_dq  : unsigned(6 downto 0) := (others => '0');
    signal y3_t, y4_t, y5_t : unsigned(7 downto 0) := (others => '0');
    signal y3_wv, y3_zm, y4_zm, y3_inv : unsigned(5 downto 0) := (others => '0');
    signal y3_hs, y4_hs, y5_hs : unsigned(7 downto 0) := (others => '0');
    signal y3_l, y4_l, y5_l, y6_l, y7_l, y8_l : unsigned(7 downto 0) := (others => '0');
    signal y_hb, y3_g, y4_g : unsigned(15 downto 0) := (others => '0');
    signal y5_g, y6_g, y7_g, y8_g : unsigned(5 downto 0) := (others => '0');
    signal y3_ma  : unsigned(9 downto 0) := (others => '0');
    signal y4_pa, y4_pb : signed(11 downto 0) := (others => '0');
    signal y4_sa, y4_sb : signed(9 downto 0) := (others => '0');
    signal y4_ra, y4_rb : signed(10 downto 0) := (others => '0');
    signal y4_e   : signed(8 downto 0) := (others => '0');
    signal y5_tl, y5_s8 : unsigned(7 downto 0) := (others => '0');
    signal y5_r   : unsigned(5 downto 0) := (others => '0');
    signal y5_cov, y6_cov : unsigned(2 downto 0) := (others => '0');
    signal y5_mot : unsigned(3 downto 0) := (others => '0');
    signal y6_tg  : unsigned(4 downto 0) := (others => '0');
    signal y6_td, y6_m8, y6_tm : unsigned(7 downto 0) := (others => '0');
    signal y7_tdg, y7_tme, y7_mm, y7_m8 : unsigned(7 downto 0) := (others => '0');
    signal y8_idx, y8_al, y9_al, y10_al : unsigned(5 downto 0) := (others => '0');
    signal y8_ml  : std_logic := '0';
    signal y9_uc, y9_uf, y10_hf : unsigned(5 downto 0) := (others => '0');
    signal y9_ub  : unsigned(7 downto 0) := (others => '0');
    signal y10_py : unsigned(7 downto 0) := (others => '0');
    signal y10_pu, y10_pv : signed(7 downto 0) := (others => '0');
    signal y10_ua, y10_uq, y11_ya, y11_yb : signed(11 downto 0) := (others => '0');
    signal y11_ua, y11_ub, y11_va, y11_vb : signed(10 downto 0) := (others => '0');
    signal y11_un, y12_un, y12_y : unsigned(10 downto 0) := (others => '0');
    signal y12_u, y12_v, q12_u, q12_v : signed(9 downto 0) := (others => '0');
    signal h_c    : signed(8 downto 0) := (others => '0');
    signal h_px   : std_logic_vector(1 downto 0) := "00";
    signal q11_a, q11_b : signed(11 downto 0) := (others => '0');
    signal s_plq  : std_logic_vector(23 downto 0) := (others => '0');
    signal s_moq  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_kc   : unsigned(3 downto 0);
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
    signal w_x, w_lo, w_nc, w_fc, w_phi, w_base, w_clr, w_dc, w_lx, w_ly, w_ca, w_wk, w_pal, w_mo : std_logic;
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - camera strength
    signal s_fc   : unsigned(12 downto 0) := to_unsigned(2400, 13);  -- time, 1/60 s

    -- the program's own scene
    type t_u10 is array (0 to 3) of unsigned(9 downto 0);
    type t_u12 is array (0 to 3) of unsigned(11 downto 0);
    signal m_x, m_y : t_u10 := (others => (others => '0'));
    signal m_q    : t_u12 := (others => (others => '0'));
    signal m_on   : std_logic;
    signal m_ph   : unsigned(1 downto 0) := "00";
    signal m_b    : unsigned(2 downto 0) := "000";
    signal m_f    : std_logic_vector(10 downto 1) := (others => '0');
    signal m_a, m_d : std_logic_vector(5 downto 1) := (others => '0');
    signal m_px   : unsigned(9 downto 0) := (others => '0');
    signal m1_d   : signed(10 downto 0) := (others => '0');
    signal m2_m   : unsigned(5 downto 0) := (others => '0');
    signal m2_o, m3_o, m4_o : std_logic := '0';
    signal m3_h, m4_s, m4_r, m5_t, m_w : unsigned(11 downto 0) := (others => '0');
    signal m3_p   : signed(6 downto 0) := (others => '0');
    signal m_s    : unsigned(13 downto 0) := (others => '0');
    signal m_v, m_vq : unsigned(9 downto 0) := (others => '0');
    signal m_dv   : signed(10 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_ud, s_vd : t_cd := (others => (others => '0'));
    signal s_yd   : t_yd := (others => (others => '0'));
    signal s_uw, s_vw : signed(9 downto 0) := (others => '0');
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
            k_iir <= k_dl(5 downto 2);
            s_lcol <= to_unsigned(79, 7);
            s_lc0  <= to_unsigned(0, 7);
            if s_vc(1) = '1' then
                s_lcol <= to_unsigned(69, 7);
                s_lc0  <= to_unsigned(10, 7);
            end if;
            s_wmin <= s_vstep;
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
    -- The rings. r_lv: written with light and avid at t5, syncs at t2; read so that light and avid are at C_P - 4 in s_lvq. r_lc: colour at t3, Cb of the
    -- even pixels and Cr of the odd ones, bit 0 = odd; at C_S + 9 in s_lcq.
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
            s_lvq <= r_lv(to_integer(s_wp - (C_P - 10)));
            r_lc(to_integer(s_wp)) <= "000000" & v_c & v_x;
            s_lcq <= r_lc(to_integer(s_wp - (C_P + 10)));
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
    p_av(C_P - 4) <= s_lvq(2);

    ---------------------------------------------------------------------------
    -- Camera strength: light + (own - light) (64 - K6) / 64. The program's own picture s_ow goes in beside the pixel at C_P - 3; it has no colour. (The
    -- colours' share of K6 is in the factors they are multiplied by later.)
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_y : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            l0_y  <= unsigned(s_lvq(12 downto 3));                        -- C_P - 3
            l1_y  <= l0_y;                                                -- C_P - 2
            l1_d  <= f_s(s_ow) - f_s(l0_y);
            l2_y  <= l1_y;                                                -- C_P - 1
            l2_pa <= f_mul(l1_d, s_nc(2 downto 0));
            l2_pb <= f_mul(l1_d, s_nc(6 downto 3));
            v_y   := resize(l2_pa, 18) + shift_left(resize(l2_pb, 18), 3);
            l_y   <= unsigned(signed(l2_y) + v_y(15 downto 6));           -- C_P
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The line's height (for Osc and the own scene): k_d = its place down the picture, 8 a unit, 32 units on
    ---------------------------------------------------------------------------
    p_row : process(clk)
    begin
        if rising_edge(clk) then
            k_le <= p_av(C_P + 9) and not p_av(C_P + 8);
            if s_fld = '1' then
                k_d <= resize(k_dl, 14) + 32;
            elsif k_le = '1' then
                k_d <= k_d + k_dl;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Levels: a gain (64 = 1) that makes the scene's white 255. v_m = a running mean of 16 levelled pixels. Above white the gain goes down at
    -- once, an eighth at a time with 32 pixels between; while a whole field's brightest stretch stays under white it goes up a little, once a field.
    ---------------------------------------------------------------------------
    p_lev : process(clk)
        variable v_p : signed(18 downto 0);
    begin
        if rising_edge(clk) then
            l_ya <= l_y;                                                  -- C_P + 1, + 2
            l_yb <= l_ya;
            -- C_S - 2: black = 0
            s_l <= (l_yb(9 downto 6) - 1) & l_yb(5 downto 0);
            if l_yb(9 downto 6) = 0 then
                s_l <= (others => '0');
            end if;
            -- C_S - 1, C_S: times the gain
            g2_a <= f_mul(f_s(s_l), s_gn(3 downto 0));
            g2_b <= f_mul(f_s(s_l), s_gn(7 downto 4));
            v_p  := resize(g2_a, 19) + shift_left(resize(g2_b, 19), 4);
            if v_p(17 downto 16) /= "00" then
                x_l <= (others => '1');
            else
                x_l <= unsigned(v_p(15 downto 8));
            end if;
            v_lv <= unsigned(v_p(17 downto 8));
            -- C_S + 1
            if p_av(C_S) = '0' then
                v_m <= (others => '0');
            else
                v_m <= v_m - resize(v_m(13 downto 4), 14) + resize(v_lv, 14);
            end if;
            if v_w /= 0 then
                v_w <= v_w - 1;
            end if;
            if s_fld = '1' then
                if v_mx < 232 and s_gn < 192 then
                    s_gn <= s_gn + 1 + s_gn(7 downto 6);
                end if;
                v_mx <= (others => '0');
            else
                if v_m(13 downto 4) >= 272 and v_w = 0 and s_gn > 72 then
                    s_gn <= s_gn - s_gn(7 downto 3);
                    v_w  <= (others => '1');
                end if;
                if v_m(13 downto 4) > v_mx then
                    v_mx <= v_m(13 downto 4);
                end if;
            end if;
        end if;
    end process;

    x_h <= x_l xor (7 downto 0 => s_sw(0));                               -- S7: the dark is hot

    ---------------------------------------------------------------------------
    -- The pixel's place (C_S) and its column's sum of light (C_S + 1): 16 weights a column at every size (1080: two pixels of three;
    -- 4 : 3: every third counts twice)
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_q : unsigned(7 downto 0);
        variable v_w : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            v_q := unsigned'('0' & x_q) + resize(unsigned'(s_vstep & '0'), 8);
            if p_av(C_S - 1) = '1' and p_av(C_S) = '0' then
                x_q <= (others => '0');
                x_c <= (others => '0');
                if s_sd = '1' then
                    x_c <= to_unsigned(10, 7);
                end if;
                x_n <= "00";
            elsif v_q = 96 then
                x_q <= (others => '0');
                x_c <= x_c + 1;
                x_n <= "00";
            else
                x_q <= v_q(6 downto 0);
                if x_n = 2 then
                    x_n <= "00";
                else
                    x_n <= x_n + 1;
                end if;
            end if;

            v_w := '0' & x_h;
            if s_vc = "00" then
                if x_n = 2 then
                    v_w := (others => '0');
                end if;
            elsif s_vc(1) = '1' then
                if x_n = 0 then
                    v_w := x_h & '0';
                end if;
            end if;
            x_e <= '0';
            if p_av(C_S) = '1' then
                if x_q = 0 then
                    x_s <= resize(v_w, 12);
                else
                    x_s <= x_s + v_w;
                end if;
                if v_q = 96 then
                    x_e <= '1';
                end if;
            end if;
            x_ec <= x_c;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The belt. Row j of the memory stands at place i = j - s_base (of 48); place i is 24 (i - 1) + phi units down the picture. b_i = the place
    -- above the line, b_fa = the line's way below it; b_kn = this is the first line under a row: the row is renewed on it.
    -- The processor gives phi and the first row before a field; a row that came round is cleared at once (80 clocks).
    ---------------------------------------------------------------------------
    p_belt : process(clk)
        variable v_j : unsigned(6 downto 0);
        variable v_f : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if w_phi = '1' then
                b_fa <= to_unsigned(192, 9) - unsigned(c_a(14 downto 7));
                b_i  <= (others => '0');
                b_kn <= '0';
            elsif b_go = '1' then
                b_fa <= b_fa + k_dl;
                b_kn <= '0';
            elsif b_fa >= 192 then
                b_fa <= b_fa - 192;
                b_i  <= b_i + 1;
                b_kn <= '1';
            end if;

            v_j := unsigned'('0' & s_base) + unsigned'('0' & b_i);
            if v_j >= 48 then
                v_j := v_j - 48;
            end if;
            b_j0 <= v_j(5 downto 0);
            if b_j0 = 47 then
                b_j1 <= (others => '0');
            else
                b_j1 <= b_j0 + 1;
            end if;
            b_a0 <= unsigned'(b_j0 & "000000") + unsigned'("00" & b_j0 & "0000");
            b_a1 <= unsigned'(b_j1 & "000000") + unsigned'("00" & b_j1 & "0000");
            v_f  := resize(b_fa, 10) + resize(b_fa(8 downto 2), 10) + resize(b_fa(8 downto 4), 10) + resize(b_fa(8 downto 6), 10);
            b_f8 <= v_f(7 downto 0);

            if w_clr = '1' then
                cl_on <= '1';
                cl_n  <= to_unsigned(79, 7);
                cl_a  <= unsigned'(unsigned(c_a(5 downto 0)) & "000000") + unsigned'("00" & unsigned(c_a(5 downto 0)) & "0000");
            elsif cl_on = '1' then
                if cl_n = 0 then
                    cl_on <= '0';
                end if;
                cl_n <= cl_n - 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The column unit. A column's sum is complete (x_e) -> the column before it goes through 15 stages (u_t(k) = it is at stage k); the last one of
    -- a line follows 12 clocks later. Columns come 12 clocks apart or more, so a number that is loaded at one stage holds for the next 11.
    --    0      the three sums; the column's own numbers and its smoothed light are asked for
    --    1, 2   [1 6 1]; the belt's row above and the row below are asked for
    --    3 .. 5 one pole down the lines (r_z), a sixteenth a unit; a field's first line starts it.  This field's cooling for the row above:
    --           the class's number x (heat / 16 + 2) / 16: melt cools slower as it gets colder (under 32, where nothing shows, in full)
    --    6, 7   heat = the smooth step of (light - Heat's level) x 4, as 32 .. 224; the straight line between the two rows; the row above, cooled
    --    8      the larger of line and heat: what hangs here. On a row's line: the row above <- the larger of cooled and heat
    --    9, 10  + the lump (in full for the width, a quarter for the temperature; only where melt is): v on six bits, twice
    --    11 .. 13  Cooling's bend toward the cube root or the cube of v;  width = the column's x (.25 + .75 root v) x Width
    --    14     the two words for the pixels: T and width; smoothed light, 256 / width, the column's middle
    ---------------------------------------------------------------------------
    s_cca <= unsigned'("1000" & unsigned(u_cc(11 downto 8))) when u_t(2) = '1' else unsigned'('0' & u_c);
    s_dth <= s_fc(0) & s_fc(1) & s_fc(2) & s_fc(3) & s_fc(4) & s_fc(5) & s_fc(6) & s_fc(7);

    p_unit : process(clk)
        variable v_ph  : unsigned(7 downto 0);
        variable v_f   : unsigned(4 downto 0);
        variable v_dp  : unsigned(17 downto 0);
        variable v_ux, v_uw : unsigned(7 downto 0);
        variable v_21  : unsigned(12 downto 0);
        variable v_l   : unsigned(8 downto 0);
        variable v_c   : signed(10 downto 0);
        variable v_t   : signed(10 downto 0);
        variable v_w   : unsigned(14 downto 0);
        variable v_wv  : unsigned(5 downto 0);
        variable v_z   : signed(17 downto 0);
        variable v_al  : std_logic;
    begin
        if rising_edge(clk) then
            u_t <= u_t(15 downto 0) & '0';
            if p_av(C_S) = '0' then
                u_fst <= '1';
            end if;
            if b_cnt /= 0 then
                b_cnt <= b_cnt - 1;
            end if;
            b_go <= '0';
            if b_cnt = 2 then
                b_go <= '1';
            end if;
            if s_fld = '1' then                                           -- a field's first line (until its columns are through)
                u_l1 <= '1';
            elsif b_go = '1' then
                u_l1 <= '0';
            end if;
            if x_e = '1' then
                u_s1 <= x_s;
                u_s2 <= u_s1;
                if u_fst = '1' then
                    u_fst <= '0';
                    u_s2  <= x_s;
                else
                    u_t(0) <= '1';
                    u_c    <= x_ec - 1;
                    u0_a   <= u_s2;
                    u0_b   <= u_s1;
                    u0_d   <= x_s;
                end if;
                if x_ec = s_lcol then
                    b_cnt <= to_unsigned(40, 6);
                end if;
            elsif b_cnt = 28 then
                u_t(0) <= '1';
                u_c    <= s_lcol;
                u0_a   <= u_s2;
                u0_b   <= u_s1;
                u0_d   <= u_s1;
            end if;

            -- 1, 2
            u1_s <= resize(u0_a, 15) + resize(u0_d, 15) + resize(unsigned'(u0_b & "00"), 15) + resize(unsigned'(u0_b & '0'), 15);
            if u_t(0) = '1' then
                s_mra <= b_a0 + u_c;
            else
                s_mra <= b_a1 + u_c;
            end if;
            if u_t(1) = '1' then
                u_cc <= s_ccq;
            end if;
            u2_z <= unsigned(s_zq);
            u2_s <= u1_s;
            -- 3 .. 5
            u3_d <= f_s(unsigned'(u2_s & '0')) - f_s(u2_z);
            u3_z <= u2_z;
            u3_s <= u2_s;
            if u_t(2) = '1' then
                u3_m0 <= unsigned(s_mq);
            end if;
            u4_p <= f_mul(u3_d, k_iir);
            u4_z <= u3_z;
            u4_s <= u3_s;
            if u_t(3) = '1' then
                u4_m1 <= unsigned(s_mq);
                u4_dc <= unsigned(s_ccq(11 downto 0));
            end if;
            v_z := resize(f_s(u4_z), 18) + resize(u4_p(20 downto 5), 18);
            if u_l1 = '1' then
                u5_z <= u4_s & '0';
            else
                u5_z <= unsigned(v_z(15 downto 0));
            end if;
            u5_dm <= f_s(u4_m1) - f_s(u3_m0);
            if u3_m0(7 downto 5) = "000" then
                v_f := to_unsigned(16, 5);
            else
                v_f := resize(u3_m0(7 downto 4), 5) + 2;
            end if;
            u5_da <= f_mul(f_s(u4_dc), v_f(2 downto 0));
            u5_db <= f_mul(f_s(u4_dc), v_f(4 downto 3));
            -- 6
            u6_e  <= f_s(u5_z(15 downto 6)) - f_s(unsigned'(s_lo & "00"));
            u6_lp <= f_mul(u5_dm, b_f8(7 downto 4));
            if u_t(5) = '1' then
                u_zm <= u5_z(15 downto 10);
            end if;
            if u_cc(4) = '0' then
                v_ph := b_j0(2 downto 0) & b_f8(7 downto 3);
            else
                v_ph := b_j0(3 downto 0) & b_f8(7 downto 4);
            end if;
            u6_ph <= v_ph + unsigned'(unsigned(u_cc(2 downto 0)) & "00000");
            v_dp := resize(unsigned(u5_da(14 downto 0)), 18) + shift_left(resize(unsigned(u5_db(13 downto 0)), 18), 3) + resize(s_dth, 18);
            if v_dp(17 downto 16) /= "00" then
                u6_dec <= (others => '1');
            else
                u6_dec <= v_dp(15 downto 8);
            end if;
            -- 7
            if u6_e(10) = '1' or u6_e(9 downto 0) = 0 then
                u7_us <= (others => '0');
            elsif u6_e(9 downto 8) /= "00" then
                u7_us <= to_unsigned(224, 8);
            else
                u7_us <= f_sst(unsigned(u6_e(7 downto 2))) + 32;
            end if;
            v_c   := resize(f_s(u3_m0), 11) + resize(u6_lp(12 downto 4), 11);
            u7_mi <= unsigned(v_c(7 downto 0));
            if u3_m0 > u6_dec then
                u7_mc <= u3_m0 - u6_dec;
            else
                u7_mc <= (others => '0');
            end if;
            if u6_ph(7 downto 6) = "00" then
                u7_bw <= f_lump(u6_ph(5 downto 0));
            else
                u7_bw <= (others => '0');
            end if;
            -- 8: what hangs here; the row is renewed (or a row is cleared)
            if u7_mi > u7_us then
                u8_vm <= u7_mi;
            else
                u8_vm <= u7_us;
            end if;
            u8_bw <= u7_bw;
            if cl_on = '1' then
                s_mwe <= '1';
                s_mwa <= cl_a + cl_n;
                s_mwd <= (others => '0');
            else
                s_mwe <= u_t(7) and b_kn;
                s_mwa <= b_a0 + u_c;
                if u7_mc > u7_us then
                    s_mwd <= std_logic_vector(u7_mc);
                else
                    s_mwd <= std_logic_vector(u7_us);
                end if;
            end if;
            if u_t(7) = '1' then
                u_cb <= u_c;
                u_jb <= u_cc(15 downto 12);
            end if;
            -- 9, 10: the lump only adds, and only where melt is (in a quarter of the columns a little further: a loose drop under the tip)
            v_al := '0';
            if u8_vm(7 downto 5) /= "000" or (u8_vm(4) = '1' and u_cc(4 downto 3) = "11") then
                v_al := '1';
            end if;
            if u8_vm = 0 then
                u9_xt <= to_signed(-32, 10);
                u9_xw <= to_signed(-32, 10);
            elsif v_al = '1' then
                u9_xt <= resize(f_s(u8_vm), 10) + resize(f_s(u8_bw(4 downto 2)), 10) - 32;
                u9_xw <= resize(f_s(u8_vm), 10) + resize(f_s(u8_bw), 10) - 32;
            else
                u9_xt <= resize(f_s(u8_vm), 10) - 32;
                u9_xw <= resize(f_s(u8_vm), 10) - 32;
            end if;
            if u9_xt(9) = '1' then
                v_ux := (others => '0');
            else
                v_ux := unsigned(u9_xt(7 downto 0));
            end if;
            if u9_xw(9) = '1' then
                v_uw := (others => '0');
            else
                v_uw := unsigned(u9_xw(7 downto 0));
            end if;
            v_21 := resize(unsigned'(v_ux & "0000"), 13) + resize(unsigned'(v_ux & "00"), 13) + resize(v_ux, 13);
            if v_21(12) = '1' then
                u10_v <= (others => '1');
            else
                u10_v <= v_21(11 downto 6);
            end if;
            v_21 := resize(unsigned'(v_uw & "0000"), 13) + resize(unsigned'(v_uw & "00"), 13) + resize(v_uw, 13);
            if v_21(12) = '1' then
                u10_vw <= (others => '1');
            else
                u10_vw <= v_21(11 downto 6);
            end if;
            v_l := resize(v_ux, 9) + resize(v_ux(7 downto 5), 9);
            if v_l > 199 then
                u10_l <= to_unsigned(199, 8);
            else
                u10_l <= v_l(7 downto 0);
            end if;
            u10_dd <= '0';
            if v_uw < 6 then
                u10_dd <= '1';
            end if;
            -- 11 .. 13
            if s_cas = '1' then
                u11_g <= f_bdn(u10_v);
            else
                u11_g <= f_bup(u10_v);
            end if;
            u11_sh <= f_shp(u10_vw);
            u11_l  <= u10_l;
            u11_dd <= u10_dd;
            u12_cp <= f_mul(f_s(u11_g), s_cam);
            u12_w1 <= f_mul(f_s(u11_sh), unsigned'('0' & unsigned(u_cc(7 downto 5))) + 5);
            u12_l  <= u11_l;
            u12_dd <= u11_dd;
            v_c := resize(u12_cp(11 downto 4), 11);
            if s_cas = '1' then
                v_t := resize(f_s(u12_l), 11) + 56 - v_c;
            else
                v_t := resize(f_s(u12_l), 11) + 56 + v_c;
            end if;
            if u_t(12) = '1' then
                if u12_dd = '1' or v_t(10) = '1' then
                    u13_t <= (others => '0');
                elsif v_t(9 downto 8) /= "00" then
                    u13_t <= (others => '1');
                else
                    u13_t <= unsigned(v_t(7 downto 0));
                end if;
            end if;
            u13_wa <= f_mul(u12_w1, s_wk(2 downto 0));
            u13_wb <= f_mul(u12_w1, s_wk(5 downto 3));
            v_w := resize(unsigned(u13_wa(12 downto 0)), 15) + unsigned'(unsigned(u13_wb(11 downto 0)) & "000");
            if v_w(14 downto 13) /= "00" then
                v_wv := (others => '1');
            else
                v_wv := v_w(12 downto 7);
            end if;
            if v_wv < resize(s_wmin, 6) then                              -- never thinner than a pixel
                v_wv := resize(s_wmin, 6);
            end if;
            if u_t(13) = '1' then
                u14_wv <= v_wv;
            end if;
        end if;
    end process;

    p_rm : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe = '1' then
                r_m(to_integer(s_mwa)) <= s_mwd;
            end if;
            s_mq <= r_m(to_integer(s_mra));
        end if;
    end process;

    p_rz : process(clk)
    begin
        if rising_edge(clk) then
            if u_t(5) = '1' then
                r_z(to_integer(u_c)) <= std_logic_vector(u5_z);
            end if;
            s_zq <= r_z(to_integer(u_c));
        end if;
    end process;

    p_rcc : process(clk)
    begin
        if rising_edge(clk) then
            if w_dc = '1' then
                r_cc(to_integer(unsigned'("1000" & unsigned(c_xr(3 downto 0))))) <= "0000" & std_logic_vector(c_a(11 downto 0));
            end if;
            s_ccq <= r_cc(to_integer(s_cca));
        end if;
    end process;

    p_rda : process(clk)
    begin
        if rising_edge(clk) then
            if u_t(14) = '1' then
                r_da(to_integer(u_cb)) <= std_logic_vector(u13_t) & std_logic_vector(u14_wv) & "00";
            end if;
            s_daq <= r_da(to_integer(d_ra));
        end if;
    end process;

    p_rdb : process(clk)
    begin
        if rising_edge(clk) then
            if u_t(14) = '1' then
                r_db(to_integer(u_cb)) <= std_logic_vector(u_zm) & std_logic_vector(f_inv(u14_wv)) & u_jb;
            end if;
            s_dbq <= r_db(to_integer(d_ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The pixel, C_S .. C_S + 13.
    --   + 1, + 2   the words of its column, of the column before and the one after (read a column ahead); its light [1 2 1] across for the melt
    --   + 3 .. + 5 straight lines between the columns' middles: temperature (for the glow) and smoothed light; the drip: way from its middle,
    --              cover of its edge in quarters of a pixel, way / width; the grain (a hash of the cell of 2 x 2 units); the melt's mottle
    --   + 6        glow = (line of T - 56) / 8; drip a little cooler toward its edge; the melt's strength m = ((smoothed + own light) / 2 - Heat's
    --              level) x 4 and its temperature 128 + light / 2 + mottle
    --   + 7, + 8   drip x cover, the larger of that and glow; the melt lies over them where the smaller of its temperature and strength is more,
    --              a quarter of (255 - strength) cooler, laid on by its strength in 32 steps (the grain between them); + grain -> step of 64
    --   + 9 .. + 13  the step's colour from the table x its share, + what lies under (rock with grain, glass, or the live picture) x its share
    ---------------------------------------------------------------------------
    d_ra <= s_lc0 when p_av(C_S) = '0' else x_c + 1;
    s_kc <= resize(shift_right(to_unsigned(64, 7) - s_nc, 3), 4);          -- the colour's share of K6, in eighths

    p_pix : process(clk)
        variable v_na, v_nb : std_logic_vector(15 downto 0);
        variable v_p   : unsigned(6 downto 0);
        variable v_tw  : unsigned(6 downto 0);
        variable v_j   : signed(3 downto 0);
        variable v_e   : signed(8 downto 0);
        variable v_hn, v_hp : unsigned(7 downto 0);
        variable v_h4  : unsigned(9 downto 0);
        variable v_pt  : signed(15 downto 0);
        variable v_tl  : signed(9 downto 0);
        variable v_ps  : signed(13 downto 0);
        variable v_r   : unsigned(12 downto 0);
        variable v_cv  : signed(8 downto 0);
        variable v_dk  : unsigned(3 downto 0);
        variable v_m   : signed(11 downto 0);
        variable v_tm  : signed(10 downto 0);
        variable v_td  : unsigned(7 downto 0);
        variable v_q   : unsigned(5 downto 0);
        variable v_t   : unsigned(7 downto 0);
        variable v_i   : unsigned(8 downto 0);
        variable v_a9  : unsigned(8 downto 0);
        variable v_uf  : unsigned(5 downto 0);
        variable v_gs  : signed(6 downto 0);
        variable v_ug  : signed(7 downto 0);
        variable v_h   : unsigned(15 downto 0);
        variable v_un  : signed(14 downto 0);
        variable v_y   : signed(14 downto 0);
        variable v_u   : signed(13 downto 0);
        variable v_s   : unsigned(11 downto 0);
        variable v_cs  : signed(10 downto 0);
        variable v_qc  : signed(15 downto 0);
        variable v_mx  : unsigned(8 downto 0);
        variable v_my  : unsigned(7 downto 0);
        variable v_kf  : signed(10 downto 0);
        variable v_sq  : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- C_S + 1: the words out of the block RAM; C_S + 2: the three columns' words stand
            d_nxa  <= s_daq;
            d_nxb  <= s_dbq;
            y1_q   <= x_q;
            y1_c   <= x_c;
            y1_h   <= x_h;
            y1_l   <= x_l;
            y1_lst <= '0';
            if x_c = s_lcol then
                y1_lst <= '1';
            end if;
            if p_av(C_S + 1) = '0' then
                d_fst <= '1';
            elsif y1_q = 0 then
                d_cua <= d_nxa;
                d_cub <= d_nxb;
                if d_fst = '1' then
                    d_pra <= d_nxa;
                    d_prb <= d_nxb;
                else
                    d_pra <= d_cua;
                    d_prb <= d_cub;
                end if;
                d_fst <= '0';
            end if;
            y2_q   <= y1_q;
            y2_c   <= y1_c;
            y2_l   <= y1_l;
            y2_hr  <= y1_h;
            y2_lst <= y1_lst;
            v_hn := x_h;                                                  -- the light [1 2 1] across (a line's ends: the pixel itself)
            if p_av(C_S) = '0' then
                v_hn := y1_h;
            end if;
            v_hp := y2_hr;
            if p_av(C_S + 2) = '0' then
                v_hp := y1_h;
            end if;
            v_h4  := resize(v_hn, 10) + resize(unsigned'(y1_h & '0'), 10) + resize(v_hp, 10) + 2;
            y2_hs <= v_h4(9 downto 2);

            -- C_S + 3
            if y2_q(6 downto 4) < 3 then                                  -- left of the column's middle: toward the column before
                v_na := d_pra;
                v_nb := d_prb;
                v_p  := to_unsigned(48, 7) - y2_q;
            else
                if y2_lst = '1' then
                    v_na := d_cua;
                    v_nb := d_cub;
                else
                    v_na := d_nxa;
                    v_nb := d_nxb;
                end if;
                v_p := y2_q - 48;
            end if;
            v_tw  := v_p + resize(v_p(6 downto 2), 7) + resize(v_p(6 downto 4), 7) + resize(v_p(6 downto 6), 7);   -- x 4 / 3: 0 .. 63 of 128
            y3_tw <= v_tw(5 downto 0);
            y3_dt <= f_s(unsigned(v_na(15 downto 8))) - f_s(unsigned(d_cua(15 downto 8)));
            y3_ds <= f_s(unsigned(v_nb(15 downto 10))) - f_s(unsigned(d_cub(15 downto 10)));
            v_j := signed(d_cub(3 downto 0));
            if s_sd = '1' then                                            -- 4 : 3: the middle on a pixel
                v_j(0) := '0';
            end if;
            v_e   := resize(f_s(y2_q), 9) - 48 - resize(v_j & "00", 9);
            v_e   := abs(v_e);
            y3_dq <= unsigned(v_e(6 downto 0));
            y3_t   <= unsigned(d_cua(15 downto 8));
            y3_wv  <= unsigned(d_cua(7 downto 2));
            y3_zm  <= unsigned(d_cub(15 downto 10));
            y3_inv <= unsigned(d_cub(9 downto 4));
            y3_hs  <= y2_hs;
            y3_l   <= y2_l;
            if u_l1 = '1' then                                            -- a field's first line: the words are the last line's; no drips, the pixel's own light
                y3_t  <= (others => '0');
                y3_dt <= (others => '0');
                y3_ds <= (others => '0');
                y3_zm <= y2_hs(7 downto 2);
            end if;
            -- the grain: a hash of the cell
            v_h   := resize(unsigned'(k_d(13 downto 4) & k_d(13 downto 9)), 16) + resize(unsigned'(k_d(13 downto 4) & "00"), 16);
            y_hb  <= v_h;
            y3_g  <= resize(unsigned'(y2_c & y2_q(6 downto 3)), 16) + y_hb;
            -- the mottle's cell (8 x 8 units, 32 x 32 of them), moved with the flow
            v_mx  := resize(y2_c, 9) + resize(unsigned'(y2_c & '0'), 9) + resize(y2_q(6 downto 5), 9);
            v_my  := k_d(10 downto 3) - s_mo;
            y3_ma <= v_my(7 downto 3) & v_mx(4 downto 0);

            -- C_S + 4
            y4_pa <= f_mul(y3_dt, y3_tw(2 downto 0));
            y4_pb <= f_mul(y3_dt, y3_tw(5 downto 3));
            y4_sa <= f_mul(y3_ds, y3_tw(2 downto 0));
            y4_sb <= f_mul(y3_ds, y3_tw(5 downto 3));
            y4_ra <= f_mul(f_s(y3_dq), y3_inv(2 downto 0));
            y4_rb <= f_mul(f_s(y3_dq), y3_inv(5 downto 3));
            y4_e  <= resize(f_s(y3_wv), 9) - resize(f_s(y3_dq), 9);
            y4_t  <= y3_t;
            y4_zm <= y3_zm;
            y4_hs <= y3_hs;
            y4_l  <= y3_l;
            v_h   := y3_g + (y3_g(8 downto 0) & y3_g(15 downto 9));
            v_h   := v_h xor ("00000" & v_h(15 downto 5));
            y4_g  <= v_h + (v_h(12 downto 0) & "000");

            -- C_S + 5
            v_pt  := resize(y4_pa, 16) + shift_left(resize(y4_pb, 16), 3);
            v_tl  := resize(f_s(y4_t), 10) + resize(v_pt(15 downto 7), 10);
            y5_tl <= unsigned(v_tl(7 downto 0));
            v_ps  := resize(y4_sa, 14) + shift_left(resize(y4_sb, 14), 3);
            v_tl  := resize(f_s(unsigned'(y4_zm & "00")), 10) + resize(v_ps(13 downto 5), 10);
            y5_s8 <= unsigned(v_tl(7 downto 0));
            v_r   := resize(unsigned(y4_ra(9 downto 0)), 13) + shift_left(resize(unsigned(y4_rb(9 downto 0)), 13), 3);
            if v_r(12 downto 8) /= "00000" then
                y5_r <= (others => '1');
            else
                y5_r <= v_r(7 downto 2);
            end if;
            if s_sd = '0' then                                            -- the edge over a pixel: 4 quarter units (4 : 3: 8)
                v_cv := y4_e + 2;
            else
                v_cv := shift_right(y4_e + 4, 1);
            end if;
            if v_cv(8) = '1' then
                y5_cov <= "000";
            elsif v_cv(7 downto 2) /= "000000" then
                y5_cov <= "100";
            else
                y5_cov <= '0' & unsigned(v_cv(1 downto 0));
            end if;
            y5_t   <= y4_t;
            y5_hs  <= y4_hs;
            y5_l   <= y4_l;
            y5_mot <= unsigned(s_moq);
            v_h    := y4_g xor ("0000000" & y4_g(15 downto 7));
            v_h    := v_h + (v_h(10 downto 0) & "00000");
            v_h    := v_h xor ("000000000" & v_h(15 downto 9));
            y5_g   <= v_h(9 downto 4);

            -- C_S + 6
            if y5_tl > 56 then
                y6_tg <= resize(shift_right(y5_tl - 56, 3), 5);
            else
                y6_tg <= (others => '0');
            end if;
            v_sq := f_sq6(y5_r);
            v_dk := v_sq(6 downto 3);
            if y5_t > resize(v_dk, 8) then
                y6_td <= y5_t - resize(v_dk, 8);
            else
                y6_td <= (others => '0');
            end if;
            y6_cov <= y5_cov;
            v_m := resize(f_s(y5_s8), 12) + resize(f_s(y5_hs), 12) - resize(f_s(unsigned'(s_lo & '0')), 12);
            if v_m(11) = '1' then
                y6_m8 <= (others => '0');
            elsif v_m(10 downto 7) /= "0000" then
                y6_m8 <= (others => '1');
            else
                y6_m8 <= unsigned(v_m(6 downto 0)) & '0';
            end if;
            v_tm := to_signed(112, 11) + resize(f_s(y5_hs(7 downto 1)), 11) + resize(f_s(unsigned'(y5_mot & '0')), 11);
            if v_tm(10 downto 8) /= "000" then
                y6_tm <= (others => '1');
            else
                y6_tm <= unsigned(v_tm(7 downto 0));
            end if;
            y6_l <= y5_l;
            y6_g <= y5_g;

            -- C_S + 7
            case y6_cov is
                when "000"  => v_td := (others => '0');
                when "001"  => v_td := "00" & y6_td(7 downto 2);
                when "010"  => v_td := '0' & y6_td(7 downto 1);
                when "011"  => v_td := ('0' & y6_td(7 downto 1)) + ("00" & y6_td(7 downto 2));
                when others => v_td := y6_td;
            end case;
            if v_td > resize(y6_tg, 8) then
                y7_tdg <= v_td;
            else
                y7_tdg <= resize(y6_tg, 8);
            end if;
            v_q := not y6_m8(7 downto 2);
            if y6_tm > resize(v_q, 8) then
                y7_tme <= y6_tm - resize(v_q, 8);
            else
                y7_tme <= (others => '0');
            end if;
            if y6_tm < y6_m8 then
                y7_mm <= y6_tm;
            else
                y7_mm <= y6_m8;
            end if;
            y7_m8 <= y6_m8;
            y7_l  <= y6_l;
            y7_g  <= y6_g;

            -- C_S + 8
            if y7_mm > y7_tdg then
                v_t    := y7_tme;
                v_a9   := resize(y7_m8, 9) + resize(y7_g(4 downto 2), 9);
                y8_al  <= v_a9(8 downto 3);
                y8_ml  <= '1';
            else
                v_t    := y7_tdg;
                y8_al  <= to_unsigned(32, 6);
                y8_ml  <= '0';
            end if;
            v_i := resize(v_t, 9) + resize(y7_g(1 downto 0), 9);
            if v_i(8) = '1' then
                y8_idx <= (others => '1');
            else
                y8_idx <= v_i(7 downto 2);
            end if;
            y8_l <= y7_l;
            y8_g <= y7_g;

            -- C_S + 9: how much of what lies under shows (32 = all of it), with the grain; and what lies under
            if y8_ml = '1' then
                v_uf := to_unsigned(32, 6) - y8_al;
            elsif y8_idx(5 downto 4) /= "00" then
                v_uf := (others => '0');
            elsif y8_idx(3) = '0' then
                v_uf := to_unsigned(32, 6);
            else
                v_uf := (to_unsigned(8, 4) - resize(y8_idx(2 downto 0), 4)) & "00";
            end if;
            if s_sw(3) = '0' then
                y9_uc <= (others => '0');
            elsif s_sw(2) = '1' then                                      -- the live picture as glass: half its colour
                y9_uc <= '0' & v_uf(5 downto 1);
            else
                y9_uc <= v_uf;
            end if;
            v_gs := resize(signed(std_logic_vector'((not y8_g(5)) & std_logic_vector(y8_g(4 downto 0)))), 7);   -- the grain, -32 .. 31
            if v_uf = 0 or s_sw(2) = '1' then
                v_gs := (others => '0');
            elsif s_sw(3) = '1' then
                v_gs := shift_right(v_gs, 3);
            else
                v_gs := shift_right(v_gs, 2);
            end if;
            v_ug := resize(f_s(v_uf), 8) + resize(v_gs, 8);
            if v_ug(7) = '1' then
                y9_uf <= (others => '0');
            else
                y9_uf <= unsigned(v_ug(5 downto 0));
            end if;
            if s_sw(2) = '1' then                                         -- S9: glass, the light squared: half of it, or all of it (S10)
                v_sq := f_sq6(y8_l(7 downto 2));
                if s_sw(3) = '1' then
                    y9_ub <= v_sq & '0';
                else
                    y9_ub <= '0' & v_sq;
                end if;
            elsif s_sw(3) = '1' then                                      -- S10: the live picture
                y9_ub <= y8_l;
            else                                                          -- rock
                y9_ub <= resize(y8_l(7 downto 3), 8) + 4;
            end if;
            y9_al <= y8_al;

            -- C_S + 10
            y10_py <= unsigned(s_plq(23 downto 16));
            y10_pu <= signed(s_plq(15 downto 8));
            y10_pv <= signed(s_plq(7 downto 0));
            y10_ua <= f_mul(f_s(y9_ub), y9_uf(2 downto 0));
            y10_uq <= f_mul(f_s(y9_ub), y9_uf(5 downto 3));
            y10_al <= y9_al;
            -- the live colour's share: what shows of it x K6
            v_kf   := f_mul(f_s(y9_uc), s_kc);
            y10_hf <= unsigned(v_kf(8 downto 3));
            h_c    <= signed(s_lcq(9 downto 1));
            h_px   <= h_px(0) & s_lcq(0);

            -- C_S + 11
            y11_ya <= f_mul(f_s(y10_py), y10_al(2 downto 0));
            y11_yb <= f_mul(f_s(y10_py), y10_al(5 downto 3));
            y11_ua <= f_mul(y10_pu, y10_al(2 downto 0));
            y11_ub <= f_mul(y10_pu, y10_al(5 downto 3));
            y11_va <= f_mul(y10_pv, y10_al(2 downto 0));
            y11_vb <= f_mul(y10_pv, y10_al(5 downto 3));
            v_un   := resize(y10_ua, 15) + shift_left(resize(y10_uq, 15), 3);
            y11_un <= unsigned(v_un(13 downto 3));
            q11_a  <= f_mul(h_c, y10_hf(2 downto 0));
            q11_b  <= f_mul(h_c, y10_hf(5 downto 3));

            -- C_S + 12
            v_y    := resize(y11_ya, 15) + shift_left(resize(y11_yb, 15), 3);
            y12_y  <= unsigned(v_y(13 downto 3));
            v_u    := resize(y11_ua, 14) + shift_left(resize(y11_ub, 14), 3);
            y12_u  <= v_u(12 downto 3);
            v_u    := resize(y11_va, 14) + shift_left(resize(y11_vb, 14), 3);
            y12_v  <= v_u(12 downto 3);
            y12_un <= y11_un;
            v_qc   := resize(q11_a, 16) + shift_left(resize(q11_b, 16), 3);
            if p_av(C_S + 11) = '0' then
                q12_u <= (others => '0');
                q12_v <= (others => '0');
            elsif h_px(1) = '0' then                                      -- Cb came with the even pixel, Cr with the odd one
                q12_u <= v_qc(13 downto 4);
            else
                q12_v <= v_qc(13 downto 4);
            end if;

            -- C_S + 13 = C_E
            v_s := resize(y12_y, 12) + resize(y12_un, 12);
            if v_s(11 downto 10) /= "00" then
                s_ey <= (others => '1');
            else
                s_ey <= v_s(9 downto 0);
            end if;
            v_cs := resize(y12_u, 11) + resize(q12_u, 11);
            if v_cs(10) /= v_cs(9) then
                s_eu <= (9 => v_cs(10), others => not v_cs(10));
            else
                s_eu <= v_cs(9 downto 0);
            end if;
            v_cs := resize(y12_v, 11) + resize(q12_v, 11);
            if v_cs(10) /= v_cs(9) then
                s_ev <= (9 => v_cs(10), others => not v_cs(10));
            else
                s_ev <= v_cs(9 downto 0);
            end if;
        end if;
    end process;

    -- the tables of colour and of the mottle (block RAM that is only read)
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            s_plq <= r_py(to_integer(unsigned'(s_pal & y8_idx))) & r_pu(to_integer(unsigned'(s_pal & y8_idx))) & r_pv(to_integer(unsigned'(s_pal & y8_idx)));
            s_moq <= r_mot(to_integer(y3_ma));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The program's own scene (what K6 fades to): four round lights on black. Everything in steps of two units. Light i = r_i^2 - dy^2 - dx^2, clipped; one
    -- light a clock, so one sample of the picture every four pixels, straight between them. Places, and r^2 - dy^2 for the line, stand in rings of four
    -- that turn with m_ph; they turn once more after every line, when dy^2 is worked out. (mN = N clocks after a light stands at the front of its ring.)
    ---------------------------------------------------------------------------
    m_on <= '1' when s_av(11) = '1' or m_b /= 0 else '0';

    p_own : process(clk)
        variable v_t : unsigned(12 downto 0);
        variable v_y : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            m_ph <= "00";
            if m_on = '1' then
                m_ph <= m_ph + 1;
            end if;
            if s_av(11) = '1' then
                m_b <= "100";
            elsif m_b /= 0 then
                m_b <= m_b - 1;
            end if;
            m_f <= m_f(9 downto 1) & '0';
            if m_on = '1' and m_ph = 0 then
                m_f(1) <= '1';
            end if;
            m_a <= m_a(4 downto 1) & s_av(11);
            m_d <= m_d(4 downto 1) & (m_on and not s_av(11));
            if s_av(11) = '0' then
                m_px <= (others => '0');
            elsif m_ph = 3 then
                m_px <= m_px + s_vstep;
            end if;

            -- the places' rings; the processor pushes four new ones in once a field
            if m_on = '1' or w_lx = '1' then
                m_x(0 to 2) <= m_x(1 to 3);
                m_x(3)      <= m_x(0);
                if w_lx = '1' then
                    m_x(3) <= unsigned(c_a(15 downto 6));
                end if;
            end if;
            if m_on = '1' or w_ly = '1' then
                m_y(0 to 2) <= m_y(1 to 3);
                m_y(3)      <= m_y(0);
                if w_ly = '1' then
                    m_y(3) <= unsigned(c_a(15 downto 6));
                end if;
            end if;

            -- m1 .. m4: the distance across (after a line: down), its square
            if s_av(11) = '1' then
                m1_d <= f_s(m_px) - f_s(m_x(0));
            else
                m1_d <= f_s(k_d(13 downto 4)) - f_s(m_y(0));
            end if;
            m2_m <= unsigned(m1_d(5 downto 0)) xor (5 downto 0 => m1_d(10));
            m2_o <= '0';
            if m1_d(10 downto 6) /= (10 downto 6 => m1_d(10)) then
                m2_o <= '1';
            end if;
            m3_h <= f_sq3(m2_m(5 downto 3)) & f_sq3(m2_m(2 downto 0));
            m3_p <= f_mul(f_s(m2_m(5 downto 3)), m2_m(2 downto 0));
            m3_o <= m2_o;
            m4_s <= m3_h + (unsigned(m3_p(5 downto 0)) & "0000");
            m4_o <= m3_o;
            if m_a(3) = '1' then
                m4_r <= m_q(0);
            elsif m_f(3) = '1' then
                m4_r <= to_unsigned(46 * 46, 12);
            elsif m_f(4) = '1' then
                m4_r <= to_unsigned(26 * 26, 12);
            elsif m_f(5) = '1' then
                m4_r <= to_unsigned(38 * 38, 12);
            else
                m4_r <= to_unsigned(31 * 31, 12);
            end if;
            -- m5: what is left
            v_t  := ('0' & m4_r) - ('0' & m4_s);
            m5_t <= v_t(11 downto 0);
            if v_t(12) = '1' or m4_o = '1' then
                m5_t <= (others => '0');
            end if;
            if m_a(3) = '1' or m_d(5) = '1' then
                m_q(0 to 2) <= m_q(1 to 3);
                m_q(3)      <= m_q(0);
                if m_d(5) = '1' then
                    m_q(3) <= m5_t;
                end if;
            end if;

            -- all four together, held at 895, then the way from sample to sample in quarters
            if m_f(5) = '1' then
                m_s <= "00" & (m5_t and (11 downto 0 => m_a(5)));
            else
                m_s <= m_s + (m5_t and (11 downto 0 => m_a(5)));
            end if;
            if m_f(9) = '1' then
                m_v <= m_s(9 downto 0);
                if m_s(13 downto 10) /= 0 or m_s(9 downto 7) = "111" then
                    m_v <= to_unsigned(895, 10);
                end if;
            end if;
            if s_av(14) = '0' and p_av(C_P - 4) = '0' then
                m_vq <= (others => '0');
                m_dv <= (others => '0');
                m_w  <= (others => '0');
            else
                if m_f(10) = '1' then
                    m_vq <= m_v;
                    m_dv <= f_s(m_v) - f_s(m_vq);
                end if;
                m_w <= m_w + unsigned(resize(m_dv, 12));
            end if;
            v_y  := m_w(11 downto 2);
            s_ow <= (v_y(9 downto 6) + 1) & v_y(5 downto 0);                  -- black = 64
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
                when 9      => c_in <= s_sw(1) & "000000000000000";
                when 10     => c_in <= "00000000000000" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= x"00" & s_slow & (not s_slow) & "000000";
                when 13     => c_in <= x"00" & '0' & s_slow & '1' & (not s_slow) & "0000";
                when 14     => c_in <= x"00" & s_fc(0) & s_fc(1) & s_fc(2) & s_fc(3) & s_fc(4) & s_fc(5) & s_fc(6) & s_fc(7);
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
    w_x    <= c_ow and c_ir(8) and c_ir(4);
    w_lo   <= c_ow and c_ir(8) and c_ir(3);
    w_nc   <= c_ow and c_ir(8) and c_ir(2);
    w_fc   <= c_ow and c_ir(8) and c_ir(1);
    w_phi  <= c_ow and c_ir(7) and c_ir(4);
    w_base <= c_ow and c_ir(7) and c_ir(3);
    w_clr  <= c_ow and c_ir(7) and c_ir(2);
    w_dc   <= c_ow and c_ir(7) and c_ir(1);
    w_lx   <= c_ow and c_ir(7) and c_ir(0);
    w_ly   <= c_ow and c_ir(6) and c_ir(4);
    w_ca   <= c_ow and c_ir(6) and c_ir(3);
    w_wk   <= c_ow and c_ir(6) and c_ir(2);
    w_pal  <= c_ow and c_ir(6) and c_ir(1);
    w_mo   <= c_ow and c_ir(6) and c_ir(0);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x    = '1' then c_xr   <= std_logic_vector(c_a(4 downto 0)); end if;
            if w_nc   = '1' then s_nc   <= unsigned(c_a(15 downto 9)); end if;
            if w_fc   = '1' then s_fc   <= unsigned(c_a(12 downto 0)); end if;
            if w_lo   = '1' then s_lo   <= unsigned(c_a(14 downto 7)); end if;
            if w_base = '1' then s_base <= unsigned(c_a(5 downto 0)); end if;
            if w_wk   = '1' then s_wk   <= unsigned(c_a(14 downto 9)); end if;
            if w_pal  = '1' then s_pal  <= unsigned(c_a(2 downto 0)); end if;
            if w_mo   = '1' then s_mo   <= unsigned(c_a(14 downto 7)); end if;
            if w_ca   = '1' then
                s_cas <= c_a(16);
                if c_a(16) = '1' then
                    s_cam <= not unsigned(c_a(13 downto 10));
                elsif c_a(14) = '1' then
                    s_cam <= (others => '1');
                else
                    s_cam <= unsigned(c_a(13 downto 10));
                end if;
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), [1 2 1] / 4 on light and colour; at the HD timings colour then goes through [1 0 1 0 1 0 1] / 4
    -- (together [1 2 2 2 2 2 2 2 1] / 16: a red drip beside black rock is a step of colour of 270, spread over eight pixels); light waits.
    -- Black / neutral outside the line.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
        variable v_w  : signed(11 downto 0);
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

            -- C_E + 4 .. C_E + 7: the colour's wide smoothing
            if p_av(C_E + 3) = '1' and p_av(C_E + 4) = '0' then          -- a line's first pixel is its own neighbours on the left
                for k in 1 to 6 loop
                    s_ud(k) <= s_ouf;
                    s_vd(k) <= s_ovf;
                end loop;
            else
                for k in 2 to 6 loop
                    s_ud(k) <= s_ud(k - 1);
                    s_vd(k) <= s_vd(k - 1);
                end loop;
                s_ud(1) <= s_ouf;
                s_vd(1) <= s_ovf;
            end if;
            v_w  := resize(s_ouf, 12) + resize(s_ud(2), 12) + resize(s_ud(4), 12) + resize(s_ud(6), 12) + 2;
            s_uw <= v_w(11 downto 2);
            v_w  := resize(s_ovf, 12) + resize(s_vd(2), 12) + resize(s_vd(4), 12) + resize(s_vd(6), 12) + 2;
            s_vw <= v_w(11 downto 2);
            s_yd(1) <= s_oyf;
            for k in 2 to 4 loop
                s_yd(k) <= s_yd(k - 1);
            end loop;

            -- C_E + 8 (inside the program U is Cb and V is Cr; the hardware has them the other way round). At the 4 : 3 timings the colour is
            -- the [1 2 1] alone, at the same latency.
            if p_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(s_yd(4) + 64);
                if s_sd = '0' then
                    s_out.u <= (not s_vw(9)) & std_logic_vector(s_vw(8 downto 0));
                    s_out.v <= (not s_uw(9)) & std_logic_vector(s_uw(8 downto 0));
                else
                    s_out.u <= (not s_vd(4)(9)) & std_logic_vector(s_vd(4)(8 downto 0));
                    s_out.v <= (not s_ud(4)(9)) & std_logic_vector(s_ud(4)(8 downto 0));
                end if;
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

