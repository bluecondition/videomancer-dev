-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        MYLAR
-- Author:              czartroniks
--
-- The picture as foil balloons, welded along their edges. The incoming picture is boiled down to cells (8 pixels wide, 8 lines
-- high), smoothed and levelled. Its brightness is cut into 2 to 6 tones, and every tone is a sheet of foil blown up between its
-- seams. What the foil shows is a room that is not there (a window with a crossbar, two lamps, a dark band at eye level), bent by
-- the way the foil leans: round toward the seams, creased across them, with a slow bend and a crumple all over. No picture pixel goes
-- any further: everything drawn comes from the smoothed brightness, how steep it is and which way it falls.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end)
--   p_in      input latch, field start s_fld, counters, the line's place in its cell row
--   p_osc     the built-in picture for S11 = Osc: lit globes in three sizes
--   p_own     the balloons that K6 = 0 % leaves: balls, hearts and stars going up, painted into a row of cells
--   p_src     cells -> two one-pole steps down, two across -> levels -> camera strength (one multiplier)
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor for everything that happens once a field: levels, smoothing, the turn of the room, how tight the foil is,
--             the profile of a balloon from its seam inward, the colours; and, row by row, where its own balloons lie. Its program is
--             in this file, in the lines that start with "--|"; the three tables below them are made from those lines
--   p_dis     four rows of cells read back, a line at a time: brightness, how steep it is, which way uphill (one multiplier)
--   p_pos     where a pixel is, in pixels of a 1080-line picture; the breath's wave
--   p_ton     brightness -> tone, the nearer of its two seams, how many pixels away it is and in which direction
--   p_wld     the weld along the seam: two crossed knurls, lit by a lamp
--   p_crs     creases: noise read at the nearest point of the seam, so they run square to it
--   p_lit     how dark the foil gets toward the seam; the shadow of the balloon above; how round it is there
--   p_sht     the slow bend and the crumple, one tile of 16 x 16 points read at two sizes and angles (one multiplier)
--   p_len     the sum: the lean of the foil, across and down
--   p_rom2    what the room looks like in that direction: a wall, and three lights, each a pattern across x a pattern down
--   p_hue     the hue of rainbow foil (S9 = Holo)
--   p_col     foil and light -> palette -> x how dark it is there
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--
--   t4  s4_y            t5  s5_l; s_x = the pixel's number (runs on after the line, stops at 2047)
--   t73 (C_T)           d_t   brightness, 12.3 bits (0 .. 32767)
--                       d_gi  pixels (of 1080 lines) for a change of brightness from 0 to 1, x 3.72 (12.3 bits, top value = flat)
--                       d_nx, d_ny  which way uphill, 512 = 1
--                       p_av(73) = the register holds a pixel
--   t75 the tone        t78 distance from the seam, quarter pixels      t79 the way to it
--   t81 the weld        t88 how dark, how round       t89 creases       t93 the sheet
--   t96, t97 the lean, across at one pixel and down at the next, half way between two for the pixels in between
--   t102 the room's light, the hue      t104 palette address      t106 palette      t108 (C_E) s_ey, s_eu, s_ev      C_E + 4 = data_out
--
-- Cells: 240 x 135 at 1080 lines, 160 x 90 at 720, 90 x 72 at 576, 90 x 60 at 480 (four lines a cell when interlaced).
-- A cell row is drawn 2.5 cells lower than it came in (20 lines at 1080), and later still by the smoothing.
-- "Pixels" are pixels of a 1080-line picture everywhere, so the picture is the same at every size.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture mylar of program_top is

    constant C_T   : natural := 73;            -- the stage of d_t
    constant C_E   : natural := 108;           -- the engine's last stage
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

    -- a (signed) x b (signed): the top bit of b takes away
    function f_muls(a : signed; b : signed) return signed is
        constant n : natural := a'length;
        constant m : natural := b'length;
        variable aa  : signed(n downto 0);
        variable gg  : signed(m - 1 downto 0);
        variable acc : signed(n downto 0);
        variable sh  : signed(n downto 0);
        variable p   : signed(n + m - 1 downto 0);
    begin
        aa  := resize(a, n + 1);
        gg  := b;
        acc := (others => '0');
        if gg(0) = '1' then
            acc := aa;
        end if;
        for k in 1 to m - 1 loop
            p(k - 1) := acc(0);
            sh := shift_right(acc, 1);
            if gg(k) = '1' then
                if k = m - 1 then
                    acc := sh - aa;
                else
                    acc := sh + aa;
                end if;
            else
                acc := sh;
            end if;
        end loop;
        p(n + m - 1 downto m - 1) := acc;
        return p;
    end function;

    -- 63 .. 32: one over 1 + i / 32
    function f_rec(i : unsigned(4 downto 0)) return unsigned is
        type t_rc is array (0 to 31) of unsigned(5 downto 0);
        variable r : t_rc;
    begin
        for k in 0 to 31 loop
            r(k) := to_unsigned(4096 / (66 + 2 * k), 6);                 -- (65: a way straight left or right came out as 64, one too many)
        end loop;
        return r(to_integer(i));
    end function;

    -- a table of 16 bits (one cell); the first of the four signals counts 1, the last 8
    function f_lut(t : std_logic_vector(15 downto 0); a : unsigned(3 downto 0)) return std_logic is
        variable i : unsigned(3 downto 0);
        variable x : std_logic_vector(0 to 15);
    begin
        i := a(0) & a(1) & a(2) & a(3);
        for k in 0 to 15 loop
            x(k) := t(k);
        end loop;
        return x(to_integer(i));
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_ring is array (0 to 1023) of std_logic_vector(11 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_rs  : t_r16  := (others => (others => '0'));   -- syncs alignment (13 spare bits)
    signal r_acc : t_r16  := (others => (others => '0'));   -- a cell row's running sums (2 spare bits)
    signal r_s0  : t_r16  := (others => (others => '0'));   -- the two one-pole states down the screen: 24 bits, the lower 16 here
    signal r_s1  : t_r16  := (others => (others => '0'));   -- the upper 8, and above them the own scene's row of cells
    signal r_rg  : t_ring := (others => (others => '0'));   -- four rows of finished cells
    signal r_cp  : t_r16  := (others => (others => '0'));   -- the top row once more, for the first lines of the next field (4 spare bits)

    -- filled by the processor
    signal r_pfa : t_r16  := (others => (others => '0'));   -- by the distance from the seam: strength of the fine and the long creases (6 + 6 bits)
    signal r_pfb : t_r16  := (others => (others => '0'));   --                             lean (7), light (6), "this is the weld"
    signal r_two : t_r16  := (others => (others => '0'));   -- 0 .. 127 lean by the place within the tone; 128 .. 255 the shadow by the distance from the seam above
    signal r_py  : t_r8   := (others => (others => '0'));   -- palette: Y, Cb, Cr by foil and light, or by hue and light
    signal r_pu  : t_r8   := (others => (others => '0'));
    signal r_pv  : t_r8   := (others => (others => '0'));

    -- delays
    signal r_d1  : t_r16  := (others => (others => '0'));
    signal r_d2  : t_r16  := (others => (others => '0'));

    -- creases: smooth noise along a line, two sizes (8 + 8 bits, signed), 2 pixels a place
    signal r_cr : t_r16 := (
        -- <<< tab cr
        x"4D5E", x"4D5E", x"4E5C", x"4E59", x"4E56", x"4E52", x"4E4D", x"4E48", x"4E41", x"4E3B", x"4E34", x"4E2D", x"4E25", x"4E1D", x"4E16", x"4C0E",
        x"4706", x"42FF", x"3BF7", x"33F0", x"2BE9", x"23E3", x"1BDD", x"13D8", x"0DD4", x"08D0", x"05CD", x"04CB", x"03CA", x"00CA", x"FCCB", x"F7CC",
        x"F1CD", x"EBCF", x"E5D2", x"DED5", x"D8D8", x"D3DB", x"CFDF", x"CBE3", x"CAE7", x"C9EB", x"C7EF", x"C4F3", x"BFF8", x"BAFC", x"B400", x"AD04",
        x"A708", x"A00B", x"9B0E", x"9611", x"9214", x"8F16", x"8F18", x"9019", x"941A", x"9A1A", x"A11A", x"AA1B", x"B31C", x"BC1D", x"C51E", x"CE1F",
        x"D521", x"DC23", x"E025", x"E227", x"E229", x"E32B", x"E32E", x"E430", x"E432", x"E535", x"E537", x"E639", x"E73B", x"E73D", x"E83F", x"E841",
        x"E942", x"E944", x"E745", x"E246", x"DC46", x"D446", x"CB46", x"C146", x"B646", x"AC46", x"A345", x"9B45", x"9444", x"8F44", x"8D43", x"8D42",
        x"8D42", x"8D41", x"8D40", x"8D3F", x"8D3E", x"8D3E", x"8D3D", x"8D3C", x"8D3B", x"8D3A", x"8D3A", x"8D39", x"8E39", x"9338", x"9F38", x"B037",
        x"C537", x"DE37", x"F837", x"1337", x"2D38", x"4639", x"5B3A", x"6D3B", x"793D", x"7F3F", x"7E41", x"7B43", x"7546", x"6E48", x"664B", x"5C4E",
        x"5350", x"4953", x"4055", x"3758", x"305B", x"2B5D", x"275F", x"2761", x"2463", x"1F65", x"1766", x"0E68", x"0369", x"F769", x"EB69", x"E069",
        x"D569", x"CC69", x"C469", x"BF68", x"BD68", x"BD68", x"BF67", x"C266", x"C666", x"CB65", x"D164", x"D664", x"DC63", x"E162", x"E661", x"EA61",
        x"ED60", x"EF5F", x"F05F", x"F35E", x"FA5D", x"045D", x"115D", x"1F5C", x"2E5C", x"3D5C", x"4C5C", x"595C", x"655C", x"6F5C", x"765C", x"785C",
        x"785D", x"775D", x"765E", x"755F", x"735F", x"7160", x"6E61", x"6C61", x"6A62", x"6863", x"6764", x"6665", x"6565", x"6566", x"6567", x"6467",
        x"6368", x"6268", x"6069", x"5F69", x"5D6A", x"5C6A", x"5A6A", x"596A", x"586A", x"5867", x"5764", x"565F", x"5158", x"4A51", x"4049", x"3540",
        x"2936", x"1C2B", x"0F20", x"0315", x"F909", x"F0FD", x"E9F1", x"E5E5", x"E5DA", x"E5CE", x"E7C3", x"E9B9", x"EBAF", x"EEA6", x"F19E", x"F397",
        x"F691", x"F98D", x"FB8A", x"FD88", x"FE88", x"FE89", x"FF8C", x"0190", x"0496", x"089C", x"0CA4", x"11AC", x"17B5", x"1CBF", x"21C9", x"25D4",
        x"29DF", x"2BEA", x"2DF5", x"2D01", x"2E0C", x"3017", x"3221", x"352B", x"3935", x"3C3D", x"4045", x"434D", x"4753", x"4957", x"4C5B", x"4D5D"
        -- >>> tab cr
    );
    -- the sheet: 16 x 16 points; slow bend (6 bits), slopes of the folds across and down (5 + 5 bits), all signed
    signal r_sh : t_r16 := (
        -- <<< tab sh
        x"3D85", x"01E5", x"E465", x"A427", x"A723", x"B6DC", x"A7FE", x"A7E3", x"8ADF", x"845E", x"A572", x"A4F3", x"94F9", x"B788", x"DA29", x"241C",
        x"2DE3", x"29DD", x"087E", x"F821", x"E6A2", x"D6A3", x"AC22", x"C800", x"BE21", x"B07E", x"AFFF", x"98B8", x"A9F6", x"C476", x"FA3C", x"3AE4",
        x"38C0", x"2D15", x"4198", x"1CC2", x"1304", x"E2C7", x"D384", x"F3BE", x"EAC2", x"C7BF", x"BC21", x"AC3B", x"9D16", x"D091", x"0B78", x"33C3",
        x"2C3A", x"2C9A", x"19FA", x"2919", x"235A", x"0B1D", x"F73D", x"F79C", x"F73C", x"FB9E", x"EC65", x"CC25", x"E7A7", x"D89E", x"F857", x"2039",
        x"03AB", x"17E1", x"0DD2", x"24F1", x"1BF1", x"2377", x"2318", x"1B78", x"241E", x"08CB", x"0786", x"17DD", x"ECE1", x"E40C", x"0F8E", x"13CC",
        x"03C1", x"03C3", x"1AE9", x"1CB5", x"3871", x"47F1", x"3F55", x"3044", x"3924", x"389E", x"2ADD", x"1780", x"0D9E", x"F09C", x"F7BE", x"FBC1",
        x"DF9B", x"F81B", x"08A4", x"1C4F", x"33CF", x"53EF", x"6BEF", x"73E8", x"57E2", x"4FB7", x"3FD9", x"5802", x"3C9E", x"1C55", x"F038", x"D43C",
        x"AB83", x"C445", x"D5A5", x"04C2", x"23C3", x"37A7", x"6F44", x"5FBE", x"6B5F", x"6F21", x"7020", x"583C", x"3FFD", x"303F", x"E480", x"C442",
        x"9FE4", x"A886", x"E060", x"0835", x"3119", x"5043", x"5220", x"7B17", x"7819", x"7781", x"7840", x"6C25", x"43A3", x"3060", x"ECE1", x"B863",
        x"981F", x"BC7E", x"FB9E", x"27C0", x"41BE", x"40B9", x"463D", x"62E5", x"5484", x"7801", x"5B85", x"605B", x"4BE1", x"3045", x"F4C2", x"A860",
        x"A01D", x"D45C", x"F85F", x"1806", x"4820", x"3814", x"37DC", x"3BED", x"3F6A", x"57C1", x"5845", x"4C4B", x"342A", x"23E6", x"E442", x"983D",
        x"A817", x"D438", x"10B7", x"4C56", x"5777", x"2BD9", x"2CF9", x"1477", x"1AF9", x"47BD", x"40DE", x"307E", x"3FFE", x"179F", x"C7DC", x"A3F7",
        x"BBAE", x"DBCC", x"13E9", x"4C08", x"4FE7", x"2BE4", x"1401", x"0C1F", x"0C3E", x"243D", x"3877", x"2C54", x"1C55", x"EFDA", x"DF59", x"B4AF",
        x"D3BD", x"F004", x"EC87", x"0C47", x"1368", x"FB68", x"F425", x"C802", x"DF62", x"EC05", x"EC29", x"002D", x"F76E", x"E81F", x"E164", x"C0BB",
        x"0555", x"0923", x"E445", x"B820", x"D3E2", x"E745", x"BBA2", x"AFDF", x"9FDF", x"B883", x"B4A7", x"BC6B", x"D34C", x"DF2A", x"E360", x"03DB",
        x"301F", x"FDE3", x"E025", x"A407", x"A805", x"B322", x"AB61", x"87A2", x"97E0", x"9CFD", x"913F", x"A8A2", x"B365", x"CAC9", x"F646", x"1CFE"
        -- >>> tab sh
    );
    -- the room by how far the foil leans to the side: pattern (4 bits), which light it belongs to (2), wall (6)
    signal r_rx : t_r16 := (
        -- <<< tab rx
        x"01E0", x"01F0", x"01F0", x"01F0", x"0200", x"0200", x"0200", x"0200", x"0210", x"0210", x"0210", x"0210", x"0220", x"0220", x"0220", x"0220",
        x"0230", x"0230", x"0230", x"0230", x"0240", x"0240", x"0640", x"0640", x"0640", x"0640", x"0650", x"0650", x"0650", x"0650", x"0650", x"0650",
        x"0650", x"0660", x"0660", x"0660", x"0660", x"0660", x"0660", x"0660", x"0660", x"0660", x"0660", x"0670", x"0670", x"0670", x"0670", x"0670",
        x"0670", x"0670", x"0670", x"0670", x"5670", x"C670", x"F670", x"F670", x"F670", x"F670", x"F670", x"F660", x"F660", x"F660", x"A660", x"3660",
        x"0660", x"0660", x"0660", x"0660", x"0660", x"0660", x"0650", x"0650", x"0650", x"0650", x"0650", x"0650", x"0650", x"0640", x"0640", x"0640",
        x"0640", x"0640", x"0630", x"0630", x"0630", x"0630", x"0630", x"0620", x"0620", x"0A20", x"0A20", x"0A10", x"0A10", x"0A10", x"0A10", x"0A00",
        x"0A00", x"0A00", x"0A00", x"09F0", x"09F0", x"09F0", x"09E0", x"09E0", x"09E0", x"09D0", x"09D0", x"09D0", x"09D0", x"09C0", x"09C0", x"39C0",
        x"89B0", x"D9B0", x"F9B0", x"F9A0", x"F9A0", x"F9A0", x"F990", x"F990", x"F980", x"F980", x"F980", x"F970", x"F970", x"F970", x"F960", x"F960",
        x"F960", x"F950", x"F950", x"F950", x"F940", x"F940", x"F930", x"F930", x"F930", x"F920", x"F920", x"F920", x"C910", x"7910", x"2910", x"0900",
        x"0900", x"08F0", x"08F0", x"08F0", x"08E0", x"08E0", x"08E0", x"08D0", x"08D0", x"08D0", x"08C0", x"08C0", x"0010", x"0010", x"0010", x"0010",
        x"0010", x"0010", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0030", x"0030", x"0030", x"0030", x"2030", x"7040", x"C040", x"F040",
        x"F040", x"F040", x"F050", x"F050", x"F050", x"F050", x"F060", x"F060", x"F060", x"F060", x"F070", x"F070", x"F070", x"F080", x"F080", x"F080",
        x"F080", x"F090", x"F090", x"F090", x"F0A0", x"F0A0", x"F0A0", x"F0B0", x"F0B0", x"F0B0", x"F0C0", x"F0C0", x"F0C0", x"F0D0", x"F0D0", x"A0D0",
        x"30E0", x"20E0", x"20E0", x"20F0", x"40F0", x"C0F0", x"F100", x"F100", x"F110", x"F110", x"F110", x"F120", x"F120", x"F120", x"F130", x"F130",
        x"F130", x"F140", x"F140", x"F150", x"F150", x"F150", x"F160", x"F160", x"F160", x"F170", x"F170", x"F170", x"F180", x"F180", x"F190", x"F190",
        x"F190", x"F1A0", x"F1A0", x"F1A0", x"F1B0", x"E1B0", x"A1B0", x"51C0", x"11C0", x"01C0", x"01D0", x"01D0", x"01D0", x"01E0", x"01E0", x"01E0"
        -- >>> tab rx
    );
    -- the room by how far it leans up or down: ground (6), window (4), strip light (3), lamp (3)
    signal r_ry : t_r16 := (
        -- <<< tab ry
        x"1C30", x"1C30", x"1C30", x"1C30", x"1C30", x"1C30", x"1C30", x"1C30", x"1C30", x"1C30", x"1C30", x"1C30", x"1830", x"1830", x"1830", x"1830",
        x"1830", x"1430", x"1430", x"1430", x"1430", x"1430", x"1030", x"1030", x"1030", x"1030", x"1030", x"1030", x"1030", x"1028", x"1028", x"1028",
        x"1020", x"1020", x"1018", x"1010", x"1408", x"1408", x"1400", x"1400", x"1400", x"1800", x"1800", x"1800", x"1800", x"1C00", x"1C00", x"1C00",
        x"1C00", x"1C00", x"1C00", x"1C00", x"1C00", x"1C00", x"1C00", x"1C00", x"1C00", x"1C00", x"1C00", x"1C00", x"1C00", x"1C00", x"1C00", x"1C00",
        x"1C00", x"1C00", x"1C00", x"1C00", x"2000", x"2000", x"2000", x"2000", x"2000", x"2000", x"2000", x"2000", x"2000", x"2400", x"2400", x"2400",
        x"2400", x"2400", x"2400", x"2400", x"2800", x"2800", x"2800", x"2800", x"2800", x"2C00", x"2C00", x"2C00", x"2C00", x"2C00", x"2C00", x"3000",
        x"3000", x"3000", x"3000", x"3000", x"3400", x"3400", x"3400", x"3400", x"3400", x"3800", x"3800", x"3800", x"3800", x"3800", x"3800", x"3C00",
        x"3C00", x"3C00", x"3C00", x"3C00", x"3C00", x"4000", x"4000", x"4000", x"4000", x"4000", x"4000", x"4000", x"4400", x"4400", x"4400", x"4400",
        x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00",
        x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00", x"6C00",
        x"6C00", x"6C00", x"6C00", x"6800", x"6800", x"6800", x"6800", x"6800", x"6800", x"6800", x"6408", x"6410", x"6418", x"6418", x"6420", x"6428",
        x"6028", x"6028", x"6030", x"6030", x"6030", x"5C30", x"5C30", x"5C30", x"5CF0", x"59F0", x"5AF0", x"5BB0", x"5BF0", x"57F0", x"57F0", x"57F0",
        x"57B0", x"53B0", x"53B0", x"53B0", x"53B0", x"4FB0", x"4FB0", x"4FB0", x"4FB0", x"4BB0", x"4B70", x"4B70", x"4B70", x"4770", x"4770", x"4770",
        x"4770", x"4370", x"4370", x"4330", x"3F30", x"3DF0", x"3CB0", x"3CB0", x"38B0", x"38B0", x"38F0", x"3A70", x"36F1", x"36F2", x"36F4", x"36F5",
        x"32F6", x"32F6", x"32F6", x"32F6", x"2EF6", x"2EB6", x"2EB6", x"2EB6", x"2EB6", x"2AB6", x"2AB6", x"2AB6", x"2AB6", x"2AB6", x"2676", x"2675",
        x"2674", x"2673", x"2671", x"2670", x"2270", x"2230", x"21B0", x"20F0", x"2070", x"2030", x"2030", x"2030", x"1C30", x"1C30", x"1C30", x"1C30"
        -- >>> tab ry
    );
    -- the own scene's balloons: how deep a place lies inside the outline of a ball, a heart, a star (5 bits each); 16 rows, 16 columns from the middle
    signal r_sd : t_pm := (
        -- <<< tab sd
        x"0002", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0004", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0407", x"0002", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"1809", x"1804", x"1400", x"1000", x"0800", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"300B", x"2C07", x"2C02", x"2400", x"2000", x"1400", x"0C00", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"440D", x"4409", x"4044", x"3C60", x"3480", x"28A0", x"2080", x"1460", x"0420", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"5C30", x"58AB", x"54E6", x"5122", x"4940", x"3D60", x"3140", x"2500", x"14C0", x"0860", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"70D2", x"712D", x"6D89", x"65E4", x"5E00", x"5200", x"4600", x"35C0", x"2560", x"1500", x"0480", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"7D74", x"7DD0", x"7E2B", x"7A86", x"72C2", x"66C0", x"56A0", x"4660", x"3600", x"2580", x"1100", x"0060", x"0000", x"0000", x"0000", x"0000",
        x"7E17", x"7E52", x"7ECD", x"7F29", x"7F64", x"7780", x"6760", x"5700", x"4680", x"3200", x"2160", x"0CC0", x"0020", x"0000", x"0000", x"0000",
        x"7ED9", x"7EF4", x"7F50", x"7FCB", x"7FE6", x"7FE4", x"77E3", x"67A3", x"5302", x"3E61", x"29C0", x"1520", x"0060", x"0000", x"0000", x"0000",
        x"7F9B", x"7FB7", x"7FF2", x"7FED", x"7FEA", x"7FE9", x"7FE9", x"73E8", x"5F67", x"4AC6", x"3606", x"2165", x"08A4", x"0003", x"0003", x"0002",
        x"7FFE", x"7FF9", x"7FF4", x"7FF0", x"7FEF", x"7FEE", x"7FEE", x"7FED", x"6BAC", x"52EB", x"3E2B", x"296A", x"10C9", x"0007", x"0003", x"0000",
        x"7FFF", x"7FFB", x"7FF7", x"7FF5", x"7FF4", x"7FF4", x"7FF3", x"7FF2", x"7391", x"5AF1", x"462E", x"2D6A", x"18A6", x"0003", x"0000", x"0000",
        x"7FFF", x"7FFE", x"7FFB", x"7FFA", x"7FF9", x"7FF9", x"7FF8", x"7FF5", x"7771", x"62AE", x"4A0A", x"3146", x"1CA3", x"0400", x"0000", x"0000",
        x"7FFF", x"7FFF", x"7FFF", x"7FFF", x"7FFC", x"7FF8", x"7FF5", x"7F91", x"7AED", x"666A", x"4DC6", x"3503", x"1C60", x"0400", x"0000", x"0000",
        x"7FFF", x"7FFF", x"7FFF", x"7FFC", x"7FF8", x"7FF5", x"7F91", x"7EED", x"7E6A", x"65E6", x"4D63", x"34C0", x"1C20", x"0800", x"0000", x"0000",
        x"7FFF", x"7FFF", x"7FFD", x"7FF8", x"7FF5", x"7F91", x"7EED", x"7E6A", x"79E6", x"6562", x"4CE0", x"3440", x"1C00", x"0400", x"0000", x"0000",
        x"7FFE", x"7FFF", x"7FFE", x"7FF9", x"7F94", x"7EEF", x"7E6A", x"7DE6", x"7562", x"60E0", x"4860", x"3000", x"1C00", x"0400", x"0000", x"0000",
        x"7FF9", x"7FFB", x"7FFE", x"7F9A", x"7EF5", x"7E70", x"7DEB", x"7D66", x"70E0", x"5860", x"4400", x"2C00", x"1800", x"0000", x"0000", x"0000",
        x"7FF4", x"7FF7", x"7F99", x"7EFB", x"7E76", x"7DF1", x"7D6C", x"7CE6", x"6861", x"5000", x"3C00", x"2800", x"1000", x"0000", x"0000", x"0000",
        x"7FF0", x"7F92", x"7EF5", x"7E77", x"7DF7", x"7D72", x"7CEC", x"7067", x"5C02", x"4800", x"3400", x"2000", x"0800", x"0000", x"0000", x"0000",
        x"7F8B", x"7EEE", x"7E70", x"7DF2", x"7D75", x"7CF2", x"746D", x"6408", x"5003", x"3C00", x"2800", x"1400", x"0000", x"0000", x"0000", x"0000",
        x"7EE7", x"7E69", x"7DEB", x"7D6E", x"7CF0", x"7473", x"640E", x"5409", x"4404", x"3000", x"2000", x"0C00", x"0000", x"0000", x"0000", x"0000",
        x"7E62", x"7DE4", x"7D67", x"78E9", x"706C", x"640E", x"540F", x"440A", x"3405", x"2400", x"1000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"71E0", x"7160", x"6CE2", x"6465", x"5C07", x"5009", x"440C", x"340B", x"2406", x"1401", x"0400", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"5D60", x"58E0", x"5460", x"5000", x"4802", x"3C05", x"3007", x"240A", x"1407", x"0801", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"44E0", x"4460", x"4000", x"3C00", x"3400", x"2800", x"2003", x"1405", x"0407", x"0002", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"3020", x"2C00", x"2C00", x"2400", x"2000", x"1400", x"0C00", x"0001", x"0003", x"0003", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"1800", x"1800", x"1400", x"1000", x"0800", x"0000", x"0000", x"0000", x"0000", x"0001", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0400", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- >>> tab sd
    );

    ---------------------------------------------------------------------------
    -- The processor's program and numbers. An instruction: ld, add, sub = the accumulator and a number; mul = accumulator (unsigned) x number / 65536;
    -- shr n; st; jmp, jn (if negative), jp (if not). <in = a number from outside, >out = one handed out, name[x] = with the index register
    --
    --| .in  k1 0
    --| .in  k2 1
    --| .in  k3 2
    --| .in  k4 3
    --| .in  k5 4
    --| .in  k6 5
    --| .in  sw 6                ; bit 15: S7 (one foil), 14: S8 (welded), 13: S9 (rainbow)
    --| .in  p12 7
    --| .in  n 8                 ; cells counted beyond the line, 0 .. 512
    --| .in  en 9                ; how many are "enough": 512, 256, 128 (1080, 720, SD)
    --| .in  cls 10              ; bits 1 .. 0: 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480; bits 8 .. 6: a cell's width / 4
    --| .in  ft 11               ; 8192 x sixtieths of a second in a field (1 or 2)
    --| .in  lst 12              ; below 0: the last line of a row of cells, or no picture
    --| .in  own 13              ; below 0: the painter is busy; else 16 (256 - the first cell's middle), across
    --| .in  cl 14               ; a byte x 256 from page 1, then on to the next one
    --| .in  rh 15               ; 32 x a cell's height
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out b 8 0
    --| .out sh 7 4
    --| .out cam 7 3
    --| .out oy 7 0
    --| .out ox 6 4
    --| .out xl 7 2              ; the index, all four bits
    --| .out ra 7 1              ; where <cl reads
    --| .out ta 6 3              ; where a table is written: 0 profile, 1024 by place within a tone, 2048 palette
    --| .out tl 6 2              ; held back for the next word: the last one, the one before
    --| .out tw 6 1              ; a word for the table, on to the next (the profile waits for tv)
    --| .out tv 5 2              ; the profile's second half, on to the next
    --| .out nt 6 0              ; tones: 8 n + n - 1
    --| .out gk 5 4              ; pixels a tone
    --| .out tu 5 3              ; the room's place, 65536 = once round
    --| .out gs 5 1              ; the slow bend
    --| .out gc 5 0              ; the crumple
    --| .out sl 4 3              ; how far the balloons swell
    --| .out tb 4 2              ; the breath
    --| .out ph 4 1              ; the painter: how bright
    --| .out pi 4 0              ;   across: where the row starts, then a cell's step
    --| .out pj 3 2              ;   the same down, a quarter as fine; and steps on
    --| .out go 3 1              ;   the shape, and go
    --| .out fo 3 0              ; rainbow foil: which foil
    --|
    --| ; time in sixtieths of a second; the globes of the Osc picture drift with it
    --| start:  ld   <ft
    --|         shr  13
    --|         add  fc
    --|         st   fc
    --|         st   >ox
    --|         shr  2
    --|         st   >oy
    --|
    --| ; knobs, 32 a count: a held one follows once it is 4 or more counts away. h = K1 .. K6, the switches, P12
    --|         ld   c7
    --| hold:   st   xv
    --|         st   >xl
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
    --| ; too much beyond the dark one, beyond the light one (then out), too little beyond the dark one, the light one, a step further in (then in).
    --| ; A step that repeats doubles
    --|         ld   ph
    --|         shr  14
    --|         st   >x                  ; bit 0: which bound, bit 1: in
    --|         ld   <n
    --|         sub  <en
    --|         st   t
    --|         ld   ph
    --|         jn   lin
    --|         ld   t
    --|         jn   lno
    --|         ld   tg[b]
    --|         sub  st[x]
    --|         st   tg[b]
    --|         sub  c2048
    --|         jp   lyes
    --|         ld   c2048
    --|         st   tg[b]
    --|         jmp  lno
    --| lin:    ld   t
    --|         add  <n
    --|         jp   lno
    --|         ld   tg
    --|         add  tg+1
    --|         add  st[x]
    --|         sub  cmax                ; never closer together than 0.21
    --|         jp   lno
    --|         ld   tg[b]
    --|         add  st[x]
    --|         st   tg[b]
    --| lyes:   ld   st[x]
    --|         sub  c4096
    --|         jp   lnext
    --|         ld   st[x]
    --|         add  st[x]
    --|         jmp  lset
    --| lno:    ld   c512
    --| lset:   st   st[x]
    --| lnext:  ld   ph                  ; the line for the next count
    --|         add  cmid
    --|         st   ph
    --|         shr  14
    --|         st   >x
    --|         ld   ph
    --|         jn   lin2
    --|         ld   tg[b]
    --|         jmp  lthr
    --| lin2:   ld   tg[b]
    --|         add  st[x]
    --| lthr:   st   >thr
    --|
    --| ; the bounds in use ease toward them
    --|         ld   tg
    --|         sub  us
    --|         shr  3
    --|         add  us
    --|         st   us
    --|         ld   tg+1
    --|         sub  us+1
    --|         shr  3
    --|         add  us+1
    --|         st   us+1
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
    --| ; smoothing: r+1 = 1/step, 4096 = 1: sm0 at K5 = 0, sm1 more at 100 %, with the square of the knob. K5 glides
    --|         ld   h+4
    --|         sub  e5
    --|         shr  2
    --|         add  e5
    --|         st   e5
    --|         ld   <cls
    --|         st   >x
    --|         ld   e5
    --|         mul  e5
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         mul  sm1[x]
    --|         add  sm0[x]
    --|         st   r+1
    --|         sub  c4096
    --|         st   >sh                 ; delay across: 16 (1/step - 1) pixels
    --|
    --| ; y = 2^27 / r, twice: one step of Newton's a field, y (2 - r y)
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
    --| nw1:    ld   xv
    --|         sub  one
    --|         jp   nw
    --|         ld   y+1
    --|         add  c256
    --|         st   >b
    --|         ld   h+5                 ; camera strength; the gain is 0 with it
    --|         st   >cam
    --|         sub  c512
    --|         jn   gain
    --|         ld   y
    --|         jmp  gain1
    --| gain:   ld   zero
    --| gain1:  st   >g
    --|
    --| ; the air glides
    --|         ld   h+7
    --|         sub  air
    --|         shr  3
    --|         add  air
    --|         st   air
    --|
    --| ; K2: from the middle to the right the room turns, to the left it swings
    --|         ld   zero
    --|         st   pv+4
    --|         st   pv+5
    --|         ld   one
    --|         st   >x
    --|         ld   h+1
    --|         sub  cmid
    --|         jp   tu1
    --|         st   t
    --|         ld   zero
    --|         st   >x
    --|         sub  t
    --| tu1:    sub  cdead
    --|         jn   tu2
    --|         st   t
    --|         add  t
    --|         st   t
    --|         mul  ckb
    --|         add  cka
    --|         st   v
    --|         ld   t
    --|         mul  v
    --|         st   pv+4[b]
    --|
    --| ; seven phases p, 65536 = a turn: four of the own scene, the room's swing, the room's turn, the breath. s = sin p, 32763 = 1
    --| tu2:    ld   c6
    --| sine:   st   xv
    --|         st   >xl
    --|         ld   <ft
    --|         mul  pv[x]
    --|         add  p[x]
    --|         st   p[x]
    --|         jp   sine1
    --|         add  c8000
    --| sine1:  st   t                   ; u = t / 32768 along half a turn
    --|         ld   c7fff
    --|         sub  t
    --|         st   q
    --|         ld   t
    --|         add  t
    --|         mul  q                   ; u (1 - u), 32768 = 1
    --|         st   q
    --|         add  q
    --|         st   q
    --|         add  q
    --|         st   q                   ; v = 4 u (1 - u): the sine is close to v (3/4 + v/4)
    --|         mul  q
    --|         st   t
    --|         ld   q
    --|         shr  1
    --|         add  q
    --|         add  t
    --|         shr  1
    --|         st   s[x]
    --|         ld   p[x]
    --|         jp   sine2
    --|         ld   zero
    --|         sub  s[x]
    --|         st   s[x]
    --| sine2:  ld   xv
    --|         sub  one
    --|         jp   sine
    --|         ld   cswg
    --|         mul  s+4
    --|         add  p+5
    --|         st   >tu
    --|         ld   p+6
    --|         st   >tb
    --| ; what follows from the air alone: eleven laws, five points each, straight between them
    --| laws:   ld   <lst                ; breathing: a quarter more, a quarter less, in and out
    --|         add  <lst
    --|         st   t
    --|         ld   t
    --|         jp   laws2
    --|         ld   s+6
    --|         shr  2
    --|         add  air
    --|         jp   laws3
    --|         ld   zero
    --| laws3:  sub  c7fff
    --|         jn   laws4
    --|         ld   zero
    --| laws4:  add  c7fff
    --|         jmp  laws5
    --| laws2:  ld   air
    --| laws5:  st   ae5
    --|         add  ae5
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   q                   ; 65536 = from one point to the next
    --|         ld   ae5
    --|         shr  13
    --|         st   t
    --|         add  t
    --|         add  aclaw
    --|         st   u
    --|         ld   c9
    --|         jmp  laws1
    --| .page 0
    --| .data
    --| zero:   0
    --| lw:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0       ; what follows from the air: see claw
    --| one:    1
    --| two:    2
    --| four:   4
    --| z1:     2
    --| z4:     0
    --| sg:     -1
    --| kb:     10240, 12289, 8706, 11264, 9217, 8194, 12800, 9729, 10754, 11776, 9217, 8706       ; balloons: 256 x (cells x 758 / radius) + shape
    --| ad:     1280
    --| ae:     2048
    --| kt:     0
    --| ph:     0
    --| xb:     603, 4489, 6585, 8308, 12123, 14217, 16057, 19828, 21851, 23689, 27577, 29556       ; 16 x place across, but the last eight bits: how bright
    --| fc:     0
    --| e5:     17664
    --| air:    20288
    --| ae5:    20288
    --| yb:     900, 10833, 20766, 6860, 16793, 2886, 12820, 22753, 8846, 18780, 4873, 14806       ; 16 x place down
    --| xv:     0
    --| i:      0
    --| t:      0
    --| q:      0
    --| xo:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| u:      0
    --| v:      0
    --| w:      0
    --| dw:     0
    --| yo:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| amk:    0
    --| f8:     0
    --| f9:     0
    --| cf:     0
    --| dr:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| fd:     0
    --| fk:     0
    --| rlen:   0
    --| x1:     0
    --| p:      0, 16384, -10536, 5000, 0, 9000, 0       ; phases
    --| f1:     0
    --| s:      0, 0, 0, 0, 0, 0, 0       ; their sines
    --| ge:     0
    --| pv:     696, 976, 800, 880, 0, 0, -1600       ; 8 x what they add in a sixtieth
    --| hw:     0
    --| cset:   2304, 7698, 10020, 15414, 20040, 24666, 30060, 35454       ; sets: address / 2 of the foil when there is one, of the first one
    --| rn:     16145, 11738, 8803, 7084, 5877       ; 35226 / tones, but the last six bits: 8 n + n - 1
    --| nl:     0
    --| sd:     0
    --| mone:   -1
    --| q5:     1280, 640, 427, 320, 256       ; 256 x 5 / (tones - 1)
    --| c6:     6
    --| c7:     7
    --| c9:     9
    --| h:      16368, 9824, 17024, 2048, 17664, 32736, 0, 20288       ; held knobs: K1 .. K6, the switches, P12
    --| st:     512, 512, 512, 512
    --| sm1:    17576, 11444, 8643, 7783       ; one over the step x 4096 at 100 %, less
    --| sm0:    6652, 5472, 4997, 4874       ; what it is at 0
    --| kg2:    8640, 2592, 8763       ; how fast a ramp goes on to the shine
    --| c10:    10
    --| kw0:    -15565, -13697, -15565       ; how far it is to the foil's own colour
    --| c11:    11
    --| cb:     0, 0, 0
    --| c15:    15
    --| cc:     0, 0, 0
    --| c32:    32
    --| dd:     0, 0, 0
    --| c64:    64
    --| de:     0, 0, 0
    --| c128:   128
    --| kt0:    0, -24
    --| rl0:    64, 16
    --| fk0:    16384, 65535
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| r:      23000, 8192
    --| y:      5836, 16384
    --| c256:   256
    --| c512:   512
    --| c896:   896
    --| c1024:  1024
    --| c1280:  1280
    --| c2048:  2048
    --| cnear:  2281
    --| cnear2: 4258
    --| c4096:  4096
    --| c24576: 24576
    --| cmax:   25952
    --| cmid:   16384
    --| c8000:  16#8000#
    --| c7fff:  16#7FFF#
    --| cspn:   23840
    --| cfull:  32256
    --| cdead:  960
    --| cka:    3677
    --| ckb:    11735
    --| cswg:   35332
    --| c30p:   19661
    --| c35p:   22938
    --| c3277:  3277
    --| c6554:  6554
    --| c12955: 12955
    --| cg1:    11320
    --| cfh:    43400
    --| cseg:   21479
    --| cg1i:   26410
    --| cge:    1248
    --| csh:    27416
    --| aclaw:  @claw
    --| ahue:   @chue+72
    --| awht:   @cols+69
    --| aclin:  @clin
    --| .page 2
    --| laws1:  st   xv
    --|         st   >xl
    --|         ld   u
    --|         st   >ra
    --|         add  c10
    --|         st   u
    --|         ld   <cl
    --|         shr  8
    --|         add  <cl
    --|         st   v
    --|         ld   <cl
    --|         shr  8
    --|         add  <cl
    --|         sub  v
    --|         st   t
    --|         ld   q
    --|         mul  t
    --|         add  v
    --|         st   lw[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   laws1
    --|         ld   lw+9
    --|         st   >sl
    --|         ld   lw+6
    --|         st   >gs
    --|         ld   h+2                 ; creases: K3
    --|         add  h+2
    --|         mul  lw+4
    --|         st   amk
    --|         ld   h+2                 ; its upper half: on tight foil too
    --|         add  h+2
    --|         add  c8000
    --|         jn   crs
    --|         mul  ae5
    --|         add  amk
    --|         st   amk
    --| crs:    ld   h+2
    --|         mul  c30p
    --|         add  h+2
    --|         add  c35p
    --|         mul  lw+7
    --|         st   >gc
    --|
    --| ; tones and foil; whatever is new starts the tables over, colours first
    --|         ld   h
    --|         mul  c10
    --|         st   z1                  ; tones - 2
    --|         st   >xl
    --|         ld   rn[x]
    --|         st   >nt
    --|         mul  <cls
    --|         st   >gk
    --|         ld   h+3
    --|         shr  12
    --|         st   z4
    --|         st   >fo
    --|         add  rn[x]
    --|         add  <sw
    --|         st   t
    --|         ld   t
    --|         sub  sg
    --|         jn   new
    --|         sub  one
    --|         jn   same
    --| new:    ld   t
    --|         st   sg
    --|         ld   c1280
    --|         st   ad
    --| same:   ld   <sw
    --|         add  <sw
    --|         st   f8                  ; below 0: welded
    --|         add  f8
    --|         st   f9                  ; below 0: rainbow foil
    --|
    --| ; the own scene, if it is to be seen. X, Y (Y in halves) = where the first cell of a row lies in a balloon, 758 = its radius
    --|         ld   h+5
    --|         sub  cfull
    --|         jp   jobs
    --|         ld   <ft                 ; small ones go up faster
    --|         shr  7
    --|         st   u
    --|         shr  1
    --|         add  u
    --|         st   u
    --|         ld   c11
    --| own1:   st   i
    --|         st   >xl
    --|         ld   kb[x]
    --|         add  kb[x]
    --|         st   v
    --|         mul  <rh
    --|         st   dr[x]
    --|         ld   u
    --|         mul  kb[x]
    --|         st   t
    --|         ld   yb[x]
    --|         sub  t                   ; up
    --|         jp   own2
    --|         add  cspn
    --| own2:   st   yb[x]
    --|         mul  v
    --|         st   t
    --|         ld   kb[x]
    --|         shr  3
    --|         st   q
    --|         sub  t
    --|         sub  t
    --|         add  q
    --|         sub  dr[x]
    --|         st   yo[x]
    --|         ld   r+1                 ; reading the cells takes the smoothing's lag off again
    --|         shr  4
    --|         add  xb[x]
    --|         add  <own
    --|         mul  v
    --|         sub  q
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   xo[x]
    --|         ld   i
    --|         sub  one
    --|         jp   own1
    --| ; tables, a word after the other, as long as no picture is drawn: from ad = 0 on the profile (address = distance from the seam: half pixels up to
    --| ; 32, whole ones from there), 1024 by the place within a tone, 1152 by the distance from the seam above, 2048 the palette, ramp by ramp
    --| jobs:   ld   <lst
    --|         jp   rows
    --| jobs1:  ld   ad
    --|         st   >ta
    --|         sub  c256
    --|         jn   prof
    --|         sub  c896
    --|         jn   lean
    --|         sub  c128
    --|         jn   shad
    --|         ld   ad
    --|         sub  c2048
    --|         jn   pst
    --|         ld   ad
    --|         sub  ae
    --|         jn   rmp
    --|
    --| ; the next ramp: 64 steps for a tone's foil; rainbow foil: 16 for a hue, 16 for a tone's weld
    --| rset:   ld   kt
    --|         jn   rhue
    --|         sub  z1
    --|         sub  two
    --|         jn   rs1
    --|         ld   zero                ; no more tones: the profile, from the seam on
    --|         st   ad
    --|         st   hw
    --|         ld   four
    --|         st   nl
    --|         ld   c7fff               ; how much is left of the roundness, of the creases
    --|         st   x1
    --|         st   f1
    --|         ld   cg1i
    --|         st   ge
    --|         ld   f8
    --|         jp   jobs1
    --|         ld   c15
    --|         st   hw                  ; half pixels of weld
    --|         ld   c32
    --|         st   nl
    --|         jmp  jobs1
    --| rs1:    ld   z4
    --|         st   >xl
    --|         ld   <sw
    --|         jn   rs2
    --|         ld   cf                  ; many foils: spread over the tones
    --|         shr  8
    --|         st   t
    --|         add  t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         add  cset[x]
    --|         add  cset[x]
    --|         jmp  rs3
    --| rs2:    ld   cset[x]             ; one foil
    --|         shr  7
    --| rs3:    st   >ra
    --|         ld   z1
    --|         st   >xl
    --|         ld   cf
    --|         add  q5[x]
    --|         st   cf
    --|         ld   zero
    --|         st   >x
    --|         ld   fk
    --|         st   u
    --|         add  fd
    --|         st   fk
    --|         jmp  rs5
    --| rhue:   add  kt
    --|         add  kt
    --|         add  ahue
    --|         st   >ra
    --|         ld   two
    --|         st   >x
    --|         ld   cfh
    --|         st   u
    --| rs5:    ld   u
    --|         mul  kg2[x]
    --|         st   v
    --|         ld   u
    --|         mul  cg1
    --|         st   u
    --|         shr  2
    --|         st   dw
    --|         ld   u
    --|         shr  3
    --|         add  dw
    --|         add  kw0[x]
    --|         st   w                   ; below 0 until the foil's own colour is reached
    --|         ld   u
    --|         shr  1
    --|         add  c3277
    --|         st   q
    --|         ld   two                 ; Y, Cb, Cr
    --| rs6:    st   xv
    --|         st   >x
    --|         ld   <cl
    --|         st   cb[x]
    --|         ld   q
    --|         mul  cb[x]
    --|         st   cc[x]
    --|         ld   u
    --|         mul  cb[x]
    --|         st   dd[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   rs6
    --|         ld   kt
    --|         jp   rs7
    --|         ld   awht
    --|         st   >ra
    --| rs7:    ld   two
    --| rs8:    st   xv
    --|         st   >x
    --|         ld   <cl
    --|         sub  cb[x]
    --|         st   t
    --|         ld   v
    --|         mul  t
    --|         st   de[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   rs8
    --|         ld   ae
    --|         add  rlen
    --|         st   ae
    --|         ld   kt
    --|         add  one
    --|         st   kt
    --|
    --| ; a ramp's steps: written, and if there was still time for that, on to the next
    --| rmp:    ld   cc
    --|         st   >tl
    --|         ld   cc+1
    --|         st   >tl
    --|         ld   cc+2
    --|         add  cc+2
    --|         st   >tw
    --|         jmp  go3
    --| .page 1
    --| .data
    --| ; colours: Y / 2, Cb, Cr of the foil, then of its shine, six foils a set (a byte each)
    --| ; Party
    --| cols:   16#1205#, 16#FE40#, 16#0DF9#, 16#1D36#, 16#E86B#, 16#13ED#, 16#2527#, 16#276F#, 16#1014#
    --|         16#2BFD#, 16#4B6F#, 16#FD14#, 16#48C5#, 16#3A77#, 16#ED09#, 16#64BA#, 16#227E#, 16#F602#
    --| ; Champagne
    --|         16#0D01#, 16#0140#, 16#FB06#, 16#29F5#, 16#0F73#, 16#F50E#, 16#41ED#, 16#2076#, 16#F70B#
    --|         16#4DD8#, 16#1C77#, 16#ED09#, 16#60D9#, 16#137C#, 16#F303#, 16#74F4#, 16#077F#, 16#0000#
    --| ; Candy
    --|         16#2229#, 16#0D71#, 16#0D08#, 16#3E0E#, 16#4275#, 16#040C#, 16#56EB#, 16#3379#, 16#FA07#
    --|         16#5708#, 16#CA7B#, 16#01F6#, 16#6ECB#, 16#157E#, 16#FA01#, 16#7A01#, 16#067F#, 16#0000#
    --| ; Lagoon
    --|         16#090D#, 16#F738#, 16#1BE9#, 16#1D1F#, 16#DF6D#, 16#12E6#, 16#311E#, 16#C477#, 16#08E8#
    --|         16#440F#, 16#B67A#, 16#00F3#, 16#6007#, 16#CE7F#, 16#0000#, 16#7CFC#, 16#FB7F#, 16#0000#
    --| ; Ruby
    --|         16#05FF#, 16#082F#, 16#FB1B#, 16#10FA#, 16#2464#, 16#F822#, 16#1DF3#, 16#436F#, 16#F914#
    --|         16#2FEA#, 16#5577#, 16#F90A#, 16#4CE4#, 16#3F7B#, 16#FD05#, 16#6EF2#, 16#157F#, 16#0000#
    --| ; Jungle
    --|         16#08FE#, 16#F838#, 16#F8EA#, 16#19F7#, 16#E773#, 16#F5E8#, 16#31EC#, 16#D278#, 16#F4F5#
    --|         16#4FC2#, 16#F77B#, 16#ED00#, 16#5CBD#, 16#187D#, 16#F302#, 16#78E8#, 16#087F#, 16#0000#
    --| ; Midnight
    --|         16#0303#, 16#FF2A#, 16#11F9#, 16#0D17#, 16#0061#, 16#1DFE#, 16#193D#, 16#036B#, 16#1300#
    --|         16#3548#, 16#C374#, 16#0BF1#, 16#5529#, 16#AB7D#, 16#02FA#, 16#7B04#, 16#FC7F#, 16#0000#
    --| ; Chrome
    --|         16#0B02#, 16#FF3D#, 16#07FC#, 16#1D05#, 16#FD6B#, 16#06FC#, 16#3106#, 16#FC76#, 16#05FD#
    --|         16#4807#, 16#FC7F#, 16#0000#, 16#5F06#, 16#FC7F#, 16#0000#, 16#7504#, 16#FE7F#, 16#0000#
    --| ; rainbow foil: 24 hues
    --| chue:   16#48F5#, 16#4B44#, 16#0B51#, 16#4220#, 16#5342#, 16#3453#, 16#3F46#, 16#423B#, 16#4A2E#, 16#394C#, 16#183A#, 16#4B01#
    --|         16#3E47#, 16#E944#, 16#40D3#, 16#4D37#, 16#BF56#, 16#2CAD#, 16#5F12#, 16#A25E#, 16#FFA7#, 16#5EEC#, 16#B05F#, 16#D9BC#
    --|         16#61C8#, 16#CB65#, 16#BADC#, 16#6AAE#, 16#EE6F#, 16#A600#, 16#6BAA#, 16#1B61#, 16#B929#, 16#57CA#, 16#374F#, 16#DF42#
    --| ; dark lines on the seam and beside the weld, by half pixels
    --| clin:   16#1334#, 16#687F#, 16#7F7F#, 16#7F7F#, 16#7F7F#, 16#7E7C#, 16#766C#, 16#5D4C#, 16#3E39#, 16#404F#, 16#616F#, 16#787C#
    --|         16#7E7F#, 16#7F7F#, 16#7F7F#, 16#7F7F#
    --| ; laws of the air, at 0, 25, 50, 75, 100 % (low byte, high byte)
    --| claw:   16#5EFE#, 16#0CFF#, 16#BA00#, 16#6800#, 16#1701#     ; 9 swell: -418 -244 -70 104 279
    --|         16#A139#, 16#1128#, 16#5215#, 16#F90C#, 16#6B07#     ; 8 shadow: 14497 10257 5458 3065 1899
    --|         16#B770#, 16#AD40#, 16#0C1D#, 16#D208#, 16#0000#     ; 7 crumple: 28599 16301 7436 2002 0
    --|         16#A41E#, 16#E124#, 16#1F2A#, 16#5C30#, 16#9A37#     ; 6 slow bend: 7588 9185 10783 12380 13978
    --|         16#5C3F#, 16#8530#, 16#AE20#, 16#D710#, 16#0000#     ; 5 how dark the rim: 16220 12165 8110 4055 0
    --|         16#397F#, 16#4765#, 16#544B#, 16#6231#, 16#7017#     ; 4 creases: 32569 25927 19284 12642 6000
    --|         16#6C27#, 16#CA36#, 16#EB32#, 16#CF1C#, 16#71FD#     ; 3 lean 1: 10092 13770 12779 7119 -655
    --|         16#7308#, 16#951A#, 16#D734#, 16#3757#, 16#FF80#     ; 2 lean 0: 2163 6549 13271 22327 32767
    --|         16#8901#, 16#9D01#, 16#B801#, 16#DF01#, 16#1A01#     ; 1 1 / reach of the creases: 137 157 184 223 282
    --|         16#9205#, 16#F502#, 16#F301#, 16#8B01#, 16#5900#     ; 0 1 / roundness: 1170 501 243 139 89
    --| .code
    --| go3:    ld   <lst
    --|         jp   rows
    --|         ld   cc
    --|         add  dd
    --|         st   cc
    --|         ld   cc+1
    --|         add  dd+1
    --|         st   cc+1
    --|         ld   cc+2
    --|         add  dd+2
    --|         st   cc+2
    --|         ld   w
    --|         add  dw
    --|         st   w
    --|         jn   rmp1
    --|         sub  cseg                ; from the foil's colour toward its shine; then stay there
    --|         st   w
    --|         ld   de
    --|         st   dd
    --|         ld   de+1
    --|         st   dd+1
    --|         ld   de+2
    --|         st   dd+2
    --|         ld   zero
    --|         st   de
    --|         st   de+1
    --|         st   de+2
    --| rmp1:   ld   ad
    --|         add  one
    --|         st   ad
    --|         sub  ae
    --|         jn   rmp
    --|         jmp  rset
    --|
    --| ; the palette from the start
    --| pst:    ld   c2048
    --|         st   ad
    --|         st   >ta
    --|         st   ae
    --|         ld   zero
    --|         st   fd
    --|         ld   c128
    --|         st   cf
    --|         ld   f9
    --|         shr  15
    --|         st   >x
    --|         ld   kt0[b]              ; rainbow foil: 24 hues first
    --|         st   kt
    --|         ld   rl0[b]
    --|         st   rlen
    --|         ld   fk0[b]
    --|         st   fk
    --|         jn   rset
    --|         ld   <sw
    --|         jp   rset
    --|         ld   z1                  ; one foil: lighter from tone to tone
    --|         st   >xl
    --|         ld   rn[x]
    --|         add  rn[x]
    --|         mul  c12955
    --|         st   fd
    --|         shr  1
    --|         add  c6554
    --|         st   fk
    --|         jmp  rset
    --|
    --| ; the profile: how strong the creases are, small ones and large ones
    --| prof:   ld   f1
    --|         jp   prof2
    --|         ld   zero
    --|         st   >tl
    --|         st   >tw
    --|         jmp  prof3
    --| prof2:  shr  1
    --|         add  cmid
    --|         st   t
    --|         ld   f1
    --|         add  f1
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         mul  amk
    --|         st   t
    --|         add  t
    --|         st   >tl
    --|         mul  ge
    --|         st   t
    --|         add  t
    --|         st   >tw
    --| ; the weld, the light
    --| prof3:  ld   zero
    --|         sub  hw
    --|         st   >tl
    --|         jn   prof4
    --|         ld   x1                  ; the first quarter of the way up is darker
    --|         sub  c24576
    --|         jn   prof4
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         mul  lw+5
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         jmp  prof5
    --| prof4:  ld   c7fff
    --| prof5:  st   u
    --|         ld   ad
    --|         sub  nl
    --|         jp   prof6
    --|         ld   ad
    --|         add  aclin
    --|         st   >ra
    --|         ld   u
    --|         add  u
    --|         mul  <cl
    --|         st   u
    --| prof6:  ld   u
    --|         add  u
    --|         st   >tl
    --|
    --| ; how far it leans to the seam
    --| lean:   ld   x1
    --|         jn   lean1
    --|         mul  lw+3
    --|         add  lw+2
    --|         st   t
    --|         ld   x1
    --|         add  x1
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         jmp  lean2
    --| lean1:  ld   zero
    --| lean2:  st   u
    --|         ld   ad
    --|         sub  c256
    --|         jp   lean5
    --|         ld   u
    --|         st   >tv
    --|         ld   <lst
    --|         jp   rows
    --| ; half a pixel on; from 32 pixels a whole one
    --|         ld   hw
    --|         sub  one
    --|         jn   prof7
    --|         st   hw
    --|         jmp  next1
    --| prof7:  ld   ad
    --|         sub  c64
    --| prof8:  st   xv
    --|         ld   x1
    --|         jn   prof9
    --|         sub  lw
    --|         st   x1
    --| prof9:  ld   f1
    --|         jn   profa
    --|         sub  lw+1
    --|         st   f1
    --| profa:  ld   ge
    --|         mul  cge
    --|         st   t
    --|         ld   ge
    --|         sub  t
    --|         st   ge
    --|         ld   xv
    --|         jn   next1
    --|         ld   mone
    --|         jmp  prof8
    --| lean5:  ld   u
    --|         st   >tw
    --|         ld   <lst
    --|         jp   rows
    --|         ld   x1
    --|         sub  c256
    --|         st   x1
    --|         jmp  next
    --| ; the shadow a balloon throws on the lower one
    --| shad:   ld   sd
    --|         add  sd
    --|         st   >tw
    --|         ld   <lst
    --|         jp   rows
    --|         ld   sd
    --|         mul  lw+8
    --|         st   t
    --|         ld   sd
    --|         sub  t
    --|         st   sd
    --| next:   ld   ad
    --|         add  one
    --|         st   ad
    --|         jmp  jobs1
    --| next1:  ld   ad
    --|         add  one
    --|         st   ad
    --|         sub  c256
    --|         jn   jobs1
    --|         ld   c1024               ; done: from the seam again
    --|         st   ad
    --|         ld   c7fff
    --|         st   x1
    --|         ld   csh
    --|         st   sd
    --|         jmp  jobs1
    --|
    --| ; the picture: on the first line of every row of cells the painter gets the balloons that cross it
    --| rows:   ld   <lst
    --|         jn   rows
    --|         ld   c11
    --| row1:   st   i
    --|         st   >xl
    --|         ld   yo[x]
    --|         add  dr[x]
    --|         st   yo[x]
    --|         add  cnear
    --|         jn   row3
    --|         sub  cnear2
    --|         jp   row3
    --| row2:   ld   <own
    --|         jn   row2
    --|         ld   i
    --|         st   >x
    --|         ld   s[x]
    --|         shr  2
    --|         st   u                   ; it leans up to 1/8, and sways with it
    --|         ld   i
    --|         st   >xl
    --|         ld   yo[x]
    --|         add  c4096
    --|         shr  1
    --|         mul  u
    --|         add  xo[x]
    --|         st   >pi
    --|         ld   c1024
    --|         sub  xo[x]
    --|         mul  u
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         add  yo[x]
    --|         add  yo[x]
    --|         st   >pj
    --|         ld   kb[x]
    --|         add  kb[x]
    --|         mul  <cls
    --|         st   >pi
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         mul  u
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   >pj
    --|         ld   xb[x]
    --|         st   >ph
    --|         ld   kb[x]
    --|         st   >go
    --| row3:   ld   i
    --|         sub  one
    --|         jp   row1
    --| row4:   ld   <lst
    --|         jp   row4
    --|         jmp  rows
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"020B",  -- 000 start  ld   <ft
        x"501A",  -- 001        shr  13
        x"112C",  -- 002        add  fc
        x"812C",  -- 003        st   fc
        x"8250",  -- 004        st   >ox
        x"5004",  -- 005        shr  2
        x"8281",  -- 006        st   >oy
        x"019E",  -- 007        ld   c7
        x"813C",  -- 008 hold   st   xv
        x"8284",  -- 009        st   >xl
        x"0E00",  -- 010        ld   <k1[x]
        x"3DA0",  -- 011        sub  h[x]
        x"813E",  -- 012        st   t
        x"E010",  -- 013        jp   hold1
        x"00FF",  -- 014        ld   zero
        x"313E",  -- 015        sub  t
        x"31CB",  -- 016 hold1  sub  c128
        x"D014",  -- 017        jn   hold2
        x"0E00",  -- 018        ld   <k1[x]
        x"8DA0",  -- 019        st   h[x]
        x"013C",  -- 020 hold2  ld   xv
        x"310A",  -- 021        sub  one
        x"E008",  -- 022        jp   hold
        x"011F",  -- 023        ld   ph
        x"501C",  -- 024        shr  14
        x"8310",  -- 025        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 026        ld   <n
        x"3209",  -- 027        sub  <en
        x"813E",  -- 028        st   t
        x"011F",  -- 029        ld   ph
        x"D029",  -- 030        jn   lin
        x"013E",  -- 031        ld   t
        x"D03A",  -- 032        jn   lno
        x"05D2",  -- 033        ld   tg[b]
        x"3DA8",  -- 034        sub  st[x]
        x"85D2",  -- 035        st   tg[b]
        x"31DF",  -- 036        sub  c2048
        x"E034",  -- 037        jp   lyes
        x"01DF",  -- 038        ld   c2048
        x"85D2",  -- 039        st   tg[b]
        x"C03A",  -- 040        jmp  lno
        x"013E",  -- 041 lin    ld   t
        x"1208",  -- 042        add  <n
        x"E03A",  -- 043        jp   lno
        x"01D2",  -- 044        ld   tg
        x"11D3",  -- 045        add  tg+1
        x"1DA8",  -- 046        add  st[x]
        x"31E4",  -- 047        sub  cmax                ; never closer together than 0.21
        x"E03A",  -- 048        jp   lno
        x"05D2",  -- 049        ld   tg[b]
        x"1DA8",  -- 050        add  st[x]
        x"85D2",  -- 051        st   tg[b]
        x"0DA8",  -- 052 lyes   ld   st[x]
        x"31E2",  -- 053        sub  c4096
        x"E03C",  -- 054        jp   lnext
        x"0DA8",  -- 055        ld   st[x]
        x"1DA8",  -- 056        add  st[x]
        x"C03B",  -- 057        jmp  lset
        x"01DB",  -- 058 lno    ld   c512
        x"8DA8",  -- 059 lset   st   st[x]
        x"011F",  -- 060 lnext  ld   ph                  ; the line for the next count
        x"11E5",  -- 061        add  cmid
        x"811F",  -- 062        st   ph
        x"501C",  -- 063        shr  14
        x"8310",  -- 064        st   >x
        x"011F",  -- 065        ld   ph
        x"D045",  -- 066        jn   lin2
        x"05D2",  -- 067        ld   tg[b]
        x"C047",  -- 068        jmp  lthr
        x"05D2",  -- 069 lin2   ld   tg[b]
        x"1DA8",  -- 070        add  st[x]
        x"8308",  -- 071 lthr   st   >thr
        x"01D2",  -- 072        ld   tg
        x"31D4",  -- 073        sub  us
        x"5006",  -- 074        shr  3
        x"11D4",  -- 075        add  us
        x"81D4",  -- 076        st   us
        x"01D3",  -- 077        ld   tg+1
        x"31D5",  -- 078        sub  us+1
        x"5006",  -- 079        shr  3
        x"11D5",  -- 080        add  us+1
        x"81D5",  -- 081        st   us+1
        x"01E7",  -- 082        ld   c7fff
        x"31D4",  -- 083        sub  us
        x"31D5",  -- 084        sub  us+1
        x"813E",  -- 085        st   t
        x"500A",  -- 086        shr  5
        x"11D4",  -- 087        add  us
        x"8304",  -- 088        st   >low
        x"013E",  -- 089        ld   t
        x"5008",  -- 090        shr  4
        x"81D6",  -- 091        st   r
        x"013E",  -- 092        ld   t
        x"31D6",  -- 093        sub  r
        x"81D6",  -- 094        st   r
        x"01A4",  -- 095        ld   h+4
        x"312D",  -- 096        sub  e5
        x"5004",  -- 097        shr  2
        x"112D",  -- 098        add  e5
        x"812D",  -- 099        st   e5
        x"020A",  -- 100        ld   <cls
        x"8310",  -- 101        st   >x
        x"012D",  -- 102        ld   e5
        x"412D",  -- 103        mul  e5
        x"813E",  -- 104        st   t
        x"113E",  -- 105        add  t
        x"813E",  -- 106        st   t
        x"113E",  -- 107        add  t
        x"4DAC",  -- 108        mul  sm1[x]
        x"1DB0",  -- 109        add  sm0[x]
        x"81D7",  -- 110        st   r+1
        x"31E2",  -- 111        sub  c4096
        x"8290",  -- 112        st   >sh                 ; delay across: 16 (1/step - 1) pixels
        x"010A",  -- 113        ld   one
        x"813C",  -- 114 nw     st   xv
        x"8310",  -- 115        st   >x
        x"05D8",  -- 116        ld   y[b]
        x"45D6",  -- 117        mul  r[b]
        x"813E",  -- 118        st   t
        x"01E2",  -- 119        ld   c4096
        x"313E",  -- 120        sub  t
        x"813E",  -- 121        st   t
        x"113E",  -- 122        add  t
        x"813E",  -- 123        st   t
        x"113E",  -- 124        add  t
        x"813E",  -- 125        st   t
        x"113E",  -- 126        add  t
        x"813E",  -- 127        st   t
        x"05D8",  -- 128        ld   y[b]
        x"413E",  -- 129        mul  t
        x"813E",  -- 130        st   t
        x"113E",  -- 131        add  t
        x"813E",  -- 132        st   t
        x"113E",  -- 133        add  t
        x"85D8",  -- 134        st   y[b]
        x"31E2",  -- 135        sub  c4096
        x"E08B",  -- 136        jp   nw1
        x"01E2",  -- 137        ld   c4096
        x"85D8",  -- 138        st   y[b]
        x"013C",  -- 139 nw1    ld   xv
        x"310A",  -- 140        sub  one
        x"E072",  -- 141        jp   nw
        x"01D9",  -- 142        ld   y+1
        x"11DA",  -- 143        add  c256
        x"8301",  -- 144        st   >b
        x"01A5",  -- 145        ld   h+5                 ; camera strength; the gain is 0 with it
        x"8288",  -- 146        st   >cam
        x"31DB",  -- 147        sub  c512
        x"D097",  -- 148        jn   gain
        x"01D8",  -- 149        ld   y
        x"C098",  -- 150        jmp  gain1
        x"00FF",  -- 151 gain   ld   zero
        x"8302",  -- 152 gain1  st   >g
        x"01A7",  -- 153        ld   h+7
        x"312E",  -- 154        sub  air
        x"5006",  -- 155        shr  3
        x"112E",  -- 156        add  air
        x"812E",  -- 157        st   air
        x"00FF",  -- 158        ld   zero
        x"8184",  -- 159        st   pv+4
        x"8185",  -- 160        st   pv+5
        x"010A",  -- 161        ld   one
        x"8310",  -- 162        st   >x
        x"01A1",  -- 163        ld   h+1
        x"31E5",  -- 164        sub  cmid
        x"E0AA",  -- 165        jp   tu1
        x"813E",  -- 166        st   t
        x"00FF",  -- 167        ld   zero
        x"8310",  -- 168        st   >x
        x"313E",  -- 169        sub  t
        x"31EA",  -- 170 tu1    sub  cdead
        x"D0B5",  -- 171        jn   tu2
        x"813E",  -- 172        st   t
        x"113E",  -- 173        add  t
        x"813E",  -- 174        st   t
        x"41EC",  -- 175        mul  ckb
        x"11EB",  -- 176        add  cka
        x"814D",  -- 177        st   v
        x"013E",  -- 178        ld   t
        x"414D",  -- 179        mul  v
        x"8584",  -- 180        st   pv+4[b]
        x"019D",  -- 181 tu2    ld   c6
        x"813C",  -- 182 sine   st   xv
        x"8284",  -- 183        st   >xl
        x"020B",  -- 184        ld   <ft
        x"4D80",  -- 185        mul  pv[x]
        x"1D70",  -- 186        add  p[x]
        x"8D70",  -- 187        st   p[x]
        x"E0BE",  -- 188        jp   sine1
        x"11E6",  -- 189        add  c8000
        x"813E",  -- 190 sine1  st   t                   ; u = t / 32768 along half a turn
        x"01E7",  -- 191        ld   c7fff
        x"313E",  -- 192        sub  t
        x"813F",  -- 193        st   q
        x"013E",  -- 194        ld   t
        x"113E",  -- 195        add  t
        x"413F",  -- 196        mul  q                   ; u (1 - u), 32768 = 1
        x"813F",  -- 197        st   q
        x"113F",  -- 198        add  q
        x"813F",  -- 199        st   q
        x"113F",  -- 200        add  q
        x"813F",  -- 201        st   q                   ; v = 4 u (1 - u): the sine is close to v (3/4 + v/4)
        x"413F",  -- 202        mul  q
        x"813E",  -- 203        st   t
        x"013F",  -- 204        ld   q
        x"5002",  -- 205        shr  1
        x"113F",  -- 206        add  q
        x"113E",  -- 207        add  t
        x"5002",  -- 208        shr  1
        x"8D78",  -- 209        st   s[x]
        x"0D70",  -- 210        ld   p[x]
        x"E0D7",  -- 211        jp   sine2
        x"00FF",  -- 212        ld   zero
        x"3D78",  -- 213        sub  s[x]
        x"8D78",  -- 214        st   s[x]
        x"013C",  -- 215 sine2  ld   xv
        x"310A",  -- 216        sub  one
        x"E0B6",  -- 217        jp   sine
        x"01ED",  -- 218        ld   cswg
        x"417C",  -- 219        mul  s+4
        x"1175",  -- 220        add  p+5
        x"8228",  -- 221        st   >tu
        x"0176",  -- 222        ld   p+6
        x"8214",  -- 223        st   >tb
        x"020C",  -- 224 laws   ld   <lst                ; breathing: a quarter more, a quarter less, in and out
        x"120C",  -- 225        add  <lst
        x"813E",  -- 226        st   t
        x"013E",  -- 227        ld   t
        x"E0EF",  -- 228        jp   laws2
        x"017E",  -- 229        ld   s+6
        x"5004",  -- 230        shr  2
        x"112E",  -- 231        add  air
        x"E0EA",  -- 232        jp   laws3
        x"00FF",  -- 233        ld   zero
        x"31E7",  -- 234 laws3  sub  c7fff
        x"D0ED",  -- 235        jn   laws4
        x"00FF",  -- 236        ld   zero
        x"11E7",  -- 237 laws4  add  c7fff
        x"C0F0",  -- 238        jmp  laws5
        x"012E",  -- 239 laws2  ld   air
        x"812F",  -- 240 laws5  st   ae5
        x"112F",  -- 241        add  ae5
        x"813E",  -- 242        st   t
        x"113E",  -- 243        add  t
        x"813E",  -- 244        st   t
        x"113E",  -- 245        add  t
        x"813F",  -- 246        st   q                   ; 65536 = from one point to the next
        x"012F",  -- 247        ld   ae5
        x"501A",  -- 248        shr  13
        x"813E",  -- 249        st   t
        x"113E",  -- 250        add  t
        x"11F9",  -- 251        add  aclaw
        x"814C",  -- 252        st   u
        x"019F",  -- 253        ld   c9
        x"C200",  -- 254        jmp  laws1
        x"0000",  -- 255 zero   0
        x"0000",  -- 256 lw     0
        x"0000",  -- 257        0
        x"0000",  -- 258        0
        x"0000",  -- 259        0
        x"0000",  -- 260        0
        x"0000",  -- 261        0
        x"0000",  -- 262        0
        x"0000",  -- 263        0
        x"0000",  -- 264        0
        x"0000",  -- 265        0
        x"0001",  -- 266 one    1
        x"0002",  -- 267 two    2
        x"0004",  -- 268 four   4
        x"0002",  -- 269 z1     2
        x"0000",  -- 270 z4     0
        x"FFFF",  -- 271 sg     -1
        x"2800",  -- 272 kb     10240
        x"3001",  -- 273        12289
        x"2202",  -- 274        8706
        x"2C00",  -- 275        11264
        x"2401",  -- 276        9217
        x"2002",  -- 277        8194
        x"3200",  -- 278        12800
        x"2601",  -- 279        9729
        x"2A02",  -- 280        10754
        x"2E00",  -- 281        11776
        x"2401",  -- 282        9217
        x"2202",  -- 283        8706
        x"0500",  -- 284 ad     1280
        x"0800",  -- 285 ae     2048
        x"0000",  -- 286 kt     0
        x"0000",  -- 287 ph     0
        x"025B",  -- 288 xb     603
        x"1189",  -- 289        4489
        x"19B9",  -- 290        6585
        x"2074",  -- 291        8308
        x"2F5B",  -- 292        12123
        x"3789",  -- 293        14217
        x"3EB9",  -- 294        16057
        x"4D74",  -- 295        19828
        x"555B",  -- 296        21851
        x"5C89",  -- 297        23689
        x"6BB9",  -- 298        27577
        x"7374",  -- 299        29556
        x"0000",  -- 300 fc     0
        x"4500",  -- 301 e5     17664
        x"4F40",  -- 302 air    20288
        x"4F40",  -- 303 ae5    20288
        x"0384",  -- 304 yb     900
        x"2A51",  -- 305        10833
        x"511E",  -- 306        20766
        x"1ACC",  -- 307        6860
        x"4199",  -- 308        16793
        x"0B46",  -- 309        2886
        x"3214",  -- 310        12820
        x"58E1",  -- 311        22753
        x"228E",  -- 312        8846
        x"495C",  -- 313        18780
        x"1309",  -- 314        4873
        x"39D6",  -- 315        14806
        x"0000",  -- 316 xv     0
        x"0000",  -- 317 i      0
        x"0000",  -- 318 t      0
        x"0000",  -- 319 q      0
        x"0000",  -- 320 xo     0
        x"0000",  -- 321        0
        x"0000",  -- 322        0
        x"0000",  -- 323        0
        x"0000",  -- 324        0
        x"0000",  -- 325        0
        x"0000",  -- 326        0
        x"0000",  -- 327        0
        x"0000",  -- 328        0
        x"0000",  -- 329        0
        x"0000",  -- 330        0
        x"0000",  -- 331        0
        x"0000",  -- 332 u      0
        x"0000",  -- 333 v      0
        x"0000",  -- 334 w      0
        x"0000",  -- 335 dw     0
        x"0000",  -- 336 yo     0
        x"0000",  -- 337        0
        x"0000",  -- 338        0
        x"0000",  -- 339        0
        x"0000",  -- 340        0
        x"0000",  -- 341        0
        x"0000",  -- 342        0
        x"0000",  -- 343        0
        x"0000",  -- 344        0
        x"0000",  -- 345        0
        x"0000",  -- 346        0
        x"0000",  -- 347        0
        x"0000",  -- 348 amk    0
        x"0000",  -- 349 f8     0
        x"0000",  -- 350 f9     0
        x"0000",  -- 351 cf     0
        x"0000",  -- 352 dr     0
        x"0000",  -- 353        0
        x"0000",  -- 354        0
        x"0000",  -- 355        0
        x"0000",  -- 356        0
        x"0000",  -- 357        0
        x"0000",  -- 358        0
        x"0000",  -- 359        0
        x"0000",  -- 360        0
        x"0000",  -- 361        0
        x"0000",  -- 362        0
        x"0000",  -- 363        0
        x"0000",  -- 364 fd     0
        x"0000",  -- 365 fk     0
        x"0000",  -- 366 rlen   0
        x"0000",  -- 367 x1     0
        x"0000",  -- 368 p      0
        x"4000",  -- 369        16384
        x"D6D8",  -- 370        -10536
        x"1388",  -- 371        5000
        x"0000",  -- 372        0
        x"2328",  -- 373        9000
        x"0000",  -- 374        0
        x"0000",  -- 375 f1     0
        x"0000",  -- 376 s      0
        x"0000",  -- 377        0
        x"0000",  -- 378        0
        x"0000",  -- 379        0
        x"0000",  -- 380        0
        x"0000",  -- 381        0
        x"0000",  -- 382        0
        x"0000",  -- 383 ge     0
        x"02B8",  -- 384 pv     696
        x"03D0",  -- 385        976
        x"0320",  -- 386        800
        x"0370",  -- 387        880
        x"0000",  -- 388        0
        x"0000",  -- 389        0
        x"F9C0",  -- 390        -1600
        x"0000",  -- 391 hw     0
        x"0900",  -- 392 cset   2304
        x"1E12",  -- 393        7698
        x"2724",  -- 394        10020
        x"3C36",  -- 395        15414
        x"4E48",  -- 396        20040
        x"605A",  -- 397        24666
        x"756C",  -- 398        30060
        x"8A7E",  -- 399        35454
        x"3F11",  -- 400 rn     16145
        x"2DDA",  -- 401        11738
        x"2263",  -- 402        8803
        x"1BAC",  -- 403        7084
        x"16F5",  -- 404        5877
        x"0000",  -- 405 nl     0
        x"0000",  -- 406 sd     0
        x"FFFF",  -- 407 mone   -1
        x"0500",  -- 408 q5     1280
        x"0280",  -- 409        640
        x"01AB",  -- 410        427
        x"0140",  -- 411        320
        x"0100",  -- 412        256
        x"0006",  -- 413 c6     6
        x"0007",  -- 414 c7     7
        x"0009",  -- 415 c9     9
        x"3FF0",  -- 416 h      16368
        x"2660",  -- 417        9824
        x"4280",  -- 418        17024
        x"0800",  -- 419        2048
        x"4500",  -- 420        17664
        x"7FE0",  -- 421        32736
        x"0000",  -- 422        0
        x"4F40",  -- 423        20288
        x"0200",  -- 424 st     512
        x"0200",  -- 425        512
        x"0200",  -- 426        512
        x"0200",  -- 427        512
        x"44A8",  -- 428 sm1    17576
        x"2CB4",  -- 429        11444
        x"21C3",  -- 430        8643
        x"1E67",  -- 431        7783
        x"19FC",  -- 432 sm0    6652
        x"1560",  -- 433        5472
        x"1385",  -- 434        4997
        x"130A",  -- 435        4874
        x"21C0",  -- 436 kg2    8640
        x"0A20",  -- 437        2592
        x"223B",  -- 438        8763
        x"000A",  -- 439 c10    10
        x"C333",  -- 440 kw0    -15565
        x"CA7F",  -- 441        -13697
        x"C333",  -- 442        -15565
        x"000B",  -- 443 c11    11
        x"0000",  -- 444 cb     0
        x"0000",  -- 445        0
        x"0000",  -- 446        0
        x"000F",  -- 447 c15    15
        x"0000",  -- 448 cc     0
        x"0000",  -- 449        0
        x"0000",  -- 450        0
        x"0020",  -- 451 c32    32
        x"0000",  -- 452 dd     0
        x"0000",  -- 453        0
        x"0000",  -- 454        0
        x"0040",  -- 455 c64    64
        x"0000",  -- 456 de     0
        x"0000",  -- 457        0
        x"0000",  -- 458        0
        x"0080",  -- 459 c128   128
        x"0000",  -- 460 kt0    0
        x"FFE8",  -- 461        -24
        x"0040",  -- 462 rl0    64
        x"0010",  -- 463        16
        x"4000",  -- 464 fk0    16384
        x"FFFF",  -- 465        65535
        x"1000",  -- 466 tg     4096
        x"1000",  -- 467        4096
        x"1000",  -- 468 us     4096
        x"1000",  -- 469        4096
        x"59D8",  -- 470 r      23000
        x"2000",  -- 471        8192
        x"16CC",  -- 472 y      5836
        x"4000",  -- 473        16384
        x"0100",  -- 474 c256   256
        x"0200",  -- 475 c512   512
        x"0380",  -- 476 c896   896
        x"0400",  -- 477 c1024  1024
        x"0500",  -- 478 c1280  1280
        x"0800",  -- 479 c2048  2048
        x"08E9",  -- 480 cnear  2281
        x"10A2",  -- 481 cnear2 4258
        x"1000",  -- 482 c4096  4096
        x"6000",  -- 483 c24576 24576
        x"6560",  -- 484 cmax   25952
        x"4000",  -- 485 cmid   16384
        x"8000",  -- 486 c8000  16#8000#
        x"7FFF",  -- 487 c7fff  16#7FFF#
        x"5D20",  -- 488 cspn   23840
        x"7E00",  -- 489 cfull  32256
        x"03C0",  -- 490 cdead  960
        x"0E5D",  -- 491 cka    3677
        x"2DD7",  -- 492 ckb    11735
        x"8A04",  -- 493 cswg   35332
        x"4CCD",  -- 494 c30p   19661
        x"599A",  -- 495 c35p   22938
        x"0CCD",  -- 496 c3277  3277
        x"199A",  -- 497 c6554  6554
        x"329B",  -- 498 c12955 12955
        x"2C38",  -- 499 cg1    11320
        x"A988",  -- 500 cfh    43400
        x"53E7",  -- 501 cseg   21479
        x"672A",  -- 502 cg1i   26410
        x"04E0",  -- 503 cge    1248
        x"6B18",  -- 504 csh    27416
        x"0188",  -- 505 aclaw  @claw
        x"0168",  -- 506 ahue   @chue+72
        x"0045",  -- 507 awht   @cols+69
        x"0168",  -- 508 aclin  @clin
        others => x"0000"
        -- >>>
    );
    signal r_p2 : t_r16 := (   -- the program's second part
        -- <<< page 2 of the program
        x"813C",  -- 512 laws1  st   xv
        x"8284",  -- 513        st   >xl
        x"014C",  -- 514        ld   u
        x"8282",  -- 515        st   >ra
        x"11B7",  -- 516        add  c10
        x"814C",  -- 517        st   u
        x"020E",  -- 518        ld   <cl
        x"5010",  -- 519        shr  8
        x"120E",  -- 520        add  <cl
        x"814D",  -- 521        st   v
        x"020E",  -- 522        ld   <cl
        x"5010",  -- 523        shr  8
        x"120E",  -- 524        add  <cl
        x"314D",  -- 525        sub  v
        x"813E",  -- 526        st   t
        x"013F",  -- 527        ld   q
        x"413E",  -- 528        mul  t
        x"114D",  -- 529        add  v
        x"8D00",  -- 530        st   lw[x]
        x"013C",  -- 531        ld   xv
        x"310A",  -- 532        sub  one
        x"E200",  -- 533        jp   laws1
        x"0109",  -- 534        ld   lw+9
        x"8218",  -- 535        st   >sl
        x"0106",  -- 536        ld   lw+6
        x"8222",  -- 537        st   >gs
        x"01A2",  -- 538        ld   h+2                 ; creases: K3
        x"11A2",  -- 539        add  h+2
        x"4104",  -- 540        mul  lw+4
        x"815C",  -- 541        st   amk
        x"01A2",  -- 542        ld   h+2                 ; its upper half: on tight foil too
        x"11A2",  -- 543        add  h+2
        x"11E6",  -- 544        add  c8000
        x"D225",  -- 545        jn   crs
        x"412F",  -- 546        mul  ae5
        x"115C",  -- 547        add  amk
        x"815C",  -- 548        st   amk
        x"01A2",  -- 549 crs    ld   h+2
        x"41EE",  -- 550        mul  c30p
        x"11A2",  -- 551        add  h+2
        x"11EF",  -- 552        add  c35p
        x"4107",  -- 553        mul  lw+7
        x"8221",  -- 554        st   >gc
        x"01A0",  -- 555        ld   h
        x"41B7",  -- 556        mul  c10
        x"810D",  -- 557        st   z1                  ; tones - 2
        x"8284",  -- 558        st   >xl
        x"0D90",  -- 559        ld   rn[x]
        x"8241",  -- 560        st   >nt
        x"420A",  -- 561        mul  <cls
        x"8230",  -- 562        st   >gk
        x"01A3",  -- 563        ld   h+3
        x"5018",  -- 564        shr  12
        x"810E",  -- 565        st   z4
        x"8209",  -- 566        st   >fo
        x"1D90",  -- 567        add  rn[x]
        x"1206",  -- 568        add  <sw
        x"813E",  -- 569        st   t
        x"013E",  -- 570        ld   t
        x"310F",  -- 571        sub  sg
        x"D23F",  -- 572        jn   new
        x"310A",  -- 573        sub  one
        x"D243",  -- 574        jn   same
        x"013E",  -- 575 new    ld   t
        x"810F",  -- 576        st   sg
        x"01DE",  -- 577        ld   c1280
        x"811C",  -- 578        st   ad
        x"0206",  -- 579 same   ld   <sw
        x"1206",  -- 580        add  <sw
        x"815D",  -- 581        st   f8                  ; below 0: welded
        x"115D",  -- 582        add  f8
        x"815E",  -- 583        st   f9                  ; below 0: rainbow foil
        x"01A5",  -- 584        ld   h+5
        x"31E9",  -- 585        sub  cfull
        x"E278",  -- 586        jp   jobs
        x"020B",  -- 587        ld   <ft                 ; small ones go up faster
        x"500E",  -- 588        shr  7
        x"814C",  -- 589        st   u
        x"5002",  -- 590        shr  1
        x"114C",  -- 591        add  u
        x"814C",  -- 592        st   u
        x"01BB",  -- 593        ld   c11
        x"813D",  -- 594 own1   st   i
        x"8284",  -- 595        st   >xl
        x"0D10",  -- 596        ld   kb[x]
        x"1D10",  -- 597        add  kb[x]
        x"814D",  -- 598        st   v
        x"420F",  -- 599        mul  <rh
        x"8D60",  -- 600        st   dr[x]
        x"014C",  -- 601        ld   u
        x"4D10",  -- 602        mul  kb[x]
        x"813E",  -- 603        st   t
        x"0D30",  -- 604        ld   yb[x]
        x"313E",  -- 605        sub  t                   ; up
        x"E260",  -- 606        jp   own2
        x"11E8",  -- 607        add  cspn
        x"8D30",  -- 608 own2   st   yb[x]
        x"414D",  -- 609        mul  v
        x"813E",  -- 610        st   t
        x"0D10",  -- 611        ld   kb[x]
        x"5006",  -- 612        shr  3
        x"813F",  -- 613        st   q
        x"313E",  -- 614        sub  t
        x"313E",  -- 615        sub  t
        x"113F",  -- 616        add  q
        x"3D60",  -- 617        sub  dr[x]
        x"8D50",  -- 618        st   yo[x]
        x"01D7",  -- 619        ld   r+1                 ; reading the cells takes the smoothing's lag off again
        x"5008",  -- 620        shr  4
        x"1D20",  -- 621        add  xb[x]
        x"120D",  -- 622        add  <own
        x"414D",  -- 623        mul  v
        x"313F",  -- 624        sub  q
        x"813E",  -- 625        st   t
        x"00FF",  -- 626        ld   zero
        x"313E",  -- 627        sub  t
        x"8D40",  -- 628        st   xo[x]
        x"013D",  -- 629        ld   i
        x"310A",  -- 630        sub  one
        x"E252",  -- 631        jp   own1
        x"020C",  -- 632 jobs   ld   <lst
        x"E4C0",  -- 633        jp   rows
        x"011C",  -- 634 jobs1  ld   ad
        x"8248",  -- 635        st   >ta
        x"31DA",  -- 636        sub  c256
        x"D435",  -- 637        jn   prof
        x"31DC",  -- 638        sub  c896
        x"D46F",  -- 639        jn   lean
        x"31CB",  -- 640        sub  c128
        x"D4A5",  -- 641        jn   shad
        x"011C",  -- 642        ld   ad
        x"31DF",  -- 643        sub  c2048
        x"D417",  -- 644        jn   pst
        x"011C",  -- 645        ld   ad
        x"311D",  -- 646        sub  ae
        x"D2F8",  -- 647        jn   rmp
        x"011E",  -- 648 rset   ld   kt
        x"D2BB",  -- 649        jn   rhue
        x"310D",  -- 650        sub  z1
        x"310B",  -- 651        sub  two
        x"D29E",  -- 652        jn   rs1
        x"00FF",  -- 653        ld   zero                ; no more tones: the profile, from the seam on
        x"811C",  -- 654        st   ad
        x"8187",  -- 655        st   hw
        x"010C",  -- 656        ld   four
        x"8195",  -- 657        st   nl
        x"01E7",  -- 658        ld   c7fff               ; how much is left of the roundness, of the creases
        x"816F",  -- 659        st   x1
        x"8177",  -- 660        st   f1
        x"01F6",  -- 661        ld   cg1i
        x"817F",  -- 662        st   ge
        x"015D",  -- 663        ld   f8
        x"E27A",  -- 664        jp   jobs1
        x"01BF",  -- 665        ld   c15
        x"8187",  -- 666        st   hw                  ; half pixels of weld
        x"01C3",  -- 667        ld   c32
        x"8195",  -- 668        st   nl
        x"C27A",  -- 669        jmp  jobs1
        x"010E",  -- 670 rs1    ld   z4
        x"8284",  -- 671        st   >xl
        x"0206",  -- 672        ld   <sw
        x"D2AC",  -- 673        jn   rs2
        x"015F",  -- 674        ld   cf                  ; many foils: spread over the tones
        x"5010",  -- 675        shr  8
        x"813E",  -- 676        st   t
        x"113E",  -- 677        add  t
        x"113E",  -- 678        add  t
        x"813E",  -- 679        st   t
        x"113E",  -- 680        add  t
        x"1D88",  -- 681        add  cset[x]
        x"1D88",  -- 682        add  cset[x]
        x"C2AE",  -- 683        jmp  rs3
        x"0D88",  -- 684 rs2    ld   cset[x]             ; one foil
        x"500E",  -- 685        shr  7
        x"8282",  -- 686 rs3    st   >ra
        x"010D",  -- 687        ld   z1
        x"8284",  -- 688        st   >xl
        x"015F",  -- 689        ld   cf
        x"1D98",  -- 690        add  q5[x]
        x"815F",  -- 691        st   cf
        x"00FF",  -- 692        ld   zero
        x"8310",  -- 693        st   >x
        x"016D",  -- 694        ld   fk
        x"814C",  -- 695        st   u
        x"116C",  -- 696        add  fd
        x"816D",  -- 697        st   fk
        x"C2C3",  -- 698        jmp  rs5
        x"111E",  -- 699 rhue   add  kt
        x"111E",  -- 700        add  kt
        x"11FA",  -- 701        add  ahue
        x"8282",  -- 702        st   >ra
        x"010B",  -- 703        ld   two
        x"8310",  -- 704        st   >x
        x"01F4",  -- 705        ld   cfh
        x"814C",  -- 706        st   u
        x"014C",  -- 707 rs5    ld   u
        x"4DB4",  -- 708        mul  kg2[x]
        x"814D",  -- 709        st   v
        x"014C",  -- 710        ld   u
        x"41F3",  -- 711        mul  cg1
        x"814C",  -- 712        st   u
        x"5004",  -- 713        shr  2
        x"814F",  -- 714        st   dw
        x"014C",  -- 715        ld   u
        x"5006",  -- 716        shr  3
        x"114F",  -- 717        add  dw
        x"1DB8",  -- 718        add  kw0[x]
        x"814E",  -- 719        st   w                   ; below 0 until the foil's own colour is reached
        x"014C",  -- 720        ld   u
        x"5002",  -- 721        shr  1
        x"11F0",  -- 722        add  c3277
        x"813F",  -- 723        st   q
        x"010B",  -- 724        ld   two                 ; Y, Cb, Cr
        x"813C",  -- 725 rs6    st   xv
        x"8310",  -- 726        st   >x
        x"020E",  -- 727        ld   <cl
        x"8DBC",  -- 728        st   cb[x]
        x"013F",  -- 729        ld   q
        x"4DBC",  -- 730        mul  cb[x]
        x"8DC0",  -- 731        st   cc[x]
        x"014C",  -- 732        ld   u
        x"4DBC",  -- 733        mul  cb[x]
        x"8DC4",  -- 734        st   dd[x]
        x"013C",  -- 735        ld   xv
        x"310A",  -- 736        sub  one
        x"E2D5",  -- 737        jp   rs6
        x"011E",  -- 738        ld   kt
        x"E2E6",  -- 739        jp   rs7
        x"01FB",  -- 740        ld   awht
        x"8282",  -- 741        st   >ra
        x"010B",  -- 742 rs7    ld   two
        x"813C",  -- 743 rs8    st   xv
        x"8310",  -- 744        st   >x
        x"020E",  -- 745        ld   <cl
        x"3DBC",  -- 746        sub  cb[x]
        x"813E",  -- 747        st   t
        x"014D",  -- 748        ld   v
        x"413E",  -- 749        mul  t
        x"8DC8",  -- 750        st   de[x]
        x"013C",  -- 751        ld   xv
        x"310A",  -- 752        sub  one
        x"E2E7",  -- 753        jp   rs8
        x"011D",  -- 754        ld   ae
        x"116E",  -- 755        add  rlen
        x"811D",  -- 756        st   ae
        x"011E",  -- 757        ld   kt
        x"110A",  -- 758        add  one
        x"811E",  -- 759        st   kt
        x"01C0",  -- 760 rmp    ld   cc
        x"8244",  -- 761        st   >tl
        x"01C1",  -- 762        ld   cc+1
        x"8244",  -- 763        st   >tl
        x"01C2",  -- 764        ld   cc+2
        x"11C2",  -- 765        add  cc+2
        x"8242",  -- 766        st   >tw
        x"C3F6"   -- 767        jmp  go3
        -- >>> page 2
    );
    signal r_cm : t_pm := (   -- colours; the program's third part
        -- <<< page 1 of the program
        x"1205",  -- 768 cols   16#1205#
        x"FE40",  -- 769        16#FE40#
        x"0DF9",  -- 770        16#0DF9#
        x"1D36",  -- 771        16#1D36#
        x"E86B",  -- 772        16#E86B#
        x"13ED",  -- 773        16#13ED#
        x"2527",  -- 774        16#2527#
        x"276F",  -- 775        16#276F#
        x"1014",  -- 776        16#1014#
        x"2BFD",  -- 777        16#2BFD#
        x"4B6F",  -- 778        16#4B6F#
        x"FD14",  -- 779        16#FD14#
        x"48C5",  -- 780        16#48C5#
        x"3A77",  -- 781        16#3A77#
        x"ED09",  -- 782        16#ED09#
        x"64BA",  -- 783        16#64BA#
        x"227E",  -- 784        16#227E#
        x"F602",  -- 785        16#F602#
        x"0D01",  -- 786        16#0D01#
        x"0140",  -- 787        16#0140#
        x"FB06",  -- 788        16#FB06#
        x"29F5",  -- 789        16#29F5#
        x"0F73",  -- 790        16#0F73#
        x"F50E",  -- 791        16#F50E#
        x"41ED",  -- 792        16#41ED#
        x"2076",  -- 793        16#2076#
        x"F70B",  -- 794        16#F70B#
        x"4DD8",  -- 795        16#4DD8#
        x"1C77",  -- 796        16#1C77#
        x"ED09",  -- 797        16#ED09#
        x"60D9",  -- 798        16#60D9#
        x"137C",  -- 799        16#137C#
        x"F303",  -- 800        16#F303#
        x"74F4",  -- 801        16#74F4#
        x"077F",  -- 802        16#077F#
        x"0000",  -- 803        16#0000#
        x"2229",  -- 804        16#2229#
        x"0D71",  -- 805        16#0D71#
        x"0D08",  -- 806        16#0D08#
        x"3E0E",  -- 807        16#3E0E#
        x"4275",  -- 808        16#4275#
        x"040C",  -- 809        16#040C#
        x"56EB",  -- 810        16#56EB#
        x"3379",  -- 811        16#3379#
        x"FA07",  -- 812        16#FA07#
        x"5708",  -- 813        16#5708#
        x"CA7B",  -- 814        16#CA7B#
        x"01F6",  -- 815        16#01F6#
        x"6ECB",  -- 816        16#6ECB#
        x"157E",  -- 817        16#157E#
        x"FA01",  -- 818        16#FA01#
        x"7A01",  -- 819        16#7A01#
        x"067F",  -- 820        16#067F#
        x"0000",  -- 821        16#0000#
        x"090D",  -- 822        16#090D#
        x"F738",  -- 823        16#F738#
        x"1BE9",  -- 824        16#1BE9#
        x"1D1F",  -- 825        16#1D1F#
        x"DF6D",  -- 826        16#DF6D#
        x"12E6",  -- 827        16#12E6#
        x"311E",  -- 828        16#311E#
        x"C477",  -- 829        16#C477#
        x"08E8",  -- 830        16#08E8#
        x"440F",  -- 831        16#440F#
        x"B67A",  -- 832        16#B67A#
        x"00F3",  -- 833        16#00F3#
        x"6007",  -- 834        16#6007#
        x"CE7F",  -- 835        16#CE7F#
        x"0000",  -- 836        16#0000#
        x"7CFC",  -- 837        16#7CFC#
        x"FB7F",  -- 838        16#FB7F#
        x"0000",  -- 839        16#0000#
        x"05FF",  -- 840        16#05FF#
        x"082F",  -- 841        16#082F#
        x"FB1B",  -- 842        16#FB1B#
        x"10FA",  -- 843        16#10FA#
        x"2464",  -- 844        16#2464#
        x"F822",  -- 845        16#F822#
        x"1DF3",  -- 846        16#1DF3#
        x"436F",  -- 847        16#436F#
        x"F914",  -- 848        16#F914#
        x"2FEA",  -- 849        16#2FEA#
        x"5577",  -- 850        16#5577#
        x"F90A",  -- 851        16#F90A#
        x"4CE4",  -- 852        16#4CE4#
        x"3F7B",  -- 853        16#3F7B#
        x"FD05",  -- 854        16#FD05#
        x"6EF2",  -- 855        16#6EF2#
        x"157F",  -- 856        16#157F#
        x"0000",  -- 857        16#0000#
        x"08FE",  -- 858        16#08FE#
        x"F838",  -- 859        16#F838#
        x"F8EA",  -- 860        16#F8EA#
        x"19F7",  -- 861        16#19F7#
        x"E773",  -- 862        16#E773#
        x"F5E8",  -- 863        16#F5E8#
        x"31EC",  -- 864        16#31EC#
        x"D278",  -- 865        16#D278#
        x"F4F5",  -- 866        16#F4F5#
        x"4FC2",  -- 867        16#4FC2#
        x"F77B",  -- 868        16#F77B#
        x"ED00",  -- 869        16#ED00#
        x"5CBD",  -- 870        16#5CBD#
        x"187D",  -- 871        16#187D#
        x"F302",  -- 872        16#F302#
        x"78E8",  -- 873        16#78E8#
        x"087F",  -- 874        16#087F#
        x"0000",  -- 875        16#0000#
        x"0303",  -- 876        16#0303#
        x"FF2A",  -- 877        16#FF2A#
        x"11F9",  -- 878        16#11F9#
        x"0D17",  -- 879        16#0D17#
        x"0061",  -- 880        16#0061#
        x"1DFE",  -- 881        16#1DFE#
        x"193D",  -- 882        16#193D#
        x"036B",  -- 883        16#036B#
        x"1300",  -- 884        16#1300#
        x"3548",  -- 885        16#3548#
        x"C374",  -- 886        16#C374#
        x"0BF1",  -- 887        16#0BF1#
        x"5529",  -- 888        16#5529#
        x"AB7D",  -- 889        16#AB7D#
        x"02FA",  -- 890        16#02FA#
        x"7B04",  -- 891        16#7B04#
        x"FC7F",  -- 892        16#FC7F#
        x"0000",  -- 893        16#0000#
        x"0B02",  -- 894        16#0B02#
        x"FF3D",  -- 895        16#FF3D#
        x"07FC",  -- 896        16#07FC#
        x"1D05",  -- 897        16#1D05#
        x"FD6B",  -- 898        16#FD6B#
        x"06FC",  -- 899        16#06FC#
        x"3106",  -- 900        16#3106#
        x"FC76",  -- 901        16#FC76#
        x"05FD",  -- 902        16#05FD#
        x"4807",  -- 903        16#4807#
        x"FC7F",  -- 904        16#FC7F#
        x"0000",  -- 905        16#0000#
        x"5F06",  -- 906        16#5F06#
        x"FC7F",  -- 907        16#FC7F#
        x"0000",  -- 908        16#0000#
        x"7504",  -- 909        16#7504#
        x"FE7F",  -- 910        16#FE7F#
        x"0000",  -- 911        16#0000#
        x"48F5",  -- 912 chue   16#48F5#
        x"4B44",  -- 913        16#4B44#
        x"0B51",  -- 914        16#0B51#
        x"4220",  -- 915        16#4220#
        x"5342",  -- 916        16#5342#
        x"3453",  -- 917        16#3453#
        x"3F46",  -- 918        16#3F46#
        x"423B",  -- 919        16#423B#
        x"4A2E",  -- 920        16#4A2E#
        x"394C",  -- 921        16#394C#
        x"183A",  -- 922        16#183A#
        x"4B01",  -- 923        16#4B01#
        x"3E47",  -- 924        16#3E47#
        x"E944",  -- 925        16#E944#
        x"40D3",  -- 926        16#40D3#
        x"4D37",  -- 927        16#4D37#
        x"BF56",  -- 928        16#BF56#
        x"2CAD",  -- 929        16#2CAD#
        x"5F12",  -- 930        16#5F12#
        x"A25E",  -- 931        16#A25E#
        x"FFA7",  -- 932        16#FFA7#
        x"5EEC",  -- 933        16#5EEC#
        x"B05F",  -- 934        16#B05F#
        x"D9BC",  -- 935        16#D9BC#
        x"61C8",  -- 936        16#61C8#
        x"CB65",  -- 937        16#CB65#
        x"BADC",  -- 938        16#BADC#
        x"6AAE",  -- 939        16#6AAE#
        x"EE6F",  -- 940        16#EE6F#
        x"A600",  -- 941        16#A600#
        x"6BAA",  -- 942        16#6BAA#
        x"1B61",  -- 943        16#1B61#
        x"B929",  -- 944        16#B929#
        x"57CA",  -- 945        16#57CA#
        x"374F",  -- 946        16#374F#
        x"DF42",  -- 947        16#DF42#
        x"1334",  -- 948 clin   16#1334#
        x"687F",  -- 949        16#687F#
        x"7F7F",  -- 950        16#7F7F#
        x"7F7F",  -- 951        16#7F7F#
        x"7F7F",  -- 952        16#7F7F#
        x"7E7C",  -- 953        16#7E7C#
        x"766C",  -- 954        16#766C#
        x"5D4C",  -- 955        16#5D4C#
        x"3E39",  -- 956        16#3E39#
        x"404F",  -- 957        16#404F#
        x"616F",  -- 958        16#616F#
        x"787C",  -- 959        16#787C#
        x"7E7F",  -- 960        16#7E7F#
        x"7F7F",  -- 961        16#7F7F#
        x"7F7F",  -- 962        16#7F7F#
        x"7F7F",  -- 963        16#7F7F#
        x"5EFE",  -- 964 claw   16#5EFE#
        x"0CFF",  -- 965        16#0CFF#
        x"BA00",  -- 966        16#BA00#
        x"6800",  -- 967        16#6800#
        x"1701",  -- 968        16#1701#
        x"A139",  -- 969        16#A139#
        x"1128",  -- 970        16#1128#
        x"5215",  -- 971        16#5215#
        x"F90C",  -- 972        16#F90C#
        x"6B07",  -- 973        16#6B07#
        x"B770",  -- 974        16#B770#
        x"AD40",  -- 975        16#AD40#
        x"0C1D",  -- 976        16#0C1D#
        x"D208",  -- 977        16#D208#
        x"0000",  -- 978        16#0000#
        x"A41E",  -- 979        16#A41E#
        x"E124",  -- 980        16#E124#
        x"1F2A",  -- 981        16#1F2A#
        x"5C30",  -- 982        16#5C30#
        x"9A37",  -- 983        16#9A37#
        x"5C3F",  -- 984        16#5C3F#
        x"8530",  -- 985        16#8530#
        x"AE20",  -- 986        16#AE20#
        x"D710",  -- 987        16#D710#
        x"0000",  -- 988        16#0000#
        x"397F",  -- 989        16#397F#
        x"4765",  -- 990        16#4765#
        x"544B",  -- 991        16#544B#
        x"6231",  -- 992        16#6231#
        x"7017",  -- 993        16#7017#
        x"6C27",  -- 994        16#6C27#
        x"CA36",  -- 995        16#CA36#
        x"EB32",  -- 996        16#EB32#
        x"CF1C",  -- 997        16#CF1C#
        x"71FD",  -- 998        16#71FD#
        x"7308",  -- 999        16#7308#
        x"951A",  -- 1000        16#951A#
        x"D734",  -- 1001        16#D734#
        x"3757",  -- 1002        16#3757#
        x"FF80",  -- 1003        16#FF80#
        x"8901",  -- 1004        16#8901#
        x"9D01",  -- 1005        16#9D01#
        x"B801",  -- 1006        16#B801#
        x"DF01",  -- 1007        16#DF01#
        x"1A01",  -- 1008        16#1A01#
        x"9205",  -- 1009        16#9205#
        x"F502",  -- 1010        16#F502#
        x"F301",  -- 1011        16#F301#
        x"8B01",  -- 1012        16#8B01#
        x"5900",  -- 1013        16#5900#
        x"020C",  -- 1014 go3    ld   <lst
        x"E4C0",  -- 1015        jp   rows
        x"01C0",  -- 1016        ld   cc
        x"11C4",  -- 1017        add  dd
        x"81C0",  -- 1018        st   cc
        x"01C1",  -- 1019        ld   cc+1
        x"11C5",  -- 1020        add  dd+1
        x"81C1",  -- 1021        st   cc+1
        x"01C2",  -- 1022        ld   cc+2
        x"11C6",  -- 1023        add  dd+2
        x"81C2",  -- 1024        st   cc+2
        x"014E",  -- 1025        ld   w
        x"114F",  -- 1026        add  dw
        x"814E",  -- 1027        st   w
        x"D411",  -- 1028        jn   rmp1
        x"31F5",  -- 1029        sub  cseg                ; from the foil's colour toward its shine; then stay there
        x"814E",  -- 1030        st   w
        x"01C8",  -- 1031        ld   de
        x"81C4",  -- 1032        st   dd
        x"01C9",  -- 1033        ld   de+1
        x"81C5",  -- 1034        st   dd+1
        x"01CA",  -- 1035        ld   de+2
        x"81C6",  -- 1036        st   dd+2
        x"00FF",  -- 1037        ld   zero
        x"81C8",  -- 1038        st   de
        x"81C9",  -- 1039        st   de+1
        x"81CA",  -- 1040        st   de+2
        x"011C",  -- 1041 rmp1   ld   ad
        x"110A",  -- 1042        add  one
        x"811C",  -- 1043        st   ad
        x"311D",  -- 1044        sub  ae
        x"D2F8",  -- 1045        jn   rmp
        x"C288",  -- 1046        jmp  rset
        x"01DF",  -- 1047 pst    ld   c2048
        x"811C",  -- 1048        st   ad
        x"8248",  -- 1049        st   >ta
        x"811D",  -- 1050        st   ae
        x"00FF",  -- 1051        ld   zero
        x"816C",  -- 1052        st   fd
        x"01CB",  -- 1053        ld   c128
        x"815F",  -- 1054        st   cf
        x"015E",  -- 1055        ld   f9
        x"501E",  -- 1056        shr  15
        x"8310",  -- 1057        st   >x
        x"05CC",  -- 1058        ld   kt0[b]              ; rainbow foil: 24 hues first
        x"811E",  -- 1059        st   kt
        x"05CE",  -- 1060        ld   rl0[b]
        x"816E",  -- 1061        st   rlen
        x"05D0",  -- 1062        ld   fk0[b]
        x"816D",  -- 1063        st   fk
        x"D288",  -- 1064        jn   rset
        x"0206",  -- 1065        ld   <sw
        x"E288",  -- 1066        jp   rset
        x"010D",  -- 1067        ld   z1                  ; one foil: lighter from tone to tone
        x"8284",  -- 1068        st   >xl
        x"0D90",  -- 1069        ld   rn[x]
        x"1D90",  -- 1070        add  rn[x]
        x"41F2",  -- 1071        mul  c12955
        x"816C",  -- 1072        st   fd
        x"5002",  -- 1073        shr  1
        x"11F1",  -- 1074        add  c6554
        x"816D",  -- 1075        st   fk
        x"C288",  -- 1076        jmp  rset
        x"0177",  -- 1077 prof   ld   f1
        x"E43B",  -- 1078        jp   prof2
        x"00FF",  -- 1079        ld   zero
        x"8244",  -- 1080        st   >tl
        x"8242",  -- 1081        st   >tw
        x"C44B",  -- 1082        jmp  prof3
        x"5002",  -- 1083 prof2  shr  1
        x"11E5",  -- 1084        add  cmid
        x"813E",  -- 1085        st   t
        x"0177",  -- 1086        ld   f1
        x"1177",  -- 1087        add  f1
        x"413E",  -- 1088        mul  t
        x"813E",  -- 1089        st   t
        x"113E",  -- 1090        add  t
        x"415C",  -- 1091        mul  amk
        x"813E",  -- 1092        st   t
        x"113E",  -- 1093        add  t
        x"8244",  -- 1094        st   >tl
        x"417F",  -- 1095        mul  ge
        x"813E",  -- 1096        st   t
        x"113E",  -- 1097        add  t
        x"8242",  -- 1098        st   >tw
        x"00FF",  -- 1099 prof3  ld   zero
        x"3187",  -- 1100        sub  hw
        x"8244",  -- 1101        st   >tl
        x"D460",  -- 1102        jn   prof4
        x"016F",  -- 1103        ld   x1                  ; the first quarter of the way up is darker
        x"31E3",  -- 1104        sub  c24576
        x"D460",  -- 1105        jn   prof4
        x"813E",  -- 1106        st   t
        x"113E",  -- 1107        add  t
        x"813E",  -- 1108        st   t
        x"113E",  -- 1109        add  t
        x"813E",  -- 1110        st   t
        x"113E",  -- 1111        add  t
        x"413E",  -- 1112        mul  t
        x"813E",  -- 1113        st   t
        x"113E",  -- 1114        add  t
        x"4105",  -- 1115        mul  lw+5
        x"813E",  -- 1116        st   t
        x"01E7",  -- 1117        ld   c7fff
        x"313E",  -- 1118        sub  t
        x"C461",  -- 1119        jmp  prof5
        x"01E7",  -- 1120 prof4  ld   c7fff
        x"814C",  -- 1121 prof5  st   u
        x"011C",  -- 1122        ld   ad
        x"3195",  -- 1123        sub  nl
        x"E46C",  -- 1124        jp   prof6
        x"011C",  -- 1125        ld   ad
        x"11FC",  -- 1126        add  aclin
        x"8282",  -- 1127        st   >ra
        x"014C",  -- 1128        ld   u
        x"114C",  -- 1129        add  u
        x"420E",  -- 1130        mul  <cl
        x"814C",  -- 1131        st   u
        x"014C",  -- 1132 prof6  ld   u
        x"114C",  -- 1133        add  u
        x"8244",  -- 1134        st   >tl
        x"016F",  -- 1135 lean   ld   x1
        x"D47A",  -- 1136        jn   lean1
        x"4103",  -- 1137        mul  lw+3
        x"1102",  -- 1138        add  lw+2
        x"813E",  -- 1139        st   t
        x"016F",  -- 1140        ld   x1
        x"116F",  -- 1141        add  x1
        x"413E",  -- 1142        mul  t
        x"813E",  -- 1143        st   t
        x"113E",  -- 1144        add  t
        x"C47B",  -- 1145        jmp  lean2
        x"00FF",  -- 1146 lean1  ld   zero
        x"814C",  -- 1147 lean2  st   u
        x"011C",  -- 1148        ld   ad
        x"31DA",  -- 1149        sub  c256
        x"E49D",  -- 1150        jp   lean5
        x"014C",  -- 1151        ld   u
        x"8224",  -- 1152        st   >tv
        x"020C",  -- 1153        ld   <lst
        x"E4C0",  -- 1154        jp   rows
        x"0187",  -- 1155        ld   hw
        x"310A",  -- 1156        sub  one
        x"D488",  -- 1157        jn   prof7
        x"8187",  -- 1158        st   hw
        x"C4B4",  -- 1159        jmp  next1
        x"011C",  -- 1160 prof7  ld   ad
        x"31C7",  -- 1161        sub  c64
        x"813C",  -- 1162 prof8  st   xv
        x"016F",  -- 1163        ld   x1
        x"D48F",  -- 1164        jn   prof9
        x"3100",  -- 1165        sub  lw
        x"816F",  -- 1166        st   x1
        x"0177",  -- 1167 prof9  ld   f1
        x"D493",  -- 1168        jn   profa
        x"3101",  -- 1169        sub  lw+1
        x"8177",  -- 1170        st   f1
        x"017F",  -- 1171 profa  ld   ge
        x"41F7",  -- 1172        mul  cge
        x"813E",  -- 1173        st   t
        x"017F",  -- 1174        ld   ge
        x"313E",  -- 1175        sub  t
        x"817F",  -- 1176        st   ge
        x"013C",  -- 1177        ld   xv
        x"D4B4",  -- 1178        jn   next1
        x"0197",  -- 1179        ld   mone
        x"C48A",  -- 1180        jmp  prof8
        x"014C",  -- 1181 lean5  ld   u
        x"8242",  -- 1182        st   >tw
        x"020C",  -- 1183        ld   <lst
        x"E4C0",  -- 1184        jp   rows
        x"016F",  -- 1185        ld   x1
        x"31DA",  -- 1186        sub  c256
        x"816F",  -- 1187        st   x1
        x"C4B0",  -- 1188        jmp  next
        x"0196",  -- 1189 shad   ld   sd
        x"1196",  -- 1190        add  sd
        x"8242",  -- 1191        st   >tw
        x"020C",  -- 1192        ld   <lst
        x"E4C0",  -- 1193        jp   rows
        x"0196",  -- 1194        ld   sd
        x"4108",  -- 1195        mul  lw+8
        x"813E",  -- 1196        st   t
        x"0196",  -- 1197        ld   sd
        x"313E",  -- 1198        sub  t
        x"8196",  -- 1199        st   sd
        x"011C",  -- 1200 next   ld   ad
        x"110A",  -- 1201        add  one
        x"811C",  -- 1202        st   ad
        x"C27A",  -- 1203        jmp  jobs1
        x"011C",  -- 1204 next1  ld   ad
        x"110A",  -- 1205        add  one
        x"811C",  -- 1206        st   ad
        x"31DA",  -- 1207        sub  c256
        x"D27A",  -- 1208        jn   jobs1
        x"01DD",  -- 1209        ld   c1024               ; done: from the seam again
        x"811C",  -- 1210        st   ad
        x"01E7",  -- 1211        ld   c7fff
        x"816F",  -- 1212        st   x1
        x"01F8",  -- 1213        ld   csh
        x"8196",  -- 1214        st   sd
        x"C27A",  -- 1215        jmp  jobs1
        x"020C",  -- 1216 rows   ld   <lst
        x"D4C0",  -- 1217        jn   rows
        x"01BB",  -- 1218        ld   c11
        x"813D",  -- 1219 row1   st   i
        x"8284",  -- 1220        st   >xl
        x"0D50",  -- 1221        ld   yo[x]
        x"1D60",  -- 1222        add  dr[x]
        x"8D50",  -- 1223        st   yo[x]
        x"11E0",  -- 1224        add  cnear
        x"D4F6",  -- 1225        jn   row3
        x"31E1",  -- 1226        sub  cnear2
        x"E4F6",  -- 1227        jp   row3
        x"020D",  -- 1228 row2   ld   <own
        x"D4CC",  -- 1229        jn   row2
        x"013D",  -- 1230        ld   i
        x"8310",  -- 1231        st   >x
        x"0D78",  -- 1232        ld   s[x]
        x"5004",  -- 1233        shr  2
        x"814C",  -- 1234        st   u                   ; it leans up to 1/8, and sways with it
        x"013D",  -- 1235        ld   i
        x"8284",  -- 1236        st   >xl
        x"0D50",  -- 1237        ld   yo[x]
        x"11E2",  -- 1238        add  c4096
        x"5002",  -- 1239        shr  1
        x"414C",  -- 1240        mul  u
        x"1D40",  -- 1241        add  xo[x]
        x"8211",  -- 1242        st   >pi
        x"01DD",  -- 1243        ld   c1024
        x"3D40",  -- 1244        sub  xo[x]
        x"414C",  -- 1245        mul  u
        x"813E",  -- 1246        st   t
        x"113E",  -- 1247        add  t
        x"813E",  -- 1248        st   t
        x"113E",  -- 1249        add  t
        x"1D50",  -- 1250        add  yo[x]
        x"1D50",  -- 1251        add  yo[x]
        x"820C",  -- 1252        st   >pj
        x"0D10",  -- 1253        ld   kb[x]
        x"1D10",  -- 1254        add  kb[x]
        x"420A",  -- 1255        mul  <cls
        x"8211",  -- 1256        st   >pi
        x"813E",  -- 1257        st   t
        x"113E",  -- 1258        add  t
        x"813E",  -- 1259        st   t
        x"113E",  -- 1260        add  t
        x"414C",  -- 1261        mul  u
        x"813E",  -- 1262        st   t
        x"00FF",  -- 1263        ld   zero
        x"313E",  -- 1264        sub  t
        x"820C",  -- 1265        st   >pj
        x"0D20",  -- 1266        ld   xb[x]
        x"8212",  -- 1267        st   >ph
        x"0D10",  -- 1268        ld   kb[x]
        x"820A",  -- 1269        st   >go
        x"013D",  -- 1270 row3   ld   i
        x"310A",  -- 1271        sub  one
        x"E4C3",  -- 1272        jp   row1
        x"020C",  -- 1273 row4   ld   <lst
        x"E4F9",  -- 1274        jp   row4
        x"C4C0",  -- 1275        jmp  rows
        others => x"0000"
        -- >>> page 1
    );
    ---------------------------------------------------------------------------

    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pmq, s_p2q, s_cmq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_acq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_s0q, s_s1q, s_s1d : std_logic_vector(15 downto 0) := (others => '0');
    signal s_s1a, s_s1r : unsigned(7 downto 0);
    signal s_s1w  : std_logic;
    signal s_rgq  : std_logic_vector(11 downto 0) := (others => '0');
    signal s_cpq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_rs  : signal is true;
    attribute no_rw_check of r_acc : signal is true;
    attribute no_rw_check of r_s0  : signal is true;
    attribute no_rw_check of r_s1  : signal is true;
    attribute no_rw_check of r_rg  : signal is true;
    attribute no_rw_check of r_cp  : signal is true;
    attribute no_rw_check of r_pm  : signal is true;

    attribute no_rw_check of r_pfa : signal is true;
    attribute no_rw_check of r_pfb : signal is true;
    attribute no_rw_check of r_two : signal is true;
    attribute no_rw_check of r_py : signal is true;
    attribute no_rw_check of r_pu : signal is true;
    attribute no_rw_check of r_pv : signal is true;
    attribute no_rw_check of r_d1 : signal is true;
    attribute no_rw_check of r_d2 : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";   -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                       -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                       -- 24 .. 30 fields a second (else 50 / 60)
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_xe   : unsigned(10 downto 0) := to_unsigned(1986, 11);  -- s_x where the drawn line ends
    signal s_cvx  : unsigned(4 downto 0)  := to_unsigned(8, 5);      -- a cell's width and height in 1080-line pixels
    signal s_cvy  : unsigned(4 downto 0)  := to_unsigned(8, 5);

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
    signal s1_y, s2_y, s3_y, s4_y : unsigned(7 downto 0) := (others => '0');
    signal s5_l   : unsigned(7 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(7 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '1');        -- the pixel at t5; runs on after the line, stops at 2047
    signal s_ln   : unsigned(10 downto 0) := (others => '0');        -- the active line, 0 at the top
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal r_row  : unsigned(7 downto 0) := (others => '0');         -- cell row of this line, and the line's place in it (0 .. 7)
    signal r_fy   : unsigned(2 downto 0) := (others => '0');
    signal r_fst, r_lst, r_top, r_lt4 : std_logic := '0';            -- first / last line of the row; row 0; rows 0 .. 3
    signal p_on   : std_logic := '0';                                -- a drawn pixel is at t(C_T - 1)
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_T) := (others => '0');

    -- cells coming in. Every value of cell c is worked out in the clocks after its last pixel: "q" = s_x(2 downto 0)
    signal s_h8   : unsigned(10 downto 0) := (others => '0');
    signal s_ac1  : unsigned(13 downto 0) := (others => '0');
    signal s_ca   : unsigned(13 downto 0) := (others => '0');
    signal c_g, c_w : unsigned(7 downto 0) := (others => '0');
    signal c_rl, c_rl2, s_acw : std_logic := '0';
    signal s_stf  : std_logic_vector(23 downto 0) := (others => '0');
    signal s_std  : std_logic_vector(23 downto 0) := (others => '0');
    signal s_stw  : std_logic := '0';
    signal s_hld  : std_logic := '0';
    signal x_a    : signed(12 downto 0) := (others => '0');
    signal x_b    : unsigned(5 downto 0) := (others => '0');
    signal x_p    : signed(18 downto 0);                             -- the product: two halves, added where it is used
    signal x_pl, x_ph : signed(15 downto 0) := (others => '0');
    signal x_s0, x_s1, x_r : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(11 downto 0) := (others => '0');
    signal s_pl   : signed(12 downto 0) := (others => '0');
    signal s_gs   : signed(19 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := (others => '0');
    signal s_hv   : unsigned(11 downto 0) := to_unsigned(416, 12);   -- its own scene (see p_src)
    signal s_wob  : signed(10 downto 0) := (others => '0');          -- the balloons swell (see p_src)
    signal s_twd  : unsigned(11 downto 0) := (others => '0');
    signal s_twa  : unsigned(9 downto 0) := (others => '0');
    signal s_twe, s_cwe : std_logic := '0';

    -- Osc
    signal o_y0   : unsigned(9 downto 0) := (others => '0');         -- how far they have drifted, down and across
    signal o_dr   : unsigned(10 downto 0) := (others => '0');
    signal o_y    : unsigned(9 downto 0) := (others => '0');
    signal o_x, o_off, o_vx : unsigned(10 downto 0) := (others => '0');
    signal o_vy   : unsigned(8 downto 0) := (others => '0');
    signal o_c    : unsigned(2 downto 0);                            -- which globe: its size
    signal o_ss   : unsigned(16 downto 0);
    signal o_a    : unsigned(7 downto 0);
    signal o_dy2, o_sum : unsigned(14 downto 0) := (others => '0');
    signal o_in   : std_logic := '0';
    signal o_e    : unsigned(12 downto 0) := (others => '0');
    signal o_k    : signed(13 downto 0) := (others => '0');
    signal o_l    : unsigned(11 downto 0) := (others => '0');

    -- cells beyond a line
    signal s_thr  : unsigned(9 downto 0) := to_unsigned(128, 10);    -- the line, counted from the dark end or (s_inv) from the light end
    signal s_inv  : std_logic := '0';
    signal s_byd, s_smp : std_logic := '0';
    signal s_cnt  : unsigned(9 downto 0) := (others => '0');         -- stops at 512

    -- the processor
    signal c_run  : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(10 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(3 downto 0) := "0000";
    signal c_ca   : unsigned(8 downto 0);
    signal s_ra   : unsigned(8 downto 0) := (others => '0');         -- the next byte of the colours
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_q    : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal w_x, w_thr, w_low, w_g, w_b, w_sh, w_cam, w_oy, w_ox : std_logic;
    signal w_xl, w_ra, w_ta, w_tl, w_nt, w_gk, w_tu, w_gs, w_gc, w_sl, w_tb, w_ph, w_pi, w_pj, w_go, w_fo : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_bc   : unsigned(5 downto 0) := to_unsigned(32, 6);      -- the step of the smoothing, x 64
    signal s_si   : unsigned(3 downto 0) := (others => '0');         -- its delay across: cells and pixels
    signal s_sf   : unsigned(2 downto 0) := (others => '0');
    signal s_nc   : unsigned(5 downto 0) := (others => '0');         -- 63 - camera strength
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11

    -- the picture on the way out: "f" = d_u(2 downto 0)
    signal d_u    : unsigned(10 downto 0) := (others => '0');
    signal d_ra   : unsigned(9 downto 0) := (others => '0');
    signal d_q1, d_q2, d_q3, d_q4 : unsigned(11 downto 0) := (others => '0');
    signal d_e1, d_e2 : signed(12 downto 0) := (others => '0');
    signal d_a    : signed(13 downto 0) := (others => '0');
    signal d_b    : unsigned(5 downto 0) := (others => '0');
    signal d_p    : signed(19 downto 0);                             -- the product: two halves, added where it is used
    signal d_pl, d_ph : signed(16 downto 0) := (others => '0');
    signal d_tn, d_t1, d_t2, d_t3, d_t4 : unsigned(11 downto 0) := (others => '0');
    signal d_gx, d_gy, d_gyh : signed(12 downto 0) := (others => '0');
    signal d_ax, d_ay, d_mx, d_mn : unsigned(11 downto 0) := (others => '0');
    signal d_g, d_ng : unsigned(12 downto 0) := (others => '0');
    signal d_sx, d_sy : signed(13 downto 0) := (others => '0');
    signal d_syh  : signed(9 downto 0) := (others => '0');
    signal d_ex, d_ey : unsigned(2 downto 0) := (others => '0');
    signal d_m    : unsigned(5 downto 0) := (others => '0');
    signal d_gp, d_g0 : unsigned(11 downto 0) := (others => '0');
    signal d_n1x, d_n1y, d_n0x, d_n0y : signed(6 downto 0) := (others => '0');
    signal d_t, d_gi : unsigned(14 downto 0) := (others => '0');
    signal d_ts, d_gs : signed(12 downto 0) := (others => '0');
    signal d_nx, d_ny : signed(9 downto 0) := (others => '0');
    signal d_ndx, d_ndy : signed(7 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the engine's light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

    -- Numbers from the processor
    signal s_n, s_n1 : unsigned(2 downto 0) := to_unsigned(4, 3);    -- tones, tones - 1
    signal s_gk   : unsigned(5 downto 0) := to_unsigned(17, 6);      -- pixels for a tone: 64 (cell width / 8) / tones
    signal s_tu   : unsigned(7 downto 0) := (others => '0');         -- the room has turned
    signal s_fo   : unsigned(2 downto 0) := (others => '0');         -- rainbow foil: where its colours begin, by the foil
    signal h_gs, h_gc : unsigned(5 downto 0) := to_unsigned(40, 6);  -- strength of the slow bend, of the crumple
    signal s_swl  : signed(9 downto 0) := (others => '0');           -- how much the balloons swell over the darker ones
    signal s_tb   : unsigned(10 downto 0) := (others => '0');        -- breathing: where the wave is
    signal s_ta   : unsigned(11 downto 0) := (others => '0');        -- table (3 bits) and place a word goes to
    signal s_tl, s_tm : std_logic_vector(7 downto 0) := (others => '0');   -- held back for the next word: the last one, the one before
    signal s_tw   : std_logic_vector(15 downto 0);
    signal c_tw, c_tv : std_logic;

    -- places in the picture, in pixels of 1080 lines
    signal e_x    : unsigned(10 downto 0) := (others => '0');        -- across, at t79; steps every second pixel
    signal e_y    : unsigned(13 downto 0) := (others => '0');        -- down, 11.3 bits
    signal e_yi   : unsigned(10 downto 0);
    signal e_kx   : unsigned(3 downto 0) := (others => '0');         -- across, half pixels, modulo 8 pixels, at t80
    signal e_ph   : unsigned(10 downto 0) := (others => '0');
    signal e_wv   : signed(6 downto 0) := (others => '0');           -- the breath here, -63 .. 63

    -- a pixel's tone and how far its seams are
    type t_b3 is array (natural range <>) of unsigned(2 downto 0);
    type t_p14 is array (0 to 3) of signed(13 downto 0);
    type t_b7 is array (natural range <>) of unsigned(6 downto 0);
    type t_b8 is array (natural range <>) of unsigned(7 downto 0);
    signal a_tn   : unsigned(15 downto 0) := (others => '0');
    signal a_k    : t_b3(2 to 9) := (others => (others => '0'));
    signal a_lo   : std_logic_vector(12 downto 2) := (others => '0');-- the seam below is the nearer one
    signal a_tp   : std_logic_vector(5 downto 2) := (others => '0'); -- the lightest tone: no seam above
    signal a_in   : std_logic := '0';                                -- seams on both sides
    signal a_u    : unsigned(9 downto 0) := (others => '0');
    signal a_p    : t_p14 := (others => (others => '0'));
    signal a_q0, a_q1 : signed(16 downto 0) := (others => '0');
    signal a_d4   : unsigned(9 downto 0) := (others => '0');         -- distance from the seam, quarter pixels
    signal a_ox, a_oy, a_ma : signed(6 downto 0) := (others => '0'); -- the way to it, 63 = 1
    signal a_mb   : unsigned(6 downto 0) := (others => '0');
    signal a_cd   : t_b8(6 to 10) := (others => (others => '0'));    -- the distance as the profile's address
    signal a_tw   : unsigned(7 downto 0) := (others => '0');
    signal a_dt   : signed(7 downto 0) := (others => '0');
    signal a_vw   : t_b8(8 to 12) := (others => (others => '0'));    -- the weld's light

    signal s_pfa, s_pfb, s_two, s_crq, s_shq, s_rxq, s_ryq, s_d1q, s_d2q, s_sdq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pyq, s_puq, s_pvq : std_logic_vector(7 downto 0) := (others => '0');
    signal s_dp1  : unsigned(7 downto 0) := (others => '0');
    signal s_dp2  : unsigned(7 downto 0);

    -- creases
    signal b_ml   : signed(10 downto 0) := (others => '0');
    signal b_mh   : signed(9 downto 0) := (others => '0');
    signal b_pk   : unsigned(8 downto 0) := (others => '0');
    signal b_ca   : unsigned(7 downto 0) := (others => '0');
    signal b_ch   : std_logic_vector(15 downto 0) := (others => '0');
    signal b_c1, b_c2, b_wa : signed(7 downto 0) := (others => '0');
    signal b_wb   : unsigned(5 downto 0) := (others => '0');
    signal b_wl, b_wh : signed(10 downto 0) := (others => '0');
    signal b_ac   : signed(15 downto 0) := (others => '0');
    signal b_w    : signed(7 downto 0) := (others => '0');           -- the creases' sideways lean, 128 = 1

    -- light of a place
    signal c_l    : unsigned(6 downto 0) := (others => '0');
    signal c_d, c_d2 : unsigned(5 downto 0) := (others => '0');
    signal c_wd   : std_logic := '0';
    signal c_sh   : unsigned(5 downto 0) := (others => '0');
    signal c_fc   : unsigned(3 downto 0) := (others => '0');
    signal c_x1   : signed(9 downto 0) := (others => '0');
    signal c_x2   : signed(8 downto 0) := (others => '0');
    signal c_xs, c_sb, c_s2, c_sd : unsigned(5 downto 0) := (others => '0');
    signal c_p0, c_p1 : signed(9 downto 0) := (others => '0');
    signal c_lt   : t_b7(1 to 5) := (others => (others => '0'));
    signal c_lh, c_lm : unsigned(6 downto 0) := (others => '0');

    -- the lean
    signal m_1a, m_2a : signed(6 downto 0) := (others => '0');
    signal m_1b   : unsigned(6 downto 0) := (others => '0');
    signal m_2b   : signed(7 downto 0) := (others => '0');
    signal m_1l, m_2l, m_2h : signed(10 downto 0) := (others => '0');
    signal m_1h   : signed(9 downto 0) := (others => '0');
    signal m_n1, m_n2, m_n3 : signed(11 downto 0) := (others => '0');
    signal m_bs   : signed(10 downto 0) := (others => '0');
    signal m_kq, m_kr : std_logic_vector(1 downto 0) := "00";
    signal m_dk   : std_logic_vector(2 downto 0) := "000";                 -- the darkest tone
    signal m_bt   : signed(10 downto 0) := (others => '0');
    signal m_n, m_nd, m_ne, m_x, m_y : signed(9 downto 0) := (others => '0');   -- 512 = 1

    -- the sheet
    signal h_x    : unsigned(10 downto 0) := (others => '0');
    signal h_u, h_v : unsigned(9 downto 0) := (others => '0');
    signal h_a    : unsigned(7 downto 0) := (others => '0');
    signal h_fu, h_fv : unsigned(5 downto 0) := (others => '0');
    signal h_n, h_np : signed(5 downto 0) := (others => '0');
    signal h_op   : signed(11 downto 0) := (others => '0');
    signal h_b    : unsigned(5 downto 0) := (others => '0');
    signal h_c0, h_c1, h_h0, h_vh : signed(10 downto 0) := (others => '0');
    signal h_pl, h_ph : signed(14 downto 0) := (others => '0');
    signal h_r    : signed(11 downto 0) := (others => '0');
    signal h_dn, h_dx, h_dy : signed(12 downto 0) := (others => '0');
    signal h_ax, h_ay : signed(15 downto 0) := (others => '0');

    -- the room
    signal q_xa, q_ya : unsigned(7 downto 0) := (others => '0');
    signal q_f, q_f2, q_yy : unsigned(3 downto 0) := (others => '0');
    signal q_sl   : std_logic_vector(1 downto 0) := "00";
    signal q_sn   : unsigned(5 downto 0) := (others => '0');
    signal q_bs, q_b2, q_pr, q_v : unsigned(7 downto 0) := (others => '0');

    -- the rainbow
    signal i_f, i_fb : unsigned(4 downto 0) := (others => '0');
    signal i_f1   : unsigned(7 downto 0) := (others => '0');
    signal i_f2   : unsigned(3 downto 0) := (others => '0');
    signal i_h1, i_h2, i_h3, i_h4, i_h5 : unsigned(7 downto 0) := (others => '0');
    signal i_h6   : unsigned(9 downto 0) := (others => '0');
    signal i_k    : t_b3(27 to 29) := (others => (others => '0'));
    signal i_j    : unsigned(2 downto 0) := (others => '0');         -- how many tones lie above it
    signal i_hf, i_le, i_mo : std_logic := '0';                      -- its light: half, less an eighth, and an eighth
    signal i_kh   : unsigned(2 downto 0) := (others => '0');         -- the tone, for its own hue; 0 when all the foil is one

    -- colour
    signal p_l    : unsigned(5 downto 0) := (others => '0');
    signal p_w    : std_logic_vector(6 downto 0) := (others => '0');
    signal p_dz   : std_logic := '0';
    signal p_k    : unsigned(2 downto 0) := (others => '0');
    signal p_h    : unsigned(4 downto 0) := (others => '0');
    signal p_a, p_ac : unsigned(8 downto 0) := (others => '0');
    signal p_y    : unsigned(7 downto 0) := (others => '0');
    signal p_c    : signed(7 downto 0) := (others => '0');
    signal p_s    : unsigned(5 downto 0) := (others => '0');
    signal p_y0, p_y1 : signed(11 downto 0) := (others => '0');
    signal p_c0, p_c1 : signed(10 downto 0) := (others => '0');

    -- the own scene's painter
    signal t_on   : std_logic := '0';
    signal t_f    : unsigned(1 downto 0) := "00";
    signal t_x, t_dx : signed(15 downto 0) := (others => '0');       -- the cell's place in the balloon, 758 = its radius
    signal t_y, t_dy : signed(15 downto 0) := (others => '0');       -- in quarters
    signal t_c    : unsigned(7 downto 0) := (others => '0');
    signal t_h    : unsigned(7 downto 0) := (others => '0');
    signal t_k, t_sl : std_logic_vector(1 downto 0) := "00";
    signal t_st   : std_logic := '0';
    signal t_a    : unsigned(8 downto 0) := (others => '0');
    signal t_v    : unsigned(1 downto 0) := "00";                      -- how many cells were looked up since the last leap: the first three are not written
    signal t_fx, t_fy, t_fz : unsigned(3 downto 0) := (others => '0');
    signal t_b, t_ks : unsigned(4 downto 0) := (others => '0');         -- t_ks = how steep the edge is, x 16
    signal t_n, t_np : unsigned(4 downto 0) := (others => '0');
    signal t_o    : signed(8 downto 0) := (others => '0');
    signal t_c0, t_h0, t_h1 : unsigned(7 downto 0) := (others => '0');
    signal t_r    : signed(9 downto 0) := (others => '0');
    signal t_e, t_ve, t_vd : unsigned(7 downto 0) := (others => '0');
    signal t_we   : std_logic;
    signal t_ad   : unsigned(7 downto 0);
    signal t_wr   : std_logic;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 =>                                                  -- 480
                    s_vc <= "11"; s_wm1 <= to_unsigned(719, 11);  s_xe <= to_unsigned(786, 11);  s_cvx <= to_unsigned(16, 5); s_cvy <= to_unsigned(18, 5);
                when 8 | 12 =>                                                 -- 576
                    s_vc <= "10"; s_wm1 <= to_unsigned(719, 11);  s_xe <= to_unsigned(786, 11);  s_cvx <= to_unsigned(16, 5); s_cvy <= to_unsigned(15, 5);
                when 5 | 6 | 14 =>                                             -- 720p
                    s_vc <= "01"; s_wm1 <= to_unsigned(1279, 11); s_xe <= to_unsigned(1346, 11); s_cvx <= to_unsigned(12, 5); s_cvy <= to_unsigned(12, 5);
                when others =>                                                 -- 1080
                    s_vc <= "00"; s_wm1 <= to_unsigned(1919, 11); s_xe <= to_unsigned(1986, 11); s_cvx <= to_unsigned(8, 5);  s_cvy <= to_unsigned(8, 5);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 | 1 | 5 | 8 | 12 => s_slow <= '0';
                when others                                   => s_slow <= '1';   -- 24 .. 30 fields a second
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
    -- Input latch, field start, counters
    ---------------------------------------------------------------------------
    p_in : process(clk)
    begin
        if rising_edge(clk) then
            s1_y  <= unsigned(data_in.y(9 downto 2));
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s2_y  <= s1_y;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            s5_l  <= s4_y;
            s_av  <= s_av(6 downto 5) & g_avid;

            s_fld <= '0';
            if g_avid = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            if g_avid = '1' and s_av(5) = '0' then
                s_x <= (others => '0');
            elsif s_x /= 2047 then
                s_x <= s_x + 1;
            end if;
            if s_fld = '1' then
                s_ln <= (others => '0');
            elsif s_av(7) = '1' and s_av(6) = '0' then
                s_ln <= s_ln + 1;
            end if;

            -- the line's place in its row of cells, held until the next line starts
            if g_go = '1' then
                r_fst <= '0';
                r_lst <= '0';
                r_top <= '0';
                r_lt4 <= '0';
                if s_il = '1' then
                    r_row <= s_ln(9 downto 2);
                    r_fy  <= s_ln(1 downto 0) & '1';
                    if s_ln(1 downto 0) = 0 then r_fst <= '1'; end if;
                    if s_ln(1 downto 0) = 3 then r_lst <= '1'; end if;
                    if s_ln(9 downto 2) = 0 then r_top <= '1'; end if;
                    if s_ln(9 downto 4) = 0 then r_lt4 <= '1'; end if;
                else
                    r_row <= s_ln(10 downto 3);
                    r_fy  <= s_ln(2 downto 0);
                    if s_ln(2 downto 0) = 0 then r_fst <= '1'; end if;
                    if s_ln(2 downto 0) = 7 then r_lst <= '1'; end if;
                    if s_ln(10 downto 3) = 0 then r_top <= '1'; end if;
                    if s_ln(10 downto 5) = 0 then r_lt4 <= '1'; end if;
                end if;
            end if;

            -- the drawn line: as long as the one that came in, 68 clocks later
            if s_x = 66 then
                p_on <= '1';
            elsif s_x = s_xe then
                p_on <= '0';
            end if;
            p_av <= p_av(C_LAT - 2 downto C_T) & p_on;

            s_wp <= s_wp + 1;
        end if;
    end process;

    -- syncs: written at t2, read so that s_rs_q is t(C_LAT - 1)
    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= "0000000000000" & s2_fn & s2_vs & s2_hs;
            s_rs_q <= r_rs(to_integer(s_wp - (C_LAT - 4)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: lit globes in three sizes, 512 pixels apart (one place in eight is empty), every other row half way
    -- between and drifting the other way, each in a soft hollow.
    -- Worked out once a cell; the square is made in p_src's multiplier (q = 0), dy's in blanking.
    -- o_l = the value of cell s_x(10 downto 3) from q = 6 on.
    ---------------------------------------------------------------------------
    o_a <= o_vx(7 downto 0) when o_vx(8) = '1' else not o_vx(7 downto 0);         -- how far from the globe's middle
    -- the size: r^2 x 1, x 2 or x 4 (208, 147 or 104 pixels to the edge); r^2 = 16384 is open ground
    o_c <= o_y(9) & o_vx(10 downto 9);
    with to_integer(o_c) select o_ss <=
        "00" & o_sum                    when 0 | 5 | 7,
        '0' & o_sum & '0'               when 2 | 4,
        o_sum & "00"                    when 1 | 6,
        '1' & x"0000"                   when others;

    p_osc : process(clk)
        variable v_q  : unsigned(2 downto 0);
        variable v_du : unsigned(9 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_l  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);
            if s_fld = '1' then
                o_y <= o_y0;
            elsif s_av(7) = '1' and s_av(6) = '0' and r_lst = '1' then
                o_y <= o_y + s_cvy;
            end if;
            -- across; between the lines the same registers hold the way down
            if g_go = '1' then
                if s_vc(1) = '1' then o_x <= to_unsigned(240, 11); else o_x <= (others => '0'); end if;   -- (SD shows the middle)
                if o_y(9) = '1' then
                    o_off <= (unsigned'("000") - o_dr(10 downto 8)) & not o_dr(7 downto 0);
                else
                    o_off <= o_dr;
                end if;
            elsif g_avid = '0' then
                o_x   <= '0' & o_y;
                o_off <= (others => '0');
            elsif s_av(5) = '1' and v_q = 5 then
                o_x <= o_x + s_cvx;
            end if;
            o_vx <= o_x + o_off;

            if v_q = 2 then
                if s_av(5) = '1' then
                    o_sum <= o_dy2 + unsigned(x_p(14 downto 0));
                else
                    o_dy2 <= unsigned(x_p(14 downto 0));
                    o_vy  <= o_vx(8 downto 0);
                end if;
            end if;
            o_in <= '0';
            if o_ss(16 downto 6) < 169 then
                o_in <= '1';
            end if;
            v_du := resize(o_vx(8 downto 0), 10) + resize(o_vy, 10);
            o_e  <= shift_left(resize(v_du, 13), 2) + resize(v_du, 13);
            v_s  := o_ss(14 downto 3);
            if o_ss(16 downto 14) /= 0 then
                v_s := x"800";
            end if;
            -- inside: 3300 - r^2 / 32 - 5 (dx + dy); outside: r^2 / 32 - 900, flat from 256 pixels on
            if o_in = '1' then
                o_k <= signed(resize(v_s, 14)) + f_s(o_e);
                v_l := to_signed(5860, 14) - o_k;
            else
                o_k <= signed(resize(v_s, 14));
                v_l := o_k - 900;
            end if;
            if v_q = 5 and s_av(5) = '1' then
                o_l <= unsigned(v_l(11 downto 0));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells. A cell's last pixel is at t5 in the clock before q = 0. On the last line of its row:
    --   q = 1 (cell + 1)   V1 += b (mean - V1)        4  V2 += b (V1 - V2)        7  H1 += b (V2 - H1)
    --   q = 2 (cell + 2)   H2 += b (H1 - H2)          5  (H2 - low) x gain, two halves
    --   q = 3 (cell + 3)   own scene + camera strength (.. - own scene)            6  + roughness, clamp    7  into the ring
    -- Results are in x_r three clocks after the step. The first row / column starts at its own value. The two steps
    -- across are late by s_si cells and s_sf pixels: the ring's column is that much smaller, and the way out reads
    -- s_sf pixels further on; the line's last value goes on in until the last columns have come out.
    -- The ring's address is column + 3 (so 0 .. 2 can stand for "left of the picture").
    --
    -- an own scene for K6 = 0 goes into s_hv: at q = 3 the value (0 .. 4095) of cell s_x(10 downto 3) - 3.
    -- A roughness of the brightness goes into s_wob: at q = 6, same cell.
    -- A finished cell can be picked up at s_twe = '1': row r_row, ring column s_twa(7 downto 0), value s_twd.
    ---------------------------------------------------------------------------
    p_racc : process(clk)
    begin
        if rising_edge(clk) then
            if s_acw = '1' then
                r_acc(to_integer(c_g)) <= "00" & std_logic_vector(s_ca);
            end if;
            s_acq <= r_acc(to_integer(c_g));
        end if;
    end process;

    p_rs0 : process(clk)
    begin
        if rising_edge(clk) then
            if s_stw = '1' then
                r_s0(to_integer(c_w)) <= s_std(15 downto 0);
            end if;
            s_s0q <= r_s0(to_integer(c_g));
        end if;
    end process;

    -- One memory, two users. The states are read and written on a row's last line only. The own scene (p_own) is painted on the other lines; on the
    -- last one it is read at q = 3 .. 5 and wiped at q = 6. Whoever writes puts the other's byte back.
    s_s1w <= s_stw or t_wr;
    s_s1a <= c_w when s_stw = '1' else t_ad;
    s_s1d <= x"1A" & s_std(23 downto 16) when s_stw = '1' else std_logic_vector(t_e) & s_s1q(7 downto 0);
    s_s1r <= t_ad when r_lst = '0' or s_x(2 downto 0) = 3 or s_x(2 downto 1) = 2 else c_g;

    p_rs1 : process(clk)
    begin
        if rising_edge(clk) then
            if s_s1w = '1' then
                r_s1(to_integer(s_s1a)) <= s_s1d;
            end if;
            s_s1q <= r_s1(to_integer(s_s1r));
        end if;
    end process;

    p_rrg : process(clk)
    begin
        if rising_edge(clk) then
            if s_twe = '1' then
                r_rg(to_integer(s_twa)) <= std_logic_vector(s_twd);
            end if;
            s_rgq <= r_rg(to_integer(d_ra));
        end if;
    end process;

    p_rcp : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_cp(to_integer(d_ra(7 downto 0))) <= "0000" & std_logic_vector(d_q1);
            end if;
            s_cpq <= r_cp(to_integer(d_ra(7 downto 0)));
        end if;
    end process;

    x_p <= shift_left(resize(x_ph, 19), 3) + x_pl;

    p_src : process(clk)
        variable v_q  : unsigned(2 downto 0);
        variable v_c, v_t, v_s : unsigned(11 downto 0);
        variable v_ld : std_logic;
        variable v_r  : signed(13 downto 0);
        variable v_w  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);

            -- the cell's sum: eight pixels, then the lines above
            if v_q = 0 then
                s_h8 <= resize(s5_l, 11);
            else
                s_h8 <= s_h8 + s5_l;
            end if;
            if r_fst = '1' then
                s_ac1 <= (others => '0');
            else
                s_ac1 <= unsigned(s_acq(13 downto 0));
            end if;
            s_acw <= '0';
            if v_q = 0 then
                c_rl  <= s_av(6);
                c_rl2 <= c_rl;
                if s_av(6) = '1' then
                    s_ca  <= s_ac1 + s_h8;
                    s_acw <= '1';
                end if;
            end if;
            if v_q = 3 then
                c_w <= c_g;
                if s_av(5) = '1' then
                    c_g <= s_x(10 downto 3);
                end if;
            end if;
            s_stf <= s_s1q(7 downto 0) & s_s0q;
            if g_go = '1' then
                s_hld <= '1';
            elsif s_x = 18 then
                s_hld <= '0';
            end if;

            -- one subtract, one multiply, one add
            if s_sw(4) = '1' then
                v_c := o_l;
            elsif s_il = '1' then
                v_c := s_ca(12 downto 1);
            else
                v_c := s_ca(13 downto 2);
            end if;
            v_ld := '0';
            v_t  := x_r;
            case to_integer(v_q) is
                when 0      => v_t := resize(o_a, 12); v_s := (others => '0');
                when 1      => v_t := v_c;  v_s := unsigned(s_stf(11 downto 0)); v_ld := r_top;
                when 2      => v_s := s_h2; v_ld := s_hld;
                when 3      => v_t := s_hv; v_s := s_w;
                when 4      => v_s := unsigned(s_stf(23 downto 12)); v_ld := r_top;
                when 5      => v_s := s_low;
                when others => v_s := s_h1; v_ld := s_hld;
            end case;
            if v_ld = '1' then
                v_s := v_t;
            end if;
            if v_q /= 6 then
                x_a <= f_s(v_t) - f_s(v_s);
            end if;
            case to_integer(v_q) is
                when 0      => x_b <= o_a(7 downto 2);
                when 3      => x_b <= s_nc;
                when 5      => x_b <= s_g(5 downto 0);
                when 6      => x_b <= s_g(11 downto 6);
                when others => x_b <= s_bc;
            end case;
            x_s0 <= v_s;
            x_s1 <= x_s0;
            x_pl <= f_mul(x_a, x_b(2 downto 0));
            x_ph <= f_mul(x_a, x_b(5 downto 3));
            v_r  := signed(unsigned'('0' & x_s1 & '1')) + x_p(18 downto 5);
            x_r  <= unsigned(v_r(12 downto 1));

            -- where the results go
            s_stw <= '0';
            case to_integer(v_q) is
                when 2 => s_h1 <= x_r;
                when 4 => s_std(11 downto 0) <= std_logic_vector(x_r);
                when 5 => s_h2 <= x_r;
                when 7 => s_std(23 downto 12) <= std_logic_vector(x_r);
                          s_stw <= c_rl and r_lst;
                when others => null;
            end case;

            -- level
            if v_q = 7 then
                s_pl <= x_p(18 downto 6);
            end if;
            if v_q = 0 then
                s_gs <= resize(s_pl, 20) + resize(x_p, 20);
            end if;
            if s_gs(19) = '1' then
                v_w := (others => '0');
            elsif s_gs(18 downto 14) /= "00000" then
                v_w := (others => '1');
            else
                v_w := unsigned(s_gs(13 downto 2));
            end if;
            if v_q = 1 then
                s_w <= v_w;
            end if;

            -- into the ring
            s_twe <= '0';
            if v_q = 6 then
                v_r := signed(resize(x_r, 14)) + resize(s_wob, 14);
                if v_r(13) = '1' then
                    s_twd <= (others => '0');
                elsif v_r(12) = '1' then
                    s_twd <= (others => '1');
                else
                    s_twd <= unsigned(v_r(11 downto 0));
                end if;
                s_twa <= r_row(1 downto 0) & (s_x(10 downto 3) - s_si);
                s_twe <= r_lst;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Levels: how many cells of the smoothed picture lie beyond a line. The processor reads the count after the field and sets the next line.
    ---------------------------------------------------------------------------
    p_srv : process(clk)
    begin
        if rising_edge(clk) then
            s_smp <= '0';
            if s_x(2 downto 0) = 5 then
                s_smp <= c_rl2 and r_lst;
            end if;
            s_byd <= '0';
            if (x_r(11 downto 2) xor (9 downto 0 => s_inv)) < s_thr then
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
    -- Its program: words 0 .. 511 are its memory (with its numbers), 512 .. 767 and 768 .. 1279 constant tables (the second one starts with the colours).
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

    p_rp2 : process(clk)
    begin
        if rising_edge(clk) then
            s_p2q <= r_p2(to_integer(c_pc(7 downto 0)));
        end if;
    end process;

    p_rcm : process(clk)
    begin
        if rising_edge(clk) then
            s_cmq <= r_cm(to_integer(c_ca));
        end if;
    end process;

    c_ad(8 downto 4) <= unsigned(c_ir(8 downto 4));
    c_ad(3) <= c_ir(3) or (c_ir(11) and c_ir(10) and c_xr(3));
    c_ad(2) <= c_ir(2) or (c_ir(11) and c_ir(10) and c_xr(2));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ra    <= c_ad when c_ph(1) = '1' else c_pc(8 downto 0);
    c_ca    <= c_pc(10) & c_pc(7 downto 0) when c_ph = 0 else '0' & s_ra(8 downto 1);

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
                when 6      => c_in <= s_sw(0) & s_sw(1) & s_sw(2) & '0' & x"000";
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= "000000" & (not s_vc(1) and not s_vc(0)) & (not s_vc(1) and s_vc(0)) & s_vc(1) & "0000000";
                when 10     => c_in <= "0000000" & std_logic_vector(s_cvx(4 downto 2)) & "0000" & s_vc;
                when 11     => c_in <= '0' & s_slow & not s_slow & '0' & x"000";
                when 12     => c_in <= (r_lst or s_nav(10)) & s_sw(3) & "00" & x"000";
                when 13     => c_in <= t_on & "000" & not s_vc(1) & not s_vc(1) & not s_vc(1) & not s_vc(1) & '1' & not s_vc(1) & "000000";
                when 15     => c_in <= "000000" & std_logic_vector(s_cvy) & "00000";
                when others =>
                    if s_ra(0) = '0' then
                        c_in <= s_cmq(15 downto 8) & x"00";
                    else
                        c_in <= s_cmq(7 downto 0) & x"00";
                    end if;
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if s_fld = '1' then
                c_run <= '1';
                c_ph  <= "00";
                c_pc  <= (others => '0');
                c_cnt <= (others => '0');
                c_mu  <= '0';
            elsif c_run = '1' then
                case to_integer(c_ph) is
                    when 0 =>
                        if c_cnt = 0 then
                            c_ph <= "01";
                        else
                            c_cnt <= c_cnt - 1;
                        end if;
                    when 1 =>
                        c_ph <= "10";
                        if c_pc(10 downto 9) = "00" then
                            c_ir <= s_pmq;
                        elsif c_pc(9 downto 8) = "10" then
                            c_ir <= s_p2q;
                        else
                            c_ir <= s_cmq;
                        end if;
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
                            c_pc <= unsigned(c_ir(10 downto 0));                  -- jmp, jn, jp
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
            elsif c_ex = '1' or (c_mu = '1' and c_q(0) = '1' and c_cnt(5 downto 1) /= 0) then
                if c_ir(12) = '0' and c_mu = '0' then
                    c_a <= resize(signed(c_m), 17);
                else
                    c_a <= v_s(17 downto 1);
                end if;
            end if;
            if c_ph = 3 then
                c_q <= unsigned(c_a(15 downto 0));
            elsif c_cnt(0) = '1' then
                c_q <= c_a(0) & c_q(15 downto 1);
            end if;
        end if;
    end process;

    -- what it hands out (.out)
    w_x   <= c_ow and c_ir(8) and c_ir(4);
    w_thr <= c_ow and c_ir(8) and c_ir(3);
    w_low <= c_ow and c_ir(8) and c_ir(2);
    w_g   <= c_ow and c_ir(8) and c_ir(1);
    w_b   <= c_ow and c_ir(8) and c_ir(0);
    w_sh  <= c_ow and c_ir(7) and c_ir(4);
    w_cam <= c_ow and c_ir(7) and c_ir(3);
    w_xl  <= c_ow and c_ir(7) and c_ir(2);
    w_ra  <= c_ow and c_ir(7) and c_ir(1);
    w_oy  <= c_ow and c_ir(7) and c_ir(0);
    w_ox  <= c_ow and c_ir(6) and c_ir(4);
    w_ta  <= c_ow and c_ir(6) and c_ir(3);
    w_tl  <= c_ow and c_ir(6) and c_ir(2);
    c_tw  <= c_ow and c_ir(6) and c_ir(1) and s_nav(10);                     -- only while no picture is drawn
    c_tv  <= c_ow and c_ir(5) and c_ir(2) and s_nav(10);
    w_nt  <= c_ow and c_ir(6) and c_ir(0);
    w_gk  <= c_ow and c_ir(5) and c_ir(4);
    w_tu  <= c_ow and c_ir(5) and c_ir(3);
    w_gs  <= c_ow and c_ir(5) and c_ir(1);
    w_gc  <= c_ow and c_ir(5) and c_ir(0);
    w_sl  <= c_ow and c_ir(4) and c_ir(3);
    w_tb  <= c_ow and c_ir(4) and c_ir(2);
    w_ph  <= c_ow and c_ir(4) and c_ir(1);
    w_pi  <= c_ow and c_ir(4) and c_ir(0);
    w_pj  <= c_ow and c_ir(3) and c_ir(2);
    w_go  <= c_ow and c_ir(3) and c_ir(1);
    w_fo  <= c_ow and c_ir(3) and c_ir(0);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= "00" & std_logic_vector(c_a(1 downto 0)); end if;
            if w_xl  = '1' then c_xr  <= std_logic_vector(c_a(3 downto 0)); end if;
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_b   = '1' then s_bc  <= unsigned(c_a(14 downto 9)); end if;
            if w_sh  = '1' then s_si  <= unsigned(c_a(14 downto 11)); s_sf <= unsigned(c_a(10 downto 8)); end if;
            if w_cam = '1' then s_nc  <= not unsigned(c_a(14 downto 9)); end if;
            if w_oy  = '1' then o_y0  <= unsigned(c_a(9 downto 0)); end if;
            if w_ox  = '1' then o_dr  <= unsigned(c_a(10 downto 0)); end if;
            if w_nt  = '1' then s_n   <= unsigned(c_a(5 downto 3)); s_n1 <= unsigned(c_a(2 downto 0)); end if;
            if w_gk  = '1' then s_gk  <= unsigned(c_a(5 downto 0)); end if;
            if w_tu  = '1' then s_tu  <= unsigned(c_a(15 downto 8)); end if;
            if w_fo  = '1' then s_fo  <= not unsigned(c_a(2 downto 0)); end if;
            if w_gs  = '1' then h_gs  <= unsigned(c_a(14 downto 9)); end if;
            if w_gc  = '1' then h_gc  <= unsigned(c_a(14 downto 9)); end if;
            if w_sl  = '1' then s_swl <= c_a(9 downto 0); end if;
            if w_tb  = '1' then s_tb  <= unsigned(c_a(15 downto 5)); end if;
            if w_tl  = '1' then s_tl  <= std_logic_vector(c_a(15 downto 8)); s_tm <= s_tl; end if;
            -- a table's address goes up with every word written, the colours' with every byte read
            if w_ta = '1' then
                s_ta <= unsigned(c_a(11 downto 0));
            elsif c_tv = '1' or (c_tw = '1' and s_ta(11 downto 10) /= "00") then
                s_ta(8 downto 0) <= s_ta(8 downto 0) + 1;
            end if;
            if w_ra = '1' then
                s_ra <= unsigned(c_a(8 downto 0));
            elsif c_ph = 3 and c_ir(15) = '0' and c_ir(9) = '1' and c_ir(3 downto 0) = "1110" then
                s_ra <= s_ra + 1;
            end if;
            if s_fld = '1' then
                s_sw <= registers_in(6)(4 downto 0);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The way out. d_u(10 downto 3) = the column being fetched + 3 (its place in the ring); f = d_u(2 downto 0).
    -- With c the column, i = clocks from its first address (f = i + 3):
    --   i 0 .. 3   the four rows above this line, A B C D (row - 4 .. row - 1; the top row stands for what is above it)
    --              In row 0 that is the last field's top row (r_cp, kept in row 2); row 1 goes over from it to this field's
    --   4, 6       brightness B + (C - B) y          6, 8    slope down, (C - A) at B to (D - B) at C
    --   7 .. 11    slope of column c - 1, its size g = larger + half the smaller
    --   15 .. 21   all three doubled until g is 4096 or more; one over it
    --   23 .. 27   the way up (x, y), and pixels for a tone = one over g x cells' width / tones, doubled as often
    --   28, 30, 33 the pixels between columns c - 2 and c - 1 start: brightness, pixels for a tone, the way up; eight steps
    -- Multiplier: loaded at f = 7 (brightness), 1 (slope), 2 (way up, x), 3 (pixels for a tone), 4 (way up, y).
    ---------------------------------------------------------------------------
    d_p <= shift_left(resize(d_ph, 20), 3) + d_pl;

    p_dis : process(clk)
        variable f    : unsigned(2 downto 0);
        variable v_u  : unsigned(11 downto 0);
        variable v_sl : unsigned(2 downto 0);
        variable v_t  : unsigned(12 downto 0);
        variable v_r  : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            v_u := (s_x & '1') + (s_sf & '1');
            d_u <= v_u(11 downto 1);
            f   := d_u(2 downto 0);

            -- addresses
            v_sl := resize(r_row(1 downto 0), 3) + unsigned'('0' & not f(1) & f(0));
            if r_lt4 = '1' and v_sl(2) = '0' then
                v_sl := "000";
            end if;
            d_ra(9 downto 8) <= v_sl(1 downto 0);
            d_ra(7 downto 0) <= d_u(10 downto 3);
            if d_u(10 downto 5) = 0 then
                d_ra(1 downto 0) <= "11";
            end if;
            if r_top = '1' or (r_lt4 = '1' and r_row(1 downto 0) = "01" and f(0) = '1') then
                d_q1 <= unsigned(s_cpq(11 downto 0));
            else
                d_q1 <= unsigned(s_rgq);
            end if;
            s_cwe <= '0';
            if f = 5 then
                s_cwe <= r_lt4 and r_row(1) and not r_row(0);
            end if;
            d_q2 <= d_q1;
            d_q3 <= d_q2;
            d_q4 <= d_q3;
            d_e1 <= f_s(d_q1) - f_s(d_q3);

            -- the multiplier
            v_r := f_rec(d_ng(11 downto 7) and (4 downto 0 => d_ng(12)));
            case to_integer(f) is
                when 7      => d_a <= resize(f_s(d_q1) - f_s(d_q2), 14);
                               d_b <= "000" & r_fy;
                when 1      => d_a <= resize(d_e1, 14) - resize(d_e2, 14);
                               d_b <= "000" & r_fy;
                when 2      => d_a <= d_sx;
                               d_b <= v_r;
                when 4      => d_a <= d_syh & "0000";
                               d_b <= d_m;
                when others => d_a <= signed(resize(d_m, 14));
                               d_b <= s_gk;
            end case;
            d_pl <= f_mul(d_a, d_b(2 downto 0));
            d_ph <= f_mul(d_a, d_b(5 downto 3));

            -- brightness, slopes
            v_t := unsigned(f_s(d_q4) + d_p(15 downto 3));
            if f = 1 then
                d_tn <= v_t(11 downto 0);
                d_t1 <= d_tn;
                d_t2 <= d_t1;
                d_t3 <= d_t2;
                d_t4 <= d_t3;
            end if;
            d_gx <= f_s(d_tn) - f_s(d_t2);
            if f = 0 then
                d_e2 <= d_e1;
            end if;
            if f = 3 then
                d_gy  <= d_e2 + d_p(15 downto 3);
                d_gyh <= d_gy;
            end if;
            -- size
            d_ax <= unsigned(d_gx(11 downto 0)) xor (11 downto 0 => d_gx(12));
            if f = 3 then
                d_ay <= unsigned(d_gy(11 downto 0)) xor (11 downto 0 => d_gy(12));
            end if;
            if d_ax > d_ay then
                d_mx <= d_ax;
                d_mn <= d_ay;
            else
                d_mx <= d_ay;
                d_mn <= d_ax;
            end if;
            d_g <= resize(d_mx, 13) + d_mn(11 downto 1);
            -- doubled, up to six times, until the size fills its register
            if f = 2 then
                d_ng <= d_g;
                d_sx <= resize(d_gx, 14);
                d_sy <= resize(d_gyh, 14);
                d_ex <= "110";
            elsif d_ng(12) = '0' and f /= 1 then
                d_ng <= shift_left(d_ng, 1);
                d_sx <= shift_left(d_sx, 1);
                d_sy <= shift_left(d_sy, 1);
                d_ex <= d_ex - 1;
            end if;
            if f = 2 then
                d_m   <= v_r;
                d_syh <= d_sy(13 downto 4);
                d_ey  <= d_ex;
            elsif f(2 downto 1) = "11" or f = 0 then                      -- six doublings less than were done: halved, two at a time
                if d_ey(2 downto 1) /= "00" then
                    d_ey <= d_ey - 2;
                else
                    d_ey <= "000";
                end if;
            end if;
            if f = 5 then
                d_gp <= unsigned(d_p(11 downto 0));
            elsif f(2 downto 1) = "11" or f = 0 then
                if d_ey(2 downto 1) /= "00" then
                    d_gp <= shift_right(d_gp, 2);
                elsif d_ey(0) = '1' then
                    d_gp <= shift_right(d_gp, 1);
                end if;
            end if;
            if f = 4 then
                d_n1x <= d_p(18 downto 12);
            end if;
            if f = 6 then
                d_n1y <= d_p(18 downto 12);
            end if;

            -- eight steps from one column to the next
            if f = 7 then
                d_t  <= d_t4 & "000";
                d_ts <= f_s(d_t3) - f_s(d_t4);
            else
                d_t  <= unsigned(signed(d_t) + resize(d_ts, 15));
            end if;
            if f = 1 then
                d_gi <= d_g0 & "000";
                d_gs <= f_s(d_gp) - f_s(d_g0);
                d_g0 <= d_gp;
            else
                d_gi <= unsigned(signed(d_gi) + resize(d_gs, 15));
            end if;
            if f = 4 then
                d_nx  <= d_n0x & "000";
                d_ny  <= d_n0y & "000";
                d_ndx <= resize(d_n1x, 8) - resize(d_n0x, 8);
                d_ndy <= resize(d_n1y, 8) - resize(d_n0y, 8);
                d_n0x <= d_n1x;
                d_n0y <= d_n1y;
            else
                d_nx <= d_nx + d_ndx;
                d_ny <= d_ny + d_ndy;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Tables the processor fills in vertical blanking. s_ta(11 downto 9) says which one: 0 = the profile (both halves, one after the other),
    -- 2 = by the place within the tone, 4 = palette
    ---------------------------------------------------------------------------
    s_tw <= std_logic_vector(c_a(15 downto 9)) & s_tl(7 downto 2) & s_tm(7) & "00";

    p_rpfa : process(clk)
    begin
        if rising_edge(clk) then
            if c_tw = '1' and s_ta(11 downto 10) = "00" then
                r_pfa(to_integer(s_ta(7 downto 0))) <= s_tw;
            end if;
            s_pfa <= r_pfa(to_integer(a_cd(10)));
        end if;
    end process;

    p_rpfb : process(clk)
    begin
        if rising_edge(clk) then
            if c_tv = '1' then
                r_pfb(to_integer(s_ta(7 downto 0))) <= s_tw;
            end if;
            s_pfb <= r_pfb(to_integer(a_cd(10)));
        end if;
    end process;

    p_rtwo : process(clk)
    begin
        if rising_edge(clk) then
            if c_tw = '1' and s_ta(11 downto 10) = "01" then
                r_two(to_integer(s_ta(7 downto 0))) <= s_tw;
            end if;
            s_two <= r_two(to_integer(a_tw));
        end if;
    end process;

    p_rpy : process(clk)
    begin
        if rising_edge(clk) then
            if c_tw = '1' and s_ta(11) = '1' then
                r_py(to_integer(s_ta(8 downto 0))) <= std_logic_vector(c_a(15 downto 8));
            end if;
            s_pyq <= r_py(to_integer(p_a));
        end if;
    end process;

    p_rpu : process(clk)
    begin
        if rising_edge(clk) then
            if c_tw = '1' and s_ta(11) = '1' then
                r_pu(to_integer(s_ta(8 downto 0))) <= s_tl;
            end if;
            s_puq <= r_pu(to_integer(p_ac));
        end if;
    end process;

    p_rpv : process(clk)
    begin
        if rising_edge(clk) then
            if c_tw = '1' and s_ta(11) = '1' then
                r_pv(to_integer(s_ta(8 downto 0))) <= s_tm;
            end if;
            s_pvq <= r_pv(to_integer(p_ac));
        end if;
    end process;

    -- constant tables
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            s_crq <= r_cr(to_integer(b_ca));
            s_shq <= r_sh(to_integer(h_a));
            s_rxq <= r_rx(to_integer(q_xa));
            s_ryq <= r_ry(to_integer(q_ya));
        end if;
    end process;

    -- delays: 10 clocks (t79 -> t89: tone, the way to the seam) and 17 (t88 -> t105: light; t85 -> t102: the weld and its light; t82 -> t99: tone)
    p_rd1 : process(clk)
    begin
        if rising_edge(clk) then
            r_d1(to_integer(s_wp)) <= std_logic_vector(a_k(6)) & std_logic_vector(a_ox) & std_logic_vector(a_oy(6 downto 1));
            s_dp1 <= s_wp - 8;
            s_d1q <= r_d1(to_integer(s_dp1));
        end if;
    end process;

    s_dp2(7 downto 4) <= s_wp(7 downto 4) - 1;
    s_dp2(3 downto 0) <= s_wp(3 downto 0);

    p_rd2 : process(clk)
    begin
        if rising_edge(clk) then
            r_d2(to_integer(s_wp)) <= std_logic_vector(c_sh) & std_logic_vector(a_k(9)) & c_wd & std_logic_vector(a_vw(12)(7 downto 2));
            s_d2q <= r_d2(to_integer(s_dp2));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Where a pixel is, in pixels of 1080 lines (SD shows the middle: from 240 on)
    ---------------------------------------------------------------------------
    e_yi <= e_y(13 downto 3);

    p_pos : process(clk)
        variable v_t : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                e_y <= (others => '0');
            elsif s_av(7) = '1' and s_av(6) = '0' then
                if s_il = '1' then
                    e_y <= e_y + (s_cvy & '0');
                else
                    e_y <= e_y + s_cvy;
                end if;
            end if;
            if p_av(79) = '0' then
                e_x <= "000" & s_vc(1) & s_vc(1) & s_vc(1) & s_vc(1) & "0000";
            elsif s_x(0) = '1' then
                e_x <= e_x + s_cvx(4 downto 2);
            end if;
            if p_av(80) = '0' then
                e_kx <= (others => '0');
            else
                e_kx <= e_kx + s_cvx(4 downto 2);
            end if;
            -- the breath: a slow wave along the diagonal, 2,700 pixels long; straight up and down again
            e_ph <= e_x(10 downto 1) + ("00" & e_x(10 downto 2)) + e_yi(10 downto 1) + s_tb;
            v_t  := e_ph(9 downto 0) xor (9 downto 0 => e_ph(10));
            e_wv <= (others => '0');
            if s_sw(3) = '1' then
                e_wv <= signed((not v_t(9)) & v_t(8 downto 3));
            end if;
            s_wob <= resize(s_swl, 11) + shift_left(resize(e_wv, 11), 2);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- t73 .. t79: the tone, the nearer seam, how far it is (quarter pixels) and which way
    ---------------------------------------------------------------------------
    p_ton : process(clk)
        variable v_t  : signed(16 downto 0);
        variable v_k  : unsigned(2 downto 0);
        variable v_f  : unsigned(9 downto 0);
        variable v_tp, v_lo, v_lg : std_logic;
        variable v_s  : unsigned(15 downto 0);
        variable v_g  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- t74: brightness x tones
            v_t  := f_mul(f_s(d_t(14 downto 2)), s_n);
            a_tn <= unsigned(v_t(15 downto 0));
            -- t75: the tone, and how far into it from the seam that counts
            v_k  := a_tn(15 downto 13);
            v_f  := a_tn(12 downto 3);
            v_tp := '0';
            if v_k = s_n1 then
                v_tp := '1';
            end if;
            v_lo := '0';
            a_in <= '0';
            if v_k /= 0 then
                v_lo := v_tp or not v_f(9);
                a_in <= not v_tp;
            end if;
            a_u  <= v_f xor (9 downto 0 => not v_lo);
            a_k  <= v_k & a_k(2 to 8);
            if a_k(6) = "000" and a_d4(9 downto 8) /= "00" then                             -- the darkest tone, 64 pixels and more from its seam: 6
                a_k(7) <= "110";
            end if;
            a_lo <= a_lo(11 downto 2) & v_lo;
            a_tp <= a_tp(4 downto 2) & v_tp;
            -- t76 .. t78: x pixels a tone
            for i in 0 to 3 loop
                a_p(i) <= f_mul(f_s(a_u), d_gi(3 * i + 5 downto 3 * i + 3));
            end loop;
            a_q0 <= resize(a_p(0), 17) + shift_left(resize(a_p(1), 17), 3);
            a_q1 <= resize(a_p(2), 17) + shift_left(resize(a_p(3), 17), 3);
            v_s  := unsigned(a_q1(15 downto 0)) + unsigned(a_q0(15 downto 6));
            a_d4 <= v_s(13 downto 4) or (9 downto 0 => v_s(15) or v_s(14));

            -- t79: the way to the seam; the point of the seam the creases start from is worked out for x and y by turns
            a_ox <= d_nx(9 downto 3) xor (6 downto 0 => a_lo(5));
            a_oy <= d_ny(9 downto 3) xor (6 downto 0 => a_lo(5));
            if s_x(0) = '1' then
                a_ma <= d_nx(9 downto 3) xor (6 downto 0 => a_lo(5));
            else
                a_ma <= d_ny(9 downto 3) xor (6 downto 0 => a_lo(5));
            end if;
            a_mb <= a_d4(8 downto 2) or (6 downto 0 => a_d4(9));
            -- the profile's address: half pixels up to 32, whole ones from there
            v_lg := '0';
            if a_d4(9 downto 7) /= 0 then
                v_lg := '1';
            end if;
            if a_d4(9 downto 7) = 7 then
                a_cd(6) <= (others => '1');
            elsif v_lg = '1' then
                a_cd(6) <= (a_d4(9 downto 7) + 1) & a_d4(6 downto 2);
            else
                a_cd(6) <= "00" & a_d4(6 downto 1);
            end if;
            a_cd(7 to 10) <= a_cd(6 to 9);
            -- by turns: the place within the tone (t76), the distance from the seam above (t79)
            v_g := d_gi(14 downto 5) - a_d4(9 downto 2);
            if s_x(0) = '0' then
                a_tw <= '0' & (a_u(8 downto 2) and (6 downto 0 => a_in));
            elsif a_tp(5) = '1' then
                a_tw <= (others => '1');
            elsif a_lo(5) = '1' then
                a_tw <= '1' & (v_g(6 downto 0) or (6 downto 0 => v_g(9) or v_g(8) or v_g(7)));
            else
                a_tw <= '1' & (a_d4(8 downto 2) or (6 downto 0 => a_d4(9)));
            end if;

            -- t80: how much the seam's side looks up to the lamp; t81: the weld's light, two crossed knurls 7 pixels apart
            a_dt <= resize(a_ox, 8) + a_oy;
        end if;
    end process;

    p_wld : process(clk)
        variable v_a, v_b : unsigned(2 downto 0);
        variable v_n : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            v_a := e_kx(3 downto 1) + e_yi(2 downto 0);
            v_b := e_kx(3 downto 1) - e_yi(2 downto 0);
            if v_a(2) = '1' then
                if v_b(2) = '1' then v_n := to_unsigned(88, 8); else v_n := to_unsigned(106, 8); end if;
            else
                if v_b(2) = '1' then v_n := to_unsigned(61, 8); else v_n := to_unsigned(79, 8); end if;
            end if;
            a_vw(8) <= v_n + unsigned(resize(a_dt(7 downto 1), 8));
            a_vw(9 to 12) <= a_vw(8 to 11);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- t79 .. t89: creases. They are read at the nearest point of the seam, so they run square to it; every second pixel
    ---------------------------------------------------------------------------
    p_crs : process(clk)
        variable v_o : unsigned(2 downto 0);
        variable v_p : unsigned(8 downto 0);
        variable v_m : signed(10 downto 0);
        variable v_s : signed(8 downto 0);
        variable v_w : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- t80
            b_ml <= f_mul(a_ma, a_mb(3 downto 0));
            b_mh <= f_mul(a_ma, a_mb(6 downto 4));
            v_o  := a_k(6)(0) & a_k(6)(1) & a_k(6)(2);                         -- every tone has its own
            if s_x(0) = '0' then
                b_pk <= (e_x(8 downto 6) + v_o) & e_x(5 downto 0);
            else
                b_pk <= (e_yi(8 downto 6) + (v_o xor "100")) & e_yi(5 downto 0);
            end if;
            -- t81: the place
            v_m  := resize(b_mh, 11) + resize(b_ml(10 downto 4), 11);
            v_p  := b_pk + unsigned(v_m(10 downto 2));
            b_ca <= v_p(8 downto 1);
            -- t82: out of the table; t84: across + down
            b_ch <= s_crq;
            if s_x(0) = '0' then
                v_s  := resize(signed(b_ch(15 downto 8)), 9) + signed(s_crq(15 downto 8));
                b_c1 <= v_s(8 downto 1);
                v_s  := resize(signed(b_ch(7 downto 0)), 9) + signed(s_crq(7 downto 0));
                b_c2 <= v_s(8 downto 1);
            end if;
            -- t85 .. t88: x their strengths, one after the other
            if s_x(0) = '1' then
                b_wa <= b_c1;
                b_wb <= unsigned(s_pfa(15 downto 10));
            else
                b_wa <= b_c2;
                b_wb <= unsigned(s_pfa(8 downto 3));
            end if;
            b_wl <= f_mul(b_wa, b_wb(2 downto 0));
            b_wh <= f_mul(b_wa, b_wb(5 downto 3));
            v_w  := shift_left(resize(b_wh, 16), 3) + b_wl;
            if s_x(0) = '0' then
                v_w := v_w + b_ac;
            end if;
            b_ac <= v_w;
            -- t89
            if s_x(0) = '1' then
                if b_ac(15 downto 12) = "0000" or b_ac(15 downto 12) = "1111" then
                    b_w <= b_ac(12 downto 5);
                else
                    b_w <= b_ac(15) & (6 downto 0 => not b_ac(15));
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- t80 .. t88: how much light a place gets: turned down to the seam, in the shadow of the balloon above; the weld
    ---------------------------------------------------------------------------
    p_lit : process(clk)
        variable v_f : signed(7 downto 0);
        variable v_x : signed(9 downto 0);
        variable v_s : signed(6 downto 0);
        variable v_j : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            -- the shadow, stronger on the side that faces the lamp (t81 .. t84), taken from the tone's own strength (Holo)
            if s_x(0) = '1' then
                c_sd <= unsigned(s_two(15 downto 10));
                v_f  := to_signed(29, 8) + (a_dt(7 downto 1) xor (6 downto 0 => a_lo(7)));
                if v_f(7) = '1' then
                    c_fc <= "0000";
                elsif v_f(6) = '1' then
                    c_fc <= "1111";
                else
                    c_fc <= unsigned(v_f(5 downto 2));
                end if;
            end if;
            c_x1 <= resize(f_mul(f_s(c_sd), c_fc(2 downto 0)), 10);
            c_x2 <= resize(f_mul(f_s(c_sd), '1' & c_fc(3)), 9);
            v_x  := resize(c_x2, 10) + c_x1(9 downto 3);
            c_xs <= unsigned(v_x(7 downto 2));
            v_s := to_signed(63, 7) - f_s(c_xs);
            if s_x(0) = '1' then
                c_sb <= unsigned(v_s(5 downto 0));
                if v_s(6) = '1' or v_s(5 downto 2) = 0 then
                    c_sb <= to_unsigned(4, 6);
                end if;
            end if;
            -- t85: this pixel's profile
            c_l  <= unsigned(s_pfb(15 downto 9));
            c_d  <= unsigned(s_pfb(8 downto 3));
            c_wd <= s_pfb(2);
            -- t86
            c_d2 <= c_d;
            if c_wd = '0' then
                c_s2 <= c_sb;
            elsif a_lo(12) = '1' then
                c_s2 <= to_unsigned(63, 6);
            else
                c_s2 <= to_unsigned(39, 6);
            end if;
            -- t87, t88
            c_p0 <= f_mul(f_s(c_d2), c_s2(2 downto 0));
            c_p1 <= f_mul(f_s(c_d2), c_s2(5 downto 3));
            v_x  := c_p1 + c_p0(9 downto 3);
            c_sh <= unsigned(v_x(8 downto 3));

            -- the lean of a round balloon: by the distance from the seam or by the place within the tone, whichever is flatter (t88)
            if s_x(0) = '0' then
                c_lt(1) <= unsigned(s_two(15 downto 9));
                c_lt(2 to 5) <= c_lt(1 to 4);
                c_lh <= c_l;
                if c_lh < c_lt(5) then
                    c_lm <= c_lh;
                else
                    c_lm <= c_lt(5);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The sheet: a slow bend and a crumple of flat facets, each two ways (across, down). Read from a tile of 16 x 16 points that lies askew,
    -- straight between them, once every 16 clocks, and straight from there to the next. One multiplier, 16 steps (q = s_x(3 downto 0)):
    --   point n is asked for at q = n: slow bend across (4 points), folds across (4), then the same down
    --   even q     between two points of a row
    --   q = 1, 5   between two rows              q = 7, 3   x how strong
    -- A result is there three clocks after its step.
    ---------------------------------------------------------------------------
    p_sht : process(clk)
        variable q    : unsigned(3 downto 0);
        variable v_i, v_j : unsigned(3 downto 0);
        variable v_s1, v_s0 : signed(10 downto 0);
        variable v_b  : unsigned(5 downto 0);
        variable v_t  : signed(15 downto 0);
        variable v_d  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            q := s_x(3 downto 0);
            -- where: x + y / 2 and y - x / 2; the first point lies 32 clocks before the line
            if s_x(10 downto 4) = 0 then
                case to_integer(unsigned(s_vc)) is
                    when 0      => h_x <= to_unsigned(2016, 11);
                    when 1      => h_x <= to_unsigned(2000, 11);
                    when others => h_x <= to_unsigned(176, 11);
                end case;
            elsif q = 14 then
                h_x <= h_x + (s_cvx & '0');
            end if;
            if q = 15 then
                h_u <= h_x(9 downto 0) + e_yi(10 downto 1);
                h_v <= e_yi(9 downto 0) - h_x(10 downto 1);
            end if;
            -- the points
            if q(2) = '0' then
                v_i := h_u(9 downto 6);
                v_j := h_v(9 downto 6);
                v_i(3) := v_i(3) xor q(3);
                v_j(3) := v_j(3) xor q(3);
            else
                v_i := h_u(8 downto 5);
                v_j := h_v(8 downto 5);
            end if;
            h_a <= (v_j + ("000" & q(1))) & (v_i + ("000" & q(0)));
            -- point n is in h_n at q = n + 3
            v_i := q - 2;
            if v_i(2) = '0' then
                h_n <= signed(s_shq(15 downto 10));
            elsif v_i(3) = '0' then
                h_n <= signed(s_shq(9 downto 5)) & '0';
            else
                h_n <= signed(s_shq(4 downto 0)) & '0';
            end if;
            h_np <= h_n;
            if q = 3 then
                h_fu <= h_u(5 downto 0);
            end if;
            if q = 7 then
                h_fv <= h_v(5 downto 0);
            end if;

            -- the multiplier: (s1 - s0) x b + s0
            if q(0) = '0' then
                v_s1 := h_n & "00000";
                v_s0 := h_np & "00000";
                v_b  := h_fu;
            elsif q(1) = '0' then
                v_s1 := h_r(10 downto 0);
                v_s0 := h_h0;
                v_b  := h_fv;
            else
                v_s1 := h_vh;
                v_s0 := (others => '0');
                v_b  := h_gs;
            end if;
            if q(0) = '0' then
                if q(2) = '0' then                                                          -- folds: points twice as close
                    v_b := v_b(4 downto 0) & '0';
                end if;
            elsif q(1) = '0' then
                if q(2) = '1' then
                    v_b := v_b(4 downto 0) & '0';
                end if;
            elsif q(2) = '0' then
                v_b := h_gc;
            end if;
            h_op <= resize(v_s1, 12) - resize(v_s0, 12);
            h_b  <= v_b;
            h_c0 <= v_s0;
            h_pl <= f_mul(h_op, h_b(2 downto 0));
            h_ph <= f_mul(h_op, h_b(5 downto 3));
            h_c1 <= h_c0;
            v_t  := resize(h_ph, 16) + h_pl(14 downto 3);
            h_r  <= resize(h_c1, 12) + v_t(14 downto 3);
            if q(1 downto 0) = 3 then
                h_h0 <= h_r(10 downto 0);
            end if;
            if q(1 downto 0) = 0 then
                h_vh <= h_r(10 downto 0);
            end if;

            -- slow bend + folds; then sixteen steps from the last sum to this one
            if q(2 downto 0) = 2 then
                h_dn <= resize(h_r, 13);
            elsif q(2 downto 0) = 6 then
                h_dn <= h_dn + h_r;
            end if;
            if q = 7 then
                h_dx <= h_dn - h_ax(15 downto 4);
            end if;
            if q = 15 then
                h_dy <= h_dn - h_ay(15 downto 4);
            end if;
            if s_x(10 downto 5) = 0 then
                h_ax <= (others => '0');
                h_ay <= (others => '0');
            else
                h_ax <= h_ax + h_dx;
                h_ay <= h_ay + h_dy;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- t89 .. t97: the lean of the foil, across and down by turns: toward the seam x roundness, sideways x crease, + the sheet
    ---------------------------------------------------------------------------
    p_len : process(clk)
        variable v_m : signed(8 downto 0);
        variable v_n : signed(11 downto 0);
        variable v_b : signed(10 downto 0);
        variable v_a : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            -- t90
            if s_x(0) = '0' then
                v_m  := f_s(c_lm) + resize(b_w(7 downto 3), 9);
                m_1b <= unsigned(v_m(6 downto 0));
                if v_m(8) = '1' then
                    m_1b <= (others => '0');
                elsif v_m(7) = '1' then
                    m_1b <= (others => '1');
                end if;
                m_2b <= b_w;
                m_1a <= signed(s_d1q(12 downto 6));
                m_2a <= signed(not (s_d1q(5 downto 0) & '0'));
            else
                m_1a <= signed(s_d1q(5 downto 0) & '0');
                m_2a <= signed(s_d1q(12 downto 6));
            end if;
            m_kq <= s_d1q(14 downto 13);
            m_dk <= m_dk(1 downto 0) & '0';
            if s_d1q(15 downto 13) = "000" then
                m_dk(0) <= '1';
            end if;
            -- t91
            m_1l <= f_mul(m_1a, m_1b(3 downto 0));
            m_1h <= f_mul(m_1a, m_1b(6 downto 4));
            m_2l <= f_mul(m_2a, unsigned(m_2b(3 downto 0)));
            m_2h <= f_muls(m_2a, m_2b(7 downto 4));
            m_kr <= m_kq;
            -- t92
            m_n1 <= resize(m_1h, 12) + m_1l(10 downto 4);
            m_n2 <= resize(m_2h, 12) + m_2l(10 downto 4);
            -- t92, t93: the sheet; every tone has its own piece of it (turned, or the other way round), the darkest half of it
            if (s_x(0) xor m_kr(0)) = '0' then
                v_b := h_ax(15 downto 5);
            else
                v_b := h_ay(15 downto 5);
            end if;
            if s_x(0) = '0' and m_kr(1) = '1' then
                v_b := not v_b;
            end if;
            m_bt <= v_b;
            m_n3 <= m_n1 + m_n2;
            if m_dk(2) = '1' then
                m_bs <= m_bt(10) & m_bt(10 downto 1);
            else
                m_bs <= m_bt;
            end if;
            -- t94
            v_n := m_n3 + m_bs;
            if v_n(11) = '1' and v_n(10 downto 9) /= "11" then
                m_n <= to_signed(-510, 10);
            elsif v_n(11) = '0' and v_n(10 downto 9) /= "00" then
                m_n <= to_signed(510, 10);
            else
                m_n <= v_n(9 downto 0);
            end if;
            -- t96 (across), t97 (down): in the pixels between, half way
            m_nd <= m_n;
            m_ne <= m_nd;
            v_a  := resize(m_n, 11) + m_ne;
            if s_x(0) = '0' then
                m_x <= m_nd;
                m_y <= v_a(10 downto 1);
            else
                m_x <= v_a(10 downto 1);
                m_y <= m_nd;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- t97 .. t102: what the foil sees of the room that way: wall + one pattern across x one pattern down
    ---------------------------------------------------------------------------
    p_rom2 : process(clk)
        variable v_d : unsigned(1 downto 0);
        variable v_a : unsigned(9 downto 0);
        variable v_p : signed(8 downto 0);
        variable v_v : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- t97, t98: the two addresses, dithered
            v_d  := s_x(0) & (s_x(1) xor s_ln(0));
            v_a  := unsigned(m_x) + (s_tu & v_d);
            q_xa <= v_a(9 downto 2);
            v_d  := not s_x(0) & (s_x(1) xor s_ln(0));
            v_a  := unsigned(m_y) + v_d;
            q_ya <= v_a(9 downto 2);
            -- t99
            q_f  <= unsigned(s_rxq(15 downto 12));
            if s_d2q(9 downto 8) = "11" then                                               -- hardly a window there
                q_f <= "00" & unsigned(s_rxq(15 downto 14));
            end if;
            q_sl <= s_rxq(11 downto 10);
            q_sn <= unsigned(s_rxq(9 downto 4));
            -- t100
            q_f2 <= q_f;
            case q_sl is
                when "00"   => q_yy <= unsigned(s_ryq(9 downto 6));
                when "01"   => q_yy <= unsigned(s_ryq(5 downto 3)) & '0';
                when others => q_yy <= '0' & unsigned(s_ryq(2 downto 0));
            end case;
            v_d  := s_x(0) & (s_x(1) xor s_ln(0));
            q_bs <= (unsigned(s_ryq(15 downto 10)) & v_d) + q_sn;
            -- t101
            v_p  := f_mul(f_s(q_f2), q_yy);
            q_pr <= unsigned(v_p(7 downto 0));
            q_b2 <= q_bs;
            -- t102
            v_v  := ('0' & q_b2) + q_pr;
            q_v  <= v_v(7 downto 0) or (7 downto 0 => v_v(8));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- t97 .. t102: the hue of rainbow foil: it follows the lean and the turn of the room; every tone starts elsewhere
    ---------------------------------------------------------------------------
    p_hue : process(clk)
        variable v_c : unsigned(7 downto 0);
        variable v_f : unsigned(9 downto 0);
        variable v_k : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            -- facets: strips of 32 pixels along both diagonals cut it into lozenges, each a few steps of hue away from the next
            v_f  := e_x(9 downto 0) + (e_yi(9 downto 0) xor (9 downto 0 => s_x(0)));
            i_f  <= v_f(9 downto 5);
            i_fb <= i_f;
            if s_x(0) = '0' then
                i_f1 <= f_lut(x"2B53", i_f(4) & i_f(3) & i_fb(3) & i_fb(1))
                      & f_lut(x"46DC", i_f(1) & i_f(2) & i_fb(1) & i_fb(4))
                      & f_lut(x"D661", i_f(4) & i_f(2) & i_fb(1) & i_fb(0))
                      & f_lut(x"5857", i_f(3) & i_f(0) & i_fb(0) & i_fb(2))
                      & f_lut(x"6B92", i_f(3) & i_f(0) & i_fb(3) & i_fb(4))
                      & f_lut(x"C372", i_f(3) & i_f(2) & i_fb(2) & i_fb(3))
                      & f_lut(x"D8B4", i_f(2) & i_f(4) & i_fb(0) & i_fb(3))
                      & f_lut(x"8CA7", i_f(4) & i_f(2) & i_fb(2) & i_fb(1));
            end if;
            i_f2 <= f_lut(x"4DCC", i_f1(7) & i_f1(3) & i_f1(5) & i_f1(0))
                  & f_lut(x"866B", i_f1(4) & i_f1(5) & i_f1(6) & i_f1(1))
                  & f_lut(x"6EC1", i_f1(3) & i_f1(1) & i_f1(4) & i_f1(5))
                  & f_lut(x"9479", i_f1(5) & i_f1(3) & i_f1(2) & i_f1(6));
            i_h1 <= unsigned(m_x(8 downto 1)) + unsigned(m_x(9 downto 2));
            i_h2 <= i_h1 + unsigned(m_y(8 downto 1));
            i_h3 <= i_h2 + s_tu;
            i_h4 <= i_h3 + (s_fo & i_f2 & '0');
            v_k := unsigned(s_d2q(9 downto 7));
            if v_k(2 downto 1) = "11" then
                v_k := "000";
            end if;
            i_k(27) <= v_k;
            i_kh    <= v_k and (2 downto 0 => not s_sw(0));
            i_k(28 to 29) <= i_k(27 to 28);
            -- the lower a tone of rainbow foil, the less light it sends back: 1, 7/8, 5/8, 1/2, the darkest 3/8
            i_j  <= s_n1 - i_k(27);
            i_hf <= '0';
            i_le <= '0';
            i_mo <= '0';
            if s_sw(2) = '1' then
                if i_k(28) = 0 then
                    i_hf <= '1';
                    i_le <= '1';
                elsif i_j = 1 then
                    i_le <= '1';
                elsif i_j = 2 then
                    i_hf <= '1';
                    i_mo <= '1';
                elsif i_j /= 0 then
                    i_hf <= '1';
                end if;
            end if;
            v_c  := i_kh & "00000";
            v_c  := v_c + (i_kh & "000");
            i_h5 <= i_h4 + v_c;
            i_h6 <= ("00" & i_h5) + ('0' & i_h5 & '0');
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- t103 .. t108: colour from the palette, x the light of the place (Y at every pixel, Cb and Cr by turns)
    --   palette: foil (tone, 3 bits) and light (6 bits); Holo: hue 0 .. 23 and light (4 bits), and from 384 on the welds: tone (3) and light (4)
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_l : unsigned(5 downto 0);
        variable v_4 : unsigned(4 downto 0);
        variable v_p, v_q, v_a : unsigned(8 downto 0);
        variable v_t : unsigned(9 downto 0);
        variable v_y, v_c : signed(14 downto 0);
        variable v_b : std_logic;
    begin
        if rising_edge(clk) then
            v_p := '0' & q_v;
            if i_hf = '1' then
                v_p := "00" & q_v(7 downto 1);
            end if;
            v_q := (others => '0');
            if i_le = '1' then
                v_q := not ("0000" & q_v(7 downto 3));
            elsif i_mo = '1' then
                v_q := "0000" & q_v(7 downto 3);
            end if;
            v_p := v_p + v_q;
            p_l <= v_p(7 downto 2);
            p_w <= s_d2q(6 downto 0);
            p_dz <= s_x(1) xor s_ln(0);
            p_k <= i_k(29);
            v_t := i_h6 + ((s_x(0) & (s_x(1) xor s_ln(0))) & "000");
            p_h <= v_t(9 downto 5);
            if v_t(9 downto 8) = "11" then                                                  -- hue 24 is hue 0
                p_h(4 downto 3) <= "00";
            end if;
            -- t104: the palette's address
            v_l := p_l;
            if p_w(6) = '1' then
                v_l := unsigned(p_w(5 downto 0));
            end if;
            v_b := (v_l(1) and s_x(0)) or (v_l(1) and v_l(0) and p_dz) or (v_l(0) and p_dz and s_x(0));
            v_4 := ('0' & v_l(5 downto 2)) + v_b;
            if s_sw(2) = '0' then
                v_a := p_k & v_l;
            elsif p_w(6) = '1' then
                v_a := "11" & p_k & v_l(5 downto 2);
            else
                v_a := p_h & (v_4(3 downto 0) or (3 downto 0 => v_4(4)));
            end if;
            p_a <= v_a;
            if s_x(0) = '0' then                                                            -- both colour values of two pixels from the same place
                p_ac <= v_a;
            end if;
            -- t106
            p_y <= unsigned(s_pyq);
            if s_x(0) = '0' then
                p_c <= signed(s_puq);
            else
                p_c <= signed(s_pvq);
            end if;
            p_s <= unsigned(s_d2q(15 downto 10));
            -- t107
            p_y0 <= f_mul(f_s(p_y), p_s(2 downto 0));
            p_y1 <= f_mul(f_s(p_y), p_s(5 downto 3));
            p_c0 <= f_mul(p_c, p_s(2 downto 0));
            p_c1 <= f_mul(p_c, p_s(5 downto 3));
            -- t108
            v_y  := shift_left(resize(p_y1, 15), 3) + p_y0;
            v_c  := shift_left(resize(p_c1, 15), 3) + p_c0;
            s_ey <= unsigned(v_y(13 downto 4));
            if s_x(0) = '0' then
                s_eu <= v_c(13 downto 4);
            else
                s_ev <= v_c(13 downto 4);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The own scene (K6 to the left): balls, hearts and stars going up. The processor sends every balloon that crosses the row of cells that is
    -- drawn next; it is painted into the row, the larger value stays. Four clocks a cell: four points of its shape, straight between them, then
    -- a soft edge and a dome. A cell is written three cells after it was looked up. While the row is read (on its last line) it is wiped.
    ---------------------------------------------------------------------------
    t_ad <= s_x(10 downto 3) + 1 when r_lst = '1' else t_c;
    t_we <= '1' when t_f = 3 and t_v = 3 and t_e > unsigned(s_s1q(15 downto 8)) else '0';
    t_wr <= t_we when r_lst = '0' else (s_x(2) and s_x(1) and not s_x(0));

    p_rsd : process(clk)
    begin
        if rising_edge(clk) then
            s_sdq <= r_sd(to_integer(t_a));
        end if;
    end process;

    p_own : process(clk)
        variable v_a  : unsigned(9 downto 0);
        variable v_1, v_0 : unsigned(7 downto 0);
        variable v_m  : signed(13 downto 0);
        variable v_ka, v_kb : unsigned(4 downto 0);
        variable v_e  : unsigned(8 downto 0);
        variable v_g  : unsigned(7 downto 0);
        variable v_c  : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            -- from the processor: brightness; where the row's first cell lies in the balloon, then the way from one cell to the next; shape, and go
            t_st <= w_pj;
            if w_ph = '1' then t_h  <= unsigned(c_a(7 downto 0)); end if;
            if w_pi = '1' then t_dx <= c_a(15 downto 0); end if;
            if w_pj = '1' then t_dy <= c_a(15 downto 0); end if;
            if w_go = '1' then
                t_k  <= std_logic_vector(c_a(1 downto 0));
                t_on <= '1';
            end if;
            case to_integer(unsigned(s_vc)) is
                when 0      => v_c := "111111";
                when 1      => v_c := "101100";
                when others => v_c := "011011";
            end case;
            t_f <= "00";
            if t_on = '1' then
                t_f <= t_f + 1;
                if t_f = 3 then
                    t_c <= t_c + 1;
                    if t_v /= 3 then
                        t_v <= t_v + 1;
                    end if;
                end if;
                if t_x(15) = '1' and (t_x(14 downto 11) /= "1111" or t_x(10 downto 9) = "00") then    -- still far away: a cell a clock
                    t_f  <= "11";
                    t_v  <= "00";
                    t_sl <= "11";                                                           -- what is still on its way counts for nothing
                end if;
            else
                t_v <= "00";
            end if;
            if t_st = '1' or t_f = 3 then
                t_x <= t_x + t_dx;
                t_y <= t_y + t_dy;
            end if;
            if t_f = 3 and (t_c(7 downto 2) = v_c or (t_x(15) = '0' and (t_x(14 downto 11) /= 0 or t_x(10 downto 9) = "11"))) then    -- the row's end, or well past it
                t_on <= '0';
                t_x  <= (others => '0');
                t_y  <= (others => '0');
                t_c  <= (others => '0');
            end if;

            -- four points around the place
            v_a := unsigned(t_x(9 downto 0)) xor (9 downto 0 => t_x(15));
            t_a <= (((not t_y(12)) & unsigned(t_y(11 downto 8))) + ("0000" & t_f(1))) & (v_a(9 downto 6) + ("000" & t_f(0)));
            if t_f = 1 then
                t_sl <= t_k;
                if v_a(9 downto 6) = "1111" or (t_x(15 downto 10) /= "000000" and t_x(15 downto 10) /= "111111") or (t_y(15 downto 12) /= "0000" and t_y(15 downto 12) /= "1111") then
                    t_sl <= "11";                                                           -- off the table: nothing there
                end if;
            end if;
            if t_f = 3 then
                t_fx <= v_a(5 downto 2);
                t_fy <= unsigned(t_y(7 downto 4));
                t_fz <= t_fy;
            end if;
            case t_sl is
                when "00"   => t_n <= unsigned(s_sdq(14 downto 10));
                when "01"   => t_n <= unsigned(s_sdq(9 downto 5));
                when "10"   => t_n <= unsigned(s_sdq(4 downto 0));
                when others => t_n <= (others => '0');
            end case;
            t_np <= t_n;
            -- between them; in the fourth step the depth is spread about the outline: the edge is softer with Smooth and on coarser cells
            v_ka := '0' & s_bc(5 downto 2);
            v_kb := (others => '0');
            if s_vc = "00" then
                v_ka := s_bc(5 downto 1);
                v_kb := '0' & s_bc(5 downto 2);
            elsif s_vc = "01" then
                v_kb := "00" & s_bc(5 downto 3);
            end if;
            t_ks <= v_ka + v_kb;
            if t_f = 1 then
                v_1 := t_h1;
                v_0 := t_h0;
                t_b <= '0' & t_fz;
            elsif t_f = 3 then
                v_1 := unsigned(t_r(7 downto 0));
                v_0 := to_unsigned(43, 8);
                t_b <= t_ks;
            else
                v_1 := t_n & "000";
                v_0 := t_np & "000";
                t_b <= '0' & t_fx;
            end if;
            t_o  <= f_s(v_1) - f_s(v_0);
            t_c0 <= v_0;
            v_m  := f_mul(t_o, t_b);
            t_r  <= signed(resize(t_c0, 10)) + v_m(13 downto 4);
            if t_f = 0 then
                t_h1 <= unsigned(t_r(7 downto 0));
            end if;
            if t_f = 2 then
                t_h0 <= unsigned(t_r(7 downto 0));
            end if;

            -- a soft edge, then a dome as bright as the balloon
            v_g := unsigned(t_r(7 downto 0)) - 16;
            if v_g < 22 then
                v_e := '0' & v_g(6 downto 0) & '0';
            elsif v_g < 66 then
                v_e := (v_g(6 downto 0) & "00") - 44;
            else
                v_e := ('0' & v_g(6 downto 0) & '0') + 88;
            end if;
            if t_r < 16 then
                v_e := (others => '0');
            elsif t_r(8) = '1' or v_g >= 84 then
                v_e := "011111111";
            end if;
            if t_f = 1 then
                t_ve <= v_e(7 downto 0);
            end if;
            if t_f = 3 then
                t_vd <= t_h + unsigned(t_r(7 downto 2));
            end if;
            if r_lst = '1' then
                t_e <= to_unsigned(26, 8);
            elsif t_f = 2 then
                if t_ve < t_vd then
                    t_e <= t_ve;
                else
                    t_e <= t_vd;
                end if;
            end if;
            if s_x(2 downto 0) = 4 then
                s_hv <= unsigned(s_s1q(15 downto 8)) & "0000";
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: light x 11/16 of the range (white 767), [1 2 1] / 4 (the first and the last pixel stand in for what lies beyond them), gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if p_av(C_E) = '1' then
                v_y   := resize(s_ey, 14) + resize(s_ey & '0', 14) + resize(s_ey & "000", 14);
                s_oy0 <= v_y(13 downto 4);
                s_ou0 <= s_eu;
                s_ov0 <= s_ev;
            end if;
            -- C_E + 3
            s_oy1 <= s_oy0;
            s_oy2 <= s_oy1;
            v_s   := resize(s_oy0, 12) + resize(s_oy1 & '0', 12) + resize(s_oy2, 12) + 2;
            s_oyf <= v_s(11 downto 2);
            s_ou1 <= s_ou0;
            s_ou2 <= s_ou1;
            v_c   := resize(s_ou0, 12) + resize(s_ou1 & '0', 12) + resize(s_ou2, 12) + 2;
            s_ouf <= v_c(11 downto 2);
            s_ov1 <= s_ov0;
            s_ov2 <= s_ov1;
            v_c   := resize(s_ov0, 12) + resize(s_ov1 & '0', 12) + resize(s_ov2, 12) + 2;
            s_ovf <= v_c(11 downto 2);
            if p_av(C_E + 2) = '0' then
                s_oy2 <= s_oy0;
                s_ou2 <= s_ou0;
                s_ov2 <= s_ov0;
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
            s_out.field_n <= s_rs_q(2);
            s_out.vsync_n <= s_rs_q(1);
            s_out.hsync_n <= s_rs_q(0);
        end if;
    end process;

    data_out <= s_out;

end architecture;
